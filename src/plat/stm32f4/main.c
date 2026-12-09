/* main.c - cefi on an STM32F4 board: start-up, the 1 kHz loop, the tuner link,
 * CAN, the SD log, controller commands and the wideband flasher. Platform code
 * (C99). The engine logic itself is the universal-C core. */
#include <string.h>
#include "board_cfg.h"
#include "hw.h"
#include "usb.h"
#include "ce_engine.h"
#include "ce_can.h"
#include "ce_mlg.h"
#include "ce_ts.h"
#include "tsuart.h"
#include "ce_wbf.h"
#include "ce_msc.h"
#include "ce_rdisk.h"
#ifdef BOARD_ETH
#include "ce_net.h"
#include "eth.h"
#endif
#include "ce_version.h"

/* the wideband controller's firmware, built in when WBO_IMAGE is given to build.sh */
extern const unsigned char wbo_image[];
extern const unsigned long wbo_image_len;
/* the TunerStudio .ini (ini/cefi.ini), built in by build.sh for the USB drive */
extern const unsigned char ini_image[];
extern const unsigned long ini_image_len;

ce_engine eng;                      /* shared with the interrupt handlers in hw.c */
static ce_cfg cfg;                  /* the tune the engine runs on */
static ce_cfg cand;                 /* an edited tune being checked */
static unsigned char page[CE_PAGE_SIZE];
static ce_ts ts;
static ce_can can;
static ce_log logger;
static ce_wbf wbf;
static int page_dirty, sd_card, log_tried, wbf_on, can_up;
static int restart_wait;          /* a layout change waits for the engine to stop */
static unsigned char wbf_status;    /* shown as benchStatus: 2 flashing, 3 done, 4 failed */
static unsigned sys_cmd;            /* reboot / DFU, done once the reply has gone */
static uint32_t sys_at;
static uint32_t ms_now, us_last;
static unsigned comm_blink;
static int usb_on;
static ce_rdisk rdisk;              /* USB drive 0: the .ini, read only */
/* USB drive 1: the SD card, on request (CE_SYS_MSC_SD). 0 off, 1 wait for the log to
   close, 2 start the card, 3 read its size, 4 on */
static int msc_sd;                    /* 0 off, 1 log closing, 2 card start, 3 size, 4 host owns it, 5 handing back */
static int msc_s0_pend;               /* the sector 0 read answered busy and is not finished */
static unsigned char msc_sec[512];

static const unsigned char readme_txt[] =
    "cefi engine controller\r\n"
    "Open cefi.ini in TunerStudio (File, Project, Create project, or copy it into the\r\n"
    "project's projectCfg folder). The SD card appears as the second drive when the\r\n"
    "\"SD card as a USB drive\" button is on (Controller menu).\r\n";

static void ts_och(void *ctx, unsigned char *buf, size_t off, size_t n)
{
    unsigned char all[CE_OCH_SIZE];
    size_t i;

    (void)ctx;
    ce_engine_och(&eng, all);
    for (i = 0; i < n; i++)
        buf[i] = off + i < CE_OCH_SIZE ? all[off + i] : 0;
}

static void ts_changed(void *ctx, size_t off, size_t n)
{
    (void)ctx;
    (void)off;
    (void)n;
    page_dirty = 1;
}

/* stopped, and no output pulse (a bench test, a priming squirt) still to end */
static int engine_stopped(void)
{
    return eng.rpm == 0u && eng.trig.sync == CE_SYNC_NONE && eng.q.n == 0;
}

/* Writing flash stalls the CPU (an erase for a second or two), so only with the
   engine stopped. */
static int ts_burn(void *ctx)
{
    (void)ctx;
    if (!engine_stopped())
        return CE_TS_BUSY;
    return hw_tune_save(page, sizeof(page)) ? CE_TS_BURN_OK : CE_TS_BUSY;
}

/* Re-initialise the engine core with every engine output off first. */
static void restart_engine(void)
{
    uint32_t ext = eng.ext_status;

    irq_disable();
    hw_engine_outs_off();
    hw_map_outputs(&cfg);
    ce_engine_init(&eng, &cfg);
    eng.ext_status = ext;
    ce_trig_level(&eng.trig, 0, hw_in(0));
    ce_trig_level(&eng.trig, 1, hw_in(1));
    hw_timer_arm();
    irq_enable();
}

/* the output assignment differs: the outputs are remapped with the engine restarted */
static int outputs_changed(const ce_cfg *a, const ce_cfg *b)
{
    p_u8 x[CE_NAUX_PINS], y[CE_NAUX_PINS];

    ce_cfg_aux_pins(a, x);
    ce_cfg_aux_pins(b, y);
    return a->cylinders != b->cylinders || a->pin_tach != b->pin_tach ||
           memcmp(a->inj_pin, b->inj_pin, sizeof(a->inj_pin)) != 0 ||
           memcmp(a->ign_pin, b->ign_pin, sizeof(a->ign_pin)) != 0 ||
           memcmp(x, y, sizeof(x)) != 0;
}

/* the trigger, cylinder count and output assignment: changing these restarts the
   engine core */
/* the cam inputs of the rusEFI trigger (ce_tcam), all but the offsets, which are live */
static int cams_changed(const ce_cfg *a, const ce_cfg *b)
{
    return a->vvt_cam_mode1 != b->vvt_cam_mode1 || a->vvt_cam_mode2 != b->vvt_cam_mode2 ||
           a->vvt_cam_sync != b->vvt_cam_sync || a->vvt_cam_inv != b->vvt_cam_inv ||
           a->vvt_cam_in1 != b->vvt_cam_in1 || a->vvt_cam_in2 != b->vvt_cam_in2 ||
           a->vvt_cam_in3 != b->vvt_cam_in3 || a->vvt_cam_in4 != b->vvt_cam_in4 ||
           a->vvt_cam_maxrpm != b->vvt_cam_maxrpm || a->vvt_cam_2jz_pos != b->vvt_cam_2jz_pos ||
           a->vvt_cam_2jz_prec != b->vvt_cam_2jz_prec || a->vvt_cam_gap_on != b->vvt_cam_gap_on ||
           a->vvt_cam_gap_n != b->vvt_cam_gap_n ||
           a->vvt_cam_gfrom1 != b->vvt_cam_gfrom1 || a->vvt_cam_gto1 != b->vvt_cam_gto1 ||
           a->vvt_cam_gfrom2 != b->vvt_cam_gfrom2 || a->vvt_cam_gto2 != b->vvt_cam_gto2 ||
           a->vvt_cam_gfrom3 != b->vvt_cam_gfrom3 || a->vvt_cam_gto3 != b->vvt_cam_gto3 ||
           a->vvt_cam_gfrom4 != b->vvt_cam_gfrom4 || a->vvt_cam_gto4 != b->vvt_cam_gto4;
}

static int layout_changed(const ce_cfg *a, const ce_cfg *b)
{
    return a->trigger_type != b->trigger_type || a->trigger_invert != b->trigger_invert ||
           a->cam_sync_angle != b->cam_sync_angle || a->trig_teeth != b->trig_teeth ||
           a->trig_missing != b->trig_missing || a->trig_on_cam != b->trig_on_cam ||
           a->trig_cam != b->trig_cam || a->trig_shape != b->trig_shape ||
           a->trig_rusefi != b->trig_rusefi || a->trig_rf_cam != b->trig_rf_cam ||
           a->trig_rf_teeth != b->trig_rf_teeth || a->trig_rf_skip != b->trig_rf_skip ||
           cams_changed(a, b) || outputs_changed(a, b);
}

/* those settings, and the firing order that goes with the cylinder count, from b */
static void keep_layout(ce_cfg *a, const ce_cfg *b)
{
    a->trigger_type = b->trigger_type;
    a->trigger_invert = b->trigger_invert;
    a->cam_sync_angle = b->cam_sync_angle;
    a->trig_teeth = b->trig_teeth;
    a->trig_missing = b->trig_missing;
    a->trig_on_cam = b->trig_on_cam;
    a->trig_cam = b->trig_cam;
    a->trig_shape = b->trig_shape;
    a->trig_rusefi = b->trig_rusefi;
    a->trig_rf_cam = b->trig_rf_cam;
    a->trig_rf_teeth = b->trig_rf_teeth;
    a->trig_rf_skip = b->trig_rf_skip;
    a->vvt_cam_mode1 = b->vvt_cam_mode1;
    a->vvt_cam_mode2 = b->vvt_cam_mode2;
    a->vvt_cam_sync = b->vvt_cam_sync;
    a->vvt_cam_inv = b->vvt_cam_inv;
    a->vvt_cam_in1 = b->vvt_cam_in1;
    a->vvt_cam_in2 = b->vvt_cam_in2;
    a->vvt_cam_in3 = b->vvt_cam_in3;
    a->vvt_cam_in4 = b->vvt_cam_in4;
    a->vvt_cam_maxrpm = b->vvt_cam_maxrpm;
    a->vvt_cam_2jz_pos = b->vvt_cam_2jz_pos;
    a->vvt_cam_2jz_prec = b->vvt_cam_2jz_prec;
    a->vvt_cam_gap_on = b->vvt_cam_gap_on;
    a->vvt_cam_gap_n = b->vvt_cam_gap_n;
    a->vvt_cam_gfrom1 = b->vvt_cam_gfrom1;
    a->vvt_cam_gto1 = b->vvt_cam_gto1;
    a->vvt_cam_gfrom2 = b->vvt_cam_gfrom2;
    a->vvt_cam_gto2 = b->vvt_cam_gto2;
    a->vvt_cam_gfrom3 = b->vvt_cam_gfrom3;
    a->vvt_cam_gto3 = b->vvt_cam_gto3;
    a->vvt_cam_gfrom4 = b->vvt_cam_gfrom4;
    a->vvt_cam_gto4 = b->vvt_cam_gto4;
    a->cylinders = b->cylinders;
    a->pin_tach = b->pin_tach;
    a->pin_iacv = b->pin_iacv;
    a->pin_vvt = b->pin_vvt;
    a->pin_boost = b->pin_boost;
    a->pin_alt = b->pin_alt;
    a->pin_fp = b->pin_fp;
    a->pin_mainrly = b->pin_mainrly;
    a->pin_ac = b->pin_ac;
    a->pin_fan = b->pin_fan;
    a->pin_cel = b->pin_cel;
    a->pin_ls7 = b->pin_ls7;
    memcpy(a->inj_pin, b->inj_pin, sizeof(a->inj_pin));
    memcpy(a->ign_pin, b->ign_pin, sizeof(a->ign_pin));
    memcpy(a->firing_order, b->firing_order, sizeof(a->firing_order));
}

/* An edit from the tuner: applied only if the whole tune is valid (TunerStudio
   writes tables in pieces; a half-written bin axis must not stop the engine).
   A layout change restarts the engine core, which cuts every coil mid-dwell and
   drops sync, so with the engine running it waits until the engine stops; the rest
   of the edit applies now. */
static void apply_page(void)
{
    page_dirty = 0;
    ce_cfg_decode(&cand, page);
    if (ce_cfg_check(&cand) != 0) {
        eng.ext_status |= CE_ST_TUNE_BAD;
        return;
    }
    eng.ext_status &= ~(uint32_t)CE_ST_TUNE_BAD;
    restart_wait = 0;
    if (layout_changed(&cand, &cfg)) {
        if (engine_stopped()) {
            cfg = cand;
            restart_engine();             /* the decoder has to start over */
            return;
        }
        restart_wait = 1;
        keep_layout(&cand, &cfg);
        if (ce_cfg_check(&cand) != 0)
            return;                       /* the rest needs the new layout too */
    }
    cfg = cand;                           /* the interrupts only read eng.cur, not cfg */
    irq_disable();
    eng.trig.offset = (p_s32)cfg.trigger_offset * 10;   /* live: set timing with a light */
    eng.trig.rf.cam.cfg.offset[0] = (float)cfg.vvt_cam_off1 * 0.1f;   /* rusEFI vvtOffsets */
    eng.trig.rf.cam.cfg.offset[1] = (float)cfg.vvt_cam_off2 * 0.1f;
    eng.trig.rf.cam.cfg.offset[2] = (float)cfg.vvt_cam_off3 * 0.1f;
    eng.trig.rf.cam.cfg.offset[3] = (float)cfg.vvt_cam_off4 * 0.1f;
    eng.tune_ok = 1;
    irq_enable();
}

/* Give the SD card back to the logger. The card is not handed over at once: the host's
   running request (or the sector 0 read below) has to finish first, because the SD driver
   keeps its one request until it is called again with the same arguments, and refuses
   everything else meanwhile. State 5 waits for that (msc_sd_service). */
static void msc_sd_stop(void)
{
    if (msc_sd == 5)
        return;
    if (msc_sd == 4)
        usb_msc_attach(1, 0, 0, 0, 0u);
    msc_sd = 5;
}

/* The SD card as USB drive 1: the log closes, the card is brought up if it was not, its
   size comes from the CSD (read at card start-up; the first sector's partition table is
   only the fallback), then the host owns it until the command is given again or the
   engine starts. Steps through the 1 ms loop, never waits.
   rusEFI does this differently: its sdModeSelector hands the card to the PC whenever USB
   is connected, unless alwaysWriteSdCard is set (then the PC never gets it), and the
   hand-over waits for the host's running command. Here the host has to ask for it (the
   TunerStudio command) and the card goes back to the logger when the engine starts, as
   the log must not be lost. That detach does not wait for the host to eject: a host that
   has cached writes of its own can leave the card's file system inconsistent, which is why
   rusEFI's option exists. */
static void msc_sd_service(void)
{
    int r;
    p_u32 blocks;

    if (msc_sd == 0)
        return;
    if (msc_sd == 5) {
        if (msc_s0_pend) {            /* finish the sector 0 read with its own arguments */
            msc_s0_pend = hw_sd_read(0, 0u, msc_sec) == CE_FAT_BUSY;
            if (msc_s0_pend)
                return;
        }
        if (!usb_msc_lun_quiet(1))
            return;
        msc_sd = 0;
        log_tried = 0;                /* a new log file starts */
        return;
    }
    if (!engine_stopped()) {
        msc_sd_stop();
        return;
    }
    switch (msc_sd) {
    case 1:
        if (ce_log_idle(&logger))
            msc_sd = sd_card ? 3 : 2;
        break;
    case 2:
        r = hw_sd_init_step();
        if (r < 0) {
            msc_sd_stop();
        } else if (r > 0) {
            sd_card = 1;
            msc_sd = 3;
        }
        break;
    case 3:
        blocks = hw_sd_blocks();
        if (blocks == 0u) {           /* the CSD did not say: the partition table */
            r = hw_sd_read(0, 0u, msc_sec);
            msc_s0_pend = r == CE_FAT_BUSY;
            if (msc_s0_pend)
                break;                /* busy: again next tick */
            blocks = r == 0 ? ce_msc_card_blocks(msc_sec) : 0u;
        }
        if (blocks == 0u) {
            msc_sd_stop();
            break;
        }
        usb_msc_attach(1, hw_sd_read, hw_sd_write, 0, blocks);
        msc_sd = 4;
        break;
    default:
        break;
    }
}

/* 'Z' sub idx from TunerStudio's buttons */
static int ts_command(void *ctx, unsigned sub, unsigned idx)
{
    int r;

    (void)ctx;
    if (sub == CE_CMD_PRESET) {
        if (!engine_stopped())
            return CE_TS_BUSY;
        if (!ce_cfg_preset(&cand, (int)idx))
            return CE_TS_RANGE;
        ce_cfg_encode(&cand, page);       /* in RAM; "burn" keeps it */
        page_dirty = 1;
        return CE_TS_OK;
    }
    if (sub == CE_CMD_SYS) {
        switch (idx) {
        case CE_SYS_REBOOT:
        case CE_SYS_DFU:
            if (!engine_stopped())
                return CE_TS_BUSY;
            sys_cmd = idx;
            sys_at = ms_now + 100u;       /* after the reply is out */
            return CE_TS_OK;
        case CE_SYS_WBO:
            if (!engine_stopped() || wbf_on)
                return CE_TS_BUSY;
            if (wbo_image_len == 0u || !BOARD_HAS_WBO)
                return CE_TS_RANGE;       /* no wideband image, or no wideband on the board */
            hw_wbo_uart(1);
            ce_wbf_start(&wbf, wbo_image, (p_u32)wbo_image_len, ms_now);
            wbf_on = 1;
            return CE_TS_OK;
        case CE_SYS_LOG_NEW:
            if (msc_sd)
                return CE_TS_BUSY;        /* the card is the host's (or on its way back) */
            ce_log_stop(&logger, &eng);
            log_tried = 0;
            return CE_TS_OK;
        case CE_SYS_MSC_SD:
            if (msc_sd) {
                msc_sd_stop();
                return CE_TS_OK;
            }
            if (!usb_on || !usb_configured() || !engine_stopped() || wbf_on)
                return CE_TS_BUSY;
            ce_log_stop(&logger, &eng);   /* the card is the host's now: no log meanwhile */
            log_tried = 1;
            msc_sd = 1;
            return CE_TS_OK;
        default:
            return CE_TS_RANGE;
        }
    }
    r = ce_engine_cmd(&eng, sub, idx);
    return r > 0 ? CE_TS_OK : (r == 0 ? CE_TS_BUSY : CE_TS_RANGE);
}

static void ts_service(void)
{
    const uint8_t *p;
    size_t n, used;

    if (ts.txn) {
        if (!usb_tx(ts.tx, ts.txn))
            return;
        ts.txn = 0;
        comm_blink = 30;
    }
    n = usb_rx_peek(&p);
    if (n) {
        used = ce_ts_rx(&ts, p, n, ms_now);
        usb_rx_drop(used);
    }
    if (ts.txn && usb_tx(ts.tx, ts.txn))
        ts.txn = 0;
}

#ifdef BOARD_ETH
/* TunerStudio over Ethernet, TCP port 29001 (rusEFI's ethernet_console): its own protocol
   instance on the same tune page, as rusEFI gives each link its own channel */
static ce_net net;
static ce_ts ts_net;

static void net_init(const ce_ts_hooks *h)
{
    ce_net_io io;
    ce_net_cfg nc;

    ce_net_cfg_defaults(&nc);
    io.ctx = 0;
    io.rx = eth_rx;
    io.tx = eth_tx;
    (void)eth_init(nc.mac);                /* on failure the link just never comes up */
    ce_net_init(&net, &io, &nc);
    ce_ts_init(&ts_net, h);
}

static void net_service(void)
{
    ce_net_poll(&net, ms_now);
    ce_net_ts_service(&net, &ts_net, ms_now);
}
#endif

static void can_service(void)
{
    ce_can_frame f, r, out[16];
    int i, n;

    while (hw_can_rx(&f))
        if (ce_can_rx(&can, &eng, &f, &r))
            hw_can_tx(&r);
    n = ce_can_tx(&can, &eng, ms_now, out, 16);
    for (i = 0; i < n; i++)
        hw_can_tx(&out[i]);
    hw_can_poll();
}

static void wbf_service(void)
{
    int c, i;

    while ((c = hw_wbo_getc()) >= 0)
        ce_wbf_poll(&wbf, c, ms_now);
    ce_wbf_poll(&wbf, -1, ms_now);
    for (i = 0; i < wbf.outn; i++)
        hw_wbo_putc(wbf.out[i]);
    wbf.outn = 0;
    hw_wbo_pins(wbf.boot0, wbf.nrst);
    wbf_status = (unsigned char)(wbf.result == CE_WBF_BUSY ? 2 :
                                 (wbf.result == CE_WBF_DONE ? 3 : 4));
    if (wbf.result != CE_WBF_BUSY) {
        hw_wbo_uart(0);
        wbf_on = 0;
    }
}

/* Nothing here waits for the card: each tick hands the card its budget (hw_sd_tick) and
   the start-up and the logger carry on from where the last tick left them. */
static void log_service(void)
{
    int r;

    hw_sd_tick();
    msc_sd_service();
    /* one attempt per power-up (or per "new log"), once the supply has settled and the
       last log is closed */
    if (!log_tried && ms_now > 1000u && ce_log_idle(&logger)) {
        r = sd_card ? 1 : hw_sd_init_step();
        if (r != 0) {
            log_tried = 1;
            sd_card = r > 0;
            if (sd_card)
                ce_log_start(&logger, &eng, hw_sd_read, hw_sd_write, 0);
            else if (cfg.sd_log)
                eng.log_status = CE_LOG_NOCARD;
        }
    }
    /* key off (2003-05 hold the main relay): close the file before the power goes */
    if (cfg.ign_sense && !eng.key_on && logger.state == CE_LOG_ON)
        ce_log_stop(&logger, &eng);
    ce_log_poll(&logger, &eng, ms_now, hw_us());
}

/* before a reboot: let the log close, for at most 1.5 s (the one place that waits) */
static void log_close(void)
{
    uint32_t t0 = hw_us();

    ce_log_stop(&logger, &eng);
    while (!ce_log_idle(&logger) && hw_us() - t0 < 1500000u) {
        hw_sd_tick();
        ce_log_poll(&logger, &eng, ms_now, hw_us());
        hw_wdg_feed();
    }
}

static void tick_1ms(void)
{
    uint16_t adc[CE_NAN];
    uint32_t st;

    hw_adc(adc);
    /* inputs the board does not have read as idle (the tune says which level that is) */
    eng.din = hw_din((cfg.ac_sw_pol ? CE_DIN_AC : 0u) | (cfg.clutch_pol ? CE_DIN_CLUTCH : 0u) |
                     (cfg.n2o_pol ? CE_DIN_N2O : 0u));
    ce_engine_slow(&eng, ms_now, hw_us(), adc);
    if (wbf_status)
        eng.bench_status = wbf_status;
    irq_disable();
    (void)ce_engine_publish(&eng, hw_us());   /* bench and priming pulses join the queue */
    (void)ce_engine_stall(&eng, hw_us());
    hw_timer_arm();
    irq_enable();
    hw_aux(eng.aux_duty, eng.aux_hz);
    hw_drivers(eng.drivers);
    hw_knock_poll();
#ifdef BOARD_ETH
    eth_poll();
#endif
    if (restart_wait && engine_stopped())
        page_dirty = 1;
    if (page_dirty)
        apply_page();
    ce_ts_tick(&ts, ms_now);
    if (can_up && cfg.can_on)
        can_service();
    if (wbf_on)
        wbf_service();
    else
        log_service();
    if (wbf_on && msc_sd) {           /* log_service does not run: the host's card access still needs */
        hw_sd_tick();                 /* its budget, and a hand-back its steps */
        msc_sd_service();
    }

    st = eng.status;
    hw_leds(eng.rpm ? 1 : (int)((ms_now / 500u) & 1u),
            comm_blink > 0u,
            (st & (CE_ST_MAP_FAIL | CE_ST_CLT_FAIL | CE_ST_IAT_FAIL | CE_ST_TPS_FAIL |
                   CE_ST_DEFAULTS | CE_ST_KNOCK)) != 0u,
            (st & (CE_ST_HSE_FAIL | CE_ST_TUNE_BAD | CE_ST_LAM_CUT | CE_ST_OVERBOOST)) != 0u);
    if (comm_blink)
        comm_blink--;
    if (sys_cmd && !ce_time_before(ms_now, sys_at)) {
        log_close();
        hw_reboot(sys_cmd == CE_SYS_DFU);
    }
    hw_wdg_feed();
}

static void board_defaults(ce_cfg *c)
{
    BOARD_TUNE_DEFAULTS(c);
}

int main(void)
{
    ce_ts_hooks h;
    uint32_t ext = 0;
    int hse, load;

    hse = hw_clock_init();
    hw_init();
    hw_periph_init();
    /* the stored tune, or the factory tune for this board (and the refused tune's car) */
    load = ce_cfg_load(&cfg, page, hw_tune_load(page, sizeof(page)), board_defaults);
    if (load & CE_LOAD_DEFAULTS)
        ext |= CE_ST_DEFAULTS;
    if (load & CE_LOAD_BAD)
        ext |= CE_ST_TUNE_BAD;
    if (!hse)
        ext |= CE_ST_HSE_FAIL;
    eng.ext_status = ext;
    restart_engine();
    ce_can_init(&can);
    ce_wbf_init(&wbf);
    if (cfg.can_on)
        can_up = hw_can_init();       /* no transceiver or bus: CAN stays off */

    memset(&h, 0, sizeof(h));
    h.page = page;
    h.page_size = sizeof(page);
    h.signature = CE_SIGNATURE;
    h.och = ts_och;
    h.changed = ts_changed;
    h.burn = ts_burn;
    h.command = ts_command;
    ce_ts_init(&ts, &h);
    {
        ce_tsch_cfg tc;

        ce_tsch_cfg_defaults(&tc);      /* until the tune carries these (docs/CONNECTIVITY.md) */
        (void)tsuart_init(&h, &tc);
    }
#ifdef BOARD_ETH
    net_init(&h);
#endif
    usb_on = hse;                        /* USB needs the crystal's accurate 48 MHz */
    if (usb_on) {
        usb_init();
        /* drive 0: the .ini and a short note, read only; drive 1 stays empty until the SD
           card is given to the host (CE_SYS_MSC_SD) */
        ce_rdisk_init(&rdisk, "CEFI", 2026u, 1u, 1u);
        if (ini_image_len != 0u)
            (void)ce_rdisk_add(&rdisk, "cefi.ini", ini_image, (p_u32)ini_image_len);
        (void)ce_rdisk_add(&rdisk, "readme.txt", readme_txt, (p_u32)(sizeof(readme_txt) - 1u));
        ce_rdisk_close(&rdisk);
        usb_msc_describe(0, "INI Drive", "0000001");
        usb_msc_describe(1, "SD Card", "0000002");
        usb_msc_attach(0, ce_rdisk_read, 0, &rdisk, ce_rdisk_blocks(&rdisk));
    }

    hw_trigger_start();
    hw_wdg_start();
    us_last = hw_us();
    for (;;) {
        uint32_t d = hw_us() - us_last;
        if (d >= 1000u) {
            us_last += 1000u;
            ms_now++;
            if (d > 100000u)              /* fell far behind (flash or SD write): catch up */
                us_last = hw_us();
            tick_1ms();
        }
        if (usb_on) {
            usb_poll();
            ts_service();
        }
        if (tsuart_service(ms_now))
            comm_blink = 30;
#ifdef BOARD_ETH
        net_service();
#endif
    }
}
