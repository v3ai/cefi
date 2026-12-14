/* main.c - cefi on an STM32F4 board: start-up, the 1 kHz loop, the tuner link,
 * CAN, the SD log, controller commands and the wideband flasher. Platform code
 * (C99). The engine logic itself is the universal-C core. */
#include <string.h>
#include "board_cfg.h"
#include "board_ram.h"
#include "hw.h"
#include "usb.h"
#include "ce_ltft.h"
#include "ce_tcu.h"
#include "ce_engine.h"
#include "ce_can.h"
#include "ce_canio.h"
#include "ce_mlg.h"
#include "ce_ts.h"
#include "tsuart.h"
#include "ce_store.h"
#include "ce_page3.h"
#include "ce_bigbuf.h"
#include "ce_tune.h"
#include "ce_pagetab.h"
#include "ce_con.h"
#include "ce_sdm.h"
#include "ce_tlog.h"
#include "ce_wbf.h"
#include "ce_lua_eng.h"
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

ce_engine eng CE_RAM_CPU;           /* shared with the interrupt handlers in hw.c (they run on the CPU:
                                       the CCM is fine; rusEFI keeps its Engine there too) */
/* The tune exists once, decoded (ce_tune.h): pages 1 and 2 for TunerStudio and flash are encoded
   from it on the way, and edits go into it as they come. It lives in the CCM RAM
   (board_ram.h CE_RAM_CPU, stm32f405vg.ld section .ccm: no DMA touches it; the CCM is CPU-only,
   interrupts do not read the tune, see ce_tune.h). The CCM is not cleared by the start-up code:
   main() initialises these. Page 3, the Lua script, is not in RAM: it is read from its flash
   record, and edited in the big buffer (ts_page_write). docs/TUNE_LAYOUT.md has the budget. */
static ce_cfg cfg CE_RAM_CPU;                    /* the tune the engine runs on */
static ce_tune tune CE_RAM_CPU;                  /* its edit state: versions, the hold overlay */
static ce_p3 p3;                                 /* page 3: its record index and the edit in the big buffer (ce_page3.h) */
static ce_ltft_state ltft_st;                    /* the long-term trims: TunerStudio's page 0x0200, the record CEF5 (ce_ltft.h) */
static ce_ltft ltft_rt;                          /* the long-term trim library's state (not run by the engine yet) */
static unsigned char ltft_dirty;                 /* the trims changed since they were stored */
static uint32_t ltft_dirty_ms;
static ce_cyl_cfg cyl_view CE_RAM_CPU;          /* the per-cylinder trims, odd fire, two coils, single point: a view of the tune (ce_cyl_view, 120 bytes on ARM) */
static ce_tcu_rt tcu_rt;                         /* the transmission control (tcuEnabled): its state, about 260 bytes, SRAM */
static ce_sensrt sens_rt CE_RAM_CPU;             /* the rusEFI sensor layer (sens_en): about 8 KB, no DMA */
static ce_ts ts;
static ce_canio canio;                         /* SRAM (the CCM is full with the tune, the Lua runtime and the sensor layer):  the CAN stack: the bus layer, OBD-II, CAN VSS and OBD sensors, the wideband and the broadcast (ce_canio.h) */
static ce_log logger;
ce_tlog tlog;                       /* tooth / composite logger; fed from the interrupts in hw.c */
static ce_con con;                  /* the text console behind TunerStudio's G and E commands */
static ce_logopt logopt;            /* SD logging options (rate, mode, conditional logging) */
static ce_logtrig logtrig;
static ce_wbf wbf;
static int sd_card, log_tried, wbf_on, can_up, can_tried, canio_ready;
static p_u32 live_seen, ok_seen;   /* tune.live_ver / ok_ver as last acted on */
static unsigned char wbf_status;    /* shown as benchStatus: 2 flashing, 3 done, 4 failed */
static unsigned sys_cmd;            /* reboot / DFU, done once the reply has gone */
static uint32_t sys_at;
static uint32_t ms_now, us_last;
static unsigned comm_blink;
static int usb_on;
static ce_rdisk rdisk;              /* USB drive 0: the .ini, read only */
/* USB drive 1: the SD card (msc_sd_service) */
static int msc_sd;                    /* 0 off, 1 log closing, 2 card start, 3 size, 4 host owns it, 5 handing back */
static int msc_s0_pend;               /* the sector 0 read answered busy and is not finished */
static int msc_req = -1;              /* CE_SDMODE_*: what TunerStudio's button asked for, -1 nothing yet */
static int msc_fail;                  /* the card could not be handed to the PC */
static ce_sdm_out sd_out;             /* the card's output channels */

static const unsigned char readme_txt[] =
    "cefi engine controller\r\n"
    "Open cefi.ini in TunerStudio (File, Project, Create project, or copy it into the\r\n"
    "project's projectCfg folder). The SD card appears as the second drive when the\r\n"
    "\"SD card as a USB drive\" button is on (Controller menu).\r\n";

/* Lua scripting (src/lua). The runtime is in the CCM (rusEFI keeps its Lua state there too); the heap is what
   the linker script leaves: region 0 in the SRAM above the data, region 1 in the CCM above .ccm
   (stm32f405vg.ld, docs/TUNE_LAYOUT.md). The script is page 3: read from its flash record in place
   (or from the edit buffer when one is open, as rusEFI's luareset starts from the RAM page). */
static ce_lua_eng lua CE_RAM_CPU;
extern char __lua_ram_base[], __lua_ram_end[], __lua_ccm_base[], __lua_ccm_end[];

static void ts_och(void *ctx, unsigned char *buf, size_t off, size_t n)
{
    unsigned char all[CE_OCH_SIZE];
    size_t i;

    (void)ctx;
    ce_engine_och(&eng, all);
    if (ce_tlog_ready(&tlog)) {
        /* "inputs" byte: toothLogReady for the logger panels; its offset comes from the
           layout table mkini writes the ini from, looked up once */
        static int in_off = -1;
        if (in_off < 0) {
            int k;
            for (k = 0; k < ce_och_nfields; k++)
                if (strcmp(ce_och_fields[k].name, "inputs") == 0)
                    in_off = ce_och_fields[k].offset;
        }
        if (in_off >= 0 && in_off < CE_OCH_SIZE)
            all[in_off] |= CE_IN_TOOTHLOG;
    }
    for (i = 0; i < n; i++)
        buf[i] = off + i < CE_OCH_SIZE ? all[off + i] : 0;
}

/* the tooth logger's consumers run in the main loop; its producers are the trigger and
   output timer interrupts, so a consumer masks interrupts while it touches the queues */
static unsigned tl_lock(void)
{
    unsigned p;

    __asm__ volatile ("mrs %0, primask\n\tcpsid i" : "=r"(p) :: "memory");
    return p;
}

static void tl_unlock(unsigned p)
{
    __asm__ volatile ("msr primask, %0" :: "r"(p) : "memory");
}

static p_u32 ts_uptime(void *ctx)
{
    (void)ctx;
    return ms_now / 1000u;
}

static size_t ts_text(void *ctx, unsigned char *buf, size_t max)
{
    (void)ctx;
    return ce_con_read(&con, buf, max);
}

static void ts_exec(void *ctx, char *line)
{
    (void)ctx;
    ce_con_exec(&con, line);
}

/* The big buffer's stop function (ce_bigbuf_steal): the trigger check, run with the engine
   stopped, needs the buffer and may take it from the tooth / composite logger (TunerStudio's
   or the SD writer's). The logger is stopped and, once the buffer is free again, started again
   in the same mode (tl_resume, main loop): a log open while a trigger setting is edited goes on
   afterwards. A buffer a reader still holds (the SD writer between passes) keeps the memory
   until it is returned: the steal then fails and the check is asked again. (The scope is not
   wired in the firmware.) */
static int tl_resume;                  /* 1 + the mode to start again, 0 none */

static void slcan_end(void);

static void bb_stop(int owner)
{
    if (owner == CE_BB_SNIFFER)
        slcan_end();
    if ((owner == CE_BB_TOOTH || owner == CE_BB_COMPOSITE) && ce_tlog_disable(&tlog, tlog.mode))
        tl_resume = 1 + tlog.mode;
}

static void tl_resume_service(void)
{
    if (tl_resume && ce_bigbuf_owner() == CE_BB_NONE && !tlog.release) {
        (void)ce_tlog_enable(&tlog, tl_resume - 1);
        tl_resume = 0;
    }
}

/* console commands: "tooth_logger 0|1|2" (off, composite, primary tooth),
   "engineSnifferRpmThreshold N", "sd_rate N" (sdCardLogFrequency), "uptime" */
static int cmd_tooth(ce_con *c, int argc, char **argv)
{
    int ok;
    long v = ce_con_atoi(argv[1], &ok);

    (void)argc;
    if (!ok || v < 0 || v > 2)
        return -1;
    tl_resume = 0;                      /* an explicit command wins over a pending restart of the log */
    if (v == 0)
        ce_tlog_disable(&tlog, tlog.mode);
    else
        ce_tlog_enable(&tlog, v == 1 ? CE_TLM_FULL : CE_TLM_PRIMARY);
    ce_con_put_int(c, "tooth logger", ce_tlog_is_enabled(&tlog) ? tlog.mode + 1 : 0);
    return 0;
}

/* a console "set": the tune's field of that name, through the tune (range checked, held if it is a restart field) */
static int set_field(ce_con *c, const char *name, long v, long lo, long hi)
{
    if (v < lo || v > hi)
        return -1;
    if (ce_tune_set(&tune, ce_tune_find(name), 0, (float)v, ms_now) == CE_TUNE_REFUSED)
        return -1;
    ce_con_put_int(c, name, v);
    return 0;
}

static int cmd_sniffer(ce_con *c, int argc, char **argv)
{
    int ok;
    long v = ce_con_atoi(argv[1], &ok);

    (void)argc;
    return ok ? set_field(c, "engineSnifferRpmThreshold", v, 0, 30000) : -1;
}

static int cmd_sdrate(ce_con *c, int argc, char **argv)
{
    int ok;
    long v = ce_con_atoi(argv[1], &ok);

    (void)argc;
    return ok ? set_field(c, "sdCardLogFrequency", v, 1, 250) : -1;
}

static int cmd_uptime(ce_con *c, int argc, char **argv)
{
    (void)argc;
    (void)argv;
    ce_con_put_int(c, "uptime", (long)(ms_now / 1000u));
    return 0;
}

/* "slcan": the USB byte stream becomes an SLCAN session (ce_slcan.h) once the answer to this command is out: TunerStudio's binary protocol
   is off until the host closes the terminal ('C') or the USB link drops. rusEFI runs the sniffer on a second USB serial port; this firmware
   has the one, so the console starts it. The trace ring is the big buffer (CE_BB_SNIFFER). */
static int slcan_req, slcan_on, slcan_closing, sl_sent;

static int cmd_slcan(ce_con *c, int argc, char **argv)
{
    (void)argc;
    (void)argv;
    if (!can_up) {
        ce_con_puts(c, "no CAN bus");
        return -1;
    }
    slcan_req = 1;
    ce_con_puts(c, "SLCAN starts: close the terminal with C to come back");
    return 0;
}

/* rusEFI's "bluetooth_hc05 <baud> <name> <pincode>" and its kin: the module on the TunerStudio UART
   is set up once that link has been quiet for a second (ce_tsch.h) */
static int cmd_bt(ce_con *c, int argc, char **argv)
{
    int type = ce_bt_command_module(argv[0]), r;

    (void)argc;
    if (type < 0)
        return -1;
    r = tsuart_bt_request((ce_bt_module)type, ce_bt_parse_baud(argv[1]), argv[2], argv[3]);
    if (r != CE_BT_REQ_OK)
        ce_con_puts(c, ce_bt_req_text(r));
    return r == CE_BT_REQ_OK ? 0 : -1;
}

static void bt_line(void *ctx, const char *line)
{
    (void)ctx;
    ce_con_puts(&con, line);
}

static const ce_con_cmd con_cmds[] = {
    { "bluetooth_hc05", 3, cmd_bt },
    { "bluetooth_hc06", 3, cmd_bt },
    { "bluetooth_bk", 3, cmd_bt },
    { "bluetooth_jdy", 3, cmd_bt },
    { "bluetooth_jdy31", 3, cmd_bt },
    { "slcan", 0, cmd_slcan },
    { "tooth_logger", 1, cmd_tooth },
    { "engineSnifferRpmThreshold", 1, cmd_sniffer },
    { "sd_rate", 1, cmd_sdrate },
    { "uptime", 0, cmd_uptime }
};

/* the tuner's pages, by internal index (CE_PG_*; the wire identifiers are ce_ts.h's): settings 1, settings 2
   and the second tables are the decoded tune, encoded and applied on the way (ce_tune.h);
   the Lua script is bytes: not resident (rusEFI keeps it in RAM; the F405 cannot spare 8 KB),
   it reads from its flash record (zero past the end of the record), and the first write takes the
   big buffer (CE_BB_LUA_EDIT), copies the record in and edits it there until it is burned. While
   the buffer is the script's, the tooth log and scope are not running, and the other way round:
   a page 3 write answers BUSY then. */
static void ts_page_read(void *ctx, int pg, size_t off, unsigned char *out, size_t n)
{
    (void)ctx;
    if (pg == CE_PG_LUA)
        ce_p3_read(&p3, off, out, n);      /* the record index: no walk of the store per chunk */
    else if (pg == CE_PG_LTFT)
        ce_ltft_page_read(&ltft_st, off, out, n);
    else
        ce_tune_read(&tune, pg, off, out, n);
}

static int ts_page_write(void *ctx, int pg, size_t off, const unsigned char *in, size_t n)
{
    (void)ctx;
    if (pg == CE_PG_LUA)
        return ce_p3_write(&p3, off, in, n);
    if (pg == CE_PG_LTFT) {
        int w = ce_ltft_page_write(&ltft_st, off, in, n);

        if (w & CE_LTFT_W_CHANGED) {
            ltft_dirty = 1;                /* stored by the firmware when the engine has stopped (no burn command) */
            ltft_dirty_ms = ms_now;
        }
        return (w & CE_LTFT_W_REFUSED) ? CE_TS_RANGE : CE_TS_OK;     /* a refused value is an error, not a silent CRC mismatch */
    }
    return ce_tune_write(&tune, pg, off, in, n, ms_now);
}

/* stopped, and no output pulse (a bench test, a priming squirt) still to end */
static int engine_stopped(void)
{
    return eng.rpm == 0u && eng.trig.sync == CE_SYNC_NONE && eng.q.n == 0;
}

static void restart_engine(void);
static void can_configure(void);
static int can_start(void);
static void tune_service(uint32_t ms);

/* Writing flash stalls the CPU (an erase for a second or two), so only with the
   engine stopped. */
/* hw_tune_save, then the record index again: a save (a compaction above all) moves the records */
static int tune_save(void *ctx, int id, const ce_store_src *src)
{
    int ok = hw_tune_save(id, src);

    (void)ctx;
    hw_tune_index(&p3.idx);
    return ok;
}

static int ts_burn(void *ctx, int pg)
{
    ce_tune_src src;
    int had;

    (void)ctx;
    if (!engine_stopped())
        return CE_TS_BUSY;
    /* the script being edited is stored first, for page 1 and 2 as well (TunerStudio burns them
       before page 3): the buffer is then free for the check below, which a restart edit needs.
       Page 3 itself: nothing edited, nothing to store; the tune's checks are not its business. */
    had = p3.edit != 0 || p3.cleared;
    if (!ce_p3_burn(&p3, &tune, tune_save, 0))
        return CE_TS_BUSY;
    if (had)
        ce_lua_reset(&lua.rt);         /* the new script starts at rpm 0 (rusEFI CMD_LUA_RESET) */
    if (pg == CE_PG_LUA)
        return CE_TS_BURN_OK;
    /* edits still waiting for the quiet check or for a stopped engine take effect now */
    tune_service(ms_now + 2u);
    /* never store a tune that fails the checks or has a value waiting (the next boot would
       refuse it) */
    if (ce_tune_burn_check(&tune) != 0)
        return CE_TS_BUSY;
    ce_tune_src_init(&src, &tune, 0);
    return tune_save(0, pg, &src.src) ? CE_TS_BURN_OK : CE_TS_BUSY;
}

/* Re-initialise the engine core with every engine output off first. */
static void restart_engine(void)
{
    uint32_t ext = eng.ext_status;

    /* the trigger check builds its shape in the big buffer (ce_cfg_check inside ce_engine_init):
       a tooth log or scope running there is stopped for it; the script editor's text stays */
    (void)ce_bigbuf_steal(CE_BB_TRIGCHECK);
    irq_disable();
    hw_engine_outs_off();
    hw_map_outputs(&cfg);
    ce_engine_reload(&eng, &cfg);     /* keeps the trigger emulator's self-stimulation across a tune change */
    eng.sr = &sens_rt;
    eng.tcu = &tcu_rt;
    eng.canio = &canio;
    ce_cyl_view(&cyl_view, &cfg);
    eng.cyl = &cyl_view;
    eng.sd = &sd_out;
    eng.lua = &lua.stat;                   /* the platform pointers: ce_engine_init cleared them */
    eng.ext_status = ext;
    ce_trig_level(&eng.trig, 0, hw_in(0));
    ce_trig_level(&eng.trig, 1, hw_in(1));
    hw_timer_arm();
    irq_enable();
    if (eng.tune_ok) {                     /* the sensor channels are restart fields: applied here, from a checked tune */
        ce_p2_sens_configure(&eng, hw_us(), 1);
        can_configure();
    }
    ce_bigbuf_give(CE_BB_TRIGCHECK);
}

static p_u32 lua_clock(void)
{
    return (p_u32)hw_us();                /* the script's time limits and cycle times */
}

static void lua_alarm(void *ctx, p_u32 at_us)
{
    (void)ctx;
    hw_alarm(at_us);
}

static void lua_tick_isr(void)
{
    ce_lua_timer_isr(&lua.rt);            /* arms the count hook once a poll's slice is over */
}

/* the script for ce_lua_start_reader: the text of page 3 in one piece, in place. `rd(ud, NULL)` rewinds. */
static const char *lua_rd(void *ud, size_t *n)
{
    static int done;
    const char *t;

    (void)ud;
    if (n == NULL) {
        done = 0;
        return NULL;
    }
    if (done) {
        *n = 0;
        return NULL;
    }
    done = 1;
    t = ce_p3_text(&p3, n);
    if (t == NULL)
        *n = 0;
    return t;
}

/* what the interrupts need from the tune and that may change while the engine runs: set
   timing with a light, the cam offsets (the interrupts only read eng.cur and eng.trig, not cfg) */
static void tune_live(void)
{
    irq_disable();
    eng.trig.offset = (p_s32)cfg.trigger_offset * 10;
    eng.trig.rf.cam.cfg.offset[0] = (float)cfg.vvt_cam_off1 * 0.1f;   /* rusEFI vvtOffsets */
    eng.trig.rf.cam.cfg.offset[1] = (float)cfg.vvt_cam_off2 * 0.1f;
    eng.trig.rf.cam.cfg.offset[2] = (float)cfg.vvt_cam_off3 * 0.1f;
    eng.trig.rf.cam.cfg.offset[3] = (float)cfg.vvt_cam_off4 * 0.1f;
    irq_enable();
}

/* The tune's edit state, every main-loop pass: the quiet check, held restart fields applied with
   the engine stopped (ce_tune.h; the engine core restarts in the same pass, so no slow-loop code
   sees the new structure with the old engine), and what follows from a change. */
static void tune_service(uint32_t ms)
{
    /* the long-term trims: stored (record CEF5) once the engine has stopped, when they changed (learning asks for it too) */
    if (ltft_rt.save_requested) {
        ltft_rt.save_requested = 0;
        ltft_dirty = 1;
        ltft_dirty_ms = ms;
    }
    if (ltft_dirty && engine_stopped() && ms - ltft_dirty_ms >= 2000u) {
        ce_ltft_src lsrc;

        ce_ltft_src_init(&lsrc, &ltft_st);
        ltft_dirty = 0;
        if (tune_save(0, CE_PG_LTFT, &lsrc.src))
            ce_ltft_stored(&ltft_rt);
        else
            ltft_dirty = 1;
    }
    if (ce_tune_tick(&tune, ms, engine_stopped()) == CE_TUNE_RESTART)
        restart_engine();
    if (tune.live_ver != live_seen) {
        live_seen = tune.live_ver;
        tune_live();
    }
    if (tune.ok_ver != ok_seen) {          /* the whole tune passed the checks after a change */
        ok_seen = tune.ok_ver;
        eng.tune_ok = 1;
        ce_cyl_view(&cyl_view, &cfg);               /* the view of the checked tune (it points into it: the trim tables, the axes) */
        ce_logopt_configure(&logopt, &cfg);       /* the SD log options: a cache of the tune's log fields */
        ce_log_options(&logger, &logopt);
        ce_p2_sens_configure(&eng, hw_us(), 0);   /* rebuilt from a checked tune; the library restarts only if what it uses changed
                                                     (and not again after the restart_engine of this pass: same settings) */
        can_configure();
        if (!tune.bad)
            eng.ext_status &= ~(uint32_t)CE_ST_TUNE_BAD;
    }
    if (tune.bad)
        eng.ext_status |= CE_ST_TUNE_BAD;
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

/* The card cannot be handed over (no card, no size): not tried again until the cable is
   pulled or the button is pressed */
static void msc_sd_failed(void)
{
    msc_fail = 1;
    msc_sd_stop();
}

/* The SD card as USB drive 1, when rusEFI's sdModeSelector says so (ce_sdm_select): the PC has
   the card while USB is connected, unless alwaysWriteSdCard is set, and TunerStudio's button
   overrules that until power off. The log closes, the card is brought up if it was not, its size
   comes from the CSD (read at card start-up; the first sector's partition table is only the
   fallback), then the host owns it. Steps through the 1 ms loop, never waits. */
static void msc_sd_service(void)
{
    int r, usb = usb_on && usb_configured(), want;
    p_u32 blocks;

    if (!usb)
        msc_fail = 0;
    want = ms_now > 1000u && usb && !msc_fail && CE_B(&cfg, isSdCardEnabled) &&
           ce_sdm_select(msc_req, usb, eng.key_on, CE_B(&cfg, alwaysWriteSdCard), 1) == CE_SDMODE_PC;
    if (msc_sd == 0) {
        if (!want || wbf_on)
            return;
        ce_log_stop(&logger, &eng);   /* the card is the host's now: no log meanwhile */
        msc_sd = 1;
    }
    if (msc_sd == 5) {
        if (msc_s0_pend) {            /* finish the sector 0 read with its own arguments */
            msc_s0_pend = hw_sd_read(0, 0u, logger.fat.tmp) == CE_FAT_BUSY;
            if (msc_s0_pend)
                return;
        }
        if (!usb_msc_lun_quiet(1))
            return;
        msc_sd = 0;
        if (sd_card)
            log_tried = 0;            /* a new log file starts */
        return;
    }
    if (!want) {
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
            msc_sd_failed();
        } else if (r > 0) {
            sd_card = 1;
            msc_sd = 3;
        }
        break;
    case 3:
        blocks = hw_sd_blocks();
        if (blocks == 0u) {           /* the CSD did not say: the partition table; the closed
                                         logger's sector buffer is free */
            r = hw_sd_read(0, 0u, logger.fat.tmp);
            msc_s0_pend = r == CE_FAT_BUSY;
            if (msc_s0_pend)
                break;                /* busy: again next tick */
            blocks = r == 0 ? ce_msc_card_blocks(logger.fat.tmp) : 0u;
        }
        if (blocks == 0u) {
            msc_sd_failed();
            break;
        }
        usb_msc_attach(1, hw_sd_read, hw_sd_write, 0, blocks);
        msc_sd = 4;
        break;
    default:
        break;
    }
}

/* the card's output channels (rusEFI's sd_* and sdCardMode): the logger and the USB drive in the
   terms of the SD manager */
static void sd_publish(void)
{
    sd_out.sd_present = (unsigned char)(sd_card != 0);
    if (msc_sd == 4) {
        sd_out.sd_mode = CE_SDMODE_PC;
        sd_out.sd_status = CE_SDST_MSD;
    } else if (logger.state == CE_LOG_ON) {
        sd_out.sd_mode = CE_SDMODE_ECU;
        sd_out.sd_status = CE_SDST_MOUNTED;
    } else {
        sd_out.sd_mode = CE_SDMODE_IDLE;
        sd_out.sd_status = (unsigned char)(msc_sd ? CE_SDST_CONNECTING :
                                           (log_tried && !sd_card ? CE_SDST_NOT_INSERTED : CE_SDST_INIT));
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
        if (p3.edit != 0)
            return CE_TS_BUSY;            /* the new tune's trigger is checked in the big buffer,
                                             which holds the script being edited: burn it first */
        if (!ce_cfg_preset(&cfg, (int)idx))
            return CE_TS_RANGE;           /* the tune, in RAM; "burn" keeps it */
        ce_tune_replaced(&tune);
        restart_engine();
        /* rusEFI's resetExtraPages: the Lua page goes back to its default (an empty script) with the
           rest, as an edit that a burn stores (and a luareset runs); the big buffer is free here
           (restart_engine just took and gave it back), else the script stays */
        (void)ce_p3_defaults(&p3);
        if (ce_cfg_check(&cfg) != 0) {
            eng.ext_status |= CE_ST_TUNE_BAD;   /* the preset does not fit the other settings */
            return CE_TS_RANGE;
        }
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
        case CE_SYS_LUA_RESET:
            ce_lua_reset(&lua.rt);        /* rusEFI "luareset": reload at the next pass (at rpm 0) */
            return CE_TS_OK;
        case CE_SYS_MSC_SD:
            /* rusEFI's "Mount to PC" and "Mount to ECU" in one button: kept until power off */
            if (!CE_B(&cfg, isSdCardEnabled))
                return CE_TS_RANGE;
            msc_req = msc_req == CE_SDMODE_PC || (msc_req < 0 && msc_sd) ? CE_SDMODE_ECU : CE_SDMODE_PC;
            msc_fail = 0;
            return CE_TS_OK;
        default:
            return CE_TS_RANGE;
        }
    }
    r = ce_engine_cmd(&eng, sub, idx);
    return r > 0 ? CE_TS_OK : (r == 0 ? CE_TS_BUSY : CE_TS_RANGE);
}

static int ts_sent;                    /* ts.tx is being sent by the USB driver */

static void slcan_end(void)
{
    ce_canio_slcan_stop(&canio);
    ce_bigbuf_give(CE_BB_SNIFFER);
    slcan_on = slcan_closing = sl_sent = 0;
}

/* the SLCAN session: the host's characters to the sniffer, its answers and the trace to the host (256 bytes a pass) */
static void slcan_service(void)
{
    static uint8_t out[256];
    const uint8_t *p;
    size_t n, i, k;

    if (!usb_configured()) {
        slcan_end();
        return;
    }
    if (sl_sent) {
        if (!usb_tx_idle())
            return;
        sl_sent = 0;
    }
    if (!slcan_closing) {
        n = usb_rx_peek(&p);
        for (i = 0; i < n && !slcan_closing; i++)
            if (!ce_canio_slcan_put(&canio, &eng, p[i], ms_now))
                slcan_closing = 1;                 /* the host closed the terminal: the answer goes out, then TunerStudio is back */
        usb_rx_drop(i);
    }
    k = ce_canio_slcan_read(&canio, out, sizeof(out));
    if (k && usb_tx(out, k))
        sl_sent = 1;
    else if (slcan_closing && !k)
        slcan_end();
}

/* the session starts once the answer of the command that asked for it has gone out */
static void slcan_begin(void)
{
    ce_bigbuf *b = ce_bigbuf_steal(CE_BB_SNIFFER);

    slcan_req = 0;
    if (b == 0)
        return;                                    /* the big buffer is busy (the script editor): not now */
    ce_canio_slcan_start(&canio, b->sniffer, sizeof(b->sniffer), ms_now);
    slcan_on = 1;
}

static void ts_service(void)
{
    const uint8_t *p;
    size_t n, used;

    if (slcan_on) {
        slcan_service();
        return;
    }
    if (slcan_req && !ts.txn && !ts_sent)
        slcan_begin();
    /* the response goes out of ts.tx itself (no copy, the transmit buffer is shared with the
       USB driver): ts.txn stays set until the driver has read the last byte */
    if (ts_sent) {
        if (usb_tx_idle() && usb_configured()) {
            ts_sent = 0;
            ts.txn = 0;
            comm_blink = 30;
        } else if (!usb_configured()) {
            ts_sent = 0;
            ts.txn = 0;
        } else {
            return;
        }
    }
    if (ts.txn) {
        if (usb_tx(ts.tx, ts.txn))
            ts_sent = 1;
        return;
    }
    n = usb_rx_peek(&p);
    if (n) {
        used = ce_ts_rx(&ts, p, n, ms_now);
        usb_rx_drop(used);
    }
    if (ts.txn && usb_tx(ts.tx, ts.txn))
        ts_sent = 1;
}

/* the ECU control packets' user control (ECU_CAN_BUS_USER_CONTROL, rusEFI executeTSCommand): the same commands as TunerStudio's buttons */
static void can_user_control(void *ctx, unsigned sub, unsigned idx)
{
    (void)ctx;
    (void)ts_command(0, sub, idx);
}

/* a frame from the bus layer's queue to the controller: 1 if it was queued for the mailboxes */
static int can_send(void *ctx, int bus, const ce_can_frame *f)
{
    (void)ctx;
    (void)bus;                                /* one controller */
    return hw_can_tx(f);
}

/* the controller's bit rate and listen-only mode from the tune (canBaudRate, can1ListenMode); false: no bus */
static int can_start(void)
{
    can_tried = 1;
    can_up = hw_can_init(ce_cb_btr_f4((int)canio.cb.baud[0]), ce_canio_listen_only(&eng, 0));
    return can_up;
}

/* the CAN settings of the checked tune (restart fields included: this runs after a restart and when the tune changes):
   the OBD-II and CAN VSS listeners, the sensors they publish to the sensor registry, the controller's bit rate */
static void can_configure(void)
{
    if (!canio_ready || !eng.tune_ok)         /* (the first restart_engine runs before ce_canio_init) */
        return;
    if (ce_canio_configure(&canio, &eng, &sens_rt.S.reg) && can_tried)
        (void)can_start();                    /* the bit rate or listen mode changed: the controller restarts, and one
                                                 that failed to start (no transceiver, a stuck bus) is tried again */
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
    ce_can_frame f, out[16];
    int i, n;

    while (hw_can_rx(&f)) {
        ce_lua_eng_can_rx(&lua, 0, &f);
        (void)ce_canio_rx(&canio, &eng, 0, &f, ms_now);
    }
    /* frames the script queued (txCan); allowCanTx is the script's enableCanTx() */
    n = ce_lua_eng_can_tx(&lua, out, 16);
    for (i = 0; i < n; i++)
        (void)ce_canio_tx(&canio, 0, CE_CB_CAT_LUA, &out[i]);
    ce_canio_service(&canio, &eng, ms_now, can_send, 0);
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
    if (!log_tried && !msc_sd && ms_now > 1000u && ce_log_idle(&logger)) {
        r = sd_card ? 1 : (CE_B(&cfg, isSdCardEnabled) ? hw_sd_init_step() : -1);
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
    /* sd_log_trigger: with conditional logging the file stays open and records pause */
    ce_log_pause(&logger, !ce_logtrig_update(&logtrig, &logopt, ms_now, eng.rpm, eng.tps10,
                                            eng.map10, eng.speed10, -1));
    ce_log_poll(&logger, &eng, ms_now, hw_us());
    sd_publish();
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
    {
        /* the MAP averaging fast ADC interrupt runs only while the library has a window to fill */
        static uint8_t map_adc_on;
        uint8_t want = (uint8_t)(ce_p2_sens_map_ch(&eng) != 0);

        if (want != map_adc_on) {
            hw_map_adc(want);
            map_adc_on = want;
        }
    }
    ce_lua_eng_apply(&lua);              /* the script's adjustments (as of its last poll) join this pass's targets */
    ce_tlog_slow(&tlog, &cfg, eng.rpm, hw_us());            /* the engine sniffer gate of the tooth logger */
    if (wbf_status)
        eng.bench_status = wbf_status;
    irq_disable();
    (void)ce_engine_publish(&eng, hw_us());   /* bench and priming pulses join the queue */
    if (ce_engine_stall(&eng, hw_us()))
        ce_tlog_stall(&tlog, &eng.trig, hw_us());   /* the sync drop of a stall is logged too */
    hw_timer_arm();
    irq_enable();
    /* last, after the targets are out: the script can delay nothing (its poll is a
       slice of poll_limit_us, a longer onTick goes on next time, ce_lua.c), and its results join the next pass */
    ce_lua_eng_poll(&lua, hw_us(), ms_now);
    hw_aux(eng.aux_duty, eng.aux_hz);
    hw_drivers(eng.drivers);
    hw_knock_poll();
    tune_service(ms_now);
    tl_resume_service();
#ifdef BOARD_ETH
    eth_poll();
#endif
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
    ce_tsch_cfg tc;

    tsuart_cfg_defaults(&tc);          /* the board's secondary UART pins (rusEFI: setBoardDefaultConfiguration) */
    c->binarySerialTxPin = tc.tx_pin;
    c->binarySerialRxPin = tc.rx_pin;
    BOARD_TUNE_DEFAULTS(c);
}

int main(void)
{
    ce_ts_hooks h;
    uint32_t ext = 0;
    int hse, load;
    ce_rec rec[CE_STORE_NPAGES];
    int sp;

    /* the tooth logger first: the trigger interrupts feed it once they are on */
    ce_tlog_init(&tlog);
    tlog.lock = tl_lock;
    tlog.unlock = tl_unlock;
    tlog.sample = ce_tlog_engine_sample;
    tlog.sctx = &eng;
    ce_bigbuf_set_stop(bb_stop);
    memset(&eng, 0, sizeof(eng));       /* in the CCM (above): the start-up code does not clear it */
    hse = hw_clock_init();
    hw_init();
    hw_mpu_guard();
    hw_periph_init();
    /* .ccm is not cleared by the start-up code: what main() does not initialise itself is zeroed */
    memset(&sens_rt, 0, sizeof(sens_rt));
    ce_tcu_rt_init(&tcu_rt);
    /* the stored tune, or the factory tune for this board (and the refused tune's car) */
    ce_p3_init(&p3);
    hw_tune_index(&p3.idx);
    for (sp = 0; sp < CE_STORE_NPAGES; sp++) {
        rec[sp].n = 0;
        rec[sp].p = hw_tune_map(sp, &rec[sp].n);
    }
    load = ce_tune_load(&cfg, rec, board_defaults);
    ce_ltft_init(&ltft_rt, &ltft_st);
    ce_ltft_load_begin(&ltft_rt);
    ce_ltft_loaded(&ltft_rt, &ltft_st, ce_ltft_load_record(&ltft_st, rec[CE_PG_LTFT].p, rec[CE_PG_LTFT].n));   /* none or refused: zero trims */
    ce_tune_init(&tune, &cfg);
    if (load & CE_LOAD_DEFAULTS)
        ext |= CE_ST_DEFAULTS;
    if (load & (CE_LOAD_BAD | CE_LOAD_P2_BAD | CE_LOAD_P4_BAD))
        ext |= CE_ST_TUNE_BAD;
    if (!hse)
        ext |= CE_ST_HSE_FAIL;
    eng.ext_status = ext;
    restart_engine();
    ce_canio_init(&canio, &eng, 1, "cefi " CE_VERSION);
    ce_canio_ecu_ops(&canio, can_user_control, 0, 0);        /* one controller; the version string is OBD mode 09's calibration id */
    eng.canio = &canio;
    canio_ready = 1;
    can_configure();
    {
        ce_lua_region reg[2];

        reg[0].p = __lua_ram_base;                          /* region 0: the SRAM leftover; first fit starts here */
        reg[0].n = (size_t)(__lua_ram_end - __lua_ram_base);
        reg[1].p = __lua_ccm_base;                          /* region 1: the CCM leftover */
        reg[1].n = (size_t)(__lua_ccm_end - __lua_ccm_base);
        ce_lua_eng_init(&lua, &eng, &tune, reg, 2, lua_clock);
    }
    lua.rt.opt.reader = lua_rd;            /* page 3, in place */
    ce_lua_use_timer(&lua.rt, 1);          /* the count hook costs +66% run time: arm it only when due */
    lua.rt.host.alarm = lua_alarm;         /* the slice ends at its limit: a one-shot TIM2 compare */
    hw_systick_start(lua_tick_isr);
    ce_wbf_init(&wbf);
    if (cfg.can_on)
        (void)can_start();            /* no transceiver or bus: CAN stays off */

    memset(&h, 0, sizeof(h));
    for (sp = 0; sp < CE_TS_NPAGES; sp++)
        h.page_size[sp] = ce_page_table[sp].size;     /* by wire identifier: the pages this firmware has */
    h.page_read = ts_page_read;
    h.page_write = ts_page_write;
    h.signature = CE_SIGNATURE;
    h.och = ts_och;
    h.burn = ts_burn;
    h.command = ts_command;
    h.och_size = CE_OCH_SIZE;
    h.version = "cefi v" CE_VERSION;
    h.build = __DATE__;
    h.uptime = ts_uptime;
    h.text = ts_text;
    h.exec = ts_exec;
    h.tlog = &tlog;                         /* TunerStudio's tooth and composite loggers */
    h.scatter = 1;                        /* scattered output read: the scatter offsets page */
    ce_con_init(&con, con_cmds, sizeof(con_cmds) / sizeof(con_cmds[0]), 0);
    ce_logopt_configure(&logopt, &cfg);     /* the log fields of the tune (rusEFI's names) */
    ce_log_options(&logger, &logopt);
    ce_log_tooth(&logger, &tlog);
    ce_logtrig_init(&logtrig);
    ce_ts_init(&ts, &h);
    {
        ce_tsch_cfg tc;

        ce_tsch_cfg_tune(&tc, &cfg);   /* restart fields: read here only */
        tsuart_log(bt_line);
        if (tsuart_init(&h, &tc) < TS_UARTS)
            ce_con_puts(&con, "TunerStudio UART: a port is not started (its USART or pins are taken, or no TX pin)");
    }
#ifdef BOARD_ETH
    net_init(&h);
#endif
    usb_on = hse;                         /* USB needs the crystal's accurate 48 MHz */
    if (usb_on) {
        usb_init();
        /* drive 0: the .ini and a short note, read only; drive 1 stays empty until the SD
           card is given to the host (msc_sd_service) */
        ce_rdisk_init(&rdisk, "CEFI", 2026u, 1u, 1u);
        (void)ce_rdisk_add_packed(&rdisk, "cefi.ini", ini_image, (p_u32)ini_image_len);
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

/* libm wrappers (exp, pow, log, ... for the Lua math library) set errno through __errno; newlib's own
pulls in its 76-byte reentrancy block (_impure_data) with it. The firmware has no use for the value: one int. */
int *__errno(void)
{
    static int err;

    return &err;
}
