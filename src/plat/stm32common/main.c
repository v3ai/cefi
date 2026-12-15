/* main.c - cefi on an STM32 board (the F4, F7, H7 and AT32F435 platforms share it): start-up, the 1 kHz
 * loop, the tuner link, CAN, the SD log, controller commands and the wideband flasher. Platform code
 * (C99). The engine logic itself is the universal-C core. It touches no register, only the
 * platform's hw.h, usb.h, board_cfg.h and board_ram.h, which build.sh puts on the include path
 * (-I src/plat/<platform>); that is why it lives here and not in a platform directory. */
#include <string.h>
#include "board_cfg.h"
#include "board_ram.h"
#include "hw.h"
#include "usb.h"
#include "ce_ltft.h"
#include "ce_tcu.h"
#include "ce_engine.h"
#include "ce_etype.h"
#include "ce_can.h"
#include "ce_canio.h"
#include "ce_err.h"
#include "ce_mlg.h"
#include "ce_ts.h"
#include "tsuart.h"
#include "ce_store.h"
#include "ce_page3.h"
#include "ce_bigbuf.h"
#include "ce_tune.h"
#include "ce_pagetab.h"
#include "ce_con.h"
#include "ce_dyno.h"
#include "ce_torque.h"
#include "ce_sdm.h"
#include "ce_tlog.h"
#include "ce_wbf.h"
#include "ce_lua_eng.h"
#include "ce_wbc.h"
#include "ce_tscan.h"
#include "ce_blt.h"
#include "ce_msc.h"
#include "ce_rdisk.h"
#ifdef BOARD_ETH
#include "ce_net.h"
#include "eth.h"
#endif
#include "ce_rtc.h"
#include "ce_opt.h"
#include "ce_adc.h"
#include "ce_fmath.h"
#include "ce_version.h"
#ifdef CE_BLT_APP
#include "shared.h"
#endif
#ifdef CE_BLT_APP
#define CE_BLT_CAN_UP 1
#else
#define CE_BLT_CAN_UP 0
#endif

/* the wideband controller's firmware, built in when WBO_IMAGE is given to build.sh */
extern const unsigned char wbo_image[];
extern const unsigned long wbo_image_len;
/* the wideband controller's CAN-bootloader image (WBO_CAN_IMAGE), 0 bytes if none */
extern const unsigned char wbo_can_image[];
extern const unsigned long wbo_can_image_len;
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
#ifdef CE_PAGE3_RESIDENT                         /* board_ram.h: a platform with the RAM keeps the script page resident, as rusEFI's
                                                    luaConfigPageContainer, at the board's size (BOARD_LUA_SIZE) */
static char page3[CE_PAGE3_SIZE];
#elif CE_PAGE3_SIZE > CE_BIGBUF_SIZE
#error "the script page is edited in the big buffer: a bigger one needs CE_PAGE3_RESIDENT (board_ram.h)"
#endif
static ce_ltft_state ltft_st;                    /* the long-term trims: TunerStudio's page 0x0200, the record CEF5 (ce_ltft.h) */
static ce_ltft ltft_rt;                          /* the long-term trim library's state (not run by the engine yet) */
static unsigned char ltft_dirty;                 /* the trims changed since they were stored */
static uint32_t ltft_dirty_ms;
static ce_cyl_cfg cyl_view CE_RAM_CPU;          /* the per-cylinder trims, odd fire, two coils, single point: a view of the tune (ce_cyl_view, 120 bytes on ARM) */
static ce_tcu_rt tcu_rt;                         /* the transmission control (tcuEnabled): its state, 204 bytes, SRAM */
static ce_sensrt sens_rt CE_RAM_CPU;             /* the rusEFI sensor layer (sens_en): about 8 KB, no DMA */
static ce_ts ts;
static ce_canio canio;                         /* SRAM (the CCM is full with the tune, the Lua runtime and the sensor layer):  the CAN stack: the bus layer, OBD-II, CAN VSS and OBD sensors, the wideband and the broadcast (ce_canio.h) */
static ce_log logger;
ce_tlog tlog;                       /* tooth / composite logger; fed from the interrupts in hw.c */
static ce_logc conlog;               /* the text log (rusEFI's logging central): what TunerStudio's G command reads */
static ce_con con;                  /* the text console behind TunerStudio's E command; it answers into the log */
static ce_dyno dyno;                /* the virtual dyno (dyno* fields) */
static ce_logopt logopt;            /* SD logging options (rate, mode, conditional logging) */
static ce_logtrig logtrig;
static ce_wbf wbf;
static int sd_card, log_tried, wbf_on, can_up, can_tried, canio_ready;
static p_u32 live_seen, ok_seen;   /* tune.live_ver / ok_ver as last acted on */
static ce_wbc wbc;                  /* the wideband update over CAN (CE_SYS_WBC) */
static ce_wbc_cfg wbcc;
static int wbc_on;
#if BOARD_TS_CAN
static ce_ts ts_can;                /* TunerStudio over CAN: its own parser, same tune */
static ce_tscan tscan;
#endif
#ifdef HW_HAVE_RTC
static ce_rtc_cmdst rtc_cmd;        /* the pair of TunerStudio commands that sets the clock */
#endif
static unsigned char wbf_status;    /* shown as benchStatus: 2 flashing, 3 done, 4 failed */
static unsigned sys_cmd;            /* reboot / DFU, done once the reply has gone */
static uint32_t sys_at;
static uint32_t ms_now, us_last;
static unsigned comm_blink;
static int usb_on;
static int fault_seen;              /* the last run ended in a fault / watchdog reset: warning LED */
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
    "project's projectCfg folder). The SD card appears as the second drive while USB is\r\n"
    "connected, unless \"Always write the card\" is set. The \"SD card as a USB drive\"\r\n"
    "button (Controller menu) switches it between the PC and the logger until power off.\r\n";
static const struct ce_chips *chips;    /* the smart driver chips (chips.c); 0 on a board without them */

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

/* the log's next lines (the long listings print on as it empties), whole lines up to the packet's size */
static size_t ts_text(void *ctx, unsigned char *buf, size_t max)
{
    (void)ctx;
    ce_con_poll(&con);
    return ce_logc_drain(&conlog, buf, max, max);
}

static void ts_exec(void *ctx, char *line)
{
    (void)ctx;
    con.ms = ms_now;
    (void)ce_con_line(&con, line);
}

/* 'e' and 't' (rusEFI handleGetConfigErorr): the critical error, else the configuration error, else nothing. rusEFI
   then shows its last warning's text; the warning store's (eng.dtc) is not fed yet. Code: the last warning's */
static const char *ts_error(void *ctx, int *code)
{
    const ce_err *e = hw_fault_state();

    (void)ctx;
    *code = (int)eng.dtc_last;
    return e->has_critical ? e->critical_msg : e->has_config_error ? e->config_msg : "";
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

/* the firmware's own console commands (the standard ones are ce_con_add_standard's; a tune field is
   "set NAME VALUE"): "tooth_logger 0|1|2" (off, composite, primary tooth), "sd_rate N"
   (sdCardLogFrequency), "uptime", "luareset", "slcan" */
static void cmd_tooth(ce_con *c, p_s32 v)
{
    if (v < 0 || v > 2) {
        ce_con_printf(c, "tooth_logger: 0 off, 1 composite, 2 primary tooth");
        return;
    }
    tl_resume = 0;                      /* an explicit command wins over a pending restart of the log */
    if (v == 0)
        ce_tlog_disable(&tlog, tlog.mode);
    else
        ce_tlog_enable(&tlog, v == 1 ? CE_TLM_FULL : CE_TLM_PRIMARY);
    ce_con_printf(c, "tooth logger %d", ce_tlog_is_enabled(&tlog) ? tlog.mode + 1 : 0);
}

static void cmd_sdrate(ce_con *c, p_s32 v)
{
    if (v < 1 || v > 250) {
        ce_con_printf(c, "sd_rate: 1 to 250 Hz");
        return;
    }
    (void)ce_con_set_value(c, "sdCardLogFrequency", (float)v);
    ce_con_printf(c, "sdCardLogFrequency %ld", (long)v);
}

static void cmd_uptime(ce_con *c)
{
    ce_con_printf(c, "uptime %lu", (unsigned long)(ms_now / 1000u));
}

static void cmd_luareset(ce_con *c)
{
    (void)c;
    ce_lua_reset(&lua.rt);               /* at the next pass, at rpm 0 (rusEFI's "luareset") */
}

/* "slcan": the USB byte stream becomes an SLCAN session (ce_slcan.h) once the answer to this command is out: TunerStudio's binary protocol
   is off until the host closes the terminal ('C') or the USB link drops. rusEFI runs the sniffer on a second USB serial port; this firmware
   has the one, so the console starts it. The trace ring is the big buffer (CE_BB_SNIFFER). */
static int slcan_req, slcan_on, slcan_closing, sl_sent;

static void cmd_slcan(ce_con *c)
{
    if (!can_up) {
        ce_con_printf(c, "no CAN bus");
        return;
    }
    slcan_req = 1;
    ce_con_printf(c, "SLCAN starts: close the terminal with C to come back");
}

/* rusEFI's "bluetooth_hc05 <baud> <name> <pincode>" and its kin (bluetooth.cpp, addConsoleActionSSS): the module on
   the TunerStudio UART is set up once that link has been quiet for a second (ce_tsch.h) */
static void bt_start(ce_con *c, ce_bt_module type, const char *baud, const char *name, const char *code)
{
    int r = tsuart_bt_request(type, ce_bt_parse_baud(baud), name, code);

    if (r != CE_BT_REQ_OK)
        ce_con_printf(c, "%s", ce_bt_req_text(r));
}

static void cmd_bt_hc05(ce_con *c, const char *a, const char *b, const char *p) { bt_start(c, CE_BT_HC05, a, b, p); }
static void cmd_bt_hc06(ce_con *c, const char *a, const char *b, const char *p) { bt_start(c, CE_BT_HC06, a, b, p); }
static void cmd_bt_bk(ce_con *c, const char *a, const char *b, const char *p) { bt_start(c, CE_BT_BK3231, a, b, p); }
static void cmd_bt_jdy(ce_con *c, const char *a, const char *b, const char *p) { bt_start(c, CE_BT_JDY3X, a, b, p); }
static void cmd_bt_jdy31(ce_con *c, const char *a, const char *b, const char *p) { bt_start(c, CE_BT_JDY31, a, b, p); }

/* the Bluetooth setup's progress lines (rusEFI's efiPrintf) go to the text log */
static void bt_line(void *ctx, const char *line)
{
    (void)ctx;
    ce_logc_printf(&conlog, "%s", line);
}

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
    had = ce_p3_pending(&p3);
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
    hw_board_controls(&cfg);
    ce_engine_reload(&eng, &cfg);     /* keeps the trigger emulator's self-stimulation across a tune change */
    eng.sr = &sens_rt;
    eng.tcu = &tcu_rt;
    eng.canio = &canio;
    ce_cyl_view(&cyl_view, &cfg);
    eng.cyl = &cyl_view;
    ce_dyno_clear(&dyno);                  /* the wheel size and the SAE factors are computed again */
    eng.dyno = &dyno;
    eng.err = hw_fault_state();            /* a critical error: no fuel, no spark, the outputs off until a reset (ce_aux.c) */
    eng.sd = &sd_out;
    eng.chips = chips;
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
        hw_board_controls(&cfg);
        if (!tune.bad)
            eng.ext_status &= ~(uint32_t)CE_ST_TUNE_BAD;
    }
    if (tune.bad)
        eng.ext_status |= CE_ST_TUNE_BAD;
}

#ifdef CE_BLT_APP
/* the 'L' query: this build is linked behind the OpenBLT bootloader and can reboot into it */
static int ts_bootloader(void *ctx)
{
    (void)ctx;
    return CE_TS_BOOTLOADER_OPENBLT;
}
#endif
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
   the card while USB is connected (usb_connected: not with the cable out or the PC asleep),
   unless alwaysWriteSdCard is set, and TunerStudio's button overrules that until power off. The log closes, the card is brought up if it was not, its size
   comes from the CSD (read at card start-up; the first sector's partition table is only the
   fallback), then the host owns it. Steps through the 1 ms loop, never waits. */
static void msc_sd_service(void)
{
    int r, usb = usb_on && usb_connected(), want;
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

static void board_defaults(ce_cfg *c);
static void board_only(ce_cfg *c);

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
        if (!ce_cfg_preset_board(&cfg, (int)idx, board_only))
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
    if (sub == CE_CMD_ETYPE) {            /* idx: a rusEFI engine_type (ce_etype.h) */
        if (!engine_stopped())
            return CE_TS_BUSY;
        if (p3.edit != 0)
            return CE_TS_BUSY;            /* as CE_CMD_PRESET: the trigger check needs the big buffer */
        if (!ce_etype_apply(&cfg, (int)idx, board_only, BOARD_NTC_PULLUP, BOARD_NTC_VSUP_MV))
            return CE_TS_RANGE;           /* no preset for the type: the tune is unchanged */
        ce_tune_replaced(&tune);          /* in RAM; "burn" keeps it */
        restart_engine();
        (void)ce_p3_defaults(&p3);        /* rusEFI's resetConfigurationExt resets the extra pages too */
        if (ce_cfg_check(&cfg) != 0) {    /* a preset cefi's decoder refuses (see ce_etype.c): shown as
                                             a bad tune, which cannot be burned, as for CE_CMD_PRESET */
            eng.ext_status |= CE_ST_TUNE_BAD;
            return CE_TS_RANGE;
        }
        return CE_TS_OK;
    }
    if (sub == CE_CMD_SYS) {
        switch (idx) {
        case CE_SYS_DFU:
#ifdef HW_NO_DFU                          /* hw.h: the platform has no verified jump to the chip's boot loader */
            return CE_TS_RANGE;
#endif
        case CE_SYS_REBOOT:
            if (!engine_stopped())
                return CE_TS_BUSY;
            sys_cmd = idx;
            sys_at = ms_now + 100u;       /* after the reply is out */
            return CE_TS_OK;
        case CE_SYS_BLT:
#ifdef CE_BLT_APP
            if (!engine_stopped())
                return CE_TS_BUSY;
            sys_cmd = idx;
            sys_at = ms_now + 100u;       /* after the reply is out */
            return CE_TS_OK;
#else
            return CE_TS_RANGE;           /* no bootloader behind this build */
#endif
        case CE_SYS_WBC:
            if (!engine_stopped() || wbf_on || wbc_on)
                return CE_TS_BUSY;
            if (wbo_can_image_len == 0u || !can_up)
                return CE_TS_RANGE;       /* no wideband image, or no CAN */
            ce_wbc_start(&wbc, wbo_can_image, (p_u32)wbo_can_image_len, CE_WBC_ANY, ms_now);
            wbc_on = 1;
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
#ifdef HW_HAVE_OPT
        case CE_SYS_WRP_REMOVE:           /* rusEFI console remove_wrp */
            if (!engine_stopped())
                return CE_TS_BUSY;
            return hw_opt_wrp_remove() ? CE_TS_OK : CE_TS_BUSY;
#endif
        case CE_SYS_LUA_RESET:
            ce_lua_reset(&lua.rt);        /* rusEFI "luareset": reload at the next pass (at rpm 0) */
            return CE_TS_OK;
        case CE_SYS_TORQUE:               /* rusEFI TS_ESTIMATE_TORQUE_TABLE */
            ce_logc_printf(&conlog, "estimateTorqueTable %d", (int)ce_torque_estimate(&tune, ms_now));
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
#ifdef HW_HAVE_RTC                        /* hw.h: the platform has the real-time clock (hw_rtc_*) */
    {
        ce_datetime dt;
        int rc = ce_rtc_cmd(&rtc_cmd, sub, idx, &dt);   /* set the clock: upper half, then lower */

        if (rc != 0) {
            if (rc == 2)
                return hw_rtc_set(&dt) ? CE_TS_OK : CE_TS_BUSY;
            return rc == 1 ? CE_TS_OK : CE_TS_RANGE;
        }
    }
#endif
    r = ce_engine_cmd(&eng, sub, idx);
    return r > 0 ? CE_TS_OK : (r == 0 ? CE_TS_BUSY : CE_TS_RANGE);
}

/* what the console's standard commands do here. A reboot or a provoked fault needs the engine
   stopped, as TunerStudio's buttons do (rusEFI: any time). */
static void con_sys(unsigned sys)
{
    if (ts_command(0, CE_CMD_SYS, sys) != CE_TS_OK)
        ce_logc_printf(&conlog, "stop the engine first");
}

static void con_reset(void *ctx)
{
    (void)ctx;
    con_sys(CE_SYS_REBOOT);
}

static void con_dfu(void *ctx)
{
    (void)ctx;
    con_sys(CE_SYS_DFU);
}

static int con_burn(void *ctx)
{
    /* both tune pages and the second tables, as TunerStudio's burns */
    return ts_burn(ctx, CE_PG_SET1) == CE_TS_BURN_OK ? 0 : -1;
}

static void con_hard_fault(void *ctx)
{
    (void)ctx;
    if (engine_stopped())
        __asm__ volatile ("udf #0");       /* causeHardFault: the record of fault.c, then a reset */
    ce_logc_printf(&conlog, "stop the engine first");
}

static void con_soft_fault(void *ctx)
{
    (void)ctx;
    if (engine_stopped())
        hw_fault_critical("firmwareError: cefi " CE_VERSION);
    else
        ce_logc_printf(&conlog, "stop the engine first");
}

/* the report of the last run and the reset cause (rusEFI errorHandlerShowBootReasonAndErrors): lines for
   the first reader of the log; the end of a long stack listing is dropped, some room stays for others */
static void boot_line(void *ctx, const char *line)
{
    (void)ctx;
    if (conlog.free_n > 8u)
        ce_logc_printf(&conlog, "%s", line);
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
    if (!usb_configured()) {               /* no host, or it went away in the middle of a response */
        ts_sent = 0;
        ce_ts_drop(&ts);
        return;
    }
    /* the response goes out of ts.tx itself (no copy, the transmit buffer is shared with the
       USB driver): ts.txn stays set until the driver has read the last byte */
    if (ts_sent) {
        if (usb_tx_idle()) {
            ts_sent = 0;
            ts.txn = 0;
            comm_blink = 30;
            if (ce_ts_more(&ts))
                ce_ts_tick(&ts, ms_now);       /* the next piece of a long response goes out at once */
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
    can_up = hw_can_init((int)canio.cb.baud[0], ce_canio_listen_only(&eng, 0));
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
#ifdef CE_BLT_APP
        /* OpenBLT's host starts a CAN update with a CONNECT: reboot into the bootloader
           (rusEFI can_rx.cpp isOpenBltCanFrame -> jump_to_openblt). cefi does it only with
           the engine stopped, as the tuner's command does. */
        if (ce_blt_can_is_connect(&f) && engine_stopped() && !sys_cmd) {
            sys_cmd = CE_SYS_BLT;
            sys_at = ms_now;
        }
#endif
        if (wbc_on)
            ce_wbc_rx(&wbc, &f, ms_now);
#if BOARD_TS_CAN
        if (ce_tscan_is_ours(&tscan, &f))
            ce_tscan_rx(&tscan, &f, ms_now);
#endif
        if (!cfg.can_on)
            continue;                         /* up only for the bootloader or TunerStudio */
        ce_lua_eng_can_rx(&lua, 0, &f);
        (void)ce_canio_rx(&canio, &eng, 0, &f, ms_now);
    }
    /* frames the script queued (txCan); allowCanTx is the script's enableCanTx() */
    n = cfg.can_on ? ce_lua_eng_can_tx(&lua, out, 16) : 0;
    for (i = 0; i < n; i++)
        (void)ce_canio_tx(&canio, 0, CE_CB_CAT_LUA, &out[i]);
    if (wbc_on) {
        ce_can_frame r;

        if (ce_wbc_poll(&wbc, ms_now, &r))
            (void)ce_canio_tx(&canio, CE_B(&cfg, widebandOnSecondBus) ? 1 : 0, CE_CB_CAT_WBO, &r);   /* getWidebandBus() */
        eng.sd_wb_status = (unsigned char)wbc.status;          /* canReWidebandCmdStatus: CE_WBC_* = can_wbo_re_status_e */
        if (wbc.status != CE_WBC_BUSY)
            wbc_on = 0;
    }
#if BOARD_TS_CAN
    {
        ce_can_frame r;

        ce_tscan_serve(&tscan, &ts_can, ms_now);    /* commands in, the response out (ce_tscan.h) */
        /* only pop a frame when the bus queue can take it: a lost consecutive frame breaks the
           TS session */
        for (i = 0; i < 6 && canio.cb.qn[0] < CE_CB_TXQ && ce_tscan_poll(&tscan, ms_now, &r); i++)
            (void)ce_canio_tx(&canio, 0, CE_CB_CAT_SERIAL, &r);
        /* rusEFI slows the verbose broadcast fivefold while a serial-over-CAN host is talking
           (can_tx.cpp, pauseCANdueToSerialUntil) */
        canio.can.serial_slow = ce_tscan_quiet(&tscan, ms_now);
    }
#endif
    if (cfg.can_on)
        ce_canio_service(&canio, &eng, ms_now, can_send, 0);
    else
        ce_canio_flush(&canio, &eng, ms_now, can_send, 0);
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
    eng.sd_logging_state = (unsigned char)logtrig.state;       /* sdLoggingState */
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

/* ten times a second: what the platform knows and the engine only shows (rusEFI's status loop: rtcUnixEpochTime,
   internalMcuTemperature, internalVref) */
static void mcu_channels(void)
{
#ifdef HW_HAVE_RTC
    {
        ce_datetime dt;

        memset(&dt, 0, sizeof(dt));
        (void)hw_rtc_get(&dt);            /* a clock that was never set counts from 1980, as in rusEFI */
        eng.rtc_epoch = ce_rtc_epoch(&dt);
    }
#endif
#if defined(HW_HAVE_ADC_MCU) && HW_HAVE_ADC_MCU
    {
        static ce_adc_mcu mcu;            /* rusEFI averages 4 rows of one batch; here the last 4 readings */
        uint16_t t, v;
        float vref, temp;

        hw_adc_mcu(&t, &v);
        ce_adc_mcu_push(&mcu, t, v, 0);
        vref = ce_adc_mcu_vref(&mcu);
        temp = ce_adc_mcu_temp(&mcu, (float)cfg.vref * 0.001f);
        eng.mcu_vref_mv = (p_s16)ce_clamp(ce_f2i_round(vref * 1000.0f), 0L, 32767L);
        eng.mcu_temp = (signed char)ce_clamp(ce_f2i(temp), -128L, 127L);
    }
#endif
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
    if (ms_now % 100u == 0u)
        mcu_channels();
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
#ifdef HW_HAVE_CHIPS
    /* rusEFI isIgnVoltage(): the ignition (or, without its own input, battery) voltage above 6 V */
    hw_chips_step(hw_us(), (cfg.ign_sense ? eng.vign : eng.vbat) > 6000, eng.cur.cranking);
#endif
    hw_drivers(eng.drivers);
    hw_knock_poll();
    tune_service(ms_now);
    tl_resume_service();
#ifdef BOARD_ETH
    eth_poll();
#endif
    ce_ts_tick(&ts, ms_now);
    if (can_up)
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
            fault_seen || (st & (CE_ST_MAP_FAIL | CE_ST_CLT_FAIL | CE_ST_IAT_FAIL | CE_ST_TPS_FAIL |
                   CE_ST_DEFAULTS | CE_ST_KNOCK)) != 0u,
            eng.halted || (st & (CE_ST_HSE_FAIL | CE_ST_TUNE_BAD | CE_ST_LAM_CUT | CE_ST_OVERBOOST)) != 0u);
    if (comm_blink)
        comm_blink--;
#ifdef CE_BLT_APP
    /* the application has run for 3 s: the watchdog and software resets that sent it here
       were not a loop (rusEFI errorHandlerResetCounters) */
    if (ms_now == 3000u)
        ce_blt_reset_counters(blt_shared);
#endif
    if (sys_cmd && !ce_time_before(ms_now, sys_at)) {
        log_close();
        hw_fault_note_reboot(sys_cmd == CE_SYS_DFU ? CE_REBOOT_DFU :
                             (sys_cmd == CE_SYS_BLT ? CE_REBOOT_OPENBLT : CE_REBOOT_COMMAND));
        hw_reboot(sys_cmd == CE_SYS_DFU ? HW_REBOOT_DFU :
                  (sys_cmd == CE_SYS_BLT ? HW_REBOOT_BLT : HW_REBOOT_NORMAL));
    }
    hw_wdg_feed();
}

static void board_defaults(ce_cfg *c)
{
    BOARD_TUNE_DEFAULTS(c);
}

/* the board without a car (rusEFI's board callback before applyEngineType) */
static void board_only(ce_cfg *c)
{
    BOARD_TUNE_BOARD(c);
}

int main(void)
{
    ce_ts_hooks h;
    uint32_t ext = 0;
    int hse, load;
    const ce_err *fe;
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
    /* The record of the last fault stays in hw_fault_state()->last (the backup copy is cleared
       here, so the next boot reports only a new one): the warning LED shows it for this whole run
       and the report goes to the text log below. After a watchdog reset the engine may run again:
       ce_err_raise_watchdog() is not called (rusEFI latches a critical error then). */
    fe = hw_fault_init();
    fault_seen = ce_err_last_was_crash(fe) ? 1 : 0;    /* not a deliberate reboot / DFU jump */
    hw_init();
    hw_mpu_guard();
    hw_periph_init();
#ifdef HW_BOARD_ID
    hw_board_id_detect();               /* rusEFI getBoardId(): a Hellen board's ID resistors (about 0.4 s) or the fixed ID */
#endif
#ifdef HW_HAVE_RTC
    ce_rtc_cmd_init(&rtc_cmd);
    (void)hw_rtc_init();              /* a board without a running RTC just has no date */
#endif
#ifdef HW_HAVE_OPT
    (void)hw_opt_apply();             /* the brown-out level, if the board asks for one */
#endif
    /* .ccm is not cleared by the start-up code: what main() does not initialise itself is zeroed */
    memset(&sens_rt, 0, sizeof(sens_rt));
    ce_tcu_rt_init(&tcu_rt);
    /* the stored tune, or the factory tune for this board (and the refused tune's car) */
    ce_p3_init(&p3);
    hw_tune_index(&p3.idx);
#ifdef CE_PAGE3_RESIDENT
    ce_p3_resident(&p3, page3);         /* loaded from its record; TunerStudio, Lua and the burn use it (ce_page3.h) */
#endif
    for (sp = 0; sp < CE_STORE_NPAGES; sp++) {
        rec[sp].n = 0;
        rec[sp].p = hw_tune_map(sp, &rec[sp].n);
    }
    load = ce_tune_load(&cfg, rec, board_defaults);
    ce_ltft_init(&ltft_rt, &ltft_st);
    ce_ltft_load_begin(&ltft_rt);
    ce_ltft_loaded(&ltft_rt, &ltft_st, ce_ltft_load_record(&ltft_st, rec[CE_PG_LTFT].p, rec[CE_PG_LTFT].n));   /* none or refused: zero trims */
    ce_tune_init(&tune, &cfg);
#ifdef HW_HAVE_CHIPS
    chips = hw_chips_init(&cfg);
#endif
    if (load & CE_LOAD_DEFAULTS)
        ext |= CE_ST_DEFAULTS;
    if (load & (CE_LOAD_BAD | CE_LOAD_P2_BAD | CE_LOAD_P4_BAD))
        ext |= CE_ST_TUNE_BAD;
    if (!hse)
        ext |= CE_ST_HSE_FAIL;
#ifdef HW_TIMEBASE_OK                     /* hw.h: a platform whose timer can fail to come up (the AT32's 32-bit TIM2) */
    if (!HW_TIMEBASE_OK())
        ext |= CE_ST_HSE_FAIL;
#endif
    eng.ext_status = ext;
    ce_logc_init(&conlog);
    ce_err_report(fe, boot_line, 0);
    if (CE_B(&cfg, rethrowHardFault))
        ce_err_rethrow(hw_fault_state());  /* a hard fault of the last run: a critical error now */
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
    /* CAN comes up for the tune, and in the builds that listen on it for the bootloader's
       CONNECT or carry TunerStudio (the engine data goes out only with the tune's switch) */
    if (cfg.can_on || BOARD_TS_CAN || CE_BLT_CAN_UP)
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
    h.error = ts_error;
    h.text = ts_text;
    h.exec = ts_exec;
    h.tlog = &tlog;                         /* TunerStudio's tooth and composite loggers */
    h.scatter = 1;                        /* scattered output read: the scatter offsets page */
    ce_con_init(&con, &conlog, 0, 0);
    ce_con_set_tune(&con, &tune);
    {
        ce_con_hooks ch;

        memset(&ch, 0, sizeof(ch));
        ch.reset = con_reset;
        ch.bootloader = con_dfu;
        ch.burn = con_burn;
        ch.hard_fault = con_hard_fault;
        ch.soft_fault = con_soft_fault;
        ce_con_set_hooks(&con, &ch);
    }
    ce_con_add_standard(&con);
    (void)ce_con_add(&con, "slcan", cmd_slcan);
    (void)ce_con_add_i(&con, "tooth_logger", cmd_tooth);
    (void)ce_con_add_i(&con, "sd_rate", cmd_sdrate);
    (void)ce_con_add(&con, "uptime", cmd_uptime);
    (void)ce_con_add(&con, "luareset", cmd_luareset);
    (void)ce_con_add_sss(&con, "bluetooth_hc05", cmd_bt_hc05);
    (void)ce_con_add_sss(&con, "bluetooth_hc06", cmd_bt_hc06);
    (void)ce_con_add_sss(&con, "bluetooth_bk", cmd_bt_bk);
    (void)ce_con_add_sss(&con, "bluetooth_jdy", cmd_bt_jdy);
    (void)ce_con_add_sss(&con, "bluetooth_jdy31", cmd_bt_jdy31);
    ce_logopt_configure(&logopt, &cfg);     /* the log fields of the tune (rusEFI's names) */
    ce_log_options(&logger, &logopt);
    ce_log_tooth(&logger, &tlog);
    ce_logtrig_init(&logtrig);
#ifdef CE_BLT_APP
    h.bootloader = ts_bootloader;           /* the 'L' query: this build can reboot into OpenBLT */
    ce_blt_sp_init(blt_shared);
#endif
    ce_ts_init(&ts, &h);
#if BOARD_TS_CAN
    ce_ts_init(&ts_can, &h);
    {
        ce_tscan_cfg tc;

        ce_tscan_cfg_defaults(&tc);
        ce_tscan_init(&tscan, &tc);
    }
#endif
    ce_wbc_cfg_defaults(&wbcc);
    ce_wbc_init(&wbc, &wbcc);
    {
        ce_tsch_cfg tc;

        ce_tsch_cfg_tune(&tc, &cfg);   /* restart fields: read here only */
        tsuart_log(bt_line);
        if (tsuart_init(&h, &tc) < TS_UARTS)
            ce_logc_printf(&conlog, "TunerStudio UART: a port is not started (its USART or pins are taken, or no TX pin)");
    }
#ifdef BOARD_ETH
    net_init(&h);
#endif
#ifdef HW_USB_OK
    usb_on = HW_USB_OK();                 /* hw.h: the platform says whether USB has its 48 MHz */
#else
    usb_on = hse;                         /* USB needs the crystal's accurate 48 MHz */
#endif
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
