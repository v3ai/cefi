/* main.c - cefi on the miata-ecus board: start-up, the 1 kHz loop, the tuner link.
 * Platform code (C99). The engine logic itself is the universal-C core. */
#include <string.h>
#include "board.h"
#include "hw.h"
#include "usb.h"
#include "ce_engine.h"
#include "ce_ts.h"
#include "ce_version.h"

ce_engine eng;                      /* shared with the interrupt handlers in hw.c */
static ce_cfg cfg;                  /* the tune the engine runs on */
static ce_cfg cand;                 /* an edited tune being checked */
static unsigned char page[CE_PAGE_SIZE];
static ce_ts ts;
static int page_dirty;
static uint32_t ms_now, us_last;
static unsigned comm_blink;
static int usb_on;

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

/* Writing flash stalls the CPU (an erase for a second or two), so only with the
   engine stopped. */
static int ts_burn(void *ctx)
{
    (void)ctx;
    if (eng.rpm != 0u || eng.trig.sync != CE_SYNC_NONE)
        return CE_TS_BUSY;
    return hw_tune_save(page, sizeof(page)) ? CE_TS_BURN_OK : CE_TS_BUSY;
}

/* Re-initialise the engine core with every engine output off first. */
static void restart_engine(void)
{
    uint32_t ext = eng.ext_status;

    irq_disable();
    hw_engine_outs_off();
    ce_engine_init(&eng, &cfg);
    eng.ext_status = ext;
    ce_trig_level(&eng.trig, 0, hw_in(0));
    ce_trig_level(&eng.trig, 1, hw_in(1));
    hw_timer_arm();
    irq_enable();
}

/* An edit from the tuner: applied only if the whole tune is valid (TunerStudio
   writes tables in pieces; a half-written bin axis must not stop the engine). */
static void apply_page(void)
{
    page_dirty = 0;
    ce_cfg_decode(&cand, page);
    if (ce_cfg_check(&cand) != 0) {
        eng.ext_status |= CE_ST_TUNE_BAD;
        return;
    }
    eng.ext_status &= ~(uint32_t)CE_ST_TUNE_BAD;
    if (cand.trigger_type != cfg.trigger_type || cand.trigger_invert != cfg.trigger_invert ||
        cand.cam_sync_angle != cfg.cam_sync_angle) {
        cfg = cand;
        restart_engine();                 /* the decoder has to start over */
        return;
    }
    cfg = cand;                           /* the interrupts only read eng.cur, not cfg */
    irq_disable();
    eng.trig.offset = (p_s32)cfg.trigger_offset * 10;   /* live: set timing with a light */
    eng.tune_ok = 1;
    irq_enable();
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

static void tick_1ms(void)
{
    uint16_t adc[CE_NAN];
    uint32_t st;
    int cel;

    hw_adc(adc);
    ce_engine_slow(&eng, ms_now, adc);
    irq_disable();
    ce_engine_publish(&eng);
    if (ce_engine_stall(&eng, hw_us()))
        hw_timer_arm();
    irq_enable();
    if (page_dirty)
        apply_page();
    ce_ts_tick(&ts, ms_now);

    st = eng.status;
    /* check engine lamp: 2 s bulb check at key on, then sensor / tune / clock faults */
    cel = (ms_now < 2000u && eng.rpm == 0u) ||
          (st & (CE_ST_MAP_FAIL | CE_ST_CLT_FAIL | CE_ST_TUNE_BAD | CE_ST_HSE_FAIL)) != 0u;
    hw_relays(eng.pump, eng.fan, cfg.main_relay == 1u, cel, eng.drivers);
    hw_leds(eng.rpm ? 1 : (int)((ms_now / 500u) & 1u),
            comm_blink > 0u,
            (st & (CE_ST_MAP_FAIL | CE_ST_CLT_FAIL | CE_ST_DEFAULTS)) != 0u,
            (st & (CE_ST_HSE_FAIL | CE_ST_TUNE_BAD)) != 0u);
    if (comm_blink)
        comm_blink--;
    hw_wdg_feed();
}

int main(void)
{
    ce_ts_hooks h;
    uint32_t ext = 0;
    int hse;

    hse = hw_clock_init();
    hw_init();
    if (!hw_tune_load(page, sizeof(page))) {
        ce_cfg_defaults(&cfg);
        memset(page, 0, sizeof(page));
        ce_cfg_encode(&cfg, page);
        ext |= CE_ST_DEFAULTS;
    }
    ce_cfg_decode(&cfg, page);
    if (ce_cfg_check(&cfg) != 0) {        /* stored tune unusable: factory tune */
        ce_cfg_defaults(&cfg);
        memset(page, 0, sizeof(page));
        ce_cfg_encode(&cfg, page);
        ext |= CE_ST_DEFAULTS | CE_ST_TUNE_BAD;
    }
    if (!hse)
        ext |= CE_ST_HSE_FAIL;
    eng.ext_status = ext;
    restart_engine();

    memset(&h, 0, sizeof(h));
    h.page = page;
    h.page_size = sizeof(page);
    h.signature = CE_SIGNATURE;
    h.och = ts_och;
    h.changed = ts_changed;
    h.burn = ts_burn;
    ce_ts_init(&ts, &h);
    usb_on = hse;                         /* USB needs the crystal's accurate 48 MHz */
    if (usb_on)
        usb_init();

    hw_trigger_start();
    hw_wdg_start();
    us_last = hw_us();
    for (;;) {
        uint32_t d = hw_us() - us_last;
        if (d >= 1000u) {
            us_last += 1000u;
            ms_now++;
            if (d > 100000u)              /* fell far behind (flash write): catch up */
                us_last = hw_us();
            tick_1ms();
        }
        if (usb_on) {
            usb_poll();
            ts_service();
        }
    }
}
