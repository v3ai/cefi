/* ce_chips.c - the board's smart driver chips as one set. See ce_chips.h. */
#include "ce_chips.h"
#include "ce_cfg.h"

/* a blocking frame (TLE8888, TLE9104): start it and wait for it. A platform whose frame is polled finishes it inside xfer
   and done answers at once. The wait is bounded (CE_CHIPS_WAIT_TRIES polls for xfer and again for done); a frame that
   times out answers 0xFFFF (what a chip that does not answer reads) and ends the step's bursts, and the bus is left
   alone for CE_CHIPS_BACKOFF_MS: every blocking frame answers 0xFFFF without touching it until then, so a stuck bus costs
   one bounded wait per back-off period (the 1 kHz loop, and the TLE8888's window watchdog that needs a step at least every
   6.6 ms, keep running), not one per step. DEVIATION from rusEFI (whose SPI calls block in the thread, with a timeout of their own): the 1 kHz loop must
   not stall. */
#if CE_CHIPS_HAVE_TLE8888 || CE_CHIPS_N_TLE9104 > 0
static void blk_timeout(ce_chips *s)
{
    s->blk_dead = 1;
    s->blk_back = 1;
    s->blk_until = s->ms + CE_CHIPS_BACKOFF_MS;
    s->blk_timeouts++;
}

static p_u16 blocking_frame(const ce_chips_bind *b, p_u16 tx)
{
    ce_chips *s = b->s;
    const ce_chips_io *io = s->io;
    p_u16 rx = 0xFFFFu;
    int i;

    if (s->blk_dead)
        return 0xFFFFu;
    for (i = 0; i < CE_CHIPS_WAIT_TRIES; i++)
        if (io->xfer(io->ctx, b->kind, b->inst, tx) == 0)
            break;
    if (i == CE_CHIPS_WAIT_TRIES) {
        blk_timeout(s);
        return 0xFFFFu;
    }
    for (i = 0; i < CE_CHIPS_WAIT_TRIES; i++)
        if (io->done(io->ctx, b->kind, b->inst, &rx))
            return rx;
    blk_timeout(s);
    return 0xFFFFu;
}
#endif

/* the millisecond counter of the stepped chips: now_us wraps at 2^32 us (71.6 minutes), so now_us / 1000 would jump back
   to 0 and stay below 4294968 ms; this one adds the elapsed microseconds and wraps at 2^32 ms */
static p_u32 ms_now(ce_chips *s, p_u32 now_us)
{
    p_u32 d;

    if (!s->started) {
        s->started = 1;
        s->ms = now_us / 1000u;
        s->us_rem = (p_u16)(now_us % 1000u);
        s->last_us = now_us;
        return s->ms;
    }
    d = now_us - s->last_us;
    s->last_us = now_us;
    s->ms += d / 1000u;
    d = (p_u32)s->us_rem + d % 1000u;
    s->ms += d / 1000u;
    s->us_rem = (p_u16)(d % 1000u);
    return s->ms;
}

/* the start of a step (or an add): the bus is tried again once the back-off after a timeout is over */
static void blk_begin(ce_chips *s, p_u32 ms)
{
    if (s->blk_back && (p_u32)(ms - s->blk_until) < 0x80000000u)
        s->blk_back = 0;
    s->blk_dead = s->blk_back;
}

#if CE_CHIPS_HAVE_TLE8888 || CE_CHIPS_N_TLE9104 > 0
static void pin_set(const ce_chips_bind *b, unsigned which, int level)
{
    const ce_chips_io *io = b->s->io;

    io->pin(io->ctx, b->kind, b->inst, which, level);
}

static void pin_out(const ce_chips_bind *b, unsigned which)
{
    const ce_chips_io *io = b->s->io;

    if (io->pin_out != 0)
        io->pin_out(io->ctx, b->kind, b->inst, which);
}
#endif

#if CE_CHIPS_HAVE_TLE8888 || CE_CHIPS_N_TLE9104 > 0
/* the blocking chips' SPI call (TLE8888 and TLE9104) */
static p_u16 t88_spi(void *ctx, p_u16 tx)
{
    return blocking_frame((const ce_chips_bind *)ctx, tx);
}
#endif

#if CE_CHIPS_HAVE_TLE8888
/* ---- TLE8888 ------------------------------------------------------------------------------------------------------ */

static unsigned t88_which(int id)
{
    if (id == CE_TLE8888_GPIO_RESET)
        return CE_CHIPS_PIN_RST;
    if (id == CE_TLE8888_GPIO_IGN_EN)
        return CE_CHIPS_PIN_EN;
    if (id == CE_TLE8888_GPIO_INJ_EN)
        return CE_CHIPS_PIN_AUX;
    return CE_CHIPS_PIN_IO(id - CE_TLE8888_GPIO_DIRECT(0));
}

static void t88_gpio_out(void *ctx, int id)
{
    pin_out((const ce_chips_bind *)ctx, t88_which(id));
}

static void t88_gpio_set(void *ctx, int id, int level)
{
    pin_set((const ce_chips_bind *)ctx, t88_which(id), level);
}

static void t88_lock(void *ctx)
{
    const ce_chips_bind *b = (const ce_chips_bind *)ctx;

    if (b->s->io->lock != 0)
        b->s->io->lock(b->s->io->ctx, 1);
}

static void t88_unlock(void *ctx)
{
    const ce_chips_bind *b = (const ce_chips_bind *)ctx;

    if (b->s->io->lock != 0)
        b->s->io->lock(b->s->io->ctx, 0);
}

static int add_tle8888(ce_chips *s, const ce_chip_wire *w, p_u32 now_us)
{
    ce_tle8888_cfg *cfg = &s->tle8888_cfg;
    unsigned i;
    int any = 0;

    ce_tle8888_defaults(cfg);
    cfg->reset_used = w->rst;
    cfg->ign_en_used = w->en;
    cfg->inj_en_used = w->aux;
    for (i = 0; i < CE_TLE8888_DIRECT_OUTPUTS; i++)
        cfg->direct_used[i] = (p_u8)((w->io >> i) & 1u);
    for (i = 0; i < CE_TLE8888_DIRECT_MISC; i++)
        if (w->map[i] != 0)
            any = 1;
    if (any)
        for (i = 0; i < CE_TLE8888_DIRECT_MISC; i++)
            cfg->direct_map[i] = w->map[i];
    cfg->burst = w->burst;
    s->tle8888_b.s = s;
    s->tle8888_b.kind = CE_CHIPS_TLE8888;
    s->tle8888_b.inst = 0;
    s->tle8888_hw.ctx = &s->tle8888_b;
    s->tle8888_hw.spi = t88_spi;
    s->tle8888_hw.gpio_out = t88_gpio_out;
    s->tle8888_hw.gpio_set = t88_gpio_set;
    s->tle8888_hw.lock = t88_lock;
    s->tle8888_hw.unlock = t88_unlock;
    return ce_tle8888_init(&s->tle8888, cfg, &s->tle8888_hw, s->tune, now_us);
}

#endif /* CE_CHIPS_HAVE_TLE8888 */

#if CE_CHIPS_N_TLE9104 > 0
/* ---- TLE9104 ------------------------------------------------------------------------------------------------------ */

static unsigned t94_which(int id)
{
    if (id == CE_TLE9104_GPIO_EN)
        return CE_CHIPS_PIN_EN;
    if (id == CE_TLE9104_GPIO_RESN)
        return CE_CHIPS_PIN_RST;
    return CE_CHIPS_PIN_IO(id - CE_TLE9104_GPIO_DIRECT(0));
}

static void t94_gpio_out(void *ctx, int id)
{
    pin_out((const ce_chips_bind *)ctx, t94_which(id));
}

static void t94_gpio_set(void *ctx, int id, int level)
{
    pin_set((const ce_chips_bind *)ctx, t94_which(id), level);
}

static int add_tle9104(ce_chips *s, const ce_chip_wire *w, p_u32 now_us)
{
    unsigned n = w->inst;
    ce_tle9104_cfg *cfg;
    unsigned i;

    if (n >= CE_CHIPS_N_TLE9104 || (s->have & (1u << (8u + n))) != 0)
        return -1;
    cfg = &s->tle9104_cfg[n];
    ce_tle9104_defaults(cfg);
    for (i = 0; i < CE_TLE9104_OUT_COUNT; i++)
        cfg->direct_used[i] = (p_u8)((w->io >> i) & 1u);
    /* EN and RESN are board pins (rusEFI's board code drives TleEn and TleReset high before the chips start; the chips'
       own en / resn are Unassigned): driven high once, here, by the first chip that lists them, and no chip pulses or
       drives them. A chip added later than another one that already started is not held in reset by it. */
    s->tle9104_b[n].s = s;
    s->tle9104_b[n].kind = CE_CHIPS_TLE9104;
    s->tle9104_b[n].inst = (p_u8)n;
    if (w->en && !s->en_owner) {
        s->en_owner = 1;
        pin_out(&s->tle9104_b[n], CE_CHIPS_PIN_EN);
        pin_set(&s->tle9104_b[n], CE_CHIPS_PIN_EN, 1);
    }
    if (w->rst && !s->rst_owner) {
        s->rst_owner = 1;
        pin_out(&s->tle9104_b[n], CE_CHIPS_PIN_RST);
        pin_set(&s->tle9104_b[n], CE_CHIPS_PIN_RST, 1);
    }
    cfg->en_used = 0;
    cfg->resn_used = 0;
    cfg->burst = w->burst;
    s->tle9104_hw[n].ctx = &s->tle9104_b[n];
    s->tle9104_hw[n].spi = t88_spi;
    s->tle9104_hw[n].gpio_out = t94_gpio_out;
    s->tle9104_hw[n].gpio_set = t94_gpio_set;
    if (ce_tle9104_init(&s->tle9104[n], cfg, &s->tle9104_hw[n], now_us) != 0)
        return -1;
    s->have = (p_u16)(s->have | (1u << (8u + n)));
    s->tle9104_n = (p_u8)(s->tle9104_n + 1u);
    return 0;
}
#endif /* CE_CHIPS_N_TLE9104 */

#define CE_CHIPS_STEPPED (CE_CHIPS_HAVE_MC33810 || CE_CHIPS_HAVE_L9779 || CE_CHIPS_HAVE_TLE6240)

#if CE_CHIPS_STEPPED
/* ---- the stepped chips -------------------------------------------------------------------------------------------- */

static int sx_xfer(void *ctx, p_u16 tx)
{
    const ce_chips_bind *b = (const ce_chips_bind *)ctx;

    return b->s->io->xfer(b->s->io->ctx, b->kind, b->inst, tx);
}

static int sx_done(void *ctx, p_u16 *rx)
{
    const ce_chips_bind *b = (const ce_chips_bind *)ctx;

    return b->s->io->done(b->s->io->ctx, b->kind, b->inst, rx);
}

static void sx_pin(void *ctx, unsigned which, int level)
{
    const ce_chips_bind *b = (const ce_chips_bind *)ctx;
    unsigned w;

    if (which == CE_CHIP_PIN_EN)
        w = CE_CHIPS_PIN_EN;
    else if (which == CE_CHIP_PIN_RESET)
        w = CE_CHIPS_PIN_RST;
    else
        w = CE_CHIPS_PIN_IO(which);
    b->s->io->pin(b->s->io->ctx, b->kind, b->inst, w, level);
}

static void sx_lock(void *ctx, int begin)
{
    const ce_chips_bind *b = (const ce_chips_bind *)ctx;

    if (b->s->io->lock != 0)
        b->s->io->lock(b->s->io->ctx, begin);
}

static int sx_frame_isr(void *ctx, p_u16 tx, p_u16 *rx)
{
    const ce_chips_bind *b = (const ce_chips_bind *)ctx;

    return b->s->io->frame_isr != 0 ? b->s->io->frame_isr(b->s->io->ctx, tx, rx) : -3;
}

static void sx_burst(void *ctx, int begin)
{
    const ce_chips_bind *b = (const ce_chips_bind *)ctx;

    if (b->s->io->burst != 0)
        b->s->io->burst(b->s->io->ctx, begin);
}

static void sx_wd_arm(void *ctx, p_u32 ticks)
{
    const ce_chips_bind *b = (const ce_chips_bind *)ctx;

    if (b->s->io->wd_arm != 0)
        b->s->io->wd_arm(b->s->io->ctx, ticks);
}

static void sx_wd_stop(void *ctx)
{
    const ce_chips_bind *b = (const ce_chips_bind *)ctx;

    if (b->s->io->wd_stop != 0)
        b->s->io->wd_stop(b->s->io->ctx);
}

static int sx_wd_active(void *ctx)
{
    const ce_chips_bind *b = (const ce_chips_bind *)ctx;

    return b->s->io->wd_active != 0 ? b->s->io->wd_active(b->s->io->ctx) : 0;
}

static p_u32 sx_wd_left(void *ctx)
{
    const ce_chips_bind *b = (const ce_chips_bind *)ctx;

    return b->s->io->wd_left != 0 ? b->s->io->wd_left(b->s->io->ctx) : 0xFFFFFFFFu;
}

static void sx_hw(ce_chip_hw *hw, ce_chips_bind *b, ce_chips *s, unsigned kind)
{
    b->s = s;
    b->kind = (p_u8)kind;
    b->inst = 0;
    hw->ctx = b;
    hw->xfer = sx_xfer;
    hw->done = sx_done;
    hw->pin = sx_pin;
    hw->lock = sx_lock;
    hw->frame_isr = sx_frame_isr;
    hw->burst = sx_burst;
    hw->wd_arm = sx_wd_arm;
    hw->wd_stop = sx_wd_stop;
    hw->wd_active = sx_wd_active;
    hw->wd_left = sx_wd_left;
}

#endif /* CE_CHIPS_STEPPED */

void ce_chips_init(ce_chips *s, const ce_cfg *tune, const ce_chips_io *io)
{
    unsigned char *p = (unsigned char *)s;
    unsigned i;

    for (i = 0; i < (unsigned)sizeof(*s); i++)
        p[i] = 0;
    s->tune = tune;
    s->io = io;
}

int ce_chips_add(ce_chips *s, const ce_chip_wire *w, p_u32 now_us)
{
    int r = -1;
    p_u32 ms;

    if (s == 0 || w == 0 || s->tune == 0 || s->io == 0 || s->io->xfer == 0 || s->io->done == 0 || s->io->pin == 0)
        return -1;
    ms = ms_now(s, now_us);
    blk_begin(s, ms);
    switch (w->kind) {
#if CE_CHIPS_HAVE_TLE8888
    case CE_CHIPS_TLE8888:
        if ((s->have & (1u << 0)) != 0)
            return -1;
        r = add_tle8888(s, w, now_us);
        if (r == 0)
            s->have |= 1u << 0;
        return r;
#endif
#if CE_CHIPS_N_TLE9104 > 0
    case CE_CHIPS_TLE9104:
        return add_tle9104(s, w, now_us);
#endif
#if CE_CHIPS_HAVE_MC33810
    case CE_CHIPS_MC33810:
        {
            ce_mc33810_cfg cfg;

            if ((s->have & (1u << 1)) != 0)
                return -1;
            ce_mc33810_defaults(&cfg);
            cfg.direct_present = (p_u8)(w->io & 0xffu);
            cfg.has_en = w->en;
            cfg.has_spkdur = w->spkdur;
            sx_hw(&s->mc33810_hw, &s->mc33810_b, s, CE_CHIPS_MC33810);
            if (ce_mc33810_add(&s->mc33810, &cfg, s->tune) != 0)
                return -1;
            r = ce_mc33810_start(&s->mc33810, &s->mc33810_hw, ms);
            if (r == 0)
                s->have |= 1u << 1;
            return r;
        }
#endif
#if CE_CHIPS_HAVE_L9779
    case CE_CHIPS_L9779:
        {
            ce_l9779_cfg cfg;

            if ((s->have & (1u << 2)) != 0)
                return -1;
            ce_l9779_defaults(&cfg);
            cfg.direct_present = w->io;
            sx_hw(&s->l9779_hw, &s->l9779_b, s, CE_CHIPS_L9779);
            if (ce_l9779_add(&s->l9779, &cfg) != 0)
                return -1;
            r = ce_l9779_start(&s->l9779, &s->l9779_hw, ms);
            if (r == 0)
                s->have |= 1u << 2;
            return r;
        }
#endif
#if CE_CHIPS_HAVE_TLE6240
    case CE_CHIPS_TLE6240:
        {
            ce_tle6240_cfg cfg;

            if ((s->have & (1u << 3)) != 0)
                return -1;
            ce_tle6240_defaults(&cfg);
            cfg.direct_present = (p_u8)(w->io & 0xffu);
            cfg.has_reset = w->rst;
            sx_hw(&s->tle6240_hw, &s->tle6240_b, s, CE_CHIPS_TLE6240);
            if (ce_tle6240_add(&s->tle6240, &cfg) != 0)
                return -1;
            r = ce_tle6240_start(&s->tle6240);
            if (r == 0)
                s->have |= 1u << 3;
            return r;
        }
#endif
    default:
        break;
    }
    (void)r;
    (void)ms;
    (void)now_us;
    return -1;
}

void ce_chips_step(ce_chips *s, p_u32 now_us, int ign_voltage, int cranking)
{
    p_u32 ms = ms_now(s, now_us);

    blk_begin(s, ms);
#if CE_CHIPS_HAVE_TLE8888
    if ((s->have & (1u << 0)) != 0) {
        ce_tle8888_cranking_hack(&s->tle8888, now_us, cranking);
        ce_tle8888_step(&s->tle8888, now_us);
    }
#endif
#if CE_CHIPS_N_TLE9104 > 0
    {
        unsigned i;

        for (i = 0; i < CE_CHIPS_N_TLE9104; i++)
            if ((s->have & (1u << (8u + i))) != 0)
                ce_tle9104_step(&s->tle9104[i], now_us, ign_voltage);
    }
#endif
#if CE_CHIPS_HAVE_MC33810
    if ((s->have & (1u << 1)) != 0)
        ce_mc33810_step(&s->mc33810, &s->mc33810_hw, ms);
#endif
#if CE_CHIPS_HAVE_L9779
    if ((s->have & (1u << 2)) != 0)
        ce_l9779_step(&s->l9779, &s->l9779_hw, ms);
#endif
#if CE_CHIPS_HAVE_TLE6240
    if ((s->have & (1u << 3)) != 0)
        ce_tle6240_step(&s->tle6240, &s->tle6240_hw, ms);
#endif
    (void)ms;
    (void)ign_voltage;
    (void)cranking;
}

int ce_chips_write(ce_chips *s, unsigned kind, unsigned inst, unsigned pin, int value)
{
    (void)s;
    (void)inst;
    (void)pin;
    (void)value;
    switch (kind) {
#if CE_CHIPS_HAVE_TLE8888
    case CE_CHIPS_TLE8888:
        return (s->have & (1u << 0)) != 0 ? ce_tle8888_write(&s->tle8888, pin, value) : -1;
#endif
#if CE_CHIPS_N_TLE9104 > 0
    case CE_CHIPS_TLE9104:
        return (inst < CE_CHIPS_N_TLE9104 && (s->have & (1u << (8u + inst))) != 0) ?
               ce_tle9104_write(&s->tle9104[inst], pin, value) : -1;
#endif
#if CE_CHIPS_HAVE_MC33810
    case CE_CHIPS_MC33810:
        return (s->have & (1u << 1)) != 0 ? ce_mc33810_write(&s->mc33810, &s->mc33810_hw, pin, value) : -1;
#endif
#if CE_CHIPS_HAVE_L9779
    case CE_CHIPS_L9779:
        return (s->have & (1u << 2)) != 0 ? ce_l9779_write(&s->l9779, &s->l9779_hw, pin, value) : -1;
#endif
#if CE_CHIPS_HAVE_TLE6240
    case CE_CHIPS_TLE6240:
        return (s->have & (1u << 3)) != 0 ? ce_tle6240_write(&s->tle6240, &s->tle6240_hw, pin, value) : -1;
#endif
    default:
        break;
    }
    return -1;
}

int ce_chips_diag(const ce_chips *s, unsigned kind, unsigned inst, unsigned pin, p_u32 now_us)
{
    (void)s;
    (void)inst;
    (void)pin;
    (void)now_us;
    switch (kind) {
#if CE_CHIPS_HAVE_TLE8888
    case CE_CHIPS_TLE8888:
        if ((s->have & (1u << 0)) != 0)
            return ce_tle8888_get_diag(&s->tle8888, pin, now_us);
        break;
#endif
#if CE_CHIPS_N_TLE9104 > 0
    case CE_CHIPS_TLE9104:
        if (inst < CE_CHIPS_N_TLE9104 && (s->have & (1u << (8u + inst))) != 0)
            return ce_tle9104_get_diag(&s->tle9104[inst], pin);
        break;
#endif
#if CE_CHIPS_HAVE_MC33810
    case CE_CHIPS_MC33810:
        if ((s->have & (1u << 1)) != 0)
            return ce_mc33810_diag(&s->mc33810, pin);
        break;
#endif
#if CE_CHIPS_HAVE_L9779
    case CE_CHIPS_L9779:
        if ((s->have & (1u << 2)) != 0)
            return ce_l9779_diag(&s->l9779, pin);
        break;
#endif
#if CE_CHIPS_HAVE_TLE6240
    case CE_CHIPS_TLE6240:
        if ((s->have & (1u << 3)) != 0)
            return ce_tle6240_diag(&s->tle6240, pin);
        break;
#endif
    default:
        break;
    }
    return CE_PIN_UNKNOWN;
}

void ce_chips_spkdur(ce_chips *s, p_u32 now_us, int level)
{
#if CE_CHIPS_HAVE_MC33810
    if ((s->have & (1u << 1)) != 0)
        ce_mc33810_on_spkdur(&s->mc33810, now_us, level);
#else
    (void)s;
    (void)now_us;
    (void)level;
#endif
}

void ce_chips_wd_isr(ce_chips *s, p_u32 now_us)
{
#if CE_CHIPS_HAVE_L9779
    if ((s->have & (1u << 2)) != 0)
        ce_l9779_wd_isr(&s->l9779, &s->l9779_hw, now_us);
#else
    (void)s;
    (void)now_us;
#endif
}

void ce_chips_reinit(ce_chips *s, unsigned kind)
{
#if CE_CHIPS_HAVE_TLE8888
    if (kind == CE_CHIPS_TLE8888 && (s->have & (1u << 0)) != 0)
        ce_tle8888_req_init(&s->tle8888);
#endif
#if CE_CHIPS_HAVE_MC33810
    if (kind == CE_CHIPS_MC33810 && (s->have & (1u << 1)) != 0)
        ce_mc33810_req_init(&s->mc33810);
#endif
    (void)s;
    (void)kind;
}

/* two bits per chip: the TLE8888, the first TLE9104, the MC33810, the L9779, the TLE6240 (CE_CHIP_*: 0 not added or off,
   1 waiting for init, 2 ready, 3 failed) */
p_u32 ce_chips_state(const ce_chips *s)
{
    p_u32 v = 0;

#if CE_CHIPS_HAVE_TLE8888
    if ((s->have & (1u << 0)) != 0)
        v |= (p_u32)((unsigned)s->tle8888.drv & 3u);
#endif
#if CE_CHIPS_N_TLE9104 > 0
    if ((s->have & (1u << 8)) != 0)
        v |= (p_u32)((unsigned)s->tle9104[0].drv & 3u) << 2;
#endif
#if CE_CHIPS_HAVE_MC33810
    if ((s->have & (1u << 1)) != 0)
        v |= (p_u32)((unsigned)s->mc33810.drv_state & 3u) << 4;
#endif
#if CE_CHIPS_HAVE_L9779
    if ((s->have & (1u << 2)) != 0)
        v |= (p_u32)((unsigned)s->l9779.drv_state & 3u) << 6;
#endif
#if CE_CHIPS_HAVE_TLE6240
    if ((s->have & (1u << 3)) != 0)
        v |= (p_u32)((unsigned)s->tle6240.drv_state & 3u) << 8;
#endif
    (void)s;
    return v;
}
