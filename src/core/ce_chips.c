/* ce_chips.c - the board's smart driver chips as one set. See ce_chips.h. */
#include "ce_chips.h"
#include "ce_cfg.h"

/* a blocking frame (TLE8888, TLE9104): start it and wait for it. A platform whose frame is polled finishes it inside xfer
   and done answers at once; the wait is bounded, the answer 0xFFFF (what a chip that does not answer reads) after it */
#define BLOCK_TRIES 200000

static p_u16 blocking_frame(const ce_chips_bind *b, p_u16 tx)
{
    const ce_chips_io *io = b->s->io;
    p_u16 rx = 0xFFFFu;
    int i;

    for (i = 0; i < BLOCK_TRIES; i++)
        if (io->xfer(io->ctx, b->kind, b->inst, tx) == 0)
            break;
    if (i == BLOCK_TRIES)
        return 0xFFFFu;
    for (i = 0; i < BLOCK_TRIES; i++)
        if (io->done(io->ctx, b->kind, b->inst, &rx))
            return rx;
    return 0xFFFFu;
}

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

/* ---- TLE8888 ------------------------------------------------------------------------------------------------------ */

static p_u16 t88_spi(void *ctx, p_u16 tx)
{
    return blocking_frame((const ce_chips_bind *)ctx, tx);
}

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

    if (n >= CE_CHIPS_TLE9104_MAX || (s->have & (1u << (8u + n))) != 0)
        return -1;
    cfg = &s->tle9104_cfg[n];
    ce_tle9104_defaults(cfg);
    for (i = 0; i < CE_TLE9104_OUT_COUNT; i++)
        cfg->direct_used[i] = (p_u8)((w->io >> i) & 1u);
    /* the pins a board shares between its TLE9104s (rusEFI's board code drives them) belong to the first chip that
       lists them: a second chip's reset pulse would reset the first one after it is configured */
    cfg->en_used = (p_u8)(w->en && !s->en_owner);
    cfg->resn_used = (p_u8)(w->rst && !s->rst_owner);
    if (cfg->en_used)
        s->en_owner = 1;
    if (cfg->resn_used)
        s->rst_owner = 1;
    cfg->burst = w->burst;
    s->tle9104_b[n].s = s;
    s->tle9104_b[n].kind = CE_CHIPS_TLE9104;
    s->tle9104_b[n].inst = (p_u8)n;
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

    if (s == 0 || w == 0 || s->tune == 0 || s->io == 0 || s->io->xfer == 0 || s->io->done == 0 || s->io->pin == 0)
        return -1;
    switch (w->kind) {
    case CE_CHIPS_TLE8888:
        if ((s->have & (1u << 0)) != 0)
            return -1;
        r = add_tle8888(s, w, now_us);
        if (r == 0)
            s->have |= 1u << 0;
        return r;
    case CE_CHIPS_TLE9104:
        return add_tle9104(s, w, now_us);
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
            r = ce_mc33810_start(&s->mc33810, &s->mc33810_hw, now_us / 1000u);
            if (r == 0)
                s->have |= 1u << 1;
            return r;
        }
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
            r = ce_l9779_start(&s->l9779, &s->l9779_hw, now_us / 1000u);
            if (r == 0)
                s->have |= 1u << 2;
            return r;
        }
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
    default:
        break;
    }
    return -1;
}

void ce_chips_step(ce_chips *s, p_u32 now_us, int ign_voltage, int cranking)
{
    p_u32 ms = now_us / 1000u;
    unsigned i;

    if ((s->have & (1u << 0)) != 0) {
        ce_tle8888_cranking_hack(&s->tle8888, now_us, cranking);
        ce_tle8888_step(&s->tle8888, now_us);
    }
    for (i = 0; i < CE_CHIPS_TLE9104_MAX; i++)
        if ((s->have & (1u << (8u + i))) != 0)
            ce_tle9104_step(&s->tle9104[i], now_us, ign_voltage);
    if ((s->have & (1u << 1)) != 0)
        ce_mc33810_step(&s->mc33810, &s->mc33810_hw, ms);
    if ((s->have & (1u << 2)) != 0)
        ce_l9779_step(&s->l9779, &s->l9779_hw, ms);
    if ((s->have & (1u << 3)) != 0)
        ce_tle6240_step(&s->tle6240, &s->tle6240_hw, ms);
}

int ce_chips_write(ce_chips *s, unsigned kind, unsigned inst, unsigned pin, int value)
{
    switch (kind) {
    case CE_CHIPS_TLE8888:
        return (s->have & (1u << 0)) != 0 ? ce_tle8888_write(&s->tle8888, pin, value) : -1;
    case CE_CHIPS_TLE9104:
        return (inst < CE_CHIPS_TLE9104_MAX && (s->have & (1u << (8u + inst))) != 0) ?
               ce_tle9104_write(&s->tle9104[inst], pin, value) : -1;
    case CE_CHIPS_MC33810:
        return (s->have & (1u << 1)) != 0 ? ce_mc33810_write(&s->mc33810, &s->mc33810_hw, pin, value) : -1;
    case CE_CHIPS_L9779:
        return (s->have & (1u << 2)) != 0 ? ce_l9779_write(&s->l9779, &s->l9779_hw, pin, value) : -1;
    case CE_CHIPS_TLE6240:
        return (s->have & (1u << 3)) != 0 ? ce_tle6240_write(&s->tle6240, &s->tle6240_hw, pin, value) : -1;
    default:
        break;
    }
    return -1;
}

int ce_chips_diag(const ce_chips *s, unsigned kind, unsigned inst, unsigned pin, p_u32 now_us)
{
    switch (kind) {
    case CE_CHIPS_TLE8888:
        if ((s->have & (1u << 0)) != 0)
            return ce_tle8888_get_diag(&s->tle8888, pin, now_us);
        break;
    case CE_CHIPS_TLE9104:
        if (inst < CE_CHIPS_TLE9104_MAX && (s->have & (1u << (8u + inst))) != 0)
            return ce_tle9104_get_diag(&s->tle9104[inst], pin);
        break;
    case CE_CHIPS_MC33810:
        if ((s->have & (1u << 1)) != 0)
            return ce_mc33810_diag(&s->mc33810, pin);
        break;
    case CE_CHIPS_L9779:
        if ((s->have & (1u << 2)) != 0)
            return ce_l9779_diag(&s->l9779, pin);
        break;
    case CE_CHIPS_TLE6240:
        if ((s->have & (1u << 3)) != 0)
            return ce_tle6240_diag(&s->tle6240, pin);
        break;
    default:
        break;
    }
    return CE_PIN_UNKNOWN;
}

void ce_chips_spkdur(ce_chips *s, p_u32 now_us, int level)
{
    if ((s->have & (1u << 1)) != 0)
        ce_mc33810_on_spkdur(&s->mc33810, now_us, level);
}

void ce_chips_wd_isr(ce_chips *s, p_u32 now_us)
{
    if ((s->have & (1u << 2)) != 0)
        ce_l9779_wd_isr(&s->l9779, &s->l9779_hw, now_us);
}

void ce_chips_reinit(ce_chips *s, unsigned kind)
{
    if (kind == CE_CHIPS_TLE8888 && (s->have & (1u << 0)) != 0)
        ce_tle8888_req_init(&s->tle8888);
    if (kind == CE_CHIPS_MC33810 && (s->have & (1u << 1)) != 0)
        ce_mc33810_req_init(&s->mc33810);
}

/* two bits per chip: the TLE8888, the first TLE9104, the MC33810, the L9779, the TLE6240 (CE_CHIP_*: 0 not added or off,
   1 waiting for init, 2 ready, 3 failed) */
p_u32 ce_chips_state(const ce_chips *s)
{
    p_u32 v = 0;
    unsigned t88 = s->tle8888.drv;
    unsigned t94 = s->tle9104[0].drv;

    if ((s->have & (1u << 0)) != 0)
        v |= (p_u32)(t88 & 3u);
    if ((s->have & (1u << 8)) != 0)
        v |= (p_u32)(t94 & 3u) << 2;
    if ((s->have & (1u << 1)) != 0)
        v |= (p_u32)((unsigned)s->mc33810.drv_state & 3u) << 4;
    if ((s->have & (1u << 2)) != 0)
        v |= (p_u32)((unsigned)s->l9779.drv_state & 3u) << 6;
    if ((s->have & (1u << 3)) != 0)
        v |= (p_u32)((unsigned)s->tle6240.drv_state & 3u) << 8;
    return v;
}
