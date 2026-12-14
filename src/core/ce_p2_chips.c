/* ce_p2_chips.c - tune page 2, area "chips": defaults, checks, output channels.
 * Defaults are rusEFI's: tle8888mode Auto, useTLE8888_cranking_hack on (default_cranking.cpp), the MC33810 of
 * mc33810defaults() (default_base_engine.cpp: 8 ms dwell timer, 5.5 A nominal, 14 A maximum), no pins and no SPI device
 * (a board sets them). (C) rusEFI contributors, GPL v3. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_fmath.h"
#include "ce_chips.h"
#include "ce_extdev.h"

void ce_p2_chips_defaults(ce_cfg *c)
{
    c->tle8888mode = CE_TLE8888_MODE_AUTO;
    ce_cfg_bit_set(c, CE_BI_useTLE8888_cranking_hack, 1);
    ce_cfg_bit_set(c, CE_BI_verboseTLE8888, 0);
    ce_cfg_bit_set(c, CE_BI_useTLE8888_stepper, 0);
    c->mc33810maxDwellTimer = CE_MC33810_DWELL_8MS;
    c->mc33810Nomi = 22;                /* 5.5 A in 0.25 A steps */
    c->mc33810Maxi = 14;
}

const char *ce_p2_chips_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

static void p16(unsigned char *b, int off, p_u32 v)
{
    if (v > 0xFFFFu)
        v = 0xFFFFu;
    b[off] = (unsigned char)(v & 0xFFu);
    b[off + 1] = (unsigned char)((v >> 8) & 0xFFu);
}

#if CE_CHIPS_HAVE_MC33810
static void pf(unsigned char *b, int off, float v)
{
    p_u32 u = ce_f32_to_bits(ce_fisnan(v) ? 0.0f : v);

    b[off] = (unsigned char)(u & 0xFFu);
    b[off + 1] = (unsigned char)((u >> 8) & 0xFFu);
    b[off + 2] = (unsigned char)((u >> 16) & 0xFFu);
    b[off + 3] = (unsigned char)((u >> 24) & 0xFFu);
}
#endif

/* the external devices' (ce_extdev.h) counters and states */
static void ext_och(const ce_extdev *x, unsigned char *b)
{
    p_u32 v = 0;
    int i;

    if (x == 0)
        return;
    p16(b, 774, (p_u32)x->pca9685.errors);
    if (x->mc33972.added) {
        p16(b, 776, x->mc33972.i_state & 0xFFFFu);
        p16(b, 778, (x->mc33972.i_state >> 16) & 0xFFFFu);
    }
    b[780] = (unsigned char)((unsigned)x->step.cur_pos & 0xFFu);
    b[781] = (unsigned char)(((unsigned)x->step.cur_pos >> 8) & 0xFFu);
    b[782] = (unsigned char)((unsigned long)x->kline.total_bytes & 0xFFu);          /* wraps */
    b[783] = (unsigned char)(((unsigned long)x->kline.total_bytes >> 8) & 0xFFu);
    for (i = 0; i < CE_EGT_CHANNELS; i++)
        v |= (p_u32)(x->egt_state[i] & 15u) << (4 * i);
    p16(b, 784, v & 0xFFFFu);
    p16(b, 786, v >> 16);
    p16(b, 788, (p_u32)x->repo.err.count + (p_u32)x->hub.err.count);
}

void ce_p2_chips_och(const ce_engine *e, unsigned char *b)
{
    const ce_chips *s = e->chips;
    p_u32 sum;
    unsigned i;

    ext_och(e->xd, b);
    if (s == 0)
        return;
#if CE_CHIPS_HAVE_MC33810
    if ((s->have & (1u << 1)) != 0) {
        /* engine_state.txt int8_t, the MC33810's counters truncated to 8 bits as rusEFI's thread assigns them */
        b[736] = (unsigned char)(s->mc33810.init_cnt & 0xFFu);
        b[737] = (unsigned char)(s->mc33810.alive_cnt & 0xFFu);
        p16(b, 738, s->mc33810.spi_error_cnt);
        for (i = 0; i < CE_MC33810_IGN_OUTPUTS; i++)
            pf(b, 740 + (int)(4u * i), s->mc33810.spark_duration[i]);
        p16(b, 766, s->mc33810.rst_cnt + s->mc33810.cor_cnt + s->mc33810.sor_cnt + s->mc33810.ov_cnt +
                    s->mc33810.lv_cnt);
    }
#endif
    p16(b, 756, ce_chips_state(s));
#if CE_CHIPS_HAVE_TLE8888
    if ((s->have & (1u << 0)) != 0) {
        p16(b, 758, (p_u32)s->tle8888.por_cnt + (p_u32)s->tle8888.wdr_cnt);
        p16(b, 760, (p_u32)s->tle8888.tot_err_cnt);
    }
#endif
#if CE_CHIPS_N_TLE9104 > 0
    sum = 0;
    for (i = 0; i < CE_CHIPS_N_TLE9104; i++)
        if ((s->have & (1u << (8u + i))) != 0)
            sum += (p_u32)s->tle9104[i].por_cnt + (p_u32)s->tle9104[i].wdr_cnt;
    p16(b, 762, sum);
    sum = 0;
    for (i = 0; i < CE_CHIPS_N_TLE9104; i++)
        if ((s->have & (1u << (8u + i))) != 0)
            sum += (p_u32)s->tle9104[i].fault_cnt + (p_u32)s->tle9104[i].fault_comm_cnt +
                   (p_u32)s->tle9104[i].spi_parity_err_cnt;
    p16(b, 764, sum);
#endif
#if CE_CHIPS_HAVE_L9779
    if ((s->have & (1u << 2)) != 0) {
        p16(b, 768, s->l9779.spi_err_parity + s->l9779.spi_err_frame + s->l9779.spi_err);
        p16(b, 770, s->l9779.wd_fail_cnt);
    }
#endif
#if CE_CHIPS_HAVE_TLE6240
    if ((s->have & (1u << 3)) != 0)
        p16(b, 772, s->tle6240.update_cnt);
#endif
    (void)sum;
    (void)i;
}
