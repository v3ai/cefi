/* test_fpid.c - rusEFI's float PID (ce_fpid) against the values of rusEFI's
 * unit_tests/tests/test_pid.cpp at 4185dc5, plus the 3-D lookup (ce_tab) and the blend tables (ce_blend, on the tune). */
#include "t.h"
#include "ce_fpid.h"
#include "ce_blend.h"
#include "ce_tab.h"
#include "ce_cfg.h"

static void cfg_set(ce_fpid_cfg *c, float p, float i, float d, float off, float period, float mn, float mx)
{
    c->p = p;
    c->i = i;
    c->d = d;
    c->offset = off;
    c->period_ms = period;
    c->min_v = mn;
    c->max_v = mx;
}

static void common_params(ce_fpid_cfg *c)
{
    cfg_set(c, 0.0f, 50.0f, 0.0f, 0.0f, 1.0f, 10.0f, 40.0f);
}

static void common_test(ce_fpid *pid)
{
    pid->i_term_max = 45.0f;
    FLT_EQ(ce_fpid_out_period(pid, 50.0f, 0.0f), 12.5f);
    FLT_EQ(pid->i_term, 12.5f);
    FLT_EQ(ce_fpid_out_period(pid, 50.0f, 0.0f), 25.0f);
    FLT_EQ(ce_fpid_out_period(pid, 50.0f, 0.0f), 37.5f);
    FLT_EQ(pid->i_term, 37.5f);
    FLT_EQ(ce_fpid_out_period(pid, 50.0f, 0.0f), 40.0f);
    FLT_EQ(pid->i_term, 45.0f);
}

static void scheduled_p(void)
{
    ce_fpid_cfg c;
    ce_fpid pid;
    cfg_set(&c, 99.0f, 2.0f, 0.1f, 5.0f, 0.0f, -100.0f, 100.0f);
    ce_fpid_init(&pid, &c, CE_FPID_PARALLEL);
    /* error 2: P=6, I=0.4, D=2, offset=5 */
    FLT_NEAR(ce_fpid_unclamped_pf(&pid, 12.0f, 10.0f, 0.1f, 3.0f), 13.4f, 0.0001f);
    FLT_EQ(c.p, 99.0f);
    FLT_NEAR(ce_fpid_unclamped_pf(&pid, 12.0f, 10.0f, 0.1f, 4.0f), 13.8f, 0.0001f);
    ce_fpid_reset(&pid);
    FLT_NEAR(ce_fpid_unclamped(&pid, 12.0f, 10.0f, 0.1f), 205.4f, 0.0001f);
}

static void basic(void)
{
    ce_fpid_cfg c;
    ce_fpid pid;
    cfg_set(&c, 50.0f, 0.5f, 0.0f, 0.0f, 1.0f, 10.0f, 90.0f);
    ce_fpid_init(&pid, &c, CE_FPID_PARALLEL);
    FLT_EQ(ce_fpid_out(&pid, 14.0f, 12.0f, 0.1f), 90.0f);
    FLT_EQ(ce_fpid_out(&pid, 14.0f, 16.0f, 0.1f), 10.0f);
    FLT_EQ(ce_fpid_out(&pid, 14.0f, 16.0f, 1.0f), 10.0f);
    c.p = 29.0f; c.i = 0.0f; c.d = 0.0f;            /* updateFactors */
    ce_fpid_reset(&pid);
    FLT_EQ(ce_fpid_out(&pid, 14.0f, 16.0f, 1.0f), 10.0f);
    FLT_EQ(ce_fpid_out(&pid, 14.0f, 16.0f, 1.0f), 10.0f);
    FLT_EQ(ce_fpid_out(&pid, 14.0f, 16.0f, 1.0f), 10.0f);
    cfg_set(&c, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 100.0f);
    ce_fpid_reset(&pid);
    FLT_EQ(ce_fpid_out_period(&pid, 50.0f, 0.0f), 50.0f);
    FLT_EQ(pid.i_term, 0.0f);
    FLT_EQ(ce_fpid_out_period(&pid, 50.0f, 70.0f), 0.0f);
    FLT_EQ(pid.i_term, 0.0f);
    FLT_EQ(ce_fpid_out_period(&pid, 50.0f, 70.0f), 0.0f);
    FLT_EQ(ce_fpid_out_period(&pid, 50.0f, 50.0f), 0.0f);
    FLT_EQ(pid.i_term, 0.0f);
}

static void limits(void)
{
    ce_fpid_cfg c;
    ce_fpid pid;
    common_params(&c);
    ce_fpid_init(&pid, &c, CE_FPID_PARALLEL);
    common_test(&pid);
    ce_fpid_init(&pid, &c, CE_FPID_INDUSTRIAL);       /* industrialPidLimits */
    common_test(&pid);
}

static void conditional(void)
{
    ce_fpid_cfg c;
    ce_fpid legacy, lim;
    int i;
    float sign;

    cfg_set(&c, 1.2f, 1.4f, 0.0f, 0.0f, 0.0f, -15.0f, 15.0f);
    ce_fpid_init(&legacy, &c, CE_FPID_PARALLEL);
    ce_fpid_init(&lim, &c, CE_FPID_PARALLEL);
    lim.cond_integration = 1;
    for (i = 0; i < 100; i++) {
        FLT_EQ(ce_fpid_out(&legacy, 120.0f, 96.0f, 0.05f), 15.0f);
        FLT_EQ(ce_fpid_out(&lim, 120.0f, 96.0f, 0.05f), 15.0f);
    }
    CHECK(legacy.i_term > 150.0f);
    FLT_NEAR(lim.i_term, 0.0f, 0.0001f);
    CHECK(ce_fpid_out(&lim, 120.0f, 125.0f, 0.05f) < 0.0f);
    FLT_EQ(ce_fpid_out(&legacy, 120.0f, 125.0f, 0.05f), 15.0f);
    ce_fpid_reset(&lim);
    for (i = 0; i < 100; i++)
        FLT_EQ(ce_fpid_out(&lim, 96.0f, 120.0f, 0.05f), -15.0f);
    FLT_NEAR(lim.i_term, 0.0f, 0.0001f);
    CHECK(ce_fpid_out(&lim, 120.0f, 115.0f, 0.05f) > 0.0f);

    /* pidConditionalIntegrationTracksPdOffsetAndPartialStep */
    for (i = 0; i < 2; i++) {
        ce_fpid pid;
        sign = i == 0 ? -1.0f : 1.0f;
        cfg_set(&c, 1.0f, 2.0f, 0.5f, sign, 0.0f, -10.0f, 10.0f);
        ce_fpid_init(&pid, &c, CE_FPID_PARALLEL);
        pid.cond_integration = 1;
        FLT_EQ(ce_fpid_out(&pid, sign * 2.0f, 0.0f, 0.5f), sign * 7.0f);
        FLT_EQ(pid.i_term, sign * 2.0f);
        FLT_EQ(ce_fpid_out(&pid, sign * 2.0f, 0.0f, 0.5f), sign * 7.0f);
        FLT_EQ(pid.i_term, sign * 4.0f);
        FLT_EQ(ce_fpid_out(&pid, sign * 3.0f, 0.0f, 0.5f), sign * 10.0f);
        FLT_EQ(pid.i_term, sign * 5.0f);
        FLT_EQ(pid.d_term, sign);
        FLT_EQ(pid.prev_err, sign * 3.0f);
        FLT_EQ(pid.output, sign * 10.0f);
        FLT_EQ(pid.target, sign * 3.0f);
        FLT_EQ(pid.input, 0.0f);
    }

    /* ...UnwindsWhileStillSaturated */
    {
        ce_fpid pid;
        cfg_set(&c, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, -10.0f, 10.0f);
        ce_fpid_init(&pid, &c, CE_FPID_PARALLEL);
        pid.cond_integration = 1;
        pid.i_term = 20.0f;
        FLT_EQ(ce_fpid_out(&pid, 0.0f, 2.0f, 0.5f), 10.0f);
        FLT_EQ(pid.i_term, 19.0f);
        pid.i_term = -20.0f;
        FLT_EQ(ce_fpid_out(&pid, 2.0f, 0.0f, 0.5f), -10.0f);
        FLT_EQ(pid.i_term, -19.0f);
    }
    /* ...ReachesLimitWithIntegralOnly */
    {
        ce_fpid pid;
        cfg_set(&c, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, -10.0f, 10.0f);
        ce_fpid_init(&pid, &c, CE_FPID_PARALLEL);
        pid.cond_integration = 1;
        FLT_EQ(ce_fpid_out(&pid, 12.0f, 0.0f, 1.0f), 10.0f);
        FLT_EQ(pid.i_term, 10.0f);
        FLT_EQ(ce_fpid_out(&pid, 12.0f, 0.0f, 1.0f), 10.0f);
        FLT_EQ(pid.i_term, 10.0f);
        ce_fpid_reset(&pid);
        FLT_EQ(ce_fpid_out(&pid, 0.0f, 12.0f, 1.0f), -10.0f);
        FLT_EQ(pid.i_term, -10.0f);
    }
    /* ...RespectsChangedIntegralBounds */
    {
        ce_fpid pid;
        cfg_set(&c, 2.0f, 1.0f, 0.0f, 0.0f, 0.0f, -10.0f, 10.0f);
        ce_fpid_init(&pid, &c, CE_FPID_PARALLEL);
        pid.cond_integration = 1;
        pid.i_term = -20.0f;
        pid.i_term_min = -2.0f;
        pid.i_term_max = 2.0f;
        FLT_EQ(ce_fpid_out(&pid, 20.0f, 0.0f, 1.0f), 10.0f);
        FLT_EQ(pid.i_term, -2.0f);
        pid.i_term = 20.0f;
        FLT_EQ(ce_fpid_out(&pid, 0.0f, 20.0f, 1.0f), -10.0f);
        FLT_EQ(pid.i_term, 2.0f);
        c.p = 0.0f;
        ce_fpid_reset(&pid);
        FLT_EQ(ce_fpid_out(&pid, 5.0f, 0.0f, 1.0f), 2.0f);
        FLT_EQ(pid.i_term, 2.0f);
    }
}

static void industrial(void)
{
    ce_fpid_cfg c;
    ce_fpid pid, pid0;
    float v;
    int i;

    cfg_set(&c, 1.0f, 1.0f, 1.0f, 0.0f, 1.0f, 0.0f, 100.0f);
    ce_fpid_init(&pid, &c, CE_FPID_INDUSTRIAL);
    ce_fpid_init(&pid0, &c, CE_FPID_PARALLEL);
    pid.deriv_filter_loss = 0.0f;
    pid.antiwindup_freq = 0.0f;
    v = ce_fpid_out_period(&pid, 1.0f, 0.0f);
    FLT_EQ(v, 100.0f);
    for (i = 0; i < 10; i++) {
        float normal = ce_fpid_out_period(&pid0, 1.0f, 0.0f);
        FLT_EQ(normal, v);
        v = ce_fpid_out_period(&pid, 1.0f, 0.0f);
    }
    ce_fpid_reset(&pid);
    pid.deriv_filter_loss = 0.01f;
    FLT_EQ(ce_fpid_out_period(&pid, 1.0f, 0.0f), 67.671669f);
    FLT_EQ(ce_fpid_out_period(&pid, 1.0f, 0.0f), 45.4544487f);
    FLT_EQ(ce_fpid_out_period(&pid, 1.0f, 0.0f), 30.6446342f);
    ce_fpid_reset(&pid);
    pid.deriv_filter_loss = 0.1f;
    FLT_NEAR(ce_fpid_out_period(&pid, 1.0f, 0.0f), 10.5288095f, 1e-4f);
    FLT_NEAR(ce_fpid_out_period(&pid, 1.0f, 0.0f), 10.0802946f, 1e-4f);
    FLT_NEAR(ce_fpid_out_period(&pid, 1.0f, 0.0f), 9.65337563f, 1e-4f);
    ce_fpid_reset(&pid);
    pid.deriv_filter_loss = 0.0f;
    pid.antiwindup_freq = 0.1f;
    FLT_EQ(ce_fpid_out_period(&pid, 1.0f, 0.0f), 100.0f);
    FLT_NEAR(pid.i_term, -0.0455025025f, 1e-4f);
    FLT_NEAR(ce_fpid_out_period(&pid, 1.0f, 0.0f), 0.959497511f, 1e-4f);
}

/* interpolate3d on a 3 x 3 table: rows follow y, columns x */
static void interp3d(void)
{
    static const float t[9] = { 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f, 9.0f };
    static const float rb[3] = { 0.0f, 10.0f, 20.0f };
    static const float cb[3] = { 100.0f, 200.0f, 300.0f };
    /* ce_tab2: (z, scale, column bins, multiplier, columns, row bins, multiplier, rows, x, y) */
#define F3D(y, x) ce_tab2_f32_f32_f32(t, 1.0f, cb, 1.0f, 3, rb, 1.0f, 3, (x), (y))
    FLT_EQ(F3D(0.0f, 100.0f), 1.0f);
    FLT_EQ(F3D(5.0f, 150.0f), 3.0f);       /* the middle of the first cell */
    FLT_EQ(F3D(99.0f, 999.0f), 9.0f);      /* clamped high */
    FLT_EQ(F3D(-5.0f, 0.0f), 1.0f);        /* clamped low */
    FLT_EQ(F3D(10.0f, 200.0f), 5.0f);
#undef F3D
}

/* calculateBlend on the tune's blend instance: a table value scaled by the blend factor of the parameter, which the
   gppwm reader gives (channel 1 is the parameter, 2 the y axis override) */
static float rd_val[3];
static int rd_ok[3];

static p_bool rd(void *ctx, int ch, float *out)
{
    (void)ctx;
    if (ch < 1 || ch > 2 || !rd_ok[ch])
        return P_FALSE;
    *out = rd_val[ch];
    return P_TRUE;
}

static void blend(void)
{
    static ce_cfg c;
    ce_blend_result r;
    int i;

    ce_cfg_defaults(&c);
    for (i = 0; i < CE_BLEND_N * CE_BLEND_N; i++)
        c.ignBlends2_table[i] = 100;                 /* 10.0 (x0.1) */
    for (i = 0; i < CE_BLEND_FACTOR_N; i++) {
        c.ignBlends2_blendBins[i] = (ce_t_S16)(100 * i);        /* x0.1: 0, 10 .. 70 */
        c.ignBlends2_blendValues[i] = (ce_t_U08)(20 * i);       /* x0.5: percent 0, 10 .. 70 */
    }
    rd_ok[1] = 1; rd_val[1] = 40.0f;
    r = ce_blend_calc(&c, CE_BLEND_IGN(1), 3000.0f, 50.0f, rd, 0);   /* disabled: GPPWM_Zero */
    FLT_EQ(r.value, 0.0f);
    c.ignBlends2_blendParameter = CE_GPPWM_TPS;
    r = ce_blend_calc(&c, CE_BLEND_IGN(1), 3000.0f, 50.0f, rd, 0);
    FLT_EQ(r.parameter, 40.0f);
    FLT_EQ(r.bias, 40.0f);
    FLT_EQ(r.value, 4.0f);                           /* 40 % of 10 */
    FLT_EQ(r.y_axis, 50.0f);
    rd_ok[1] = 0;
    r = ce_blend_calc(&c, CE_BLEND_IGN(1), 3000.0f, 50.0f, rd, 0);   /* invalid parameter: zeros */
    FLT_EQ(r.value, 0.0f);
    rd_ok[1] = 1;
    c.ignBlends2_yAxisOverride = CE_GPPWM_MAP;
    rd_ok[2] = 1; rd_val[2] = 7.0f;
    r = ce_blend_calc(&c, CE_BLEND_IGN(1), 3000.0f, 50.0f, rd, 0);
    FLT_EQ(r.y_axis, 7.0f);
    rd_ok[2] = 0;
    r = ce_blend_calc(&c, CE_BLEND_IGN(1), 3000.0f, 50.0f, rd, 0);
    FLT_EQ(r.y_axis, 0.0f);                          /* value_or(0) */
    /* the target AFR blends keep their table at x0.01 */
    c.targetAfrBlends1_blendParameter = CE_GPPWM_TPS;
    for (i = 0; i < CE_BLEND_N * CE_BLEND_N; i++)
        c.targetAfrBlends1_table[i] = 100;           /* 1.0 */
    for (i = 0; i < CE_BLEND_FACTOR_N; i++) {
        c.targetAfrBlends1_blendBins[i] = (ce_t_S16)(100 * i);
        c.targetAfrBlends1_blendValues[i] = (ce_t_U08)(20 * i);
    }
    r = ce_blend_calc(&c, CE_BLEND_AFR(0), 3000.0f, 50.0f, rd, 0);
    FLT_EQ(r.value, 0.4f);
    r = ce_blend_calc(&c, 14, 3000.0f, 50.0f, rd, 0);                /* no such instance */
    FLT_EQ(r.value, 0.0f);
}

/* PidCic: the I term is a moving average of 32 buckets, so it starts slowly */
static void cic(void)
{
    ce_fpid_cfg c;
    ce_fpid pid;
    int i;
    cfg_set(&c, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, -100.0f, 100.0f);
    ce_fpid_init(&pid, &c, CE_FPID_CIC);
    for (i = 0; i < 64; i++)
        tf_mix(ce_fpid_out(&pid, 10.0f, 0.0f, 1.0f));
    CHECK(pid.i_term > 0.0f);
    ce_fpid_reset(&pid);
    FLT_EQ(pid.i_term, 0.0f);
    CHECK(ce_fpid_same(&pid, &c));
    c.p = 1.0f;
    CHECK(ce_fpid_same(&pid, &c));                   /* same cfg object: always the same */
}

/* the CIC counter is unsigned: it wraps without undefined behaviour and the bucket position
   (count >> 5) % 32 continues across the wrap; a PidIndustrial with p == 0 does not divide by 0 */
static void wrap_and_zero_p(void)
{
    ce_fpid_cfg c;
    ce_fpid pid;
    int i;
    cfg_set(&c, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, -100.0f, 100.0f);
    ce_fpid_init(&pid, &c, CE_FPID_CIC);
    pid.cic_count = 0xFFFFFFF0u;
    pid.reset_counter = 0xFFFFFFFFu;
    for (i = 0; i < 70; i++)
        tf_mix(ce_fpid_out(&pid, 10.0f, 0.0f, 1.0f));
    CHECK(pid.cic_count == 70u - 16u);
    CHECK(pid.i_term > 0.0f && pid.i_term <= 320.0f);
    ce_fpid_reset(&pid);
    CHECK(pid.reset_counter == 0u);

    cfg_set(&c, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, -1000.0f, 1000.0f);
    ce_fpid_init(&pid, &c, CE_FPID_INDUSTRIAL);
    pid.deriv_filter_loss = 2.0f;
    FLT_NEAR(ce_fpid_out(&pid, 10.0f, 0.0f, 0.1f), 100.0f, 0.001f);
}

void test_fpid(void)
{
    scheduled_p();
    basic();
    limits();
    conditional();
    industrial();
    interp3d();
    blend();
    cic();
    wrap_and_zero_p();
}
