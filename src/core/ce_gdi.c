/* ce_gdi.c - the GDI specifics around the pump and the driver chip (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/limp_manager.cpp, limp_manager.h   GdiComms, GdiLimits (the
 *                                                           ClearReason codes 18, 21)
 *   firmware/controllers/can/can_rx.cpp                     the module's alive frame
 *   firmware/libfirmware/can/can_common.h                   GDI4_* constants
 *   firmware/controllers/lua/examples/gdi4-communication.lua  the frames to and from
 *                                                           the external GDI module
 *   firmware/controllers/lua/examples/gdi8-pressure-input.lua the rail pressure frame
 *   firmware/controllers/algo/fuel/injector_model.cpp       HPFP manual compensation,
 *                                                           flow linearization, pressure
 *                                                           ratio, differential pressure
 *   firmware/init/sensor/init_fluid_pressure.cpp            injectorPressure proxy
 *   firmware/controllers/algo/defaults/default_base_engine.cpp  setGdiDefaults
 *   firmware/config/engines/custom_engine.cpp               setBoschHDEV_5_injectors
 *
 * Deviations from rusEFI are marked "cefi:". The CAN module protocol is rusEFI's Lua
 * script run as C: same ids, same byte layout, same 10 Hz rotation of five frames. */
#include "ce_gdi.h"
#include "ce_hpfp.h"
#include "ce_fmath.h"

#define STD_ATMOSPHERE 101.32500411216164f      /* map.h */

void ce_gdi_defaults(ce_gdi_cfg *c)
{
    c->external_module = 0;                     /* a Hellen 8ch sets it; off otherwise */
    c->hvolt = 65;
    c->i_boost = 13000;
    c->i_peak = 9400;
    c->i_hold = 3700;
    c->t_min_boost = 100;
    c->t_max_boost = 400;
    c->t_peak_off = 10;
    c->t_peak_tot = 700;
    c->t_bypass = 10;
    c->t_hold_off = 60;
    c->t_hold_tot = 10000;
    c->hpfp_i_peak = 5.0f;                      /* A not mA like above */
    c->hpfp_i_hold = 3.0f;
    c->hpfp_i_hold_off = 10;                    /* us */
    c->hpfp_max_hold = 10;                      /* this value in ms not us */
}

void ce_gdi_pt2001_cfg(const ce_gdi_cfg *c, ce_pt2001_cfg *out)
{
    out->boost_voltage = (float)c->hvolt;
    /* cefi: mA to A; rusEFI hands the milliamps to a function written for amps */
    out->boost_current = (float)c->i_boost / 1000.0f;
    out->peak_current = (float)c->i_peak / 1000.0f;
    out->hold_current = (float)c->i_hold / 1000.0f;
    out->pump_peak_current = c->hpfp_i_peak;
    out->pump_hold_current = c->hpfp_i_hold;
    out->t_peak_off = (p_u16)c->t_peak_off;
    out->t_peak_tot = (p_u16)c->t_peak_tot;
    out->t_bypass = (p_u16)c->t_bypass;
    out->t_hold_off = (p_u16)c->t_hold_off;
    out->t_hold_tot = (p_u16)c->t_hold_tot;
    out->t_boost_min = (p_u16)c->t_min_boost;
    out->t_boost_max = (p_u16)c->t_max_boost;
    out->pump_t_hold_off = (p_u16)c->hpfp_i_hold_off;
    out->pump_t_hold_tot = (p_u16)c->hpfp_max_hold;
    out->error_on_unexpected_flag = 0;          /* mc33816.cpp errorOnUnexpectedFlag() */
}

/* ---- comms and limits */

void ce_gdi_comms_init(ce_gdi_comms *g)
{
    g->last_ms = 0;
    g->seen = 0;                                /* rusEFI's Timer starts expired: cut until the first frame */
}

void ce_gdi_comms_rx(ce_gdi_comms *g, p_u32 now_ms, p_u32 id, int extended,
                     const unsigned char *data)
{
    /* rusEFI tests CAN_EID(frame) without the extended flag; a standard id cannot be
       0xBB20 (11 bits), so the flag is only a guard */
    if (extended && id == CE_GDI4_BASE_ADDRESS && data[7] == CE_GDI4_MAGIC) {
        g->last_ms = now_ms;
        g->seen = 1;
    }
}

p_bool ce_gdi_comms_ok(const ce_gdi_comms *g, p_u32 now_ms, p_bool is_gdi, int external_module)
{
    if (is_gdi && external_module) {
        /* getElapsedSeconds() > 1 */
        /* cefi: the seen flag stands in for rusEFI's Timer InitialState (and does not wrap) */
        if (!g->seen || (p_u32)(now_ms - g->last_ms) > 1000U)
            return P_FALSE;
    }
    return P_TRUE;
}

p_bool ce_gdi_limits_ok(p_bool is_gdi, float injection_ms, int t_hold_tot)
{
    /* isGDIDriverInjectorTimeTooLong = injectionDuration > mc33_t_hold_tot */
    if (is_gdi && injection_ms > (float)t_hold_tot)
        return P_FALSE;
    return P_TRUE;
}

int ce_gdi_cut_reason(const ce_gdi_comms *g, p_u32 now_ms, p_bool is_gdi, const ce_gdi_cfg *c,
                      float injection_ms)
{
    if (!ce_gdi_comms_ok(g, now_ms, is_gdi, c->external_module))
        return CE_CLEAR_GDI_COMMS;
    if (!ce_gdi_limits_ok(is_gdi, injection_ms, c->t_hold_tot))
        return CE_CLEAR_GDI_LIMITS;
    return 0;
}

/* ---- frames from the module */

static p_u32 le16(const unsigned char *d, int off)
{
    return ((p_u32)d[off + 1] << 8) | (p_u32)d[off];     /* getTwoBytesLSB(data, off, 1) */
}

void ce_gdi_status_init(ce_gdi_status *s)
{
    s->got = 0;
    s->boost_voltage = 0.0f;
    s->boost_current = 0.0f;
    s->t_boost_min = 0;
    s->t_boost_max = 0;
    s->peak_current = 0.0f;
    s->t_peak_duration = 0;
    s->t_peak_off = 0;
    s->t_bypass = 0;
    s->hold_current = 0.0f;
    s->t_hold_off = 0;
    s->t_hold_duration = 0;
    s->pump_peak_current = 0.0f;
    s->pump_hold_current = 0.0f;
    s->fw_year = 0;
    s->fw_month = 0;
    s->fw_day = 0;
}

p_bool ce_gdi_status_rx(ce_gdi_status *s, p_u32 id, int extended, const unsigned char *d)
{
    float fp = CE_GDI4_FIXED_POINT;

    if (!extended || id <= CE_GDI4_BASE_ADDRESS || id > CE_GDI4_BASE_ADDRESS + 5UL)
        return P_FALSE;
    switch ((int)(id - CE_GDI4_BASE_ADDRESS)) {
    case 1:                                     /* onCanConfiguration1 */
        s->boost_voltage = (float)le16(d, 0);
        s->boost_current = (float)le16(d, 2) * (1.0f / fp);
        s->t_boost_min = (int)le16(d, 4);
        s->t_boost_max = (int)le16(d, 6);
        break;
    case 2:                                     /* onCanConfiguration2 */
        s->peak_current = (float)le16(d, 0) * (1.0f / fp);
        s->t_peak_duration = (int)le16(d, 2);
        s->t_peak_off = (int)le16(d, 4);
        s->t_bypass = (int)le16(d, 6);
        break;
    case 3:                                     /* onCanConfiguration3 */
        s->hold_current = (float)le16(d, 0) * (1.0f / fp);
        s->t_hold_off = (int)le16(d, 2);
        s->t_hold_duration = (int)le16(d, 4);
        s->pump_peak_current = (float)le16(d, 6) * (1.0f / fp);
        break;
    case 4:                                     /* onCanConfiguration4 */
        s->pump_hold_current = (float)le16(d, 0) * (1.0f / fp);
        break;
    default:                                    /* onCanVersion */
        s->fw_year = (int)d[0] * 100 + (int)d[1];
        s->fw_month = (int)d[2];
        s->fw_day = (int)d[3];
        break;
    }
    s->got |= 1 << ((int)(id - CE_GDI4_BASE_ADDRESS) - 1);
    return P_TRUE;
}

p_bool ce_gdi_pressure_rx(p_u32 id, int extended, const unsigned char *d, float *kpa)
{
    if (!extended || id != CE_GDI4_PRESSURE_ID)
        return P_FALSE;
    if (d[7] != CE_GDI4_PRESSURE_MAGIC)         /* "invalid data" */
        return P_FALSE;
    *kpa = (float)le16(d, 0) * 10.0f;           /* getTwoBytesLSB(data, 0, 10) */
    return P_TRUE;
}

/* ---- frames to the module */

void ce_gdi_tx_init(ce_gdi_tx *t)
{
    int i;

    t->counter = 0;
    t->buf[0] = CE_GDI4_CAN_SET_TAG;
    for (i = 1; i < 7; i++)
        t->buf[i] = 0;
}

/* setTwoBytesLsb(data, offset, value): bytes offset (low) and offset + 1 (high), 0-based
   here; a value over 1e9 (an NA lookup) is not written, as the script returns early. */
static void set_two(unsigned char *buf, int off, float value)
{
    p_u32 v;

    if (value > 1000000000.0f)
        return;
    v = ce_f2u(value);                          /* math.floor of a non-negative */
    buf[off + 1] = (unsigned char)((v >> 8) & 0xFFU);
    buf[off] = (unsigned char)(v & 0xFFU);
}

void ce_gdi_tx_tick(ce_gdi_tx *t, const ce_gdi_cfg *c, p_u32 *id, unsigned char data[7])
{
    int kind, i;
    float fp = CE_GDI4_FIXED_POINT;

    /* cefi: the script's counter grows forever; only its rotation matters, and it must not
       overflow an int */
    t->counter = (t->counter + 1) % CE_GDI4_TX_KINDS;
    kind = t->counter;
    switch (kind) {
    case 0:
        set_two(t->buf, 1, (float)c->hvolt);
        set_two(t->buf, 3, ((float)c->i_boost / 1000.0f) * fp);
        set_two(t->buf, 5, (float)c->t_min_boost);
        break;
    case 1:
        set_two(t->buf, 1, (float)c->t_max_boost);
        set_two(t->buf, 3, ((float)c->i_peak / 1000.0f) * fp);
        set_two(t->buf, 5, (float)c->t_peak_tot);
        break;
    case 2:
        set_two(t->buf, 1, (float)c->t_peak_off);
        set_two(t->buf, 3, (float)c->t_bypass);
        set_two(t->buf, 5, ((float)c->i_hold / 1000.0f) * fp);
        break;
    case 3:
        set_two(t->buf, 1, (float)c->t_hold_off);
        set_two(t->buf, 3, (float)c->t_hold_tot);
        set_two(t->buf, 5, c->hpfp_i_peak * fp);
        break;
    default:
        set_two(t->buf, 1, c->hpfp_i_hold * fp);
        set_two(t->buf, 3, (float)CE_GDI4_BASE_ADDRESS);    /* outputCanID */
        break;
    }
    *id = CE_GDI4_CHANGE_ADDRESS + (p_u32)kind;
    for (i = 0; i < 7; i++)
        data[i] = t->buf[i];
}

/* ---- injector flow against fuel pressure */

/* setLinearCurve: the line from `from` at 0 to `to` at n - 1, rounded to `prec` */
static void lin_curve(float *a, int n, float from, float to, float prec)
{
    int i;
    float slope = (to - from) / (float)(n - 1);

    for (i = 0; i < n; i++) {
        float v = slope * (float)i + from;

        a[i] = (float)ce_f2i_round(v / prec) * prec;
    }
}

void ce_gdi_flow_defaults(ce_gdi_flow_cfg *c)
{
    int i, j;

    for (i = 0; i < CE_GDI_MC_SIZE; i++)
        for (j = 0; j < CE_GDI_MC_SIZE; j++)
            c->mc[i][j] = 1.0f;                 /* setTable(hpfpFuelMassCompensation, 1) */
    lin_curve(c->mc_mass_mg, CE_GDI_MC_SIZE, 0.0f, 500.0f, 10.0f);
    lin_curve(c->mc_bar, CE_GDI_MC_SIZE, 0.0f, 300.0f, 25.0f);
    c->lin_rows = 2;                            /* FLOW_LINEARIZATION_*_SIZE */
    c->lin_cols = 2;
    for (i = 0; i < CE_GDI_LIN_MAX; i++) {
        c->lin_mass_mg[i] = 0.0f;
        c->lin_bar[i] = 0.0f;
        for (j = 0; j < CE_GDI_LIN_MAX; j++)
            c->lin[i][j] = 0.0f;
    }
    lin_curve(c->lin_mass_mg, c->lin_cols, 0.0f, 500.0f, 10.0f);
    lin_curve(c->lin_bar, c->lin_rows, 0.0f, 300.0f, 25.0f);
}

float ce_gdi_mass_comp(const ce_gdi_flow_cfg *c, p_bool fp_ok, float fp_kpa, float mass_g)
{
    if (!fp_ok)
        return 1.0f;
    /* "todo: KPA vs BAR mess": the tables are in bar and mg */
    return ce_hpfp_interp3(&c->mc[0][0], c->mc_bar, CE_GDI_MC_SIZE, 0.01f * fp_kpa, c->mc_mass_mg,
                           CE_GDI_MC_SIZE, mass_g * 1000.0f);
}

p_bool ce_gdi_flow_validate(const ce_gdi_flow_cfg *c)
{
    return (p_bool)(ce_hpfp_axes_ok(c->mc_mass_mg, CE_GDI_MC_SIZE) &&
                    ce_hpfp_axes_ok(c->mc_bar, CE_GDI_MC_SIZE));
}

float ce_gdi_flow_lin_ms(const ce_gdi_flow_cfg *c, p_bool fp_ok, float fp_kpa, float ref_kpa,
                         float mass_g)
{
    float kpa = fp_ok ? fp_kpa : ref_kpa;

    /* rusEFI: no mass, no injection (the table is not looked at); NaN too */
    if (!(mass_g > 0.0f))
        return 0.0f;
    /* cefi: rusEFI's table is a fixed 2x2; the size here is a config value, so an unusable one
       gives 0 (no linearization) instead of reading outside the arrays */
    if (c->lin_rows < 2 || c->lin_cols < 2 || c->lin_rows > CE_GDI_LIN_MAX ||
        c->lin_cols > CE_GDI_LIN_MAX)
        return 0.0f;
    return ce_hpfp_interp3s(&c->lin[0][0], CE_GDI_LIN_MAX, c->lin_bar, c->lin_rows, 0.01f * kpa,
                            c->lin_mass_mg, c->lin_cols, mass_g * 1000.0f);
}

float ce_gdi_diff_pressure_fixed(float ref_kpa, float baro_kpa, p_bool map_ok, float map_kpa)
{
    /* "fixed" means a fixed pressure above atmosphere */
    return ref_kpa + baro_kpa - (map_ok ? map_kpa : STD_ATMOSPHERE);
}

p_bool ce_gdi_diff_pressure(int mode, p_bool fps_ok, float fps_kpa, p_bool map_ok, float map_kpa,
                            float baro_kpa, float *out)
{
    if (!fps_ok)
        return P_FALSE;
    switch (mode) {
    case CE_FPM_DIFFERENTIAL:
        *out = fps_kpa;                         /* directly delta-P */
        return P_TRUE;
    case CE_FPM_GAUGE:
        if (!map_ok)
            return P_FALSE;
        *out = fps_kpa + baro_kpa - map_kpa;
        return P_TRUE;
    default:                                    /* absolute */
        if (!map_ok)
            return P_FALSE;
        *out = fps_kpa - map_kpa;
        return P_TRUE;
    }
}

float ce_gdi_flow_ratio(p_bool diff_ok, float diff_kpa, float ref_kpa)
{
    /* cefi: written as negated >= / > so a NaN takes the no-correction branch (rusEFI's
       `<` / `<=` let it through and sqrt(NaN) would give a zero flow here) */
    if (!(ref_kpa >= 50.0f))
        return 1.0f;            /* impossibly low reference (rusEFI: criticalError) */
    if (!diff_ok)
        return 1.0f;            /* the sensor failed: the best is no correction */
    if (!(diff_kpa > 0.0f))
        return 1.0f;            /* assume a failed sensor */
    /* cefi: ce_fsqrt for sqrtf (a few ulp from the correctly rounded one) */
    return ce_fsqrt(diff_kpa / ref_kpa);
}

p_bool ce_gdi_injector_pressure(int type, p_bool high_ok, float high_kpa, p_bool low_ok,
                                float low_kpa, float *out)
{
    if (type == 1) {
        if (!high_ok)
            return P_FALSE;
        *out = high_kpa;
        return P_TRUE;
    }
    if (!low_ok)
        return P_FALSE;
    *out = low_kpa;
    return P_TRUE;
}

/* ---- injector deadtime */

void ce_gdi_lag_defaults(ce_gdi_lag_cfg *c)
{
    static const float batt[CE_GDI_LAG_BATT] = { 6.0f, 8.0f, 10.0f, 11.0f, 12.0f, 13.0f, 14.0f, 15.0f };
    static const float lag[CE_GDI_LAG_PRESS][CE_GDI_LAG_BATT] = {
        { 4.240f, 2.483f, 1.739f, 1.501f, 1.308f, 1.149f, 0.964f, 0.913f },
        { 3.084f, 1.641f, 1.149f, 1.194f, 0.992f, 0.759f, 0.637f, 0.603f }
    };
    int i, j;

    c->press_kpa[0] = 206.843f;                 /* default_fuel.cpp pressureBins */
    c->press_kpa[1] = 413.685f;
    for (i = 0; i < CE_GDI_LAG_BATT; i++)
        c->batt_v[i] = batt[i];
    for (i = 0; i < CE_GDI_LAG_PRESS; i++)
        for (j = 0; j < CE_GDI_LAG_BATT; j++)
            c->ms[i][j] = lag[i][j];
    c->abs_for_lag = 0;
}

p_bool ce_gdi_lag_validate(const ce_gdi_lag_cfg *c)
{
    return (p_bool)(ce_hpfp_axes_ok(c->press_kpa, CE_GDI_LAG_PRESS) &&
                    ce_hpfp_axes_ok(c->batt_v, CE_GDI_LAG_BATT));
}

void ce_gdi_lag_init(ce_gdi_lag *l)
{
    l->ref_kpa = 0.0f;                          /* the live-data field starts at zero */
    l->updated = 0;
}

float ce_gdi_lag_ref(p_bool diff_ok, float diff_kpa, float ref_kpa, int abs_for_lag,
                     p_bool map_ok, float map_kpa)
{
    float p = diff_ok ? diff_kpa : ref_kpa;

    if (abs_for_lag)
        p += map_ok ? map_kpa : STD_ATMOSPHERE;
    return p;
}

void ce_gdi_lag_update(ce_gdi_lag *l, p_bool diff_ok, float diff_kpa, float ref_kpa,
                       int abs_for_lag, p_bool map_ok, float map_kpa)
{
    l->ref_kpa = ce_gdi_lag_ref(diff_ok, diff_kpa, ref_kpa, abs_for_lag, map_ok, map_kpa);
    l->updated = 1;
}

float ce_gdi_deadtime_ms(const ce_gdi_lag_cfg *c, const ce_gdi_lag *l, float ref_kpa,
                         p_bool map_ok, float map_kpa, p_bool vbatt_ok, float vbatt)
{
    float p = l->ref_kpa;

    if (!l->updated)
        p = ce_gdi_lag_ref(P_FALSE, 0.0f, ref_kpa, c->abs_for_lag, map_ok, map_kpa);
    return ce_hpfp_interp3(&c->ms[0][0], c->press_kpa, CE_GDI_LAG_PRESS, p, c->batt_v,
                           CE_GDI_LAG_BATT, vbatt_ok ? vbatt : CE_GDI_VBAT_FALLBACK);
}
