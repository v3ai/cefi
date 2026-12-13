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
 *   firmware/controllers/algo/defaults/default_fuel.cpp     setBosch02880155868: the deadtime table defaults (ce_p2_fuel2.c)
 *   firmware/controllers/algo/engine_configuration_defaults.h  INJECTOR_BATT_LAG_CURR
 *
 * Deviations from rusEFI are marked "cefi:". The CAN module protocol is rusEFI's Lua
 * script run as C: same ids, same byte layout, same 10 Hz rotation of five frames. The settings are the tune's own fields, read
 * in place (ce_tab: the stored counts and rusEFI's scale factors; the deadtime table's pressure axis is a U32). */
#include "ce_gdi.h"
#include "ce_hpfp.h"
#include "ce_fmath.h"
#include "ce_tab.h"
#include "ce_limp.h"
#include "ce_cfg2.h"

#define STD_ATMOSPHERE 101.32500411216164f      /* map.h */

void ce_gdi_pt2001_cfg(const ce_cfg *c, ce_pt2001_cfg *out)
{
    out->boost_voltage = (float)c->mc33_hvolt;
    /* cefi: mA to A; rusEFI hands the milliamps to a function written for amps */
    out->boost_current = (float)c->mc33_i_boost / 1000.0f;
    out->peak_current = (float)c->mc33_i_peak / 1000.0f;
    out->hold_current = (float)c->mc33_i_hold / 1000.0f;
    out->pump_peak_current = CE_F_mc33_hpfp_i_peak(c);
    out->pump_hold_current = CE_F_mc33_hpfp_i_hold(c);
    out->t_peak_off = (p_u16)c->mc33_t_peak_off;
    out->t_peak_tot = (p_u16)c->mc33_t_peak_tot;
    out->t_bypass = (p_u16)c->mc33_t_bypass;
    out->t_hold_off = (p_u16)c->mc33_t_hold_off;
    out->t_hold_tot = (p_u16)c->mc33_t_hold_tot;
    out->t_boost_min = (p_u16)c->mc33_t_min_boost;
    out->t_boost_max = (p_u16)c->mc33_t_max_boost;
    out->pump_t_hold_off = (p_u16)c->mc33_hpfp_i_hold_off;
    out->pump_t_hold_tot = (p_u16)c->mc33_hpfp_max_hold;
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

p_bool ce_gdi_comms_ok(const ce_gdi_comms *g, p_u32 now_ms, p_bool is_gdi, const ce_cfg *c)
{
    if (is_gdi && CE_B(c, externalRusEfiGdiModule)) {
        /* getElapsedSeconds() > 1 */
        /* cefi: the seen flag stands in for rusEFI's Timer InitialState (and does not wrap) */
        if (!g->seen || (p_u32)(now_ms - g->last_ms) > 1000U)
            return P_FALSE;
    }
    return P_TRUE;
}

p_bool ce_gdi_limits_ok(p_bool is_gdi, float injection_ms, const ce_cfg *c)
{
    /* isGDIDriverInjectorTimeTooLong = injectionDuration > mc33_t_hold_tot */
    if (is_gdi && injection_ms > (float)c->mc33_t_hold_tot)
        return P_FALSE;
    return P_TRUE;
}

int ce_gdi_cut_reason(const ce_gdi_comms *g, p_u32 now_ms, p_bool is_gdi, const ce_cfg *c, float injection_ms)
{
    if (!ce_gdi_comms_ok(g, now_ms, is_gdi, c))
        return CE_CLR_GDI_COMMS;
    if (!ce_gdi_limits_ok(is_gdi, injection_ms, c))
        return CE_CLR_GDI_LIMITS;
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

void ce_gdi_tx_tick(ce_gdi_tx *t, const ce_cfg *c, p_u32 *id, unsigned char data[7])
{
    int kind, i;
    float fp = CE_GDI4_FIXED_POINT;

    /* cefi: the script's counter grows forever; only its rotation matters, and it must not
       overflow an int */
    t->counter = (t->counter + 1) % CE_GDI4_TX_KINDS;
    kind = t->counter;
    switch (kind) {
    case 0:
        set_two(t->buf, 1, (float)c->mc33_hvolt);
        set_two(t->buf, 3, ((float)c->mc33_i_boost / 1000.0f) * fp);
        set_two(t->buf, 5, (float)c->mc33_t_min_boost);
        break;
    case 1:
        set_two(t->buf, 1, (float)c->mc33_t_max_boost);
        set_two(t->buf, 3, ((float)c->mc33_i_peak / 1000.0f) * fp);
        set_two(t->buf, 5, (float)c->mc33_t_peak_tot);
        break;
    case 2:
        set_two(t->buf, 1, (float)c->mc33_t_peak_off);
        set_two(t->buf, 3, (float)c->mc33_t_bypass);
        set_two(t->buf, 5, ((float)c->mc33_i_hold / 1000.0f) * fp);
        break;
    case 3:
        set_two(t->buf, 1, (float)c->mc33_t_hold_off);
        set_two(t->buf, 3, (float)c->mc33_t_hold_tot);
        set_two(t->buf, 5, CE_F_mc33_hpfp_i_peak(c) * fp);
        break;
    default:
        set_two(t->buf, 1, CE_F_mc33_hpfp_i_hold(c) * fp);
        set_two(t->buf, 3, (float)CE_GDI4_BASE_ADDRESS);    /* outputCanID */
        break;
    }
    *id = CE_GDI4_CHANGE_ADDRESS + (p_u32)kind;
    for (i = 0; i < 7; i++)
        data[i] = t->buf[i];
}

/* ---- injector flow against fuel pressure */

float ce_gdi_mass_comp(const ce_cfg *c, p_bool fp_ok, float fp_kpa, float mass_g)
{
    if (!fp_ok)
        return 1.0f;
    /* "todo: KPA vs BAR mess": the tables are in bar and mg; hpfpFuelMassCompensation [bar][mg], x0.01 */
    return ce_tab2_u16_u16_u16(c->hpfpFuelMassCompensation, CE_S_hpfpFuelMassCompensation,
                               c->hpfpFuelMassCompensationFuelMass, CE_BM_hpfpFuelMassCompensationFuelMass, CE_GDI_MC_SIZE,
                               c->hpfpFuelMassCompensationFuelPressure, CE_BM_hpfpFuelMassCompensationFuelPressure,
                               CE_GDI_MC_SIZE, mass_g * 1000.0f, 0.01f * fp_kpa);
}

p_bool ce_gdi_flow_validate(const ce_cfg *c)
{
    int i;

    for (i = 1; i < CE_GDI_MC_SIZE; i++)
        if (!(c->hpfpFuelMassCompensationFuelMass[i] > c->hpfpFuelMassCompensationFuelMass[i - 1]) ||
            !(c->hpfpFuelMassCompensationFuelPressure[i] > c->hpfpFuelMassCompensationFuelPressure[i - 1]))
            return P_FALSE;
    return P_TRUE;
}

float ce_gdi_flow_lin_ms(const ce_cfg *c, p_bool fp_ok, float fp_kpa, float mass_g)
{
    float kpa = fp_ok ? fp_kpa : c->fuelReferencePressure;

    /* rusEFI: no mass, no injection (the table is not looked at); NaN too */
    if (!(mass_g > 0.0f))
        return 0.0f;
    /* injectorFlowLinearization [bar][mg], x0.01 ms */
    return ce_tab2_u16_u16_u16(c->injectorFlowLinearization, CE_S_injectorFlowLinearization,
                               c->injectorFlowLinearizationFuelMassBins, CE_BM_injectorFlowLinearizationFuelMassBins,
                               CE_GDI_LIN_SIZE, c->injectorFlowLinearizationPressureBins,
                               CE_BM_injectorFlowLinearizationPressureBins, CE_GDI_LIN_SIZE, mass_g * 1000.0f, 0.01f * kpa);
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

void ce_gdi_lag_update(ce_gdi_lag *l, const ce_cfg *c, p_bool diff_ok, float diff_kpa, p_bool map_ok, float map_kpa)
{
    l->ref_kpa = ce_gdi_lag_ref(diff_ok, diff_kpa, c->fuelReferencePressure, CE_B(c, useAbsolutePressureForLagTime),
                                map_ok, map_kpa);
    l->updated = 1;
}

float ce_gdi_deadtime_ms(const ce_cfg *c, const ce_gdi_lag *l, p_bool map_ok, float map_kpa, p_bool vbatt_ok, float vbatt)
{
    float p = l->ref_kpa;

    if (!l->updated)
        p = ce_gdi_lag_ref(P_FALSE, 0.0f, c->fuelReferencePressure, CE_B(c, useAbsolutePressureForLagTime), map_ok, map_kpa);
    /* battLagCorrTable [pressure][vbatt], x0.01 ms; the pressure axis is U32 x0.1 kPa, the battery axis S16 x0.01 V */
    return ce_tab2_s16_s16_u32(c->injector_battLagCorrTable, CE_S_injector_battLagCorrTable, c->injector_battLagCorrBattBins,
                               CE_BM_injector_battLagCorrBattBins, CE_GDI_LAG_BATT, c->injector_battLagCorrPressBins,
                               CE_BM_injector_battLagCorrPressBins, CE_GDI_LAG_PRESS,
                               vbatt_ok ? vbatt : CE_GDI_VBAT_FALLBACK, p);
}

/* ---- the high pressure sensor sources besides the analog one */

void ce_gdi_hp_can_init(ce_sens *s)
{
    ce_sens_init_stored(s, CE_ST_FuelPressureHigh, 1000000u);       /* sensor : setTimeout(1000) */
}

void ce_gdi_hp_can_post(ce_sens *s, float kpa, p_u32 now_us)
{
    ce_sens_set_valid(s, kpa, now_us);
}

void ce_gdi_hp_sent_conv(ce_cv_lin *c)
{
    /* Sig0 shows about 197..198 at 1 atm (open air) and 282 at 1000 kPa (10 bar), Sig1 about 202..203 and 283: two points,
       limited to 0 .. 1000 bar ("What is limit of this sensor?"), the average of the two signals is the input */
    ce_cv_lin_init(c, 1.0f);
    ce_cv_lin_cfg(c, 200.0f, 100.0f, 283.0f, 1000.0f, 0.0f, 100000.0f);
}

void ce_gdi_gm_read(const unsigned char nibbles[7], int *stat, int *sig0, int *sig1)
{
    /* Sig0 occupies the first 3 nibbles in MSB..LSB order, Sig1 the next 3 in LSB..MSB */
    *sig0 = ((int)nibbles[1] << 8) | ((int)nibbles[2] << 4) | (int)nibbles[3];
    *sig1 = (int)nibbles[4] | ((int)nibbles[5] << 4) | ((int)nibbles[6] << 8);
    *stat = (int)nibbles[0];
}

long ce_gdi_gm_pressure(long sig0, long sig1)
{
    /* Signals are close but not identical. Sig0 about 197..198 at 1 atm and 282 at 1000 kPa (9.86 atm); Sig1 about 202..203 and
       283: 84..85 and 80..81 units for 8.86 atm. Measurements are not ideal, so rusEFI ASSUMES 10 units per atm. In 0.001 atm.
       The sum is always even-multiplied by 100, so the division is exact. */
    return ((sig0 - 198L + 10L + sig1 - 202L + 10L) * 100L / 2L);
}
