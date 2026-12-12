/* ce_sensp.c - sensor presets and sensor setup (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3; the file list is in
 * ce_sensp.h. Deviations from rusEFI are marked "cefi:". */
#include "ce_sensp.h"
#include "ce_fmath.h"
#include "ce_math.h"
#include "ce_fuel.h"

#define STOICH_RATIO 14.7f
#define MAX_TPS_PPS_DISCREPANCY 5.0f
#define POSITION_FULLY_OPEN 100.0f
#define TPS_TS_CONVERSION 200.0f        /* 1 / PACK_MULT_RAW_VOLTAGE (0.005): 1000 counts = 5 V */
#define PACK_MULT_VOLTAGE 1000.0f
#define VSS_FILTER_MIN 3
#define VSS_FILTER_MAX 200

#define MS2US(ms) ((p_u32)(ms) * 1000u)

/* ================================================================ MAP presets */

/* getMapCfg: {v1, map1, v2, map2} */
int ce_map_preset(const ce_map_cfg *cfg, float low_v, float high_v, float v[2], float kpa[2])
{
    float p[4];

    p[0] = p[1] = p[2] = p[3] = 0.0f;
    switch (cfg->type) {
    case CE_MT_DENSO183:
        p[0] = 0.0f; p[1] = -6.64f; p[2] = 5.0f; p[3] = 182.78f;
        break;
    case CE_MT_MPX4100:
        p[0] = 0.306f; p[1] = 20.0f; p[2] = 4.897f; p[3] = 105.0f;
        break;
    case CE_MT_MPX4250:
    case CE_MT_MPX4250A:
        p[0] = 0.204f; p[1] = 20.0f; p[2] = 4.896f; p[3] = 250.0f;
        break;
    case CE_MT_HONDA3BAR:
        p[0] = 0.5f; p[1] = 91.422f; p[2] = 3.0f; p[3] = 0.0f;
        break;
    case CE_MT_DODGE_NEON_2003:
        p[0] = 0.4f; p[1] = 15.34f; p[2] = 4.5f; p[3] = 100.0f;
        break;
    case CE_MT_SUBY_DENSO:
        p[0] = 0.0f; p[1] = 0.0f; p[2] = 5.0f; p[3] = 200.0f;
        break;
    case CE_MT_GM_3_BAR:
        p[0] = 0.631f; p[1] = 40.0f; p[2] = 4.914f; p[3] = 304.0f;
        break;
    case CE_MT_GM_2_BAR:
        p[0] = 0.0f; p[1] = 8.8f; p[2] = 5.0f; p[3] = 208.0f;
        break;
    case CE_MT_GM_1_BAR:
        p[0] = 0.0f; p[1] = 10.0f; p[2] = 5.0f; p[3] = 105.0f;
        break;
    case CE_MT_TOYOTA_89420_02010:
        p[0] = 3.7f - 2.0f; p[1] = 33.32f; p[2] = 3.7f; p[3] = 100.0f;
        break;
    case CE_MT_MAZDA_1_BAR:
        p[0] = 0.0f; p[1] = 2.5f; p[2] = 5.0f; p[3] = 117.0f;
        break;
    case CE_MT_BOSCH_2_5:
        /* kpa = 54.11764705882353 v - 1.6470588235294201 */
        p[0] = 0.4f; p[1] = 20.0f; p[2] = 4.65f; p[3] = 250.0f;
        break;
    case CE_MT_MPXH6400:
        p[0] = 0.2f; p[1] = 20.0f; p[2] = 4.8f; p[3] = 400.0f;
        break;
    case CE_MT_MPXH6300:
        p[0] = 1.0f; p[1] = 60.0f; p[2] = 4.5f; p[3] = 270.0f;
        break;
    case CE_MT_BOSCH_3_BAR:
        /* 0261230566 / 0281002976: 11 kPa at 0.39 V, 310 kPa at 4.65 V */
        p[0] = 0.39f; p[1] = 11.0f; p[2] = 4.65f; p[3] = 310.0f;
        break;
    case CE_MT_CUSTOM:
        /* the voltage range is shared; each sensor has its own pressure range */
        p[0] = low_v; p[1] = cfg->low_kpa; p[2] = high_v; p[3] = cfg->high_kpa;
        break;
    default:
        v[0] = v[1] = kpa[0] = kpa[1] = 0.0f;
        return -1;
    }
    v[0] = p[0];
    kpa[0] = p[1];
    v[1] = p[2];
    kpa[1] = p[3];
    return 0;
}

/* ================================================================ EGO presets */

int ce_ego_preset(ce_afr_cfg *a, int type)
{
    switch (type) {
    case CE_ES_BPSX_D1:            /* BPSX D1 wideband controller, analog */
        a->v1 = 0.0f; a->afr1 = 9.0f; a->v2 = 5.0f; a->afr2 = 19.0f;
        break;
    case CE_ES_INNOVATE_MTX_L:
        a->v1 = 0.0f; a->afr1 = 7.35f; a->v2 = 5.0f; a->afr2 = 22.39f;
        break;
    case CE_ES_14POINT7_FREE:
        a->v1 = 0.0f; a->afr1 = 9.996f; a->v2 = 5.0f; a->afr2 = 19.992f;
        break;
    case CE_ES_PLX:                /* technically 14Point7 and PLX use the same scale */
        a->v1 = 0.0f; a->afr1 = 10.0f; a->v2 = 5.0f; a->afr2 = 20.0f;
        break;
    case CE_ES_AEM:
        a->v1 = 0.5f; a->afr1 = 8.5f; a->v2 = 4.5f; a->afr2 = 18.0f;
        break;
    case CE_ES_CUSTOM:
        break;
    default:
        return -1;
    }
    return 0;
}

/* ================================================================ thermistor presets */

void ce_therm_set_at(ce_therm_cfg *c, float t_lo, float r_lo, float t_mid, float r_mid,
                     float t_hi, float r_hi)
{
    c->temp_c[0] = t_lo;
    c->res_ohm[0] = r_lo;
    c->temp_c[1] = t_mid;
    c->res_ohm[1] = r_mid;
    c->temp_c[2] = t_hi;
    c->res_ohm[2] = r_hi;
}

void ce_therm_common_ntc_params(ce_therm_cfg *c)
{
    /* 18 kOhm at -20 C, 2.1 kOhm at 24 C, 294 Ohm at 80 C (Hella 6PT009107121) */
    c->temp_c[0] = -20.0f;
    c->temp_c[1] = 23.8889f;
    c->temp_c[2] = 120.0f;
    c->res_ohm[0] = 18000.0f;
    c->res_ohm[1] = 2100.0f;
    c->res_ohm[2] = 100.0f;
}

void ce_therm_common_ntc(ce_therm_cfg *c, float pullup)
{
    ce_therm_common_ntc_params(c);
    c->bias_ohm = pullup;
}

void ce_therm_gm_clt(ce_therm_cfg *c)
{
    c->temp_c[0] = -40.0f;
    c->temp_c[1] = 40.0f;
    c->temp_c[2] = 130.0f;
    c->res_ohm[0] = 100000.0f;
    c->res_ohm[1] = 1459.0f;
    c->res_ohm[2] = 70.0f;
}

void ce_therm_dodge(ce_therm_cfg *c, float pullup)
{
    /* {-40, 30, 120, 336660, 7550, 390, pullup} */
    c->temp_c[0] = -40.0f;
    c->temp_c[1] = 30.0f;
    c->temp_c[2] = 120.0f;
    c->res_ohm[0] = 336660.0f;
    c->res_ohm[1] = 7550.0f;
    c->res_ohm[2] = 390.0f;
    c->bias_ohm = pullup;
}

/* ================================================================ defaults */

static void lin_cfg_zero(ce_lin_cfg *l)
{
    l->ch = 0;
    l->v1 = l->val1 = l->v2 = l->val2 = 0.0f;
}

static void therm_in_zero(ce_therm_in *t)
{
    int i;

    t->ch = 0;
    for (i = 0; i < 3; i++) {
        t->c.temp_c[i] = 0.0f;
        t->c.res_ohm[i] = 0.0f;
    }
    t->c.bias_ohm = 0.0f;
    t->supply_v = 0.0f;
}

static void pos_zero(ce_pos_in *p)
{
    p->ch = 0;
    p->closed = 0.0f;
    p->open = 0.0f;
}

void ce_scfg_defaults(ce_scfg *c)
{
    int i;
    static const float level_bins[8] = {0.0f, 0.71f, 1.43f, 2.14f, 2.86f, 3.57f, 4.29f, 5.0f};

    c->adc_divider = 2.0f;                 /* analogInputDividerCoefficient */
    c->therm_supply_v = 5.0f;
    c->adc_rate_hz = 500.0f;

    c->map.type = CE_MT_MPX4250;
    c->map.ch = 0;
    c->map.low_kpa = c->map.high_kpa = 0.0f;
    c->baro.type = CE_MT_CUSTOM;
    c->baro.ch = 0;
    c->baro.low_kpa = 0.0f;
    c->baro.high_kpa = 500.0f;
    c->map_low_v = 0.0f;
    c->map_high_v = 5.0f;
    c->map_err_low = 5.0f;
    c->map_err_high = 410.0f;
    c->throttle_inlet_ch = 0;
    c->compressor_discharge_ch = 0;
    c->use_fixed_baro_from_map = 0;

    therm_in_zero(&c->clt);
    /* "is this same old setCommonNTCSensor?" */
    c->clt.c.temp_c[0] = 0.0f;
    c->clt.c.temp_c[1] = 23.8889f;
    c->clt.c.temp_c[2] = 48.8889f;
    c->clt.c.res_ohm[0] = 9500.0f;
    c->clt.c.res_ohm[1] = 2100.0f;
    c->clt.c.res_ohm[2] = 1000.0f;
    c->clt.c.bias_ohm = 1500.0f;
    therm_in_zero(&c->iat);
    ce_therm_common_ntc_params(&c->iat.c);     /* the bias resistor stays 0: boards set it */
    therm_in_zero(&c->oil_temp);
    therm_in_zero(&c->fuel_temp);
    therm_in_zero(&c->ambient_temp);
    therm_in_zero(&c->comp_disch_temp);
    therm_in_zero(&c->aux_temp1);
    therm_in_zero(&c->aux_temp2);
    c->clt_linear = c->iat_linear = c->clt_pulldown = c->iat_pulldown = 0;

    c->afr.ch = c->afr.ch2 = 0;
    c->afr.v1 = c->afr.afr1 = c->afr.v2 = c->afr.afr2 = 0.0f;
    (void)ce_ego_preset(&c->afr, CE_ES_14POINT7_FREE);
    c->afr_type = CE_ES_14POINT7_FREE;
    c->ego_shift = 0.0f;
    c->afr_alpha = 1.0f;                   /* the repaired value: no smoothing */
    c->can_wideband = 0;

    lin_cfg_zero(&c->oil_pressure);
    c->oil_pressure.v1 = 0.5f;
    c->oil_pressure.v2 = 4.5f;
    c->oil_pressure.val1 = 0.0f;
    c->oil_pressure.val2 = 689.476f;       /* 100 psi */
    lin_cfg_zero(&c->fuel_low);
    c->fuel_low.v2 = 5.0f;
    c->fuel_low.val2 = 100.0f;
    lin_cfg_zero(&c->fuel_high);
    lin_cfg_zero(&c->ac_pressure);
    c->ac_pressure.v2 = 5.0f;
    c->ac_pressure.val2 = 100.0f;
    for (i = 0; i < 4; i++)
        lin_cfg_zero(&c->aux_linear[i]);
    c->injector_pressure_high = 0;

    c->fuel_level_ch = 0;
    c->fuel_level.alpha = 0.001f;
    c->fuel_level.update_period_s = 0.1f;
    c->fuel_level.low_v = 0.25f;
    c->fuel_level.high_v = 4.5f;
    for (i = 0; i < 8; i++) {
        c->fuel_level.bins[i] = level_bins[i];
        c->fuel_level.vals[i] = 0.0f;
    }

    pos_zero(&c->tps1p);
    c->tps1p.closed = 0.0f;                /* convertVoltageTo10bitADC(0), (5) */
    c->tps1p.open = 1000.0f;
    pos_zero(&c->tps1s);
    c->tps1s.closed = 1000.0f;
    c->tps1s.open = 0.0f;
    pos_zero(&c->tps2p);
    c->tps2p.open = 1000.0f;
    pos_zero(&c->tps2s);
    c->tps2s.closed = 1000.0f;
    pos_zero(&c->pedp);
    pos_zero(&c->peds);
    c->use_ford_tps = c->use_ford_pps = c->allow_identical_pps = 0;
    c->tps_sec_max = 0.0f;
    c->pps_sec_max = 0.0f;
    c->etb_split = MAX_TPS_PPS_DISCREPANCY;
    c->err_low = -10.0f;
    c->err_high = 110.0f;
    c->tps_alpha = 1.0f;
    c->tps_reset_thr = 0.0f;
    c->tps_reset_ms = 0.0f;
    c->pps_alpha = 1.0f;
    c->func_pair_split = 0.5f;
    pos_zero(&c->wastegate);
    /* 5 V: setDefaultBaseEngine() sets 4.0 (default_base_engine.cpp:391) but
       setDefaultEngineConfiguration() overwrites it with 5.0 (engine_configuration.cpp:561) */
    c->wastegate.open = 5.0f;
    pos_zero(&c->idle_pos);
    c->idle_pos.closed = 0.0f;             /* PACK_MULT_VOLTAGE * 0 .. * 5 */
    c->idle_pos.open = 5000.0f;

    c->vss_enabled = 0;
    c->vss_filter_recip = VSS_FILTER_MIN;
    c->rev_per_km = 1000.0f;
    c->vss_gear_ratio = 3.73f;
    c->vss_tooth_count = 21;
    c->turbo_enabled = 0;
    c->turbo_mult = 1.0f;
    c->turbo_filter = 0.01f;
    c->iss_enabled = 0;
    c->iss_filter_recip = 2;
    c->iss_teeth = 1;
    c->oss_enabled = 0;
    c->oss_filter_recip = 3;
    c->oss_teeth = 1;
    c->flex_enabled = 0;
    for (i = 0; i < CE_SENS_AUX_N; i++)
        c->aux_analog[i] = 0;
    c->sent_etb_type = CE_SENT_ETB_NONE;
    c->sent_etb_input = 0;
    c->sent_tps_min = 0;
    c->sent_tps_max = 0;
    c->sent_fp_type = CE_SENT_FP_NONE;
    c->sent_fp_input = 0;
    c->consume_obd = 0;
}

/* ================================================================ AdcSubscription */

static ce_asub *sub_find(ce_sensors *S, int type)
{
    int i;

    for (i = 0; i < CE_ASUBS; i++)
        if (S->subs[i].type == type && type != CE_ST_Invalid)
            return &S->subs[i];
    return 0;
}

static void sub_touch_clear(ce_sensors *S)
{
    int i;

    for (i = 0; i < CE_ASUBS; i++)
        S->subs[i].touched = 0;
}

static void cfg_error(ce_sensors *S, const char *msg)
{
    S->config_errors++;
    S->last_config_error = msg;
}

/* SubscribeSensor: an existing subscription keeps its filter state across a reconfiguration
   unless the channel changed */
static void sub_add(ce_sensors *S, int type, int ch, float cutoff_hz)
{
    ce_asub *e;
    int i;

    if (ch == 0)
        return;
    e = sub_find(S, type);
    if (e && e->ch == ch) {
        /* cefi: the divider is refreshed on reconfiguration; rusEFI keeps the old
           VoltsPerAdcVolt until the channel changes */
        e->volts_per_adc_volt = S->cfg->adc_divider;
        e->touched = 1;
        return;
    }
    if (!e) {
        for (i = 0; i < CE_ASUBS; i++)
            if (S->subs[i].type == CE_ST_Invalid) {
                e = &S->subs[i];
                break;
            }
    }
    if (!e) {
        S->config_errors++;
        S->last_config_error = "too many ADC subscriptions";
        return;
    }
    e->type = (p_u8)type;
    e->ch = (p_u8)ch;
    e->volts_per_adc_volt = S->cfg->adc_divider;
    e->sensor_volts = 0.0f;
    e->updated = 0;
    e->touched = 1;
    ce_biquad_init(&e->f);
    /* rusEFI: criticalError("Invalid ADC low-pass parameters") */
    if (ce_biquad_lowpass(&e->f, S->cfg->adc_rate_hz, cutoff_hz) < 0)
        cfg_error(S, "Invalid ADC low-pass parameters");
}

static void sub_prune(ce_sensors *S)
{
    int i;

    for (i = 0; i < CE_ASUBS; i++)
        if (!S->subs[i].touched) {
            S->subs[i].type = CE_ST_Invalid;
            S->subs[i].ch = 0;
        }
}

/* the functional sensor object of a type, whether registered or not */
static ce_sens *own_func(ce_sensors *S, int type)
{
    switch (type) {
    case CE_ST_MapSlow: return &S->map_slow;
    case CE_ST_BarometricPressure: return &S->baro;
    case CE_ST_ThrottleInletPressure: return &S->throttle_inlet;
    case CE_ST_CompressorDischargePressure: return &S->compressor_discharge;
    case CE_ST_Clt: return &S->clt.s;
    case CE_ST_Iat: return &S->iat.s;
    case CE_ST_OilTemperature: return &S->oil_t.s;
    case CE_ST_FuelTemperature: return &S->fuel_t.s;
    case CE_ST_AmbientTemperature: return &S->ambient_t.s;
    case CE_ST_CompressorDischargeTemperature: return &S->cdt.s;
    case CE_ST_AuxTemp1: return &S->aux1.s;
    case CE_ST_AuxTemp2: return &S->aux2.s;
    case CE_ST_OilPressure: return &S->oil_s;
    case CE_ST_FuelPressureLow: return &S->fuel_low_s;
    case CE_ST_FuelPressureHigh: return &S->fuel_high_s;
    case CE_ST_AcPressure: return &S->ac_s;
    case CE_ST_AuxLinear1: return &S->aux_lin_s[0];
    case CE_ST_AuxLinear2: return &S->aux_lin_s[1];
    case CE_ST_AuxLinear3: return &S->aux_lin_s[2];
    case CE_ST_AuxLinear4: return &S->aux_lin_s[3];
    case CE_ST_FuelLevel: return &S->fuel_level_s;
    case CE_ST_Tps1Primary: return &S->tps1p.s;
    case CE_ST_Tps1Secondary: return &S->tps1s.s;
    case CE_ST_Tps2Primary: return &S->tps2p.s;
    case CE_ST_Tps2Secondary: return &S->tps2s.s;
    case CE_ST_AcceleratorPedalPrimary: return &S->pedp.s;
    case CE_ST_AcceleratorPedalSecondary: return &S->peds.s;
    case CE_ST_WastegatePosition: return &S->wastegate.s;
    case CE_ST_IdlePosition: return &S->idle_pos.s;
    case CE_ST_AuxAnalog1: return &S->aux_analog[0];
    case CE_ST_AuxAnalog2: return &S->aux_analog[1];
    case CE_ST_AuxAnalog3: return &S->aux_analog[2];
    case CE_ST_AuxAnalog4: return &S->aux_analog[3];
    case CE_ST_AuxAnalog5: return &S->aux_analog[4];
    case CE_ST_AuxAnalog6: return &S->aux_analog[5];
    case CE_ST_AuxAnalog7: return &S->aux_analog[6];
    case CE_ST_AuxAnalog8: return &S->aux_analog[7];
    default: return 0;
    }
}

void ce_sensors_adc(ce_sensors *S, int type, float mcu_volts, p_u32 now_us)
{
    ce_asub *e = sub_find(S, type);
    ce_sens *s;
    float filtered;

    if (!e)
        return;
    e->sensor_volts = mcu_volts * e->volts_per_adc_volt;
    /* on the very first update, preload the filter as if this value had been seen for a
       long time: no slow ramp-up after start-up */
    if (!e->updated) {
        /* Biquad::cookSteadyState */
        float y = e->sensor_volts * (e->f.a0 + e->f.a1 + e->f.a2) / (1.0f + e->f.b1 + e->f.b2);
        float z2 = e->sensor_volts * e->f.a2 - y * e->f.b2;

        e->f.z2 = z2;
        e->f.z1 = z2 + e->sensor_volts * e->f.a1 - y * e->f.b1;
        e->updated = 1;
    }
    filtered = ce_biquad_filter(&e->f, e->sensor_volts);
    s = own_func(S, type);
    if (s)
        ce_sens_post_raw(s, filtered, now_us);
}

void ce_sensors_adc_update(ce_sensors *S, float (*read_volts)(int ch, void *ctx), void *ctx,
                           p_u32 now_us)
{
    int i;

    for (i = 0; i < CE_ASUBS; i++)
        if (S->subs[i].type != CE_ST_Invalid && S->subs[i].ch != 0)
            ce_sensors_adc(S, S->subs[i].type, read_volts(S->subs[i].ch, ctx), now_us);
}

float ce_sensors_adc_volts(const ce_sensors *S, int type)
{
    int i;

    for (i = 0; i < CE_ASUBS; i++)
        if (S->subs[i].type == type && type != CE_ST_Invalid)
            return S->subs[i].sensor_volts;
    return 0.0f;
}

/* ================================================================ helpers */

static void reg(ce_sensors *S, ce_sens *s)
{
    (void)ce_sens_register(&S->reg, s);
}

static void unreg(ce_sensors *S, ce_sens *s)
{
    ce_sens_unregister(&S->reg, s);
}

/* ================================================================ MAP and baro */

static void map_configure(ce_sensors *S, ce_cv_lin *conv, const ce_map_cfg *m)
{
    float v[2], kpa[2];

    if (ce_map_preset(m, S->cfg->map_low_v, S->cfg->map_high_v, v, kpa) < 0)
        cfg_error(S, "Unknown MAP type");
    ce_cv_lin_cfg(conv, v[0], kpa[0], v[1], kpa[1], S->cfg->map_err_low, S->cfg->map_err_high);
}

static void init_map(ce_sensors *S)
{
    ce_scfg *c = S->cfg;

    /* one converter serves fast and slow MAP: only how the voltage is found differs */
    map_configure(S, &S->map_conv, &c->map);
    ce_sens_set_conv(&S->map_slow, &S->map_conv.base);
    ce_sens_set_conv(&S->throttle_inlet, &S->map_conv.base);
    ce_sens_set_conv(&S->compressor_discharge, &S->map_conv.base);

    if (c->map.ch != 0) {
        reg(S, &S->map_slow);
        reg(S, &S->map_fast);
        reg(S, &S->map_fast2);
        reg(S, &S->map);
        reg(S, &S->map2);
        sub_add(S, CE_ST_MapSlow, c->map.ch, 100.0f);
    }
    /* cefi: rusEFI subscribes these two but never registers them, so Sensor::get() of
       throttle inlet / compressor discharge pressure is always "not configured" there */
    if (c->throttle_inlet_ch != 0) {
        reg(S, &S->throttle_inlet);
        sub_add(S, CE_ST_ThrottleInletPressure, c->throttle_inlet_ch, 100.0f);
    }
    if (c->compressor_discharge_ch != 0) {
        reg(S, &S->compressor_discharge);
        sub_add(S, CE_ST_CompressorDischargePressure, c->compressor_discharge_ch, 100.0f);
    }
    if (c->baro.ch != 0) {
        map_configure(S, &S->baro_conv, &c->baro);
        ce_sens_set_conv(&S->baro, &S->baro_conv.base);
        reg(S, &S->baro);
        sub_add(S, CE_ST_BarometricPressure, c->baro.ch, 10.0f);
    }
}

void ce_sensors_map_fast(ce_sensors *S, int bank, float volts, p_u32 now_us)
{
    /* MapAverager::submit: the averaged voltage through the shared converter */
    ce_sens *s = bank == 0 ? &S->map_fast : &S->map_fast2;
    ce_sres r = ce_conv_run(&S->map_conv.base, volts);

    if (r.ok)
        ce_sens_set_valid(s, r.v, now_us);
    else
        ce_sens_invalidate(s, r.code);
}

void ce_sensors_map_fast_invalidate(ce_sensors *S, int bank)
{
    ce_sens_invalidate(bank == 0 ? &S->map_fast : &S->map_fast2, CE_SC_UNKNOWN);
}

/* validateBaroMap: a plausible atmospheric pressure (Eisenhower tunnel 66 kPa .. Dead Sea
   106 kPa) */
static int baro_plausible(float kpa)
{
    return !(ce_fisnan(kpa) || kpa > 110.0f || kpa < 60.0f);
}

void ce_sensors_baro_init(ce_sensors *S, p_u32 now_us)
{
    S->baro_pending = S->cfg->use_fixed_baro_from_map;
    S->baro_timer_us = now_us;
}

void ce_sensors_baro_update(ce_sensors *S, p_u32 now_us)
{
    ce_sres m;

    if (!S->baro_pending)
        return;
    /* MAP only reads the atmosphere while the engine is not turning */
    if (ce_sensor_or_zero(&S->reg, CE_ST_Rpm) > 0.0f) {
        S->baro_pending = 0;
        return;
    }
    m = ce_sensor_get(&S->reg, CE_ST_MapSlow);
    if (!m.ok) {
        /* baroFromMapTimeoutSec = 3 */
        if (ce_time_since(now_us, S->baro_timer_us) > 3000000u)
            S->baro_pending = 0;
        return;
    }
    /* whatever this sample says, there is one shot at it */
    S->baro_pending = 0;
    if (!baro_plausible(m.v))
        return;
    /* "TODO: do literally anything other than this" */
    ce_sensor_mock(&S->reg, CE_ST_BarometricPressure, m.v, 0);
}

/* ================================================================ temperatures */

static void tsens_init(ce_tsens *t, int type)
{
    ce_cv_lin_init(&t->lin, 1.0f);
    ce_cv_thermistor_init(&t->th);
    ce_sens_init_func(&t->s, type, MS2US(10), 0);
}

static void tsens_start(ce_sensors *S, ce_tsens *t, const ce_therm_in *in, int is_linear,
                        int is_pulldown, const char *msg)
{
    const ce_therm_cfg *g = &in->c;
    int rc;

    if (in->ch == 0)
        return;
    if (is_linear) {
        /* a linear sensor reuses the resistance fields as volts */
        ce_cv_lin_cfg(&t->lin, g->res_ohm[0], g->temp_c[0], g->res_ohm[1], g->temp_c[1], -50.0f, 250.0f);
        ce_sens_set_conv(&t->s, &t->lin.base);
    } else {
        /* validateThermistorConfig: the temperatures ascend */
        if (g->temp_c[0] >= g->temp_c[1] || g->temp_c[1] >= g->temp_c[2])
            cfg_error(S, msg);
        ce_cv_res_cfg(&t->th.res, in->supply_v > 0.0f ? in->supply_v : S->cfg->therm_supply_v,
                      g->bias_ohm, is_pulldown);
        rc = ce_cv_therm_cfg(&t->th.th, g);
        if (rc != 0) {
            /* rusEFI: criticalError (a fatal error in the unit tests, so the sensor never
               gets registered there); cefi never registers a sensor with a bad curve */
            cfg_error(S, msg);
            return;
        }
        ce_sens_set_conv(&t->s, &t->th.chain.base);
    }
    sub_add(S, t->s.type, in->ch, 2.0f);
    reg(S, &t->s);
}

float ce_sensors_therm_resistance(const ce_sensors *S, int type)
{
    switch (type) {
    case CE_ST_Clt: return S->clt.th.res.last_res;
    case CE_ST_Iat: return S->iat.th.res.last_res;
    case CE_ST_AuxTemp1: return S->aux1.th.res.last_res;
    case CE_ST_AuxTemp2: return S->aux2.th.res.last_res;
    default: return 0.0f;
    }
}

/* ================================================================ wideband */

float ce_sensors_afr(ce_sensors *S, int idx, float mcu_volts, p_u32 now_us)
{
    const ce_afr_cfg *a;
    float volts, afr, line_a, line_b;

    if (!S->cfg)                    /* before ce_sensors_start() */
        return 0.0f;
    a = &S->cfg->afr;
    if ((idx == 1 ? a->ch : a->ch2) == 0)
        return 0.0f;
    volts = mcu_volts * S->cfg->adc_divider;       /* adcGetScaledVoltage */
    /* interpolateMsg: an unclamped line. cefi: equal calibration voltages give afr1 */
    if (!(a->v1 > a->v2) && !(a->v1 < a->v2)) {
        afr = a->afr1;
    } else {
        line_a = (a->afr1 - a->afr2) / (a->v1 - a->v2);
        line_b = a->afr1 - line_a * a->v1;
        afr = line_a * volts + line_b;
    }
    if (idx == 1) {
        ce_expavg_alpha(&S->avg1, S->cfg->afr_alpha);
        ce_sens_set_valid(&S->smoothed1, ce_expavg_init_or_avg(&S->avg1, afr / STOICH_RATIO), now_us);
        ce_sens_set_valid(&S->lambda1, (afr + S->cfg->ego_shift) / STOICH_RATIO, now_us);
    } else {
        ce_expavg_alpha(&S->avg2, S->cfg->afr_alpha);
        ce_sens_set_valid(&S->smoothed2, ce_expavg_init_or_avg(&S->avg2, afr / STOICH_RATIO), now_us);
        ce_sens_set_valid(&S->lambda2, (afr + S->cfg->ego_shift) / STOICH_RATIO, now_us);
    }
    return afr + S->cfg->ego_shift;
}

static void init_lambda(ce_sensors *S)
{
    /* the smoothed sensors are registered first, for the early return of the CAN case */
    reg(S, &S->smoothed1);
    reg(S, &S->smoothed2);
    if (S->cfg->can_wideband)
        return;                    /* a CAN provider owns Lambda1/2 */
    if (S->cfg->afr.ch != 0)
        reg(S, &S->lambda1);
    if (S->cfg->afr.ch2 != 0)
        reg(S, &S->lambda2);
}

/* ================================================================ fluid pressure */

static void init_lin(ce_sensors *S, ce_cv_lin *f, ce_sens *s, const ce_lin_cfg *c, float bandwidth)
{
    float greater;

    if (c->ch == 0)
        return;
    /* limit to the larger given pressure (the sensor may be backwards); allow slightly
       negative output so the sensor does not fail with the engine off */
    greater = c->val1 > c->val2 ? c->val1 : c->val2;
    ce_cv_lin_cfg(f, c->v1, c->val1, c->v2, c->val2, -5.0f, greater);
    ce_sens_set_conv(s, &f->base);
    sub_add(S, s->type, c->ch, bandwidth);
    reg(S, s);
}

/* ================================================================ throttle and pedal */

static void lsu_init(ce_lsu *u, float divide, int type)
{
    ce_cv_lin_init(&u->f, divide);
    ce_sens_init_func(&u->s, type, MS2US(10), &u->f.base);
    u->ok = 0;
}

/* LinearSensorUnit::init; the sensor is subscribed and registered even with an unusable
   calibration (the raw voltage is what the user needs to see to repair it), but only a usable
   one returns 1 */
static int lsu_start(ce_sensors *S, ce_lsu *u, const ce_pos_in *p, float mn, float mx)
{
    float scaled_closed, scaled_open, split;

    u->ok = 0;
    if (p->ch == 0)
        return 0;
    sub_add(S, u->s.type, p->ch, 200.0f);
    reg(S, &u->s);
    scaled_closed = p->closed / u->f.div_in;
    scaled_open = p->open / u->f.div_in;
    split = ce_fabs(scaled_open - scaled_closed);
    /* closed and open too near: the calibration is wrong */
    if (split < S->cfg->func_pair_split) {
        cfg_error(S, "TPS/pedal open/closed cal values are too close together");
        return 0;
    }
    ce_cv_lin_cfg(&u->f, p->closed, 0.0f, p->open, POSITION_FULLY_OPEN, mn, mx);
    u->ok = 1;
    return 1;
}

static void lsu_stop(ce_sensors *S, ce_lsu *u)
{
    unreg(S, &u->s);
}

static void rpair_init(ce_rpair *p, ce_lsu *pri, ce_lsu *sec, int out_type)
{
    p->pri = pri;
    p->sec = sec;
    ce_sens_init_redundant(&p->redund, out_type, pri->s.type, sec->s.type);
    ce_sens_init_ford(&p->ford, out_type, pri->s.type, sec->s.type);
}

static void rpair_start(ce_sensors *S, ce_rpair *p, int is_ford, float sec_max,
                        const ce_pos_in *primary, const ce_pos_in *secondary, int allow_identical,
                        float mn, float mx)
{
    ce_scfg *c = S->cfg;
    int has_first, has_second;

    has_first = lsu_start(S, p->pri, primary, mn, mx);
    if (!has_first)
        return;                    /* no input if there is no first channel */
    if (!allow_identical) {
        /* a single sensor wired to both inputs is an unsafe thing: refuse it */
        int both = primary->ch != 0 && secondary->ch != 0;
        int close_closed = ce_fabs(primary->closed - secondary->closed) < 0.2f;
        int close_open = ce_fabs(primary->open - secondary->open) < 0.2f;

        if (both && close_closed && close_open) {
            cfg_error(S, "redundant pair calibrations too similar: one sensor on both inputs?");
            return;
        }
    }
    has_second = lsu_start(S, p->sec, secondary, mn, mx);
    if (c->etb_split <= 0.0f || c->etb_split > MAX_TPS_PPS_DISCREPANCY)
        c->etb_split = MAX_TPS_PPS_DISCREPANCY;
    if (is_ford) {
        ce_sens_ford_cfg(&p->ford, c->etb_split, sec_max);
        reg(S, &p->ford);
    } else {
        ce_sens_redundant_cfg(&p->redund, c->etb_split, !has_second);
        reg(S, &p->redund);
    }
}

static void rpair_stop(ce_sensors *S, ce_rpair *p)
{
    lsu_stop(S, p->pri);
    lsu_stop(S, p->sec);
    unreg(S, &p->ford);
    unreg(S, &p->redund);
}

/* the TPS exponential smoothing proxy (filterTps) */
static ce_sres tps_filter(void *ctx, ce_sres raw)
{
    ce_tpsfilt *f = (ce_tpsfilt *)ctx;
    const ce_scfg *c = f->S->cfg;

    if (!raw.ok) {
        ce_smartavg_reset(&f->avg);
        return raw;
    }
    if (!ce_fisfinite(raw.v)) {
        ce_smartavg_reset(&f->avg);
        return ce_sres_bad(CE_SC_UNKNOWN);
    }
    return ce_sres_val(ce_smartavg_update(&f->avg, raw.v, c->tps_alpha, c->tps_reset_thr,
                                          c->tps_reset_ms, f->S->reg.now_us));
}

static ce_sres pps_filter(void *ctx, ce_sres arg)
{
    ce_sensors *S = (ce_sensors *)ctx;

    if (!arg.ok)
        return arg;
    ce_expavg_alpha(&S->pps_avg, S->cfg->pps_alpha);
    return ce_sres_val(ce_expavg_init_or_avg(&S->pps_avg, arg.v));
}

static void init_tps(ce_sensors *S)
{
    ce_scfg *c = S->cfg;
    float sec_max, pps_max;

    ce_smartavg_reset(&S->tps1_flt.avg);
    ce_smartavg_reset(&S->tps2_flt.avg);
    if (c->consume_obd) {
        /* consumeObdSensors: no analog TPS, pedal, wastegate or idle position at all (the
           CAN provider registers Tps1); only the driver intent routing below remains */
        S->driver_intent.src1 = (p_u8)(c->pedp.ch != 0 ? CE_ST_AcceleratorPedal : CE_ST_Tps1);
        reg(S, &S->driver_intent);
        return;
    }
    sec_max = c->tps_sec_max < 20.0f ? 20.0f : c->tps_sec_max;     /* no split point under 20% */
    if (c->sent_etb_type != CE_SENT_ETB_NONE) {
        /* isDigitalTps1(): the SENT throttle replaces the analog pair of TPS1 */
        ce_sens_invalidate(&S->sent_tps, CE_SC_UNKNOWN);
        reg(S, &S->sent_tps);
    } else {
        rpair_start(S, &S->tps1, c->use_ford_tps, sec_max, &c->tps1p, &c->tps1s, 0, c->err_low,
                    c->err_high);
    }
    rpair_start(S, &S->tps2, c->use_ford_tps, sec_max, &c->tps2p, &c->tps2s, 0, c->err_low, c->err_high);
    /* do not reserve the resolved TPS slots without a native source: a CAN or Lua provider
       can still register Tps1/Tps2 itself */
    if (ce_sensor_has(&S->reg, CE_ST_Tps1Unfiltered))
        reg(S, &S->tps1_filt);
    if (ce_sensor_has(&S->reg, CE_ST_Tps2Unfiltered))
        reg(S, &S->tps2_filt);

    pps_max = c->pps_sec_max < 20.0f ? 20.0f : c->pps_sec_max;
    rpair_start(S, &S->ped, c->use_ford_pps, pps_max, &c->pedp, &c->peds, c->allow_identical_pps,
                c->err_low, c->err_high);
    reg(S, &S->pps_filt);

    /* TPS-like things that are not a TPS */
    (void)lsu_start(S, &S->wastegate, &c->wastegate, c->err_low, c->err_high);
    (void)lsu_start(S, &S->idle_pos, &c->idle_pos, c->err_low, c->err_high);

    /* route the pedal or the TPS to driver intent */
    S->driver_intent.src1 = (p_u8)(c->pedp.ch != 0 ? CE_ST_AcceleratorPedal : CE_ST_Tps1);
    reg(S, &S->driver_intent);
}

/* ================================================================ digital sensors */

static void filter_recip(int *p, int lo, int hi)
{
    if (*p < lo || *p > hi)
        *p = lo;
}

static void init_digital(ce_sensors *S)
{
    ce_scfg *c = S->cfg;
    int recip;

    S->vss_conv.rev_per_km = c->rev_per_km;
    S->vss_conv.gear_ratio = c->vss_gear_ratio;
    S->vss_conv.tooth_count = (float)c->vss_tooth_count;
    S->turbo_conv.multiplier = c->turbo_mult;
    S->iss_conv.teeth = (float)c->iss_teeth;
    S->oss_conv.teeth = (float)c->oss_teeth;

    /* 0.05 filter parameter means averaging over ~20 sensor teeth */
    recip = c->vss_filter_recip;
    filter_recip(&recip, VSS_FILTER_MIN, VSS_FILTER_MAX);
    if (c->vss_enabled)
        (void)ce_freqsens_start(&S->vss, &S->reg, &S->vss_conv.base, 1.0f / (float)recip);
    else
        ce_freqsens_stop(&S->vss);

    /* 0.01 filters over roughly 100 teeth */
    if (c->turbo_enabled)
        (void)ce_freqsens_start(&S->turbo, &S->reg, &S->turbo_conv.base, c->turbo_filter);
    else
        ce_freqsens_stop(&S->turbo);

    recip = c->iss_filter_recip;
    filter_recip(&recip, 3, 200);
    if (c->iss_enabled)
        (void)ce_freqsens_start(&S->iss, &S->reg, &S->iss_conv.base, 1.0f / (float)recip);
    else
        ce_freqsens_stop(&S->iss);

    recip = c->oss_filter_recip;
    filter_recip(&recip, 3, 200);
    /* unassigned pins leave the registry slot available for a Lua/CAN provider */
    ce_sens_invalidate(&S->oss.s, CE_SC_UNKNOWN);
    if (c->oss_enabled)
        (void)ce_freqsens_start(&S->oss, &S->reg, &S->oss_conv.base, 1.0f / (float)recip);
    else
        ce_freqsens_stop(&S->oss);

    if (c->flex_enabled)
        /* if an analog fuel temperature sensor is configured, the flex sensor does not
           provide the fuel temperature */
        ce_flexsens_register(&S->flex, &S->reg, c->fuel_temp.ch == 0);
}

void ce_sensors_vss_edge(ce_sensors *S, p_u32 now_us)
{
    if (S->vss.active)
        ce_freqsens_edge(&S->vss, now_us);
}

void ce_sensors_turbo_edge(ce_sensors *S, p_u32 now_us)
{
    if (S->turbo.active)
        ce_freqsens_edge(&S->turbo, now_us);
}

void ce_sensors_iss_edge(ce_sensors *S, p_u32 now_us)
{
    if (S->iss.active)
        ce_freqsens_edge(&S->iss, now_us);
}

void ce_sensors_oss_edge(ce_sensors *S, p_u32 now_us)
{
    if (S->oss.active)
        ce_freqsens_edge(&S->oss, now_us);
}

void ce_sensors_flex_edge(ce_sensors *S, p_u32 now_us, int level)
{
    if (S->cfg && S->cfg->flex_enabled)
        ce_flexsens_callback(&S->flex, now_us, level);
}

/* ================================================================ start / stop */

void ce_sensors_init(ce_sensors *S)
{
    int i;
    static const int aux_lin_type[4] = {CE_ST_AuxLinear1, CE_ST_AuxLinear2, CE_ST_AuxLinear3, CE_ST_AuxLinear4};

    ce_sreg_init(&S->reg);
    for (i = 0; i < CE_ASUBS; i++) {
        S->subs[i].type = CE_ST_Invalid;
        S->subs[i].ch = 0;
        S->subs[i].touched = 0;
    }
    S->baro_pending = 0;
    S->baro_timer_us = 0;
    S->config_errors = 0;
    S->last_config_error = 0;

    ce_cv_lin_init(&S->map_conv, 1.0f);
    ce_cv_lin_init(&S->baro_conv, 1.0f);
    ce_sens_init_func(&S->map_slow, CE_ST_MapSlow, MS2US(50), 0);
    ce_sens_init_func(&S->baro, CE_ST_BarometricPressure, MS2US(50), 0);
    ce_sens_init_func(&S->throttle_inlet, CE_ST_ThrottleInletPressure, MS2US(50), 0);
    ce_sens_init_func(&S->compressor_discharge, CE_ST_CompressorDischargePressure, MS2US(50), 0);
    /* lowest reasonable idle is maybe 600 rpm: one sample per cycle is 100 ms; plus margin */
    ce_sens_init_stored(&S->map_fast, CE_ST_MapFast, MS2US(200));
    ce_sens_init_stored(&S->map_fast2, CE_ST_MapFast2, MS2US(200));
    /* combine MAP sensors: prefer the fast one, use the slow one if it is unavailable */
    ce_sens_init_fallback(&S->map, CE_ST_Map, CE_ST_MapFast, CE_ST_MapSlow);
    ce_sens_init_fallback(&S->map2, CE_ST_Map2, CE_ST_MapFast2, CE_ST_MapSlow2);

    tsens_init(&S->clt, CE_ST_Clt);
    tsens_init(&S->iat, CE_ST_Iat);
    tsens_init(&S->oil_t, CE_ST_OilTemperature);
    tsens_init(&S->fuel_t, CE_ST_FuelTemperature);
    tsens_init(&S->ambient_t, CE_ST_AmbientTemperature);
    tsens_init(&S->cdt, CE_ST_CompressorDischargeTemperature);
    tsens_init(&S->aux1, CE_ST_AuxTemp1);
    tsens_init(&S->aux2, CE_ST_AuxTemp2);

    ce_sens_init_stored(&S->lambda1, CE_ST_Lambda1, MS2US(500));
    ce_sens_init_stored(&S->lambda2, CE_ST_Lambda2, MS2US(500));
    ce_sens_init_stored(&S->smoothed1, CE_ST_SmoothedLambda1, MS2US(500));
    ce_sens_init_stored(&S->smoothed2, CE_ST_SmoothedLambda2, MS2US(500));
    ce_expavg_init(&S->avg1);
    ce_expavg_init(&S->avg2);

    ce_cv_lin_init(&S->oil_f, 1.0f);
    ce_cv_lin_init(&S->fuel_low_f, 1.0f);
    ce_cv_lin_init(&S->fuel_high_f, 1.0f);
    ce_cv_lin_init(&S->ac_f, 1.0f);
    ce_sens_init_func(&S->oil_s, CE_ST_OilPressure, MS2US(50), 0);
    ce_sens_init_func(&S->fuel_low_s, CE_ST_FuelPressureLow, MS2US(50), 0);
    ce_sens_init_func(&S->fuel_high_s, CE_ST_FuelPressureHigh, MS2US(50), 0);
    ce_sens_init_func(&S->ac_s, CE_ST_AcPressure, MS2US(50), 0);
    for (i = 0; i < 4; i++) {
        ce_cv_lin_init(&S->aux_lin_f[i], 1.0f);
        ce_sens_init_func(&S->aux_lin_s[i], aux_lin_type[i], MS2US(50), 0);
    }
    ce_sens_init_proxy(&S->injector_p, CE_ST_FuelPressureInjector, CE_ST_FuelPressureLow, 0, 0);

    ce_cv_fuel_init(&S->fuel_level_f, 0);
    ce_sens_init_func(&S->fuel_level_s, CE_ST_FuelLevel, MS2US(500), &S->fuel_level_f.base);

    lsu_init(&S->tps1p, TPS_TS_CONVERSION, CE_ST_Tps1Primary);
    lsu_init(&S->tps1s, TPS_TS_CONVERSION, CE_ST_Tps1Secondary);
    lsu_init(&S->tps2p, TPS_TS_CONVERSION, CE_ST_Tps2Primary);
    lsu_init(&S->tps2s, TPS_TS_CONVERSION, CE_ST_Tps2Secondary);
    lsu_init(&S->pedp, 1.0f, CE_ST_AcceleratorPedalPrimary);
    lsu_init(&S->peds, 1.0f, CE_ST_AcceleratorPedalSecondary);
    lsu_init(&S->wastegate, 1.0f, CE_ST_WastegatePosition);
    lsu_init(&S->idle_pos, PACK_MULT_VOLTAGE, CE_ST_IdlePosition);
    rpair_init(&S->tps1, &S->tps1p, &S->tps1s, CE_ST_Tps1Unfiltered);
    rpair_init(&S->tps2, &S->tps2p, &S->tps2s, CE_ST_Tps2Unfiltered);
    rpair_init(&S->ped, &S->pedp, &S->peds, CE_ST_AcceleratorPedalUnfiltered);
    S->tps1_flt.S = S;
    S->tps2_flt.S = S;
    ce_smartavg_reset(&S->tps1_flt.avg);
    ce_smartavg_reset(&S->tps2_flt.avg);
    ce_expavg_init(&S->pps_avg);
    ce_sens_init_proxy(&S->tps1_filt, CE_ST_Tps1, CE_ST_Tps1Unfiltered, tps_filter, &S->tps1_flt);
    ce_sens_init_proxy(&S->tps2_filt, CE_ST_Tps2, CE_ST_Tps2Unfiltered, tps_filter, &S->tps2_flt);
    ce_sens_init_proxy(&S->pps_filt, CE_ST_AcceleratorPedal, CE_ST_AcceleratorPedalUnfiltered, pps_filter, S);
    ce_sens_init_proxy(&S->driver_intent, CE_ST_DriverThrottleIntent, CE_ST_Tps1, 0, 0);

    ce_cv_vss_init(&S->vss_conv);
    ce_cv_turbo_init(&S->turbo_conv);
    ce_cv_inshaft_init(&S->iss_conv);
    ce_cv_outshaft_init(&S->oss_conv);
    ce_freqsens_init(&S->vss, CE_ST_VehicleSpeed, MS2US(500));
    ce_freqsens_init(&S->turbo, CE_ST_TurbochargerSpeed, MS2US(500));
    ce_freqsens_init(&S->iss, CE_ST_InputShaftSpeed, MS2US(500));
    ce_freqsens_init(&S->oss, CE_ST_OutputShaftSpeed, MS2US(500));
    ce_flexsens_init(&S->flex, MS2US(30000));      /* 30 s: cranking can starve the signal */

    ce_cv_ident_init(&S->ident);
    for (i = 0; i < CE_SENS_AUX_N; i++)
        ce_sens_init_func(&S->aux_analog[i], CE_ST_AuxAnalog1 + i, MS2US(50), &S->ident.base);
    for (i = 0; i < 8; i++)
        ce_sens_init_stored(&S->lua_gauge[i], CE_ST_LuaGauge1 + i, MS2US(5000));

    ce_sens_init_stored(&S->sent_tps, CE_ST_Tps1Unfiltered, MS2US(200));
    S->sent_tps.redundant = 1;          /* SentTps::isRedundant() */
    ce_cv_lin_init(&S->sent_fp_f, 1.0f);

    ce_schk_init(&S->chk);
}

/* every sensor object start() may register, for stop() */
static void unreg_all(ce_sensors *S)
{
    int i;

    unreg(S, &S->map_slow);
    unreg(S, &S->map_fast);
    unreg(S, &S->map_fast2);
    unreg(S, &S->map);
    unreg(S, &S->map2);
    unreg(S, &S->baro);
    unreg(S, &S->throttle_inlet);
    unreg(S, &S->compressor_discharge);
    unreg(S, &S->clt.s);
    unreg(S, &S->iat.s);
    unreg(S, &S->oil_t.s);
    unreg(S, &S->fuel_t.s);
    unreg(S, &S->ambient_t.s);
    unreg(S, &S->cdt.s);
    unreg(S, &S->aux1.s);
    unreg(S, &S->aux2.s);
    unreg(S, &S->lambda1);
    unreg(S, &S->lambda2);
    unreg(S, &S->smoothed1);
    unreg(S, &S->smoothed2);
    unreg(S, &S->oil_s);
    unreg(S, &S->fuel_low_s);
    unreg(S, &S->fuel_high_s);
    unreg(S, &S->ac_s);
    for (i = 0; i < 4; i++)
        unreg(S, &S->aux_lin_s[i]);
    unreg(S, &S->injector_p);
    unreg(S, &S->fuel_level_s);
    unreg(S, &S->sent_tps);
    ce_sens_invalidate(&S->sent_tps, CE_SC_UNKNOWN);
    rpair_stop(S, &S->tps1);
    rpair_stop(S, &S->tps2);
    rpair_stop(S, &S->ped);
    unreg(S, &S->tps1_filt);
    unreg(S, &S->tps2_filt);
    unreg(S, &S->pps_filt);
    unreg(S, &S->driver_intent);
    lsu_stop(S, &S->wastegate);
    lsu_stop(S, &S->idle_pos);
    unreg(S, &S->vss.s);
    unreg(S, &S->turbo.s);
    unreg(S, &S->iss.s);
    unreg(S, &S->oss.s);
    ce_flexsens_unregister(&S->flex, &S->reg);
    for (i = 0; i < CE_SENS_AUX_N; i++)
        unreg(S, &S->aux_analog[i]);
    for (i = 0; i < 8; i++)
        unreg(S, &S->lua_gauge[i]);
}

void ce_sensors_stop(ce_sensors *S)
{
    unreg_all(S);
}

void ce_sensors_start(ce_sensors *S, ce_scfg *cfg)
{
    int i;

    S->cfg = cfg;
    S->config_errors = 0;
    S->last_config_error = 0;
    sub_touch_clear(S);

    /* initVbatt() is cefi's own; the order below is sensorStartUpOrReconfiguration() */
    init_map(S);
    /* initFuelLevel */
    S->fuel_level_f.cfg = &cfg->fuel_level;
    if (cfg->fuel_level_ch != 0) {
        /* noisy data from fuel tank slosh is handled at a higher level */
        sub_add(S, CE_ST_FuelLevel, cfg->fuel_level_ch, 100.0f);
        reg(S, &S->fuel_level_s);
    }
    init_tps(S);
    /* initFluidPressure */
    init_lin(S, &S->oil_f, &S->oil_s, &cfg->oil_pressure, 10.0f);
    init_lin(S, &S->fuel_low_f, &S->fuel_low_s, &cfg->fuel_low, 10.0f);
    if (cfg->sent_fp_type != CE_SENT_FP_NONE && cfg->sent_fp_input != 0) {
        /* SENT high pressure sensor (initSentLinearSensor): no ADC input. The GM type sends
           two pressure signals, ~200 at 1 atm and ~283 at 10 bar; rusEFI configures nothing
           for any other type, and neither do we. */
        if (cfg->sent_fp_type == CE_SENT_FP_GM) {
            ce_cv_lin_cfg(&S->sent_fp_f, 200.0f, 100.0f, 283.0f, 1000.0f, 0.0f, 100000.0f);
            ce_sens_set_conv(&S->fuel_high_s, &S->sent_fp_f.base);
            reg(S, &S->fuel_high_s);
        }
    } else {
        init_lin(S, &S->fuel_high_f, &S->fuel_high_s, &cfg->fuel_high, 100.0f);
    }
    init_lin(S, &S->ac_f, &S->ac_s, &cfg->ac_pressure, 10.0f);
    for (i = 0; i < 4; i++)
        init_lin(S, &S->aux_lin_f[i], &S->aux_lin_s[i], &cfg->aux_linear[i], 10.0f);
    S->injector_p.src1 = (p_u8)(cfg->injector_pressure_high ? CE_ST_FuelPressureHigh : CE_ST_FuelPressureLow);
    reg(S, &S->injector_p);
    /* initThermistors */
    if (!cfg->consume_obd) {
        tsens_start(S, &S->clt, &cfg->clt, cfg->clt_linear, cfg->clt_pulldown, "clt");
        tsens_start(S, &S->iat, &cfg->iat, cfg->iat_linear, cfg->iat_pulldown, "iat");
    }
    tsens_start(S, &S->oil_t, &cfg->oil_temp, 0, 0, "oil temp");
    tsens_start(S, &S->fuel_t, &cfg->fuel_temp, 0, 0, "fuel temp");
    tsens_start(S, &S->ambient_t, &cfg->ambient_temp, 0, 0, "ambient temp");
    tsens_start(S, &S->cdt, &cfg->comp_disch_temp, 0, 0, "compressor discharge temp");
    tsens_start(S, &S->aux1, &cfg->aux_temp1, 0, 0, "aux1");
    tsens_start(S, &S->aux2, &cfg->aux_temp2, 0, 0, "aux2");
    init_digital(S);
    /* initAuxSensors: these just read voltage */
    for (i = 0; i < CE_SENS_AUX_N; i++) {
        if (cfg->aux_analog[i] == 0)
            continue;
        reg(S, &S->aux_analog[i]);
        sub_add(S, CE_ST_AuxAnalog1 + i, cfg->aux_analog[i], 10.0f);
    }
    for (i = 0; i < 8; i++)
        reg(S, &S->lua_gauge[i]);
    init_lambda(S);
    sub_prune(S);
}

/* ================================================================ SENT */

/* decodeTpsSentValue (tps.cpp) */
float ce_sent_tps_decode(const ce_scfg *cfg, float sig0)
{
    switch (cfg->sent_etb_type) {
    case CE_SENT_ETB_GM1:
        return ce_fx_interp_line(3656.0f /* 0xE48 */, 0.0f, 416.0f /* 0x1A0 */, POSITION_FULLY_OPEN, sig0);
    case CE_SENT_ETB_FORD1:
        return ce_fx_interp_line(250.0f, 0.0f, 3560.0f, POSITION_FULLY_OPEN, sig0);
    default:
        /* cefi: two equal custom limits give 0 (ce_fx_interp_line) where rusEFI's interpolateMsg
           gives NaN; ce_sensors_sent_frame never posts that case (it invalidates instead) */
        return ce_fx_interp_line((float)cfg->sent_tps_min, 0.0f, (float)cfg->sent_tps_max,
                                 POSITION_FULLY_OPEN, sig0);
    }
}

void ce_sensors_sent_frame(ce_sensors *S, int n, unsigned sig0, unsigned sig1, p_u32 now_us)
{
    const ce_scfg *c = S->cfg;

    if (!c || n < 0)
        return;
    /* sentTpsDecode: isDigitalTps1() && EtbSentInput == sentCh; getSentValue() is sig0 */
    if (c->sent_etb_type != CE_SENT_ETB_NONE && c->sent_etb_input == n + 1) {
        if (c->sent_etb_type != CE_SENT_ETB_GM1 && c->sent_etb_type != CE_SENT_ETB_FORD1 &&
            c->sent_tps_min == c->sent_tps_max) {
            /* cefi: rusEFI's interpolateMsg warns and gives NaN for two equal limits (the
               unset default 0/0); here the sensor is invalid (CONFIG) instead of a valid 0%,
               so a closed loop never sees a healthy-looking stuck TPS */
            ce_sens_invalidate(&S->sent_tps, CE_SC_CONFIG);
        } else {
            ce_sens_set_valid(&S->sent_tps, ce_sent_tps_decode(c, (float)sig0), now_us);
        }
    }
    /* sentPressureDecode: the two signals are averaged */
    if (c->sent_fp_input == n + 1 && c->sent_fp_type == CE_SENT_FP_GM)
        ce_sens_post_raw(&S->fuel_high_s, ((float)sig0 + (float)sig1) / 2.0f, now_us);
}

void ce_sensors_time(ce_sensors *S, p_u32 now_us)
{
    ce_sreg_time(&S->reg, now_us);
}

/* ================================================================ sensor checker */

/* getCode: the OBD code (ObdCode values, obd_error_codes.h) of a [sensor, problem] pair */
int ce_sens_obd_code(int type, int code)
{
    switch (type) {
    case CE_ST_Tps1:
    case CE_ST_Tps1Primary:
        switch (code) {
        case CE_SC_TIMEOUT: return 120;
        case CE_SC_LOW: return 122;
        case CE_SC_HIGH: return 123;
        case CE_SC_INCONSISTENT: return 2135;
        default: break;
        }
        break;
    case CE_ST_Tps1Secondary:
        switch (code) {
        case CE_SC_TIMEOUT: return 220;
        case CE_SC_LOW: return 222;
        case CE_SC_HIGH: return 223;
        default: break;
        }
        break;
    case CE_ST_Tps2:
    case CE_ST_Tps2Primary:
        switch (code) {
        case CE_SC_TIMEOUT: return 225;
        case CE_SC_LOW: return 227;
        case CE_SC_HIGH: return 228;
        case CE_SC_INCONSISTENT: return 2136;
        default: break;
        }
        break;
    case CE_ST_Tps2Secondary:
        switch (code) {
        case CE_SC_TIMEOUT: return 2120;
        case CE_SC_LOW: return 2122;
        case CE_SC_HIGH: return 2123;
        default: break;
        }
        break;
    case CE_ST_AcceleratorPedal:
    case CE_ST_AcceleratorPedalPrimary:
        switch (code) {
        case CE_SC_TIMEOUT: return 2125;
        case CE_SC_LOW: return 2127;
        case CE_SC_HIGH: return 2128;
        case CE_SC_INCONSISTENT: return 2137;
        default: break;
        }
        break;
    case CE_ST_AcceleratorPedalSecondary:
        switch (code) {
        case CE_SC_TIMEOUT: return 2130;
        case CE_SC_LOW: return 2132;
        case CE_SC_HIGH: return 2133;
        default: break;
        }
        break;
    case CE_ST_Map:
        switch (code) {
        case CE_SC_TIMEOUT: return 106;
        case CE_SC_LOW: return 107;
        case CE_SC_HIGH: return 108;
        default: break;
        }
        break;
    case CE_ST_Clt:
        switch (code) {
        case CE_SC_TIMEOUT: return 115;
        case CE_SC_LOW: return 117;
        case CE_SC_HIGH: return 118;
        default: break;
        }
        break;
    case CE_ST_Iat:
        switch (code) {
        case CE_SC_TIMEOUT: return 110;
        case CE_SC_LOW: return 112;
        case CE_SC_HIGH: return 113;
        default: break;
        }
        break;
    case CE_ST_FuelEthanolPercent:
        switch (code) {
        case CE_SC_TIMEOUT: return 176;
        case CE_SC_LOW: return 178;
        case CE_SC_HIGH: return 179;
        default: break;
        }
        break;
    default:
        break;
    }
    return 0;
}

void ce_schk_init(ce_schk *c)
{
    c->ign_on = 0;
    c->should_work = 0;
    c->ign_seen = 0;
    c->burn_seen = 0;
    c->ign_us = 0;
    c->burn_us = 0;
}

void ce_schk_ignition(ce_schk *c, int on, p_u32 now_us)
{
    c->ign_on = (p_u8)(on ? 1 : 0);
    if (on) {
        /* the timer keeps track of how long since the ignition went on */
        c->ign_us = now_us;
        c->ign_seen = 1;
    }
}

void ce_schk_burn(ce_schk *c, p_u32 now_us)
{
    c->burn_us = now_us;
    c->burn_seen = 1;
}

int ce_schk_should_work(const ce_schk *c)
{
    return c->should_work;
}

int ce_schk_slow(ce_schk *c, const ce_sensors *S, p_u32 now_us, ce_sfault *faults, int max)
{
    /* the order of rusEFI's check() list */
    static const p_u8 list[14] = {
        CE_ST_Tps1Primary, CE_ST_Tps1Secondary, CE_ST_Tps1, CE_ST_Tps2Primary, CE_ST_Tps2Secondary,
        CE_ST_Tps2, CE_ST_AcceleratorPedalPrimary, CE_ST_AcceleratorPedalSecondary,
        CE_ST_AcceleratorPedal, CE_ST_Map, CE_ST_Map2, CE_ST_Clt, CE_ST_Iat, CE_ST_FuelEthanolPercent};
    int i, n = 0, obd;
    ce_sres r;
    int should;

    /* not with the ignition off or just turned on (let things settle), and not right after a
       flash burn, which stalls analog reads for a moment: 5 s */
    should = c->ign_on
             && (!c->ign_seen || ce_time_since(now_us, c->ign_us) > 5000000u)
             && (!c->burn_seen || ce_time_since(now_us, c->burn_us) > 5000000u);
    c->should_work = (p_u8)(should ? 1 : 0);
    if (!should)
        return 0;
    for (i = 0; i < 14; i++) {
        if (!ce_sensor_has(&S->reg, list[i]))
            continue;
        r = ce_sensor_get(&S->reg, list[i]);
        if (r.ok)
            continue;
        obd = ce_sens_obd_code(list[i], r.code);
        if (obd != 0 && n < max) {
            faults[n].type = list[i];
            faults[n].code = r.code;
            faults[n].obd = obd;
            n++;
        }
    }
    return n;
}
