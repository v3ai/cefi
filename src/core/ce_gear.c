/* ce_gear.c - detected gear from the engine rpm to vehicle speed ratio (universal C).
 * Translated from rusEFI firmware/controllers/modules/gear_detector/gear_detector.cpp (and
 * .h) at 4185dc5, (C) rusEFI contributors, GPL v3. The class becomes a struct that reads the
 * sensors through the registry; deviations are marked "cefi:". */
#include "ce_gear.h"
#include "ce_fmath.h"

static float gear_ratio_at(const ce_gear *G, int i)
{
    return (float)G->cfg->gear_ratio[i] / 100.0f;
}

void ce_gear_defaults(ce_gear_cfg *c)
{
    c->total_gears = 0;
    c->gear_ratio = 0;
    c->rev_per_km = 1000.0f;
    c->final_ratio = 100;
    c->use_oss = 0;
    c->rpm_src_iss = 0;
    c->slip_enabled = 0;
    c->slip_src_iss = 0;
    c->slip_min_vss = 5;
    c->clutch_down_pin = 0;
    c->clutch_up_pin = 0;
}

void ce_gear_init(ce_gear *G, const ce_gear_cfg *cfg, ce_sreg *reg)
{
    int i;

    G->cfg = cfg;
    G->reg = reg;
    ce_sens_init_stored(&G->sens, CE_ST_DetectedGear, 0);     /* get() never times out */
    for (i = 0; i < CE_GEAR_MAX; i++)
        G->thresholds[i] = 0.0f;
    G->ratio = 0.0f;
    G->slip_percent = 0.0f;
    G->slip_valid = 0;
    G->gear = 0;
    G->inited = 0;
    G->errors = 0;
}

int ce_gear_configure(ce_gear *G)
{
    const ce_gear_cfg *c = G->cfg;
    int n = c->total_gears;
    int i, err = CE_GEAR_OK;

    if (n == 0)
        return CE_GEAR_OK;             /* no gears, nothing to do here */
    if (n > CE_GEAR_MAX) {
        G->errors++;
        return CE_GEAR_E_COUNT;
    }
    for (i = 0; i < n; i++) {
        if (!(gear_ratio_at(G, i) > 0.0f)) {
            G->errors++;
            return CE_GEAR_E_RATIO;
        }
    }
    for (i = 0; i < n - 1; i++) {
        /* threshold i is the threshold between gears i and i + 1 */
        float a = gear_ratio_at(G, i);
        float b = gear_ratio_at(G, i + 1);

        if (a <= b) {
            G->errors++;               /* rusEFI goes on after this criticalError */
            if (err == CE_GEAR_OK)
                err = CE_GEAR_E_ORDER;
        }
        /* geometric mean; cefi: ce_fsqrt (a few ulp, not libm's sqrtf) */
        G->thresholds[i] = ce_fsqrt(a * b);
    }
    /* Register(): the gear reads 0 until the first update */
    if (ce_sens_register(G->reg, &G->sens))
        ce_sens_set_valid(&G->sens, (float)G->gear, G->sens.last_us);
    return err;
}

int ce_gear_from_ratio(const ce_gear *G, float ratio)
{
    const ce_gear_cfg *c = G->cfg;
    int n = c->total_gears;
    int gear;

    /* NaN makes every comparison below false, otherwise falling through to first gear */
    if (!ce_fisfinite(ratio))
        return 0;
    if (n == 0)
        return 0;                      /* no gears, we only have neutral */
    if (n > CE_GEAR_MAX)
        n = CE_GEAR_MAX;               /* cefi: a rejected configuration must not read past the table */
    /* 1.5x first gear is neutral or clutch slip or something */
    if (ratio > gear_ratio_at(G, 0) * 1.5f)
        return 0;
    /* 0.66x top gear is coasting with engine off or something */
    if (ratio < gear_ratio_at(G, n - 1) * 0.66f)
        return 0;
    gear = n;
    while (gear > 1) {
        if (ratio < G->thresholds[gear - 2])
            break;
        gear--;
    }
    return gear;
}

static float driveshaft_rpm(const ce_gear *G)
{
    const ce_gear_cfg *c = G->cfg;
    float kph, wheel_rpm;

    if (c->use_oss) {
        /* OSS is measured at the transmission output: it already is driveshaft rpm */
        return ce_sensor_or_zero(G->reg, CE_ST_OutputShaftSpeed);
    }
    kph = ce_sensor_or_zero(G->reg, CE_ST_VehicleSpeed);
    if (kph < 3.0f)
        return 0.0f;                   /* too slow to determine the gearbox ratio, avoid div/0 */
    /* km/h * rev/km * (1 h / 60 min) = wheel rpm, then the final drive to the driveshaft */
    wheel_rpm = kph * c->rev_per_km * (1.0f / 60.0f);
    return wheel_rpm * ((float)c->final_ratio / 100.0f);
}

static float gearbox_ratio(const ce_gear *G)
{
    const ce_gear_cfg *c = G->cfg;
    float drv = driveshaft_rpm(G);
    float eng;

    if (!(drv > 0.0f) && !(drv < 0.0f) && !ce_fisnan(drv))   /* driveshaftRpm == 0; NaN divides on */
        return 0.0f;
    if (c->use_oss)
        eng = ce_sensor_or_zero(G->reg, c->rpm_src_iss ? CE_ST_InputShaftSpeed : CE_ST_Rpm);
    else if (ce_sensor_has(G->reg, CE_ST_InputShaftSpeed))
        eng = ce_sensor_or_zero(G->reg, CE_ST_InputShaftSpeed);
    else
        eng = ce_sensor_or_zero(G->reg, CE_ST_Rpm);
    return eng / drv;
}

float ce_gear_rpm_in_gear(const ce_gear *G, int gear)
{
    if (gear <= 0 || gear > G->cfg->total_gears || gear > CE_GEAR_MAX)
        return 0.0f;
    /* ideal engine rpm is the driveshaft speed times the gear ratio */
    return driveshaft_rpm(G) * gear_ratio_at(G, gear - 1);
}

static void compute_slip(ce_gear *G)
{
    const ce_gear_cfg *c = G->cfg;
    ce_sres vss, act;
    float expected, min_vss;

    G->slip_percent = 0.0f;
    G->slip_valid = 0;
    if (!c->slip_enabled || G->gear == 0 || !ce_fisfinite(G->ratio))
        return;
    /* only the explicit output shaft path guarantees an output-shaft reference */
    if (!c->use_oss)
        return;
    vss = ce_sensor_get(G->reg, CE_ST_VehicleSpeed);
    min_vss = c->slip_min_vss ? (float)c->slip_min_vss : 5.0f;
    if (!vss.ok || !ce_fisfinite(vss.v) || vss.v < min_vss)
        return;
    act = ce_sensor_get(G->reg, c->slip_src_iss ? CE_ST_InputShaftSpeed : CE_ST_Rpm);
    if (!act.ok || !ce_fisfinite(act.v) || act.v < 0.0f)
        return;
    expected = ce_gear_rpm_in_gear(G, G->gear);
    if (!ce_fisfinite(expected) || expected <= 0.0f)
        return;
    G->slip_percent = 100.0f * (act.v / expected - 1.0f);
    G->slip_valid = 1;
}

void ce_gear_update(ce_gear *G, p_u32 now_us, int clutch_down, int clutch_up)
{
    const ce_gear_cfg *c = G->cfg;

    if (!G->inited) {
        (void)ce_gear_configure(G);
        G->inited = 1;
    }
    if (c->clutch_down_pin || c->clutch_up_pin) {
        /* clutch disengaged: the drivetrain is disconnected, the ratio is meaningless */
        if ((c->clutch_down_pin && clutch_down) || (c->clutch_up_pin && !clutch_up)) {
            G->ratio = 0.0f;
            G->gear = 0;
            G->slip_percent = 0.0f;
            G->slip_valid = 0;
            ce_sens_set_valid(&G->sens, 0.0f, now_us);
            return;
        }
    }
    G->ratio = gearbox_ratio(G);
    G->gear = (p_u8)ce_gear_from_ratio(G, G->ratio);
    compute_slip(G);
    ce_sens_set_valid(&G->sens, (float)G->gear, now_us);
}
