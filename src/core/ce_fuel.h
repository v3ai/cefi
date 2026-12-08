/* ce_fuel.h - fuel models translated from rusEFI (universal C): charge temperature,
 * intake-air fuel correction, wall wetting, injector small-pulse non-linearity, WOT
 * enrichment, the separate idle VE table, cranking TPS multiplier, the barometric
 * correction and the trip
 * computer (fuel used, distance, run time).
 *
 * The pure functions below are the rusEFI math, in single-precision float, with
 * rusEFI's operation order (so its unit tests give the same numbers). The ce_fx_*
 * glue that wires them into ce_engine_slow() is declared in ce_engine.h, because it
 * takes the engine; see ce_fuel.c for the translation notes and every deviation.
 * The reference is rusefi/rusefi 4185dc5. */
#ifndef CE_FUEL_H
#define CE_FUEL_H

#include "ce_cfg.h"

P_BEGIN_DECLS

/* tchg_mode */
#define CE_TCHG_OFF      0   /* cefi: the charge is at the intake air temperature */
#define CE_TCHG_RPM_TPS  1   /* rusEFI TCHARGE_MODE_RPM_TPS */
#define CE_TCHG_AIR      2   /* rusEFI TCHARGE_MODE_AIR_INTERP */
#define CE_TCHG_TABLE    3   /* rusEFI TCHARGE_MODE_AIR_INTERP_TABLE */
/* inj_nl_mode */
#define CE_INJNL_NONE    0
#define CE_INJNL_POLY    1   /* rusEFI INJ_PolynomialAdder */
#define CE_INJNL_FORD    2   /* rusEFI INJ_FordModel */

/* ---- rusEFI interpolation (libfirmware interpolation.h, util/math/interpolation.cpp) */
/* interpolate2d: clamped at both ends; NaN gives the first value */
float ce_fx_interp(const float *bins, const float *vals, int n, float x);
/* interpolateClamped: x1 < x2 assumed */
float ce_fx_interp_clamped(float x1, float y1, float x2, float y2, float x);
/* interpolateMsg: the line through two points, not clamped (x1 == x2 gives y1) */
float ce_fx_interp_line(float x1, float y1, float x2, float y2, float x);
/* limitRateOfChange (util/efilib.cpp) */
float ce_fx_rate_limit(float new_v, float old_v, float incr_per_s, float decr_per_s, float secs);
/* expf_taylor (libfirmware rusefi_math.cpp): 4 Taylor terms about -1; 0.818 below -2 */
float ce_fx_expf_taylor(float x);

/* ---- charge temperature (controllers/math/speed_density.cpp) */
/* IFuelComputer::getTChargeCoefficient. airflow: the engine's air flow, kg/h. */
float ce_fx_tcharge_coef(const ce_cfg *c, float rpm, float tps, float airflow_kgh);
/* IFuelComputer::getTCharge, C. *coef gets the coefficient (-1 when not computed). */
float ce_fx_tcharge(const ce_cfg *c, int clt_ok, float clt, int iat_ok, float iat, float rpm,
                    float tps, float airflow_kgh, float *coef);

/* ---- wall wetting (controllers/algo/wall_fuel.cpp) */
typedef struct ce_wall {
    float film;          /* wallFuel: fuel on the port walls (the caller's mass unit) */
    float corr;          /* wallFuelCorrection: last commanded - desired */
} ce_wall;
void  ce_fx_wall_reset(ce_wall *w);
/* WallFuel::adjust: the mass to inject for `desired`; updates the film. Disabled: the
   desired mass, film untouched. */
float ce_fx_wall_adjust(ce_wall *w, int enable, float alpha, float beta, float desired);
/* WallFuelController::computeTau / computeBeta / onFastCallback: the model parameters
   for this engine state. Returns enable. */
float ce_fx_wall_tau(const ce_cfg *c, int clt_ok, float clt, int map_ok, float map);
float ce_fx_wall_beta(const ce_cfg *c, int clt_ok, float clt, int map_ok, float map);
int   ce_fx_wall_params(const ce_cfg *c, int cranking, float rpm, int clt_ok, float clt, int map_ok,
                        float map, float *alpha, float *beta);

/* ---- injector small-pulse non-linearity (controllers/algo/fuel/injector_model.cpp) */
/* InjectorModelBase::correctInjectionPolynomial: coef[8], ms */
float ce_fx_inj_poly(const float *coef, float below_ms, float base_ms);
/* the INJ_FordModel branch of getBaseDurationImpl: mass g, flows g/s (already times the
   flow ratio), break point g; returns ms */
float ce_fx_inj_ford(float mass_g, float flow_gs, float small_flow_gs, float bp_g);

/* ---- barometric correction (controllers/algo/fuel_math.cpp getBaroCorrection) */
/* table[pressure][rpm], 4 x 4; 1 when the result is NaN or below 0.01 */
float ce_fx_baro_corr(const float *table, const float *kpa_bins, const float *rpm_bins, float kpa, float rpm);

/* ---- trip computer (controllers/modules/trip_odometer) */
typedef struct ce_trip {
    p_u32 grams;         /* m_consumedGrams */
    float grams_rem;     /* m_consumedRemainder */
    float rate;          /* m_rate, g/s */
    p_u32 meters;        /* m_distanceMeters */
    float meters_rem;    /* m_distanceRemainder */
    p_u32 ign_s, run_s;  /* m_ignitionOnSeconds, m_engineRunningSeconds */
    p_u32 ms_acc;        /* ms toward the next whole second */
} ce_trip;
void  ce_fx_trip_reset(ce_trip *t);
/* TripOdometer::consumeFuel, without the rate (cefi computes it from the rpm) */
void  ce_fx_trip_fuel(ce_trip *t, float grams);
/* TripOdometer::onSlowCallback for dt_ms: distance, ignition-on and running seconds */
void  ce_fx_trip_tick(ce_trip *t, p_u32 dt_ms, float kmh, int running);

/* ---- engine-side state of these models (inside ce_engine) */
typedef struct ce_fuelst {
    /* charge temperature */
    float tchg;          /* sd.tCharge, C */
    float tchg_coef;     /* sdTcharge_coff */
    int tchg_have;       /* sd.tChargeK != 0 */
    int tchg_clt_seen, tchg_iat_seen;
    p_s32 tchg10;        /* the charge temperature used for the air mass, 0.1 C */
    p_s32 iat_corr10;    /* IAT fuel correction, 0.1 % (1000 = none) */
    p_s32 baro_corr10;   /* barometric fuel correction, 0.1 % (1000 = none) */
    /* wall wetting */
    ce_wall wall;        /* mass in grams */
    int ww_on;
    float ww_alpha, ww_beta;
    float ww_desired_g;  /* fuel asked of the model this loop, per cylinder per cycle, g */
    float ww_cmd_g;      /* what the model commands for it, g */
    p_u32 crank_us;      /* cranking pulse before the injector correction, us */
    p_u32 cyc_acc;       /* rpm x ms since the last engine cycle (120000 = one cycle) */
    /* WOT enrichment */
    int wot_active;
    p_u32 wot_start_ms;
    float wot_time, wot_afr;
    /* trip */
    ce_trip trip;
    float cycle_g;       /* fuel injected per engine cycle, all cylinders, g */
} ce_fuelst;

void ce_fx_init(ce_fuelst *f);

P_END_DECLS

#endif /* CE_FUEL_H */
