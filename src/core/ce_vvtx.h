/* ce_vvtx.h - rusEFI's closed-loop VVT controller, up to 4 cams, as a library (universal C).
 * Translated from rusEFI at 4185dc5 (files named below), (C) rusEFI contributors, GPL v3.
 * Translated from rusEFI firmware/controllers/actuators/vvt.cpp / vvt.h and
 * vvt_advanced_*.txt at 4185dc5. One ce_vx per cam (index 0..3 = bank 1 intake, bank 1
 * exhaust, bank 2 intake, bank 2 exhaust); the intake cams share target table 1 and the
 * PID/limits of "cam 0", the exhaust cams table 2 and "cam 1". Advanced mode: base duty
 * from oil pressure and P factor from the distance to target. Settings come from a
 * ce_vx_cfg (ce_vx_defaults() = rusEFI's auxPid[0..1], vvtControlMinRpm,
 * vvtActivationDelayMs and the table axes; the tables are zero), the measurements from a ce_vx_in; the duty comes back
 * in percent. cefi's own single-cam VVT (ce_aux.c, vvt_on) is unchanged. */
#ifndef CE_VVTX_H
#define CE_VVTX_H

#include "ce_ctlf.h"

P_BEGIN_DECLS

#define CE_VX_CAMS        4          /* CAM_INPUTS_COUNT */
#define CE_VX_TBL         8          /* VVT_TABLE_SIZE = VVT_TABLE_RPM_SIZE */
#define CE_VX_DIST        9          /* VVT_ADV_DISTANCE_SIZE */
#define CE_VX_OILP        6          /* VVT_ADV_OILP_SIZE */

typedef struct ce_vx_cfg {
    float min_rpm;                   /* vvtControlMinRpm */
    float min_clt;                   /* vvtControlMinClt */
    float activation_delay_ms;       /* vvtActivationDelayMs */
    int invert_intake, invert_exhaust;   /* invertVvtControlIntake / Exhaust */
    int advanced;                    /* vvtAdvancedModeEnabled */
    float itermin_intake, itermax_intake;     /* vvtIntake_iTermMin / Max */
    float itermin_exhaust, itermax_exhaust;   /* vvtExhaust_iTermMin / Max */
    ce_fpid_cfg pid[2];              /* auxPid[cam in bank] */
    float tbl[2][CE_VX_TBL * CE_VX_TBL];      /* vvtTable1/2 [load][rpm], deg */
    float tbl_load[2][CE_VX_TBL];    /* vvtTable1/2LoadBins */
    float tbl_rpm[2][CE_VX_TBL];     /* vvtTable1/2RpmBins */
    float adv_dist_bins[2][CE_VX_DIST], adv_pfactor[2][CE_VX_DIST];   /* [0] intake, [1] exhaust */
    float adv_oil_bins[2][CE_VX_OILP], adv_duty[2][CE_VX_OILP];
} ce_vx_cfg;

typedef struct ce_vx_in {
    float rpm;                       /* getOrZero(Rpm) */
    float clt;                       /* getOrZero(Clt) */
    float secs_since_start;          /* getSecondsSinceEngineStart */
    float load;                      /* getFuelingLoad() */
    int plant_ok;                    /* isVvtPositionFresh */
    float plant;                     /* getVVTPosition(bank, cam), degrees */
    float oil_pressure;              /* getOrZero(OilPressure), kPa */
} ce_vx_in;

typedef struct ce_vx {
    const ce_vx_cfg *cfg;
    int index, bank, cam;
    ce_fpid pid;
    int initialised;
    int hyst;                        /* m_targetHysteresis state */
    int rpm_ok, clt_ok, running_long_enough;
    float target, output, distance;  /* vvtTarget, vvtOutput, vvtDistance */
    float status_p_term;             /* vvtStatus[index].pTerm after getClosedLoop */
    float status_output;
} ce_vx;

void ce_vx_defaults(ce_vx_cfg *c);
/* VvtController(index) + init(): the tables are ready in cfg */
void ce_vx_init(ce_vx *v, const ce_vx_cfg *cfg, int index);
/* onConfigurationChange(): the previous settings (0 = none), a copy made before the change */
void ce_vx_config_changed(ce_vx *v, const ce_vx_cfg *previous);
void ce_vx_fast_gates(ce_vx *v, const ce_vx_in *in);          /* the flag part of onFastCallback */
int  ce_vx_observe(ce_vx *v, const ce_vx_in *in, float *out);
int  ce_vx_setpoint(ce_vx *v, const ce_vx_in *in, float *out);
float ce_vx_open_loop(float target);                           /* 0 */
float ce_vx_closed_loop(ce_vx *v, const ce_vx_in *in, float target, float observation);
/* setOutput(): returns the duty to command, % (0 when invalid) */
float ce_vx_set_output(ce_vx *v, int valid, float out);
/* onFastCallback(): gates, setpoint, plant, closed loop; returns the duty, % */
float ce_vx_fast(ce_vx *v, const ce_vx_in *in);

/* ---- VVL (VTEC-style) controller: rusEFI modules/vvl_controller ---- */
typedef struct ce_vl_cfg {
    int enabled;                     /* vvlControlEnabled */
    float fuel_adder_percent;        /* vvlController.fuelAdderPercent */
    float ignition_retard;           /* ignitionRetard, deg */
    float minimum_tps, minimum_clt, maximum_map, maximum_afr;   /* 0 = condition off */
    float activation_rpm, deactivation_rpm, deactivation_rpm_window;
} ce_vl_cfg;

typedef struct ce_vl_in {
    int rpm_ok; float rpm;
    int tps_ok; float tps;           /* DriverThrottleIntent */
    int clt_ok; float clt;
    int map_ok; float map;
    int lambda_ok; float lambda;     /* Lambda1 */
} ce_vl_in;

typedef struct ce_vl {
    const ce_vl_cfg *cfg;
    int tps_cond, clt_cond, map_cond, afr_cond, rpm_cond, cond;   /* isVvl...Condition */
    int rpm_exceeded;                /* the MaxLimitWithHysteresis state */
    int relay;                       /* vvlRelay output */
} ce_vl;

void  ce_vl_defaults(ce_vl_cfg *c);
void  ce_vl_init(ce_vl *v, const ce_vl_cfg *cfg);
/* onSlowCallback(); the relay state is v->relay */
void  ce_vl_slow(ce_vl *v, const ce_vl_in *in);
float ce_vl_fuel_coefficient(const ce_vl *v);
float ce_vl_timing_modifier(const ce_vl *v);   /* -ignitionRetard while active (feeds ce_igx_in.vvl_modifier) */

P_END_DECLS

#endif
