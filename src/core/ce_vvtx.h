/* ce_vvtx.h - rusEFI's closed-loop VVT controller, up to 4 cams, as a library (universal C).
 * Translated from rusEFI firmware/controllers/actuators/vvt.cpp / vvt.h and
 * vvt_advanced_*.txt at 4185dc5, (C) rusEFI contributors, GPL v3. One ce_vx per cam (index 0..3 = bank 1 intake, bank 1
 * exhaust, bank 2 intake, bank 2 exhaust); the intake cams share target table 1 and the
 * PID/limits of "cam 0", the exhaust cams table 2 and "cam 1". Advanced mode: base duty
 * from oil pressure and P factor from the distance to target. The settings are the tune's, read in place on every
 * call (step 7, tune revision 9, area vvt: auxPid1 and 2, vvtControlMinRpm, vvtActivationDelayMs, the two tables and
 * their axes, the advanced mode's curves, the VVL controller); ce_p2_vvt_defaults has rusEFI's values (auxPid[0..1],
 * vvtControlMinRpm, vvtActivationDelayMs and the table axes; the tables are zero). The measurements come from a
 * ce_vx_in; the duty comes back in percent. cefi's own single-cam VVT (ce_aux.c, vvt_on) is unchanged: this library
 * is not wired to the engine. */
#ifndef CE_VVTX_H
#define CE_VVTX_H

#include "ce_cfg.h"
#include "ce_fpid.h"

P_BEGIN_DECLS

#define CE_VX_CAMS        4          /* CAM_INPUTS_COUNT */
#define CE_VX_TBL         8          /* VVT_TABLE_SIZE = VVT_TABLE_RPM_SIZE */
#define CE_VX_DIST        9          /* VVT_ADV_DISTANCE_SIZE */
#define CE_VX_OILP        6          /* VVT_ADV_OILP_SIZE */

/* what onConfigurationChange compares: a copy of the settings made before a change (ce_vx_snapshot) */
typedef struct ce_vx_snap {
    ce_fpid_cfg pid[2];              /* auxPid[cam in bank] */
    int advanced;                    /* vvtAdvancedModeEnabled */
    float itermin_intake, itermax_intake, itermin_exhaust, itermax_exhaust;
} ce_vx_snap;
void ce_vx_snapshot(ce_vx_snap *s, const ce_cfg *c);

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
    int index, bank, cam;
    ce_fpid_cfg pid_cfg;             /* the view of this cam type's auxPid the PID reads (CE_FPID_VIEW, every call) */
    ce_fpid pid;
    int initialised;
    int hyst;                        /* m_targetHysteresis state */
    int rpm_ok, clt_ok, running_long_enough;
    float target, output, distance;  /* vvtTarget, vvtOutput, vvtDistance */
    float status_p_term;             /* vvtStatus[index].pTerm after getClosedLoop */
    float status_output;
} ce_vx;

/* VvtController(index) + init() */
void ce_vx_init(ce_vx *v, const ce_cfg *c, int index);
/* onConfigurationChange(): the previous settings (0 = none), a snapshot made before the change */
void ce_vx_config_changed(ce_vx *v, const ce_cfg *c, const ce_vx_snap *previous);
void ce_vx_fast_gates(ce_vx *v, const ce_cfg *c, const ce_vx_in *in);          /* the flag part of onFastCallback */
int  ce_vx_observe(ce_vx *v, const ce_vx_in *in, float *out);
int  ce_vx_setpoint(ce_vx *v, const ce_cfg *c, const ce_vx_in *in, float *out);
float ce_vx_open_loop(float target);                           /* 0 */
float ce_vx_closed_loop(ce_vx *v, const ce_cfg *c, const ce_vx_in *in, float target, float observation);
/* setOutput(): returns the duty to command, % (0 when invalid) */
float ce_vx_set_output(ce_vx *v, int valid, float out);
/* onFastCallback(): gates, setpoint, plant, closed loop; returns the duty, % */
float ce_vx_fast(ce_vx *v, const ce_cfg *c, const ce_vx_in *in);

/* ---- VVL (VTEC-style) controller: rusEFI modules/vvl_controller ---- */
/* the settings are the tune's: vvlControlEnabled and vvlController_fuelAdderPercent ... deactivationRpmWindow (0 =
   a condition is off) */

typedef struct ce_vl_in {
    int rpm_ok; float rpm;
    int tps_ok; float tps;           /* DriverThrottleIntent */
    int clt_ok; float clt;
    int map_ok; float map;
    int lambda_ok; float lambda;     /* Lambda1 */
} ce_vl_in;

typedef struct ce_vl {
    int tps_cond, clt_cond, map_cond, afr_cond, rpm_cond, cond;   /* isVvl...Condition */
    int rpm_exceeded;                /* the MaxLimitWithHysteresis state */
    int relay;                       /* vvlRelay output */
} ce_vl;

void  ce_vl_init(ce_vl *v);
/* onSlowCallback(); the relay state is v->relay */
void  ce_vl_slow(ce_vl *v, const ce_cfg *c, const ce_vl_in *in);
float ce_vl_fuel_coefficient(const ce_vl *v, const ce_cfg *c);
float ce_vl_timing_modifier(const ce_vl *v, const ce_cfg *c);   /* -ignitionRetard while active (feeds ce_igx_in.vvl_modifier) */

P_END_DECLS

#endif
