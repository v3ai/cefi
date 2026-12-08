/* ce_boostx.h - rusEFI's boost controller as a library (universal C).
 * Translated from rusEFI at 4185dc5 (files named below), (C) rusEFI contributors, GPL v3.
 * Translated from rusEFI firmware/controllers/actuators/boost_control.cpp at 4185dc5.
 * Open loop table (rpm x load axis) with CLT/IAT multipliers, two open-loop blends and
 * a gear adder; closed loop target table with two blends and CLT/IAT adders; PID on MAP
 * with the minimum rpm/TPS/MAP gates, the safe duty and Lua hooks. Nothing here touches
 * the engine or the tune page: settings come from a ce_bx_cfg (ce_bx_defaults() fills
 * rusEFI's defaults), the sensors from a ce_bx_in, and the duty comes back in percent.
 * cefi's own boost control (ce_aux.c, boost_mode) is unchanged. */
#ifndef CE_BOOSTX_H
#define CE_BOOSTX_H

#include "ce_ctlf.h"

P_BEGIN_DECLS

#define CE_BX_N       8              /* BOOST_RPM_COUNT = BOOST_LOAD_COUNT */
#define CE_BX_CURVE   5              /* BOOST_CURVE_SIZE */
#define CE_BX_BLENDS  2              /* BOOST_BLEND_COUNT */
#define CE_BX_GEARS   10             /* TCU_GEAR_COUNT */

typedef struct ce_bx_cfg {
    int closed_loop;                 /* boostType == CLOSED_LOOP */
    int enabled;                     /* isBoostControlEnabled */
    int pin_ok;                      /* boostControlPin valid (solenoid mode) */
    float safe_duty;                 /* boostControlSafeDutyCycle, % */
    float min_rpm, min_tps, min_map; /* boostControlMinRpm / MinTps / MinMap */
    float min_cl_map;                /* minimumBoostClosedLoopMap */
    float rpm_bins[CE_BX_N];         /* boostRpmBins */
    float open_load_bins[CE_BX_N];   /* boostOpenLoopLoadBins */
    float closed_load_bins[CE_BX_N]; /* boostClosedLoopLoadBins */
    float open_tbl[CE_BX_N * CE_BX_N];    /* boostTableOpenLoop [load][rpm], % */
    float closed_tbl[CE_BX_N * CE_BX_N];  /* boostTableClosedLoop [load][rpm], target */
    float clt_corr_bins[CE_BX_CURVE], clt_corr[CE_BX_CURVE];     /* cltBoostCorr (multiplier) */
    float iat_corr_bins[CE_BX_CURVE], iat_corr[CE_BX_CURVE];
    float clt_add_bins[CE_BX_CURVE], clt_add[CE_BX_CURVE];       /* cltBoostAdder (target adder) */
    float iat_add_bins[CE_BX_CURVE], iat_add[CE_BX_CURVE];
    ce_blend_cfg open_blend[CE_BX_BLENDS];     /* boostOpenLoopBlends */
    ce_blend_cfg closed_blend[CE_BX_BLENDS];   /* boostClosedLoopBlends */
    float gear_adder[CE_BX_GEARS];   /* gearBasedOpenLoopBoostAdder, % (index gear + 1) */
    ce_fpid_cfg pid;                 /* boostPid */
    float fast_dt;                   /* FAST_CALLBACK_PERIOD_MS / 1000: 0.005 on rusEFI */
    int cl_wrap;                     /* 1: the closed loop part wraps like rusEFI's int8 channel
                                        (beyond +-64 %); 0: it saturates. cefi-only setting */
} ce_bx_cfg;

/* what the controller reads (Sensor::get...) */
typedef struct ce_bx_in {
    float rpm;
    float tps1;                      /* Tps1 getOrZero (the min-TPS gate) */
    int intent_ok; float intent;     /* DriverThrottleIntent: closed loop setpoint axis */
    int ol_ok; float ol_axis;        /* readGppwmChannel(boostOpenLoopYAxis) */
    int map_ok; float map;           /* manifold pressure, kPa */
    int clt_ok; float clt;
    int iat_ok; float iat;
    float gear;                      /* DetectedGear getOrZero */
    /* blend parameters: readGppwmChannel() of each blend, in order */
    int ol_param_ok[CE_BX_BLENDS]; float ol_param[CE_BX_BLENDS];
    int ol_yo_ok[CE_BX_BLENDS]; float ol_yo[CE_BX_BLENDS];
    int cl_param_ok[CE_BX_BLENDS]; float cl_param[CE_BX_BLENDS];
    int cl_yo_ok[CE_BX_BLENDS]; float cl_yo[CE_BX_BLENDS];
} ce_bx_in;

typedef struct ce_bx {
    const ce_bx_cfg *cfg;
    ce_fpid pid;
    int init_done;                   /* hasInitBoost */
    int should_reset_pid;
    float lua_target_add, lua_target_mult, lua_open_add;
    /* boost_control_s state */
    int is_plant_valid, is_not_closed_loop, is_tps_invalid, is_zero_rpm, is_below_cl_threshold;
    int rpm_too_low, tps_too_low, map_too_low, is_boost_controlled;
    float open_loop_part, closed_loop_part, control_target, output, open_loop_y_axis;
    float blend_cl_out[CE_BX_BLENDS], blend_ol_out[CE_BX_BLENDS];
} ce_bx;

/* rusEFI's defaults (setDefaultBoostParameters, BoostController::setDefaultConfiguration), except
   cl_wrap = 0 (saturate; rusEFI's int8 wrap is cl_wrap = 1);
   the tables get setRpmTableBin / setLinearCurve and the closed loop table = load bin */
void ce_bx_defaults(ce_bx_cfg *c);
/* init(): cfg must outlive the controller */
void ce_bx_init(ce_bx *b, const ce_bx_cfg *cfg);
void ce_bx_reset_lua(ce_bx *b);
/* onConfigurationChange(): the pid settings changed (previous pid cfg) */
void ce_bx_config_changed(ce_bx *b, const ce_fpid_cfg *previous);

/* the ClosedLoopController steps; each returns 1 and fills *out, or 0 for "unexpected" */
int ce_bx_observe(ce_bx *b, const ce_bx_in *in, float *out);
int ce_bx_setpoint(ce_bx *b, const ce_bx_in *in, float *out);
int ce_bx_open_loop(ce_bx *b, const ce_bx_in *in, float *out);
int ce_bx_closed_loop(ce_bx *b, const ce_bx_in *in, float target, float map, float *out);
/* setOutput(): percent in (valid) or the safe duty (!valid); returns the duty to command, % */
float ce_bx_set_output(ce_bx *b, int valid, float out);
/* onFastCallback(): the gates and the whole chain; returns the duty to command, %
   (and 0 before init) */
float ce_bx_fast(ce_bx *b, const ce_bx_in *in);

P_END_DECLS

#endif
