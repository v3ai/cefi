/* ce_boostx.h - rusEFI's boost controller as a library (universal C).
 * Translated from rusEFI firmware/controllers/actuators/boost_control.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 * Open loop table (rpm x load axis) with CLT/IAT multipliers, two open-loop blends and
 * a gear adder; closed loop target table with two blends and CLT/IAT adders; PID on MAP
 * with the minimum rpm/TPS/MAP gates, the safe duty and Lua hooks. The settings are the tune's, read in place on
 * every call (step 7, tune revision 9, area boost: boostType, isBoostControlEnabled, the gates, the two tables and
 * their axes, the temperature curves, the gear adders and boostPid; the four open and closed loop blends are the
 * blend area's, ce_blend.h); ce_p2_boost_defaults has rusEFI's values (setDefaultBoostParameters,
 * BoostController::setDefaultConfiguration). The sensors come from a ce_bx_in and the duty comes back in percent.
 * cefi's own boost control (ce_aux.c, boost_mode) is unchanged: this library is not wired to the engine. */
#ifndef CE_BOOSTX_H
#define CE_BOOSTX_H

#include "ce_cfg.h"
#include "ce_fpid.h"
#include "ce_blend.h"

P_BEGIN_DECLS

#define CE_BX_N       8              /* BOOST_RPM_COUNT = BOOST_LOAD_COUNT */
#define CE_BX_CURVE   5              /* BOOST_CURVE_SIZE */
#define CE_BX_BLENDS  2              /* BOOST_BLEND_COUNT */
#define CE_BX_GEARS   10             /* TCU_GEAR_COUNT */

/* FAST_CALLBACK_PERIOD_MS / 1000: 0.005 on rusEFI */
#define CE_BX_FAST_DT 0.005f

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
    /* the blends' parameters and y axes: readGppwmChannel() */
    ce_blend_read_fn rd; void *rd_ctx;
    int pin_ok;                      /* boostControlPin is valid (solenoid mode): the platform's pin_boost */
} ce_bx_in;

typedef struct ce_bx {
    ce_fpid_cfg pid_cfg;             /* the view of boostPid the PID reads (CE_FPID_VIEW, every call) */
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

/* init() */
void ce_bx_init(ce_bx *b, const ce_cfg *c);
void ce_bx_reset_lua(ce_bx *b);
/* onConfigurationChange(): the pid settings changed (previous pid cfg) */
void ce_bx_config_changed(ce_bx *b, const ce_cfg *c, const ce_fpid_cfg *previous);

/* the ClosedLoopController steps; each returns 1 and fills *out, or 0 for "unexpected" */
int ce_bx_observe(ce_bx *b, const ce_cfg *c, const ce_bx_in *in, float *out);
int ce_bx_setpoint(ce_bx *b, const ce_cfg *c, const ce_bx_in *in, float *out);
int ce_bx_open_loop(ce_bx *b, const ce_cfg *c, const ce_bx_in *in, float *out);
int ce_bx_closed_loop(ce_bx *b, const ce_cfg *c, const ce_bx_in *in, float target, float map, float *out);
/* setOutput(): percent in (valid) or the safe duty (!valid); returns the duty to command, % */
float ce_bx_set_output(ce_bx *b, const ce_cfg *c, int valid, float out);
/* onFastCallback(): the gates and the whole chain; returns the duty to command, %
   (and 0 before init) */
float ce_bx_fast(ce_bx *b, const ce_cfg *c, const ce_bx_in *in);

P_END_DECLS

#endif
