/* ce_roll.h - rolling launch control and the shared spark skip update (universal C).
 * Translated from rusEFI firmware/controllers/modules/rolling_launch/rolling_launch.{h,cpp},
 * rolling_launch_state.txt, rolling_launch_engineConfiguration.txt and
 * algo/engine2.cpp (EngineState::updateSparkSkip) at 4185dc5 (rusefi/rusefi),
 * (C) rusEFI contributors, GPL v3. See ce_roll.c for the deviations.
 *
 * Rolling launch: a button-held, captured-RPM hold (through the hard spark limiter) to
 * spool a turbo while the car is moving; fuel is added and timing pulled while held, and
 * on release the hold ends at once while the pulled timing ramps back to zero.
 * A library: settings in ce_roll_cfg, not wired into ce_engine. */
#ifndef CE_ROLL_H
#define CE_ROLL_H

#include "ce_prot.h"

P_BEGIN_DECLS

typedef struct ce_roll_cfg {
    p_bool enabled;             /* rollingLaunchEnabled */
    float  rpm_window;          /* rollingLaunchRpmWindow, rpm */
    float  min_arm_rpm;         /* rollingLaunchMinArmRpm, rpm */
    float  max_rpm;             /* rollingLaunchMaxRpm, rpm */
    float  min_vss;             /* rollingLaunchMinVss, km/h */
    float  timing_retard;       /* rollingLaunchTimingRetard, deg */
    float  fuel_adder_pct;      /* rollingLaunchFuelAdderPercent, % */
    float  ramp_out_s;          /* rollingLaunchRampOutTime, s */
    /* rollingLaunchActivatePin / ...PinMode: the caller reads the pin */
} ce_roll_cfg;

/* rolling_launch_state_s and the private members */
typedef struct ce_roll {
    p_bool lua_state;           /* luaRollingLaunchState (setRollingLaunchTrigger) */
    p_bool switch_state;        /* rollingLaunchSwitchState */
    p_bool active;              /* isRollingLaunchActive: switch or Lua */
    p_bool armed;               /* isRollingLaunchArmed */
    p_bool ramp_active;         /* isRollingLaunchRampActive */
    float  spark_skip_ratio;    /* rollingLaunchSparkSkipRatio */
    float  timing_retard_out;   /* rollingLaunchTimingRetardOut */
    float  ramp_elapsed;        /* rollingLaunchRampElapsed, s */
    float  captured_rpm;        /* capturedRpm */
    float  target_rpm;          /* rollingLaunchTargetRpm */
    p_bool prev_armed;          /* m_prevArmed */
    float  ramp_start_retard;   /* m_rampStartRetard */
    ce_tmr ramp_timer;          /* m_rampTimer */
} ce_roll;

/* setDefaultConfiguration: off; window 500, arm 2500, ceiling 7000, 10 km/h, 10 deg, 5 %, 1 s */
void ce_roll_cfg_defaults(ce_roll_cfg *c);
void ce_roll_init(ce_roll *r);
void ce_roll_reset(ce_roll *r);                 /* reset() */
void ce_roll_engine_stop(ce_roll *r);           /* onEngineStop */
void ce_roll_config_change(ce_roll *r);         /* onConfigurationChange (a burn) */
void ce_roll_lua_reset(ce_roll *r);             /* engine->resetLua: the trigger is cleared */
/* onSlowCallback. rpm / vss: the sensor values with their validity; switch_pin: the
   activation pin read with its mode (false without a pin). */
void ce_roll_slow(ce_roll *r, const ce_roll_cfg *c, p_u32 now_us, p_bool rpm_valid, float rpm,
                  p_bool vss_valid, float vss, p_bool switch_pin);
float ce_roll_spark_skip(const ce_roll *r);                     /* getSparkSkipRatio */
float ce_roll_fuel_coef(const ce_roll *r, const ce_roll_cfg *c);/* getFuelCoefficient */
float ce_roll_timing_retard(const ce_roll *r);                  /* getTimingRetard */

/* EngineState::updateSparkSkip: the soft limiter takes the Lua soft ratio and, when the
   traction skip is not hard, the traction skip; the hard limiter takes the Lua hard ratio,
   the traction skip (when hard) and the launch + shift torque reduction + rolling launch
   ratios (launch only applies to the hard limiter, see issue 6566 in rusEFI) */
void ce_spark_skip_update(ce_spark_lim *soft, ce_spark_lim *hard, p_bool use_hard_skip_in_traction,
                          float lua_soft, float lua_hard, float traction_skip_pct,
                          float launch_ratio, float shift_ratio, float rolling_ratio);

P_END_DECLS
#endif
