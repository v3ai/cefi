/* ce_limp.h - limp / protection manager translated from rusEFI (universal C): the
 * allowed-injection and allowed-ignition state with the reason of every cut (rev
 * limiter hard and soft with hysteresis and CLT curve, boost cut, oil pressure after
 * start / running / maximum, injector duty instant and sustained, lambda protection,
 * fault rev limits for a jammed ETB and fatal errors, engine phase, stop request,
 * flood clear, launch cuts, kick-start, Lua, immobilizer, GDI limits).
 * Translated from rusEFI firmware/controllers/limp_manager.{h,cpp} at 4185dc5
 * (rusefi/rusefi), (C) rusEFI contributors, GPL v3. See ce_limp.c for the deviations.
 *
 * A library: the settings are in a ce_limp_cfg (rusEFI's defaults from
 * ce_limp_cfg_defaults), the live values come in a ce_limp_in per call of
 * ce_limp_update(). Nothing here is wired into ce_engine; the tune fields it needs
 * are listed in the port report. */
#ifndef CE_LIMP_H
#define CE_LIMP_H

#include "ce_prot.h"

P_BEGIN_DECLS

/* rusEFI ClearReason, same numbers (fuelIgnCutCodeList in the .ini) */
#define CE_CLR_NONE             0
#define CE_CLR_FATAL            1
#define CE_CLR_SETTINGS         2
#define CE_CLR_HARD_LIMIT       3
#define CE_CLR_ETB_JAM_REVLIM   4
#define CE_CLR_BOOST_CUT        5
#define CE_CLR_OIL_PRESSURE     6
#define CE_CLR_STOP_REQUESTED   7
#define CE_CLR_ETB_PROBLEM      8
#define CE_CLR_LAUNCH_CUT       9
#define CE_CLR_INJ_DUTY         10
#define CE_CLR_FLOOD_CLEAR      11
#define CE_CLR_ENGINE_PHASE     12
#define CE_CLR_KICK_START       13
#define CE_CLR_IGNITION_OFF     14
#define CE_CLR_LUA              15
#define CE_CLR_ACR              16
#define CE_CLR_LAMBDA           17
#define CE_CLR_GDI_COMMS        18
#define CE_CLR_PLEASE_BRAKE     19
#define CE_CLR_FATAL_REVLIM     20
#define CE_CLR_GDI_LIMITS       21
#define CE_CLR_GDI_PUMP         22
#define CE_CLR_IMMOBILIZER      23

/* warnings raised by the last ce_limp_update() (rusEFI warning() calls, one per bit) */
#define CE_LIMPW_ETB_JAM        1u   /* OBD_Throttle_Actuator_Control_Range_Performance_Bank_1 */
#define CE_LIMPW_LEAN           2u   /* OBD_System_Too_Lean_Bank_1 (lambda protection) */
#define CE_LIMPW_BOOST          4u   /* OBD_Engine_Overboost */
#define CE_LIMPW_INJ_DUTY       8u   /* CUSTOM_TOO_LONG_FUEL_INJECTION, duty cycle cut */
#define CE_LIMPW_GDI_TIME       16u  /* CUSTOM_TOO_LONG_FUEL_INJECTION, GDI time (not rate limited) */

#define CE_LIMP_CLT_N   4   /* CLT_LIMITER_CURVE_SIZE */
#define CE_LIMP_OILMIN_N 8
#define CE_LIMP_OILMAX_N 4

/* Settings; the member comments give rusEFI's field names. */
typedef struct ce_limp_cfg {
    p_bool is_injection_enabled;    /* isInjectionEnabled */
    p_bool is_ignition_enabled;     /* isIgnitionEnabled */
    p_bool use_clt_rpm_limit;       /* useCltBasedRpmLimit */
    float  rpm_hard_limit;          /* rpmHardLimit, rpm */
    float  rpm_hard_limit_hyst;     /* rpmHardLimitHyst, rpm */
    p_bool cut_fuel_on_hard_limit;  /* cutFuelOnHardLimit */
    p_bool cut_spark_on_hard_limit; /* cutSparkOnHardLimit */
    float  soft_limit_retard;       /* rpmSoftLimitTimingRetard, deg */
    float  soft_limit_fuel_added;   /* rpmSoftLimitFuelAdded, % */
    float  clt_limit_bins[CE_LIMP_CLT_N];   /* cltRevLimitRpmBins, degC */
    float  clt_limit_rpm[CE_LIMP_CLT_N];    /* cltRevLimitRpm, rpm */
    float  boost_cut_pressure;      /* boostCutPressure, kPa; 0 = off */
    float  boost_cut_hyst;          /* boostCutPressureHyst, kPa */
    float  min_oil_after_start;     /* minOilPressureAfterStart, kPa; 0 = off */
    p_bool enable_oil_protect;      /* enableOilPressureProtect */
    float  min_oil_timeout;         /* minimumOilPressureTimeout, s */
    float  max_oil_timeout;         /* maxOilPressureTimeout, s */
    float  min_oil_bins[CE_LIMP_OILMIN_N];  /* minimumOilPressureBins, rpm */
    float  min_oil_values[CE_LIMP_OILMIN_N];/* minimumOilPressureValues, kPa */
    float  max_oil_bins[CE_LIMP_OILMAX_N];  /* maximumOilPressureBins, rpm */
    float  max_oil_values[CE_LIMP_OILMAX_N];/* maximumOilPressureValues, kPa; 0 = off */
    float  inj_duty_instant;        /* maxInjectorDutyInstant, % */
    float  inj_duty_sustained;      /* maxInjectorDutySustained, % */
    float  inj_duty_sustained_timeout; /* maxInjectorDutySustainedTimeout, s */
    p_bool cylinder_cleanup;        /* isCylinderCleanupEnabled */
    p_bool kick_start_cranking;     /* kickStartCranking */
    float  gdi_t_hold_tot;          /* mc33_t_hold_tot, ms (GDI only) */
} ce_limp_cfg;

/* Live inputs of one update. Sensor values with a *_valid flag follow rusEFI's
   SensorResult (the value is ignored when not valid). */
typedef struct ce_limp_in {
    p_u32  now_us;
    float  rpm;
    p_bool running;             /* rpmCalculator.isRunning() */
    float  secs_since_start;    /* rpmCalculator.getSecondsSinceEngineStart() */
    p_bool ignition_on;         /* the ignition switch (rusEFI: only used on the ECU, not in unit tests) */
    p_bool clt_valid;  float clt;
    p_bool map_valid;  float map;
    p_bool oil_present;         /* Sensor::hasSensor(OilPressure) */
    p_bool oil_valid;  float oil;
    float  intent;              /* DriverThrottleIntent, % (0 when invalid) */
    float  inj_duty;            /* getInjectorDutyCycle(rpm), % */
    float  inj_duration_ms;     /* engineState.injectionDuration, ms (GDI limit) */
    p_bool is_gdi;              /* isGdiEngine() */
    p_bool gdi_comms_lost;      /* external GDI module: externalGdiCanBusComms older than 1 s */
    p_bool lambda_cut;          /* lambdaMonitor.isCut() */
    p_bool phase_synced;        /* triggerState.hasSynchronizedPhase() */
    p_bool phase_sync_required; /* noFiringUntilVvtSync() || the board hook */
    p_bool engine_stop;         /* shutdownController.isEngineStop() */
    p_bool lua_ign_cut;
    p_bool lua_fuel_cut;
    p_bool immobilizer_block;
    p_bool launch_fuel_cut;     /* launchController.isLaunchFuelRpmRetardCondition() */
    p_bool launch_spark_cut;    /* launchController.isLaunchSparkRpmRetardCondition() */
} ce_limp_in;

/* A permission and why it is cleared (rusEFI Clearable) */
typedef struct ce_clearable {
    p_bool value;
    int    reason;
} ce_clearable;

typedef struct ce_limp {
    ce_hyst   rev_hyst;
    ce_hyst   boost_hyst;
    ce_hyst   duty_hyst;
    int       fault_limit_set;      /* m_faultRevLimit is not INT32_MAX */
    int       fault_rev_limit;
    int       rpm_limit_reason;
    ce_clearable allow_etb, allow_inj, allow_ign, allow_trig;   /* latched until reboot */
    ce_clearable t_inj, t_ign;      /* transient: rebuilt by every update */
    p_bool    had_oil_after_start;
    p_bool    checked_oil_after_start;
    p_bool    no_oil_after_start;
    float     rev_limit, resume_rpm;
    float     timing_retard, fuel_correction;
    ce_tmr    last_cut, last_warning, duty_sustained, low_oil, high_oil;
    unsigned  warn;                 /* CE_LIMPW_* of the last update */
} ce_limp;

void ce_limp_cfg_defaults(ce_limp_cfg *c);
void ce_limp_init(ce_limp *l);
/* LimpManager::updateState */
void ce_limp_update(ce_limp *l, const ce_limp_cfg *c, const ce_limp_in *in);
/* LimpManager::updateRevLimit (called by ce_limp_update; exposed for tests) */
void ce_limp_update_rev_limit(ce_limp *l, const ce_limp_cfg *c, p_bool clt_valid, float clt,
                              float rpm);
void ce_limp_report_etb_jammed(ce_limp *l);
void ce_limp_fatal_error(ce_limp *l);

/* allowInjection() / allowIgnition(): returns the permission, *reason the ClearReason */
p_bool ce_limp_allow_injection(const ce_limp *l, int *reason);
p_bool ce_limp_allow_ignition(const ce_limp *l, int *reason);
/* etb_ignore_jam: engine->etbIgnoreJamProtection override */
p_bool ce_limp_allow_etb(const ce_limp *l, p_bool etb_ignore_jam);
p_bool ce_limp_allow_trigger(const ce_limp *l);
float ce_limp_timing_retard(const ce_limp *l, const ce_limp_cfg *c);   /* getLimitingTimingRetard */
float ce_limp_fuel_correction(const ce_limp *l, const ce_limp_cfg *c); /* getLimitingFuelCorrection */
float ce_limp_time_since_cut(const ce_limp *l, p_u32 now_us);          /* getTimeSinceAnyCut */

P_END_DECLS
#endif
