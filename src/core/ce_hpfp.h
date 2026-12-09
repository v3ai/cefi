/* ce_hpfp.h - high pressure fuel pump (GDI) controller (universal C).
 *
 * A camshaft-driven constant displacement pump; the rail pressure is controlled by
 * closing a spill valve part-way up each cam lobe. This is rusEFI's
 * high_pressure_fuel_pump.cpp (rusefi/rusefi 4185dc5): the requested pump stroke
 * fraction (injected fuel replaced, plus a compensation table, plus a P+I loop on
 * the rail pressure error) goes through the pump's lobe profile to a valve angle,
 * and each lobe gets one valve-on event (at lobe peak - angle - deadtime) and one
 * valve-off event (activation angle later).
 *
 * It is a library: nothing here reads the tune page or touches a pin. The settings
 * are a ce_hpfp_cfg (ce_hpfp_defaults gives rusEFI's defaults); the platform fills
 * a ce_hpfp_in every 5 ms and calls ce_hpfp_fast(), then schedules the events it
 * hands back by engine angle and calls ce_hpfp_event() when each fires.
 * Angles are float degrees in the 720-degree cycle (360 for a two stroke). */
#ifndef CE_HPFP_H
#define CE_HPFP_H

#include "port.h"

P_BEGIN_DECLS

#define CE_HPFP_LOBE_PROFILE_SIZE 16   /* HPFP_LOBE_PROFILE_SIZE */
#define CE_HPFP_DEADTIME_SIZE      8   /* HPFP_DEADTIME_SIZE */
#define CE_HPFP_TARGET_SIZE       10   /* HPFP_TARGET_SIZE */
#define CE_HPFP_COMP_SIZE         10   /* HPFP_COMPENSATION_SIZE (load axis) */
#define CE_HPFP_COMP_RPM_SIZE     10   /* HPFP_COMPENSATION_RPM_SIZE */

/* WIRING CONTRACT for the platform:
 *  - ce_hpfp_fast() (5 ms task) and ce_hpfp_event() (angle scheduler, ISR/scheduler
 *    context) read and write the same ce_hpfp. This relies on aligned 32-bit float/int
 *    stores being atomic, and on h->running being set only before the event chain starts.
 *    Fields shared with the event context: running, lobe_index, activation_phase,
 *    deactivation_phase, deadangle, and the controller's output/target state.
 *  - After the first event, h->running stays 1 and only the event chain continues. The
 *    platform must never drop the pending HPFP event (rusEFI's TriggerScheduler keeps it
 *    pending); if it does (stop, desync, reschedule), it must clear h->running so the next
 *    ce_hpfp_fast() restarts the chain. rusEFI's m_running is volatile.
 *  - GDI also needs: a cam sync requirement for ignition (limp_manager.cpp criticalError
 *    "For GDI please configure CAM and require sync for ignition") and the setGDIFueling
 *    preset (sequential injection, IPT_High, ICM_SensedRailPressure, reference 10000 kPa,
 *    0.2 ms lag, injectionPhase -200), to be done with the tune page work.
 */

/* hpfp_cam_e: which cam drives the pump (its VVT position shifts the lobes) */
#define CE_HPFP_CAM_NONE 0
#define CE_HPFP_CAM_IN1  1
#define CE_HPFP_CAM_EX1  2
#define CE_HPFP_CAM_IN2  3
#define CE_HPFP_CAM_EX2  4

#define CE_HPFP_FUEL_DENSITY 0.72f     /* g/cc, rusEFI fuelDensity */
#define CE_HPFP_PERIOD_MS    5.0f      /* FAST_CALLBACK_PERIOD_MS (200 Hz) */
#define CE_HPFP_MIN_RPM      60.0f     /* rpm_spinning_cutoff */

/* The tune fields (rusEFI names in the comments; types and units: see the report). */
typedef struct ce_hpfp_cfg {
    int   cam_lobes;                   /* hpfpCamLobes, lobes per cam revolution; 0 = no pump */
    int   cam;                         /* hpfpCam, CE_HPFP_CAM_* */
    int   peak_pos;                    /* hpfpPeakPos, deg ATDC of the first lobe peak */
    int   min_angle;                   /* hpfpMinAngle, deg: below this the valve is not used */
    int   activation_angle;            /* hpfpActivationAngle, deg the valve stays on */
    float pump_volume;                 /* hpfpPumpVolume, cc per lobe; <= 0 = no pump */
    float pid_p;                       /* hpfpPidP, %/kPa */
    float pid_i;                       /* hpfpPidI, %/kPa/lobe */
    float target_decay;                /* hpfpTargetDecay, kPa/s: fastest target fall */
    int   cylinders;                   /* cylindersCount (the engine's, not a pump setting) */
    float lobe_qty[CE_HPFP_LOBE_PROFILE_SIZE];     /* hpfpLobeProfileQuantityBins, % of stroke */
    float lobe_angle[CE_HPFP_LOBE_PROFILE_SIZE];   /* hpfpLobeProfileAngle, deg */
    float dead_volts[CE_HPFP_DEADTIME_SIZE];       /* hpfpDeadtimeVoltsBins */
    float dead_ms[CE_HPFP_DEADTIME_SIZE];          /* hpfpDeadtimeMS */
    float target[CE_HPFP_TARGET_SIZE][CE_HPFP_TARGET_SIZE];  /* hpfpTarget [load][rpm], kPa */
    float target_load[CE_HPFP_TARGET_SIZE];        /* hpfpTargetLoadBins */
    float target_rpm[CE_HPFP_TARGET_SIZE];         /* hpfpTargetRpmBins */
    float comp[CE_HPFP_COMP_SIZE][CE_HPFP_COMP_RPM_SIZE];    /* hpfpCompensation [cc/lobe][rpm], % */
    float comp_load[CE_HPFP_COMP_SIZE];            /* hpfpCompensationLoadBins, cc/lobe */
    float comp_rpm[CE_HPFP_COMP_RPM_SIZE];         /* hpfpCompensationRpmBins */
} ce_hpfp_cfg;

/* One 5 ms sample of what the controller reads. */
typedef struct ce_hpfp_in {
    float rpm;
    int   vbatt_ok;
    float vbatt;                       /* V; without it 12 V is used (VBAT_FALLBACK_VALUE) */
    float load;                        /* the target table's load axis: MAP, or the throttle
                                          intent for alpha-N (rusEFI getLoad()) */
    float injection_mass_g;            /* engineState.injectionMass[0] */
    int   fp_ok;
    float fp_kpa;                      /* SensorType::FuelPressureHigh */
    int   valve_ok;                    /* the valve output exists (hpfpValvePin set) */
    float vvt[2][2];                   /* VVT position [bank][intake 0 / exhaust 1], deg */
    float cycle_deg;                   /* 720, or 360 for a two stroke */
} ce_hpfp_in;

#define CE_HPFP_EV_OFF 0
#define CE_HPFP_EV_ON  1

/* An event to schedule. absolute: at `angle` of the engine cycle (rusEFI's
   TriggerScheduler); otherwise `angle` degrees after the moment of the event that
   just fired (rusEFI's scheduleByAngle). */
typedef struct ce_hpfp_ev {
    int   kind;
    int   absolute;
    float angle;
} ce_hpfp_ev;

/* Controller state; the live-data fields are rusEFI's high_pressure_fuel_pump_s. */
typedef struct ce_hpfp {
    float requested_pump;              /* m_requested_pump, deg (without deadtime) */
    float fuel_requested_percent;
    float fuel_requested_percent_pi;
    int   no_valve;                    /* noValve */
    int   angle_above_min;             /* angleAboveMin */
    int   is_active;                   /* isHpfpActive */
    int   valve_state;                 /* HpfpValveState */
    float pressure_target_kpa;         /* m_pressureTarget_kPa */
    float p_control_percent;           /* hpfp_p_control_percent */
    float i_control_percent;           /* hpfp_i_control_percent */
    int   next_lobe;                   /* nextLobe */
    float di_next_start;               /* valve activation angle */
    float activation_phase;            /* HpfdActivationPhase, -1 unknown */
    float deactivation_phase;          /* HpfdDeactivationPhase, -1 unknown */
    float deadangle;                   /* m_deadangle, solenoid deadtime in deg */
    int   lobe_index;                  /* HpfpLobe::m_lobe_index */
    int   running;                     /* m_running: events are being scheduled */
} ce_hpfp;

/* rusEFI's interpolate3d (clamped, NaN gives the first bin): table[row (y bin)][col (x bin)],
   as the flat array table[row * nx + col]. Also used by ce_gdi.c. */
float ce_hpfp_interp3(const float *table, const float *ybins, int ny, float y, const float *xbins,
                      int nx, float x);

/* ensureArrayIsAscending: every value finite and strictly increasing. P_TRUE when so. */
p_bool ce_hpfp_axes_ok(const float *axis, int n);

/* The same with an explicit row stride (table[row * stride + col]); ny, nx >= 2. */
float ce_hpfp_interp3s(const float *table, int stride, const float *ybins, int ny, float y,
                       const float *xbins, int nx, float x);

/* rusEFI's firmware defaults (setDefaultHPFP, setGdiDefaults, and the Bosch HDEV 5 lobe
   profile of setBoschHDEV_5_injectors): 3 lobes, 0.29 cc, P 0.01, I 0.0003, target 5000 kPa
   everywhere, zero compensation and deadtime. rusEFI's unit tests start from no pump
   (cam_lobes 0) instead; tests/test_hpfp.c does the same. */
void ce_hpfp_defaults(ce_hpfp_cfg *c);
void ce_hpfp_init(ce_hpfp *h);
/* engine_controller.cpp validateGdi() plus the HPFP axis checks of validateConfig: with
   lobes set, the last hpfpLobeProfileAngle must equal 360 / lobes (integer division) and
   hpfpCompensationRpmBins, hpfpDeadtimeVoltsBins, hpfpLobeProfileQuantityBins,
   hpfpTargetRpmBins and hpfpTargetLoadBins must ascend. P_FALSE = rusEFI's criticalError /
   rejected tune. No lobes: always P_TRUE (as validateGdi; rusEFI checks the axes only for
   a GDI engine). */
p_bool ce_hpfp_validate(const ce_hpfp_cfg *c);

/* isGdiEngine(): lobes set, and (on the real controller) the valve pin exists */
p_bool ce_hpfp_is_gdi(const ce_hpfp_cfg *c, p_bool valve_ok);

/* HpfpLobe::findNextLobe: the angle of the next lobe's top; steps h->lobe_index */
float ce_hpfp_next_lobe(ce_hpfp *h, const ce_hpfp_cfg *c, const ce_hpfp_in *in);
/* HpfpQuantity::calcFuelPercent: pump stroke % needed to replace the injected fuel,
   plus the compensation table */
float ce_hpfp_fuel_percent(const ce_hpfp_cfg *c, const ce_hpfp_in *in, float rpm);
/* HpfpQuantity::calcPI: the target tracking and the P+I term (as a percent), updates h */
float ce_hpfp_pi(ce_hpfp *h, const ce_hpfp_cfg *c, const ce_hpfp_in *in, float rpm,
                 float calc_fuel_percent);
/* HpfpQuantity::pumpAngleFuel: the valve angle (deg before lobe peak) for the stroke */
float ce_hpfp_pump_angle(ce_hpfp *h, const ce_hpfp_cfg *c, const ce_hpfp_in *in, float rpm);
/* HpfpController::resetQuantity */
void ce_hpfp_reset_quantity(ce_hpfp *h);

/* HpfpController::onFastCallback, every 5 ms. Returns P_TRUE and fills *ev when the
   pump has just started and its first event must be scheduled. */
p_bool ce_hpfp_fast(ce_hpfp *h, const ce_hpfp_cfg *c, const ce_hpfp_in *in, ce_hpfp_ev *ev);
/* HpfpController::scheduleNextCycle. P_FALSE (and running cleared) without a valve. */
p_bool ce_hpfp_next_event(ce_hpfp *h, const ce_hpfp_cfg *c, const ce_hpfp_in *in, ce_hpfp_ev *ev);
/* pinTurnOn / pinTurnOff: the event fired at engine phase `phase` (-1 if unknown).
   The caller drives the valve pin to (kind == ON). Returns the next event to schedule
   (after an ON the OFF, after an OFF the next lobe's); P_FALSE only without a valve. */
p_bool ce_hpfp_event(ce_hpfp *h, const ce_hpfp_cfg *c, const ce_hpfp_in *in, int kind,
                     float phase, ce_hpfp_ev *next);

P_END_DECLS

#endif /* CE_HPFP_H */
