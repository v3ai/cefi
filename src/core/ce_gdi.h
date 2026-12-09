/* ce_gdi.h - the GDI specifics around the pump and the driver chip (universal C):
 * the external rusEFI GDI module over CAN (the frames rusEFI sends and receives), the
 * two limp reasons (GdiComms, GdiLimits), the fuel pressure dependent injector flow
 * (HPFP manual compensation, flow linearization, the sensed-rail pressure ratio) and
 * the glue from the tune's mc33_* settings to the PT2001 driver.
 *
 * Translated from rusEFI 4185dc5 (see ce_gdi.c). Library only: the platform feeds it
 * CAN frames and the injector model's inputs, and applies what it returns. */
#ifndef CE_GDI_H
#define CE_GDI_H

#include "ce_pt2001.h"

P_BEGIN_DECLS

/* libfirmware can_common.h */
#define CE_GDI4_BASE_ADDRESS   0xBB20UL     /* extended id; status frame, configs at +1 .. +5 */
#define CE_GDI4_CHANGE_ADDRESS 0xBB30UL     /* base + 0x10: the ECU's settings frames, +0 .. +4 */
#define CE_GDI4_MAGIC          0x67         /* data[7] of the module's alive frame */
#define CE_GDI4_CAN_SET_TAG    0x78         /* data[0] of the ECU's settings frames */
#define CE_GDI4_CAN_SET_DLC    7
#define CE_GDI4_PRESSURE_ID    0xBB26UL     /* gdi8-pressure-input.lua */
#define CE_GDI4_PRESSURE_MAGIC 0xDE         /* data[7] of the pressure frame */
#define CE_GDI4_FIXED_POINT    128.0f       /* currents are sent as A * 128 */
#define CE_GDI4_TX_KINDS       5            /* settings frame kinds, one per 100 ms tick */

/* ClearReason codes (limp_manager.h; the fuelIgnCutCodeList of the .ini) */
#define CE_CLEAR_GDI_COMMS   18
#define CE_CLEAR_GDI_LIMITS  21

/* the mc33_* tune fields, in the tune's units (rusEFI names in the comments) */
typedef struct ce_gdi_cfg {
    int   external_module;      /* externalRusEfiGdiModule */
    int   hvolt;                /* mc33_hvolt, V */
    int   i_boost;              /* mc33_i_boost, mA */
    int   i_peak;               /* mc33_i_peak, mA */
    int   i_hold;               /* mc33_i_hold, mA */
    int   t_min_boost;          /* mc33_t_min_boost, us */
    int   t_max_boost;          /* mc33_t_max_boost, us */
    int   t_peak_off;           /* mc33_t_peak_off, us */
    int   t_peak_tot;           /* mc33_t_peak_tot, us */
    int   t_bypass;             /* mc33_t_bypass, us */
    int   t_hold_off;           /* mc33_t_hold_off, us */
    int   t_hold_tot;           /* mc33_t_hold_tot, us (the limp check compares ms, see below) */
    float hpfp_i_peak;          /* mc33_hpfp_i_peak, A */
    float hpfp_i_hold;          /* mc33_hpfp_i_hold, A */
    int   hpfp_i_hold_off;      /* mc33_hpfp_i_hold_off, us */
    int   hpfp_max_hold;        /* mc33_hpfp_max_hold, ms */
} ce_gdi_cfg;

/* rusEFI's defaults for the GDI module (setBoschHDEV_5_injectors) */
void ce_gdi_defaults(ce_gdi_cfg *c);
/* the PT2001 driver's settings from the tune's: milliamps to amps (see ce_pt2001.c) */
void ce_gdi_pt2001_cfg(const ce_gdi_cfg *c, ce_pt2001_cfg *out);

/* ---- the module's alive frame and the GdiComms limp */
typedef struct ce_gdi_comms {
    p_u32 last_ms;              /* externalGdiCanBusComms: the last alive frame */
    int   seen;                 /* an alive frame was received since boot */
} ce_gdi_comms;

void ce_gdi_comms_init(ce_gdi_comms *g);
/* controllers/can/can_rx.cpp: an extended frame with id GDI4_BASE_ADDRESS and 0x67 in
   its last byte resets the timer. data points at 8 bytes (a shorter frame is zero padded). */
void ce_gdi_comms_rx(ce_gdi_comms *g, p_u32 now_ms, p_u32 id, int extended,
                     const unsigned char *data);
/* limp_manager.cpp: GdiComms. P_FALSE = cut fuel: a GDI engine with the external module
   whose module has been silent for more than a second. */
p_bool ce_gdi_comms_ok(const ce_gdi_comms *g, p_u32 now_ms, p_bool is_gdi, int external_module);
/* limp_manager.cpp: GdiLimits. P_FALSE = cut fuel: the injection is longer than the
   driver can hold (rusEFI compares the pulse in ms to mc33_t_hold_tot as stored, a
   microsecond field: the same comparison here). */
p_bool ce_gdi_limits_ok(p_bool is_gdi, float injection_ms, int t_hold_tot);
/* both, in rusEFI's order: 0, or CE_CLEAR_GDI_COMMS, or CE_CLEAR_GDI_LIMITS */
int ce_gdi_cut_reason(const ce_gdi_comms *g, p_u32 now_ms, p_bool is_gdi, const ce_gdi_cfg *c,
                      float injection_ms);

/* ---- frames from the module (gdi4-communication.lua, gdi8-pressure-input.lua) */
typedef struct ce_gdi_status {
    int   got;                  /* bit n: the config frame n + 1 (BASE + n + 1) was seen */
    float boost_voltage;        /* V */
    float boost_current;        /* A */
    int   t_boost_min, t_boost_max;
    float peak_current;         /* A */
    int   t_peak_duration, t_peak_off, t_bypass;
    float hold_current;         /* A */
    int   t_hold_off, t_hold_duration;
    float pump_peak_current;    /* A */
    float pump_hold_current;    /* A */
    int   fw_year, fw_month, fw_day;
} ce_gdi_status;

void ce_gdi_status_init(ce_gdi_status *s);
/* a frame from the module: ids BASE + 1 .. BASE + 5. Returns P_TRUE when it was one of ours. */
p_bool ce_gdi_status_rx(ce_gdi_status *s, p_u32 id, int extended, const unsigned char *data);
/* the pressure frame (id CE_GDI4_PRESSURE_ID, last byte 0xDE): P_TRUE and *kpa when valid.
   The Lua script posts u16 * 10 to FuelPressureHigh, which is in kPa. */
p_bool ce_gdi_pressure_rx(p_u32 id, int extended, const unsigned char *data, float *kpa);

/* ---- frames to the module: one per 100 ms tick, five kinds in rotation */
typedef struct ce_gdi_tx {
    int counter;                /* the script's tick counter */
    unsigned char buf[7];       /* data_set_settings */
} ce_gdi_tx;

void ce_gdi_tx_init(ce_gdi_tx *t);
/* One tick (the script's onTick at 10 Hz): fills the frame (id, 7 data bytes); send it as
   extended, DLC 7, on the bus the module is on. The data bytes persist between ticks as
   the script's table does: kind 4 sets bytes 1..4 and leaves 5..6 as kind 3 set them. */
void ce_gdi_tx_tick(ce_gdi_tx *t, const ce_gdi_cfg *c, p_u32 *id, unsigned char data[7]);

/* ---- injector flow against fuel pressure */
#define CE_GDI_MC_SIZE 8            /* HPFP_FUEL_MASS_COMPENSATION_SIZE */
#define CE_GDI_LIN_MAX 16           /* FLOW_LINEARIZATION_*_SIZE is 2 in rusEFI; any up to this */

typedef struct ce_gdi_flow_cfg {
    /* ICM_HPFP_Manual_Compensation: the fuel mass multiplier */
    float mc[CE_GDI_MC_SIZE][CE_GDI_MC_SIZE];       /* hpfpFuelMassCompensation [bar][mg] */
    float mc_mass_mg[CE_GDI_MC_SIZE];               /* hpfpFuelMassCompensationFuelMass */
    float mc_bar[CE_GDI_MC_SIZE];                   /* hpfpFuelMassCompensationFuelPressure */
    /* useInjectorFlowLinearizationTable */
    int   lin_rows, lin_cols;
    float lin[CE_GDI_LIN_MAX][CE_GDI_LIN_MAX];      /* injectorFlowLinearization [bar][mg], ms */
    float lin_mass_mg[CE_GDI_LIN_MAX];              /* injectorFlowLinearizationFuelMassBins */
    float lin_bar[CE_GDI_LIN_MAX];                  /* injectorFlowLinearizationPressureBins */
} ce_gdi_flow_cfg;

void ce_gdi_flow_defaults(ce_gdi_flow_cfg *c);
/* InjectorModelWithConfig::getInjectionDuration, the HPFP manual branch: the multiplier
   applied to the fuel mass before the base duration is computed. 1 when there is no
   high pressure sensor reading (the caller then uses the plain duration). */
float ce_gdi_mass_comp(const ce_gdi_flow_cfg *c, p_bool fp_ok, float fp_kpa, float mass_g);
/* the mass compensation axes strictly increasing and finite (engine_controller.cpp) */
p_bool ce_gdi_flow_validate(const ce_gdi_flow_cfg *c);
/* the linearization table: the pulse width in ms straight from pressure and mass.
   fp_ok false: the reference pressure is used (fuelReferencePressure). Like rusEFI's
   getInjectionDuration, 0 (no injection) when mass_g is not positive (or NaN): the table
   is not looked at, so the caller need not guard it. */
float ce_gdi_flow_lin_ms(const ce_gdi_flow_cfg *c, p_bool fp_ok, float fp_kpa, float ref_kpa,
                         float mass_g);

/* fuelPressureSensorMode */
#define CE_FPM_ABSOLUTE     0
#define CE_FPM_GAUGE        1
#define CE_FPM_DIFFERENTIAL 2
/* getFuelDifferentialPressure for ICM_FixedRailPressure: reference + baro - MAP
   (MAP missing: 101.325 kPa) */
float ce_gdi_diff_pressure_fixed(float ref_kpa, float baro_kpa, p_bool map_ok, float map_kpa);
/* getFuelDifferentialPressure for ICM_SensedRailPressure: injector delta-P in kPa;
   P_FALSE when it cannot be known (sensor or MAP failed). baro_kpa is the barometric
   pressure already validated by the caller (outside 50..120: 101.325). */
p_bool ce_gdi_diff_pressure(int mode, p_bool fps_ok, float fps_kpa, p_bool map_ok, float map_kpa,
                            float baro_kpa, float *out);
/* getInjectorFlowRatio for the sensed-rail mode: sqrt(deltaP / reference); 1 when the
   delta-P is unknown or not positive, or the reference below 50 kPa */
float ce_gdi_flow_ratio(p_bool diff_ok, float diff_kpa, float ref_kpa);

/* ---- injector deadtime against battery voltage and fuel pressure
   (InjectorModelWithConfig::updateState / getDeadtime) */
#define CE_GDI_LAG_PRESS 2          /* VBAT_INJECTOR_CURVE_PRESSURE_SIZE */
#define CE_GDI_LAG_BATT  8          /* VBAT_INJECTOR_CURVE_SIZE */
#define CE_GDI_VBAT_FALLBACK 12.0f  /* VBAT_FALLBACK_VALUE */

typedef struct ce_gdi_lag_cfg {
    float press_kpa[CE_GDI_LAG_PRESS];              /* battLagCorrPressBins (tune: 0.1 kPa steps) */
    float batt_v[CE_GDI_LAG_BATT];                  /* battLagCorrBattBins */
    float ms[CE_GDI_LAG_PRESS][CE_GDI_LAG_BATT];    /* battLagCorrTable [pressure][vbatt] (0.01 ms) */
    int   abs_for_lag;                              /* useAbsolutePressureForLagTime */
} ce_gdi_lag_cfg;

/* the slow-update state: pressureCorrectionReference and m_pressureStateUpdated */
typedef struct ce_gdi_lag {
    float ref_kpa;
    int   updated;
} ce_gdi_lag;

/* rusEFI's defaults (injector_default / INJECTOR_BATT_LAG_CURR, the 2 x 8 table) */
void ce_gdi_lag_defaults(ce_gdi_lag_cfg *c);
/* strictly increasing, finite axes (the injector tables are not axis-checked by rusEFI's
   validateConfig; cefi checks them as the interpolation needs it) */
p_bool ce_gdi_lag_validate(const ce_gdi_lag_cfg *c);
void ce_gdi_lag_init(ce_gdi_lag *l);
/* The deadtime lookup pressure: the injector differential pressure, else the configured
   fuelReferencePressure (also in ICM_None / no sensor: pass diff_ok false); plus MAP (or
   101.325 kPa without) when useAbsolutePressureForLagTime. */
float ce_gdi_lag_ref(p_bool diff_ok, float diff_kpa, float ref_kpa, int abs_for_lag,
                     p_bool map_ok, float map_kpa);
/* updateState: store the reference (the slow sensor update, same arguments as above) */
void ce_gdi_lag_update(ce_gdi_lag *l, p_bool diff_ok, float diff_kpa, float ref_kpa,
                       int abs_for_lag, p_bool map_ok, float map_kpa);
/* getDeadtime in ms. Before the first ce_gdi_lag_update the lookup uses the pressure
   built from the configured reference (and MAP) alone, as rusEFI does, instead of the
   zero-initialized state. vbatt_ok false: 12 V. */
float ce_gdi_deadtime_ms(const ce_gdi_lag_cfg *c, const ce_gdi_lag *l, float ref_kpa,
                         p_bool map_ok, float map_kpa, p_bool vbatt_ok, float vbatt);

/* the proxy sensor FuelPressureInjector: injectorPressureType 0 = low, 1 = high */
p_bool ce_gdi_injector_pressure(int type, p_bool high_ok, float high_kpa, p_bool low_ok,
                                float low_kpa, float *out);

P_END_DECLS

#endif /* CE_GDI_H */
