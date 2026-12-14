/* ce_gdi.h - the GDI specifics around the pump and the driver chip (universal C):
 * the external rusEFI GDI module over CAN (the frames rusEFI sends and receives), the
 * two limp reasons (GdiComms, GdiLimits), the fuel pressure dependent injector flow
 * (HPFP manual compensation, flow linearization, the sensed-rail pressure ratio) and
 * the glue from the tune's mc33_* settings to the PT2001 driver.
 *
 * Translated from rusEFI 4185dc5 (see ce_gdi.c). A library on the one tune: the mc33_* settings, the mass compensation, the
 * flow linearization and the deadtime tables are rusEFI's own fields (ce_p2_gdi.h, ce_p2_fuel2.h), read in place. The platform
 * feeds it CAN frames and the injector model's inputs, and applies what it returns. The high pressure sensor
 * (FuelPressureHigh) is the sensor registry's (ce_sensp.c: highPressureFuel_*); the external module's pressure frame and the
 * SENT GM sensor have their registrations below. */
#ifndef CE_GDI_H
#define CE_GDI_H

#include "ce_pt2001.h"
#include "ce_cfg.h"
#include "ce_sens.h"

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

/* ClearReason codes: CE_CLR_GDI_COMMS (18) and CE_CLR_GDI_LIMITS (21) of ce_limp.h (rusEFI's limp manager), the one enum */

/* the PT2001 driver's settings from the tune's mc33_* fields: milliamps to amps (see ce_pt2001.c). A derived view, built at
   configure time and on a tune change */
void ce_gdi_pt2001_cfg(const ce_cfg *c, ce_pt2001_cfg *out);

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
p_bool ce_gdi_comms_ok(const ce_gdi_comms *g, p_u32 now_ms, p_bool is_gdi, const ce_cfg *c);
/* limp_manager.cpp: GdiLimits. P_FALSE = cut fuel: the injection is longer than the
   driver can hold (rusEFI compares the pulse in ms to mc33_t_hold_tot as stored, a
   microsecond field: the same comparison here). */
p_bool ce_gdi_limits_ok(p_bool is_gdi, float injection_ms, const ce_cfg *c);
/* both, in rusEFI's order: 0, or CE_CLR_GDI_COMMS, or CE_CLR_GDI_LIMITS */
int ce_gdi_cut_reason(const ce_gdi_comms *g, p_u32 now_ms, p_bool is_gdi, const ce_cfg *c, float injection_ms);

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
void ce_gdi_tx_tick(ce_gdi_tx *t, const ce_cfg *c, p_u32 *id, unsigned char data[7]);

/* ---- injector flow against fuel pressure */
#define CE_GDI_MC_SIZE 8            /* HPFP_FUEL_MASS_COMPENSATION_SIZE */
#define CE_GDI_LIN_SIZE 2           /* FLOW_LINEARIZATION_*_SIZE */

/* InjectorModelWithConfig::getInjectionDuration, the HPFP manual branch: the multiplier
   applied to the fuel mass before the base duration is computed (hpfpFuelMassCompensation, in
   place on the tune). 1 when there is no high pressure sensor reading (the caller then uses
   the plain duration). */
float ce_gdi_mass_comp(const ce_cfg *c, p_bool fp_ok, float fp_kpa, float mass_g);
/* the mass compensation axes strictly increasing (engine_controller.cpp) */
p_bool ce_gdi_flow_validate(const ce_cfg *c);
/* the linearization table (injectorFlowLinearization, in place): the pulse width in ms straight from pressure and mass.
   fp_ok false: the reference pressure (fuelReferencePressure) is used. Like rusEFI's
   getInjectionDuration, 0 (no injection) when mass_g is not positive (or NaN): the table
   is not looked at, so the caller need not guard it. */
float ce_gdi_flow_lin_ms(const ce_cfg *c, p_bool fp_ok, float fp_kpa, float mass_g);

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
   (InjectorModelWithConfig::updateState / getDeadtime; injector_battLagCorr* of the fuel2 area) */
#define CE_GDI_LAG_PRESS 2          /* VBAT_INJECTOR_CURVE_PRESSURE_SIZE */
#define CE_GDI_LAG_BATT  8          /* VBAT_INJECTOR_CURVE_SIZE */
#define CE_GDI_VBAT_FALLBACK 12.0f  /* VBAT_FALLBACK_VALUE */

/* the slow-update state: pressureCorrectionReference and m_pressureStateUpdated */
typedef struct ce_gdi_lag {
    float ref_kpa;
    int   updated;
} ce_gdi_lag;

void ce_gdi_lag_init(ce_gdi_lag *l);
/* The deadtime lookup pressure: the injector differential pressure, else the configured
   fuelReferencePressure (also in ICM_None / no sensor: pass diff_ok false); plus MAP (or
   101.325 kPa without) when useAbsolutePressureForLagTime. */
float ce_gdi_lag_ref(p_bool diff_ok, float diff_kpa, float ref_kpa, int abs_for_lag,
                     p_bool map_ok, float map_kpa);
/* updateState: store the reference (the slow sensor update; the reference pressure and the absolute-pressure bit are the tune's) */
void ce_gdi_lag_update(ce_gdi_lag *l, const ce_cfg *c, p_bool diff_ok, float diff_kpa, p_bool map_ok, float map_kpa);
/* getDeadtime in ms. Before the first ce_gdi_lag_update the lookup uses the pressure
   built from the configured reference (and MAP) alone, as rusEFI does, instead of the
   zero-initialized state. vbatt_ok false: 12 V. */
float ce_gdi_deadtime_ms(const ce_cfg *c, const ce_gdi_lag *l, p_bool map_ok, float map_kpa, p_bool vbatt_ok, float vbatt);

/* the proxy sensor FuelPressureInjector: injectorPressureType 0 = low, 1 = high */
p_bool ce_gdi_injector_pressure(int type, p_bool high_ok, float high_kpa, p_bool low_ok,
                                float low_kpa, float *out);

/* ---- the high pressure sensor sources besides the analog one the sensor layer registers (init_fluid_pressure.cpp) */

/* the external module's rail pressure (the Lua script's Sensor:set on FuelPressureHigh): a stored sensor with a 1000 ms timeout;
   ce_gdi_pressure_rx's value goes in with ce_gdi_hp_can_post. Register it (ce_sens_register) instead of the analog one. */
void ce_gdi_hp_can_init(ce_sens *s);
void ce_gdi_hp_can_post(ce_sens *s, float kpa, p_u32 now_us);
/* the SENT GM fuel pressure sensor (FuelHighPressureSentType = GM type): the converter's calibration (SentGmFuelSensor: 200 ->
   1 bar, 283 -> 10 bar, limited to 0 .. 1000 bar... as init_fluid_pressure.cpp), for a ce_cv_lin, fed the average of the two
   signals every frame (ce_sens_post_raw). The sensor layer registers it in place of the analog sensor (ce_sensp.c:
   sent_fuel_high), ce_extdev.c feeds it from the decoder (ce_sent.c) */
void ce_gdi_hp_sent_conv(ce_cv_lin *c);
/* SentGmFuelSensor::read: the status nibble and the two signals from the payload nibbles
   (nibbles[0] status, [1..3] sig0 MSB first, [4..6] sig1 LSB first) */
void ce_gdi_gm_read(const unsigned char nibbles[7], int *stat, int *sig0, int *sig1);
/* SentGmFuelSensor::gm_GetPressure, in 0.001 atm */
long ce_gdi_gm_pressure(long sig0, long sig1);   /* long: 12-bit signals times 100 overflow a 16-bit int */

/* ---- what the channels show: the pump's state (ce_hpfp), the sensor's reading, the driver and the module */
struct ce_hpfp;
typedef struct ce_gdi_out {
    const struct ce_hpfp *h;    /* the pump controller (0: its channels are zero) */
    p_bool fp_ok;               /* FuelPressureHigh readable */
    float fp_kpa;               /* highFuelPressure */
    float fp_raw_v;             /* rawHighFuelPressure, volts */
    unsigned status;            /* gdiStatusFlags: CE_GDIS_* */
} ce_gdi_out;

#define CE_GDIS_DRIVER_READY  0x0001u    /* the PT2001 driver is up */
#define CE_GDIS_MODULE_ALIVE  0x0002u    /* the external module's alive frame is fresh */
#define CE_GDIS_CUT_COMMS     0x0004u    /* the fuel is cut: GdiComms */
#define CE_GDIS_CUT_LIMITS    0x0008u    /* the fuel is cut: GdiLimits */

P_END_DECLS

#endif /* CE_GDI_H */
