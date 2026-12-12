/* ce_rcan.h - sensors that get their value from CAN frames, in the sensor registry
 * (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/sensors/can_sensor.h (CanSensor, ObdCanSensor),
 *   firmware/controllers/can/can_listener.h, can_rx.cpp (the listener list),
 *   can_tx.cpp (CanWrite::PeriodicTask: the request round robin),
 *   firmware/controllers/sensors/impl/{AemXSeriesLambda,AemXSeriesEgt}.{h,cpp},
 *   firmware/init/sensor/{init_can_sensors,init_egt,init_lambda}.cpp (the CAN parts),
 *   firmware/controllers/can/wideband_firmware/for_rusefi/wideband_can.h.
 *
 * A "CanListener" becomes a ce_rcan_l with function pointers (accept, decode, request),
 * "inheriting" structs have it as their first member. One ce_rcan is the listener list
 * (rusEFI keeps it in canListeners_head). Everything lives in caller storage, no heap.
 * Every sensor is a stored sensor of the registry (ce_sens.h) with rusEFI's timeouts, so
 * the rest of the engine reads it with ce_sensor_get(). It is the CAN counterpart of
 * ce_sensors (ce_sensp.h): with enableAemXSeries set, ce_sensors_start() leaves Lambda1/2
 * to the providers here.
 *
 * The caller (the CAN layer of the platform)
 *   - fills ce_rcan_cfg (from the tune), calls ce_rcan_init() and ce_rcan_start();
 *   - hands every received frame to ce_rcan_rx(bus, frame, now_us)
 *     (serviceCanSubscribers);
 *   - calls ce_rcan_request(now_ms, &frame) from its CAN transmit loop (CanWrite) and
 *     sends the frame when it returns 1 (the OBD-II request of ObdCanSensor, bus 0);
 *   - calls ce_rcan_time(now_us) every loop (the silent state of the wideband);
 *   - keeps H->heater_control current (rusEFI: engine->engineState.heaterControlEnabled);
 *   - calls ce_rcan_request() only while CAN write is enabled (rusEFI gates CanWrite's
 *     PeriodicTask by canWriteEnabled; cefi also returns 0 when cfg->can_write is 0);
 *   - calls ce_sensors_start() BEFORE ce_rcan_start() (the flag checks need the sensor config;
 *     with H->S set and no config yet ce_rcan_start() refuses an enable_aem_x);
 *   - uses ONE tune field (consumeObdSensors) for ce_rcan_cfg.consume_obd and ce_scfg.consume_obd;
 *     ce_rcan_start() refuses (-1) when they differ;
 *   - uses ONE tune field for enableAemXSeries: ce_rcan_cfg.enable_aem_x and
 *     ce_scfg.can_wideband must be equal, ce_rcan_start() refuses (-1) when they differ.
 * ce_rcan_rx() and the readers are meant for the CAN receive context; ce_rcan_time()
 * for the main loop; there is no locking. */
#ifndef CE_RCAN_H
#define CE_RCAN_H

#include "ce_sensp.h"
#include "ce_can.h"

P_BEGIN_DECLS

/* can_wbo_type_e */
#define CE_WBO_RUSEFI    0
#define CE_WBO_AEM       1
#define CE_WBO_DISABLED  2

/* wbo::Status (wideband_can.h) */
#define CE_WBS_PREHEAT       0
#define CE_WBS_WARMUP        1
#define CE_WBS_RUNNING       2
#define CE_WBS_DIDNT_HEAT    3
#define CE_WBS_OVERHEAT      4
#define CE_WBS_UNDERHEAT     5
#define CE_WBS_NOT_ALLOWED   6
#define CE_WBS_CAN_SILENT    7
#define CE_WBS_HACK_INVALID_AEM 8   /* HACK_INVALID_AEM: extends the codes */

#define CE_WBO_VERSION      0xA0    /* RUSEFI_WIDEBAND_VERSION */
#define CE_WBO_VERSION_MIN  0xA0    /* RUSEFI_WIDEBAND_VERSION_MIN */
#define CE_WBO_COUNT 2              /* CAN_WBO_COUNT */
#define CE_WBO_TX_PERIOD_MS 10      /* WBO_TX_PERIOD_MS */

/* the OBD-II answers rusEFI consumes (obd2.h) */
#define CE_OBD_PID_COOLANT 0x05
#define CE_OBD_PID_RPM     0x0C
#define CE_OBD_PID_INTAKE_TEMP 0x0F
#define CE_OBD_RPM_MULT    4
#define CE_OBD_TEMP_EXTRA  40
#define CE_OBD_TPS_BYTE_PERCENT 2.55f
#define CE_OBD_REQUEST_DELAY_MS 300    /* ObdCanSensor::requestDelayMs() */

/* CAN storage of a CanSensor value (TStorage) */
#define CE_RC_U8   0
#define CE_RC_S8   1
#define CE_RC_U16  2
#define CE_RC_S16  3

#define CE_RCAN_MAX 16        /* listeners; rusEFI stops walking its list after 240 */

struct ce_rcan;

/* CanListener */
typedef struct ce_rcan_l {
    p_u32 id;                  /* m_id, compared with the frame id (standard or extended alike) */
    /* acceptFrame: NULL is the default (same id, any bus) */
    int  (*accept)(const struct ce_rcan_l *l, const struct ce_rcan *H, int bus, const ce_can_frame *f);
    void (*decode)(struct ce_rcan_l *l, struct ce_rcan *H, const ce_can_frame *f, p_u32 now_us);
    /* request(): fills *out and returns 1 when the listener sends a frame; NULL: none */
    int  (*request)(struct ce_rcan_l *l, ce_can_frame *out);
    p_u32 delay_ms;            /* requestDelayMs() */
} ce_rcan_l;

/* CanSensor<TStorage, TScale>: a little-endian integer at a byte offset, divided by the scale */
typedef struct {
    ce_rcan_l l;
    ce_sens s;
    p_u8 offset, kind;         /* CE_RC_* */
    p_u32 scale;
} ce_rcan_sens;

/* ObdCanSensor<Size, Offset>: asks OBD_TEST_REQUEST for a PID, reads OBD_TEST_RESPONSE */
typedef struct {
    ce_rcan_l l;
    ce_sens s;
    p_u8 pid, size;            /* PID; 1 or 2 data bytes (Size) */
    int offset;                /* Offset, subtracted */
    float scale;               /* Scale, divides */
} ce_rcan_obd;

/* AemXSeriesEgt */
typedef struct {
    ce_rcan_l l;
    ce_sens s;
} ce_rcan_egt;

/* wideband_state_s: the live data of a CAN wideband */
typedef struct {
    p_u8 state_code, heater_duty, pump_duty;
    p_u8 is_valid, can_silent, allowed, fw_unsupported, fw_outdated, fae_detected;
    p_u16 temp_c;
    p_u16 nernst_mv;           /* nernstVoltage in 0.001 V, as the scaled channel stores it */
    p_u16 esr;
} ce_wbo_state;

/* AemXSeriesWideband (rusEFI WBO or an AEM X-Series controller) */
typedef struct {
    ce_rcan_l l;
    ce_sens s;
    ce_wbo_state st;           /* wideband_state_s */
    p_u8 idx;                  /* m_sensorIndex */
    p_u8 state_code;           /* m_stateCode: raw code of the sensor */
    p_u8 afr_valid, is_fault, fae;     /* m_afrIsValid, m_isFault, m_faeDetected */
    p_u8 seen_rx;              /* hasSeenRx */
    p_u8 heard;                /* a frame was accepted (m_lastUpdate is meaningful) */
    p_u32 last_us;             /* m_lastUpdate */
} ce_rcan_wbo;

typedef struct {               /* wbo_s */
    p_u8 type;                 /* CE_WBO_* */
    p_u8 re_id;                /* reId: rusEFI WBO index, 0x190 + 2 * reId */
    p_u8 aem_id;               /* aemId: 0x180 + aemId, extended */
} ce_rcan_wbo_cfg;

typedef struct {
    ce_rcan_wbo_cfg wbo[CE_WBO_COUNT];   /* canWbo */
    p_u8 wbo_second_bus;       /* widebandOnSecondBus */
    p_u8 enable_aem_x;         /* enableAemXSeries */
    p_u8 enable_aem_egt;       /* enableAemXSeriesEgt */
    p_u8 can_read, can_write;  /* canReadEnabled, canWriteEnabled */
    p_u8 consume_obd;          /* consumeObdSensors */
} ce_rcan_cfg;

/* rusEFI's defaults: every canWbo rusEFI type with reId = aemId = its index, all else off */
void ce_rcan_defaults(ce_rcan_cfg *c);

typedef struct ce_rcan {
    ce_sreg *reg;
    ce_sensors *S;             /* for the smoothed lambda; may be NULL (then not posted) */
    const ce_rcan_cfg *cfg;
    p_u8 heater_control;       /* engine->engineState.heaterControlEnabled */

    ce_rcan_wbo wbo[CE_WBO_COUNT];       /* aem1, aem2 */
    ce_rcan_egt egt[6];                  /* aemEgt1 .. aemEgt6 */
    ce_rcan_obd obd[4];                  /* obdRpmSensor, obdCltSensor, obdIatSensor, obdTpsSensor */

    /* the listener list; walked from the newest (rusEFI inserts at the head) */
    ce_rcan_l *list[CE_RCAN_MAX];
    int n;

    /* CanWrite::PeriodicTask request state */
    int pending;               /* m_pendingRequest: list index, -1 for the end of the list */
    p_u8 has_pending;
    p_u32 last_req_ms, req_delay_ms;

    int errors;                /* firmwareError / criticalError count */
    const char *last_error;
    p_u32 warnings;            /* warning() count */
    int last_warning;          /* its ObdCode */
} ce_rcan;

/* constructs the sensor objects (the static AemXSeriesWideband aem1(0, Lambda1) ... of
   rusEFI); once. S may be NULL. */
void ce_rcan_init(ce_rcan *H, ce_sreg *reg, ce_sensors *S);

/* initLambda / initEgt / initCanSensors, the CAN branches: registers the providers the
   settings enable. 0 on success, -1 on a refused configuration (CAN read and write are
   required for the wideband, CAN read for the EGT; counted in H->errors). */
int  ce_rcan_start(ce_rcan *H, const ce_rcan_cfg *cfg);
/* unregisters what start() registered (cefi: rusEFI never unregisters a CAN sensor) */
void ce_rcan_stop(ce_rcan *H);

/* registerCanListener: appends nothing twice; false when the list is full */
int  ce_rcan_add(ce_rcan *H, ce_rcan_l *l);
/* registerCanSensor: the listener and its sensor */
int  ce_rcan_register(ce_rcan *H, ce_rcan_l *l, ce_sens *s);

/* a generic frame-driven sensor (CanSensor<TStorage, TScale>(eid, offset, type, timeout)) */
void ce_rcan_sens_init(ce_rcan_sens *c, p_u32 eid, int offset, int kind, p_u32 scale, int type,
                       p_u32 timeout_us);
/* an OBD-II consumer (ObdCanSensor<size, offset>(pid, scale, type)) */
void ce_rcan_obd_init(ce_rcan_obd *c, int pid, int size, int offset, float scale, int type);

/* serviceCanSubscribers: every listener that accepts the frame decodes it */
void ce_rcan_rx(ce_rcan *H, int bus, const ce_can_frame *f, p_u32 now_us);
/* the request round robin of CanWrite::PeriodicTask: 1 and a frame to send on bus 0 when a
   listener has one due */
int  ce_rcan_request(ce_rcan *H, p_u32 now_ms, ce_can_frame *out);

/* AemXSeriesWideband::refreshState for both wideband controllers (what rusEFI does when the
   live data is read) and the silent latch; the main loop calls it */
void ce_rcan_time(ce_rcan *H, p_u32 now_us);
void ce_rcan_wbo_refresh(ce_rcan *H, ce_rcan_wbo *w, p_u32 now_us);
/* getLiveData<wideband_state_s>(idx): refreshes and returns the state; NULL if idx >= 2 */
const ce_wbo_state *ce_rcan_wbo_state(ce_rcan *H, int idx, p_u32 now_us);

P_END_DECLS

#endif
