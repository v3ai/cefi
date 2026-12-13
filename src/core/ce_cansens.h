/* ce_cansens.h - sensors whose value arrives in a CAN frame (universal C): the stored
 * value with a timeout (rusEFI StoredValueSensor), the frame-driven CanSensor<TStorage,
 * TScale> (a little-endian integer at a byte offset, divided by the scale) and the OBD-II
 * consumer ObdCanSensor (the ECU asks another ECU for a PID every 300 ms and reads the
 * answer), registered with the bus layer (ce_cbus) as listeners.
 *
 * Translated from rusEFI firmware/controllers/sensors/can_sensor.h,
 * firmware/init/sensor/init_can_sensors.cpp, controllers/sensors/core/stored_value_sensor.h
 * and util scaled_channel.h at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Deviations: see ce_cansens.c.
 */
#ifndef CE_CANSENS_H
#define CE_CANSENS_H

#include "ce_cbus.h"
#include "ce_sens.h"

P_BEGIN_DECLS

/* the storage of a CanSensor value */
#define CE_CS_U8   0
#define CE_CS_S8   1
#define CE_CS_U16  2
#define CE_CS_S16  3

/* StoredValueSensor */
typedef struct ce_stored {
    float v;
    p_u32 t_ms;           /* m_lastUpdate */
    p_u32 timeout_ms;     /* 0 = the value lasts forever */
    int valid;
} ce_stored;

void ce_stored_init(ce_stored *s, p_u32 timeout_ms);
void ce_stored_set(ce_stored *s, float v, p_u32 now_ms);     /* setValidValue */
void ce_stored_invalidate(ce_stored *s);
/* the value, or 0 with *ok = 0 when never set, invalidated or older than the timeout; the
   timeout is not applied while `inhibit` is set (Sensor::s_inhibitSensorTimeouts) */
float ce_stored_get(const ce_stored *s, p_u32 now_ms, int inhibit, int *ok);

/* a CAN sensor. The value is latched here (ce_stored, in ms, what the host tests read back) and, once the sensor is
   registered with a registry (ce_cansens_register), published to it as the sensor of type `type` (CE_ST_*): the rest of the
   firmware reads it from the registry like any other sensor, and a second source of the same type is rusEFI's
   "Duplicate registration" error. */
typedef struct ce_cansens {
    ce_stored val;
    ce_sens s;            /* the registry's stored sensor (StoredValueSensor) */
    ce_sreg *reg;         /* the registry it was registered with, NULL: none */
    int type;             /* CE_ST_*, 0 (CE_ST_Invalid): not for the registry */
    p_u32 id;
    unsigned bus_mask;    /* 0 = every bus */
    int kind;             /* CE_CS_*: plain (frame) sensors */
    int offset;           /* byte offset in the frame */
    p_u32 scale;          /* TScale: value = raw / scale */
    int obd;              /* 1: an OBD-II consumer (ObdCanSensor) */
    int pid;
    int size;             /* 1 or 2 data bytes */
    float obd_scale;      /* value = raw / obd_scale - obd_offset */
    int obd_offset;
    int obd_bus;          /* the bus the request goes out on (DEFAULT_BUS_INDEX 0) */
} ce_cansens;

/* a sensor decoded from the frame with id `id`: CanSensor<TStorage, TScale>(eid, offset, type, timeout, ...) */
void ce_cansens_init(ce_cansens *s, int type, p_u32 id, int offset, int kind, p_u32 scale, p_u32 timeout_ms);
/* an OBD-II consumer: ObdCanSensor<Size, Offset>(PID, Scale, type, ...), never expires */
void ce_cansens_init_obd(ce_cansens *s, int type, int pid, int size, float scale, int offset);
/* registerCanSensor: listen for the sensor's frames (and request, for an OBD sensor); reg, if not NULL, also gets the
   sensor under its type (0 and the sensor is not registered when another sensor owns the type) */
int  ce_cansens_register(ce_cb *cb, ce_sreg *reg, ce_cansens *s);
/* leave the registry (a tune change that turns the consumer off) */
void ce_cansens_unregister(ce_cansens *s);
/* the value now: 0 with *ok = 0 if there is none */
float ce_cansens_get(const ce_cansens *s, p_u32 now_ms, int *ok);
/* decode one frame as the listener does (exposed for tests and for callers that dispatch themselves) */
void ce_cansens_decode(ce_cansens *s, int bus, const ce_can_frame *f, p_u32 now_ms);

/* initCanSensors(): the four OBD-II sensors rusEFI consumes when consumeObdSensors is set
   (Rpm, Clt, Iat, Tps1). s[0..3] in that order. */
void ce_cansens_init_obd_set(ce_cansens *s);
int  ce_cansens_register_obd_set(ce_cb *cb, ce_sreg *reg, ce_cansens *s);

P_END_DECLS

#endif /* CE_CANSENS_H */
