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

/* a CAN sensor */
typedef struct ce_cansens {
    ce_stored val;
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

/* a sensor decoded from the frame with id `id`: CanSensor<TStorage, TScale>(eid, offset, ...) */
void ce_cansens_init(ce_cansens *s, p_u32 id, int offset, int kind, p_u32 scale, p_u32 timeout_ms);
/* an OBD-II consumer: ObdCanSensor<Size, Offset>(PID, Scale, ...), never expires */
void ce_cansens_init_obd(ce_cansens *s, int pid, int size, float scale, int offset);
/* registerCanSensor: listen for the sensor's frames (and request, for an OBD sensor) */
int  ce_cansens_register(ce_cb *cb, ce_cansens *s);
/* the value now: 0 with *ok = 0 if there is none */
float ce_cansens_get(const ce_cansens *s, p_u32 now_ms, int *ok);
/* decode one frame as the listener does (exposed for tests and for callers that dispatch themselves) */
void ce_cansens_decode(ce_cansens *s, int bus, const ce_can_frame *f, p_u32 now_ms);

/* initCanSensors(): the four OBD-II sensors rusEFI consumes when consumeObdSensors is set
   (rpm, coolant, intake air, throttle). s[0..3] in that order. */
void ce_cansens_init_obd_set(ce_cansens *s);
int  ce_cansens_register_obd_set(ce_cb *cb, ce_cansens *s);

P_END_DECLS

#endif /* CE_CANSENS_H */
