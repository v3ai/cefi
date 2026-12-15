/* ce_cansens.c - CAN-received sensors (universal C). See ce_cansens.h.
 * Translated from rusEFI firmware/controllers/sensors/can_sensor.h,
 * firmware/init/sensor/init_can_sensors.cpp and controllers/sensors/core/stored_value_sensor.h
 * at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Deviations: the thread-safe Sensor registry is the caller's business (read the value with
 * ce_cansens_get); the throttle sensor of initCanSensors asks for PID_INTAKE_TEMP (a typo
 * in rusEFI: the same PID as the intake air sensor, decoded with the throttle scale), here
 * it asks for PID_THROTTLE and decodes with the same 2.55 scale, offset 0; the request's
 * DLC is 8 with the unused bytes zero (CanTxMessage); the ObdCanSensor decode
 * 1.0 * iValue / Scale - Offset is computed in double in rusEFI, here in single precision
 * float (project rule). */
#include "ce_cansens.h"
#include "ce_obd2.h"

void ce_stored_init(ce_stored *s, p_u32 timeout_ms)
{
    s->v = 0.0f;
    s->t_ms = 0;
    s->timeout_ms = timeout_ms;
    s->valid = 0;
}

void ce_stored_set(ce_stored *s, float v, p_u32 now_ms)
{
    s->v = v;
    s->t_ms = now_ms;
    s->valid = 1;
}

void ce_stored_invalidate(ce_stored *s)
{
    s->valid = 0;
}

float ce_stored_get(const ce_stored *s, p_u32 now_ms, int inhibit, int *ok)
{
    *ok = 0;
    if (!s->valid)
        return 0.0f;
    if (!inhibit && s->timeout_ms != 0u && ce_time_since(now_ms, s->t_ms) > s->timeout_ms)
        return 0.0f;                        /* UnexpectedCode::Timeout */
    *ok = 1;
    return s->v;
}

void ce_cansens_init(ce_cansens *s, int type, p_u32 id, int offset, int kind, p_u32 scale, p_u32 timeout_ms)
{
    ce_stored_init(&s->val, timeout_ms);
    s->type = type;
    s->reg = NULL;
    ce_sens_init_stored(&s->s, type, timeout_ms * 1000u);
    s->id = id;
    s->bus_mask = 0;
    s->kind = kind;
    s->offset = offset;
    s->scale = scale ? scale : 1u;
    s->obd = 0;
    s->pid = 0;
    s->size = 0;
    s->obd_scale = 1.0f;
    s->obd_offset = 0;
    s->obd_bus = 0;
}

void ce_cansens_init_obd(ce_cansens *s, int type, int pid, int size, float scale, int offset)
{
    ce_cansens_init(s, type, CE_OBD_RESPONSE, 0, CE_CS_U8, 1u, 0u);
    s->obd = 1;
    s->pid = pid;
    s->size = size == 2 ? 2 : 1;
    s->obd_scale = scale;
    s->obd_offset = offset;
}

/* latch the value and publish it to the registry (its clock, the main loop's microseconds) */
static void put(ce_cansens *s, float v, p_u32 now_ms)
{
    ce_stored_set(&s->val, v, now_ms);
    if (s->reg)
        ce_sens_set_valid(&s->s, v, s->reg->now_us);
}

float ce_cansens_get(const ce_cansens *s, p_u32 now_ms, int *ok)
{
    return ce_stored_get(&s->val, now_ms, 0, ok);
}

void ce_cansens_decode(ce_cansens *s, int bus, const ce_can_frame *f, p_u32 now_ms)
{
    float v;
    p_u32 raw;
    int need;

    (void)bus;
    if (s->obd) {
        long iv;                             /* 65535: more than a 16-bit int holds */

        if (f->len < 4 || f->d[2] != (unsigned char)s->pid)
            return;
        if (s->size == 2) {
            if (f->len < 5)
                return;
            iv = (long)f->d[3] * 256L + (long)f->d[4];
        } else {
            iv = (long)f->d[3];
        }
        v = (float)iv / s->obd_scale - (float)s->obd_offset;
        put(s, v, now_ms);
        return;
    }
    need = s->offset + ((s->kind == CE_CS_U16 || s->kind == CE_CS_S16) ? 2 : 1);
    if (s->offset < 0 || need > 8)          /* rusEFI reads data8[] past the frame; we do not */
        return;
    switch (s->kind) {
    case CE_CS_S8:
        raw = f->d[s->offset];
        v = (float)(raw >= 128u ? (p_s32)raw - 256 : (p_s32)raw);
        break;
    case CE_CS_U16:
        v = (float)((unsigned)f->d[s->offset] | ((unsigned)f->d[s->offset + 1] << 8));
        break;
    case CE_CS_S16:
        raw = (p_u32)((unsigned)f->d[s->offset] | ((unsigned)f->d[s->offset + 1] << 8));
        v = (float)(raw >= 32768u ? (p_s32)raw - 65536L : (p_s32)raw);
        break;
    default:
        v = (float)f->d[s->offset];
        break;
    }
    if (s->scale != 1u)                      /* scaled_channel: raw * (1 / scale) */
        v = v * (1.0f / (float)s->scale);
    put(s, v, now_ms);
}

static void on_rx(void *user, int bus, const ce_can_frame *f, p_u32 now_ms)
{
    ce_cansens_decode((ce_cansens *)user, bus, f, now_ms);
}

/* ObdCanSensor::request: ask for the PID; the answer window is 300 ms */
static void on_request(void *user, ce_cb *cb, p_u32 now_ms)
{
    ce_cansens *s = (ce_cansens *)user;
    ce_can_frame f;
    int i;
    (void)now_ms;
    f.id = CE_OBD_REQUEST;
    f.ext = 0;
    f.len = 8;
    for (i = 0; i < 8; i++)
        f.d[i] = 0;
    f.d[0] = 2;                              /* _OBD_2 */
    f.d[1] = CE_OBD_CURRENT_DATA;
    f.d[2] = (unsigned char)s->pid;
    (void)ce_cb_tx(cb, s->obd_bus, CE_CB_CAT_OBD, &f);
}

void ce_cansens_unregister(ce_cansens *s)
{
    if (s->reg)
        ce_sens_unregister(s->reg, &s->s);
    s->reg = NULL;
}

int ce_cansens_register(ce_cb *cb, ce_sreg *reg, ce_cansens *s)
{
    ce_cb_listener l;

    if (reg != NULL && s->type != CE_ST_Invalid) {
        if (!ce_sens_register(reg, &s->s))
            return 0;                        /* another sensor owns the type */
        s->reg = reg;
    }
    l.id = s->id;
    l.bus_mask = s->bus_mask;
    l.decode = on_rx;
    l.request = s->obd ? on_request : NULL;
    l.req_delay_ms = s->obd ? 300u : 0u;
    l.user = s;
    l.used = 0;
    return ce_cb_listen(cb, &l);
}

void ce_cansens_init_obd_set(ce_cansens *s)
{
    ce_cansens_init_obd(&s[0], CE_ST_Rpm, CE_PID_RPM, 2, (float)CE_ODB_RPM_MULT, 0);
    ce_cansens_init_obd(&s[1], CE_ST_Clt, CE_PID_COOLANT_TEMP, 1, 1.0f, CE_ODB_TEMP_EXTRA);
    ce_cansens_init_obd(&s[2], CE_ST_Iat, CE_PID_INTAKE_TEMP, 1, 1.0f, CE_ODB_TEMP_EXTRA);
    ce_cansens_init_obd(&s[3], CE_ST_Tps1, CE_PID_THROTTLE, 1, CE_ODB_TPS_BYTE_PERCENT, 0);
}

int ce_cansens_register_obd_set(ce_cb *cb, ce_sreg *reg, ce_cansens *s)
{
    int i, ok = 1;
    for (i = 0; i < 4; i++)
        ok &= ce_cansens_register(cb, reg, &s[i]);
    return ok;
}
