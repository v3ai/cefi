/* ce_canvss.c - vehicle speed from the car's CAN bus (universal C). See ce_canvss.h.
 * Translated from rusEFI firmware/controllers/can/can_vss.cpp, can_vss.h, can_rx.cpp and
 * util/efilib.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Deviations:
 *  - frames shorter than the bytes a decoder reads are ignored (rusEFI reads whatever is in
 *    the frame buffer);
 *  - the 11-bit id is compared with extended frames excluded (CAN_SID of an extended frame
 *    is not defined in rusEFI);
 *  - an invalid type is reported in `err` instead of firmwareError();
 *  - Honda Civic 9 has a frame id (0x309) and an RPM id (0x17C) as in rusEFI, but, as in
 *    rusEFI, no speed decoder: the frame is not decoded;
 *  - the RPM frame (canInputBCM) is only looked up, as in rusEFI where its handler is empty;
 *  - the "verboseCan" print in the Hyundai decoder is dropped. */
#include "ce_canvss.h"
#include "ce_cfg.h"

p_u32 ce_can_u16_lsb(const ce_can_frame *f, int offset)
{
    return (p_u32)f->d[offset + 1] * 256u + (p_u32)f->d[offset];
}

p_u32 ce_can_u16_msb(const ce_can_frame *f, int offset)
{
    return (p_u32)f->d[offset] * 256u + (p_u32)f->d[offset + 1];
}

p_u32 ce_can_u32_lsb(const ce_can_frame *f, int offset)
{
    return ((p_u32)f->d[offset + 3] << 24) + ((p_u32)f->d[offset + 2] << 16) +
           ((p_u32)f->d[offset + 1] << 8) + (p_u32)f->d[offset];
}

p_u32 ce_can_bits_lsb(const unsigned char *data, int bit_index, int bit_width)
{
    int byte_index = bit_index >> 3;
    int shift = bit_index - byte_index * 8;
    int remain = shift + bit_width;
    p_u64 value = 0;
    int data_shift = 0;
    p_u64 mask;

    if (bit_width < 1 || bit_width > 32 || bit_index < 0)
        return 0;
    while (remain > 0) {
        if (byte_index < 8)
            value += (p_u64)data[byte_index] << data_shift;
        byte_index++;
        data_shift += 8;
        remain -= 8;
    }
    mask = ((p_u64)1 << bit_width) - 1u;
    return (p_u32)((value >> shift) & mask);
}

/* ---------------------------------------------------------------- ids */

p_u32 ce_canvss_vss_id(int type)
{
    switch (type) {
    case CE_VSS_BMW_E46:      return 0x01F0u;   /* BMW e46 ABS message */
    case CE_VSS_BMW_E90:      return 0x1A0u;    /* ABS speed frame (vehicle speed, not wheel speeds) */
    case CE_VSS_NISSAN_350:   return 644u;      /* 0x284: wheel speeds (0x280 has the cluster speed) */
    case CE_VSS_HYUNDAI_PB:   return 497u;      /* 0x1F1: wheel speeds (0x4F0 CLU1 has the cluster speed) */
    case CE_VSS_HONDA_CIVIC9: return 0x309u;
    case CE_VSS_W202:         return 0x0200u;   /* W202 C180 ABS signal */
    default:                  return 0u;
    }
}

p_u32 ce_canvss_rpm_id(int type)
{
    switch (type) {
    case CE_VSS_HONDA_CIVIC9: return 0x17Cu;
    case CE_VSS_NISSAN_350:   return 0x23Du;
    default:                  return 0u;        /* the type has no RPM frame */
    }
}

p_u32 ce_canvss_vss2_id(int type)
{
    return type == CE_VSS_NISSAN_350 ? 645u : 0u;   /* 0x285 */
}

/* ---------------------------------------------------------------- decoders */

/* SLIP_RATIO(frontAxle, rearAxle) */
static float slip_ratio(int front, int rear)
{
    return (front == 0 || rear == 0) ? 1.0f : 1.0f * (float)front / (float)rear;
}

int ce_canvss_init(ce_canvss *v, const ce_cfg *c)
{
    int type = (int)c->canVssNbcType;

    v->tune = c;
    v->init = 0;
    v->err = 0;
    v->vss_id = 0;
    v->vss_id2 = 0;
    v->rpm_id = 0;
    v->nissan_front = 0;
    v->reg = NULL;
    ce_stored_init(&v->speed, CE_VSS_SPEED_TIMEOUT_MS);
    ce_stored_init(&v->slip, CE_VSS_SLIP_TIMEOUT_MS);
    ce_sens_init_stored(&v->speed_s, CE_ST_VehicleSpeed, CE_VSS_SPEED_TIMEOUT_MS * 1000u);
    ce_sens_init_stored(&v->slip_s, CE_ST_WheelSlipRatio, CE_VSS_SLIP_TIMEOUT_MS * 1000u);
    if (!CE_B(c, enableCanVss))
        return 0;
    v->vss_id = ce_canvss_vss_id(type);
    if (v->vss_id == 0u) {
        v->err = 1;                    /* "Invalid CAN VSS type" */
        return 0;
    }
    v->vss_id2 = ce_canvss_vss2_id(type);
    v->init = 1;
    if (CE_B(c, canInputBCM)) {
        v->rpm_id = ce_canvss_rpm_id(type);
        if (v->rpm_id == 0u)
            v->err = 2;                /* "CAN VSS type does not support RPM input" */
    }
    return 1;
}

int ce_canvss_register(ce_canvss *v, ce_sreg *reg)
{
    if (!v->init)
        return 0;
    if (!ce_sens_register(reg, &v->speed_s))
        return 0;
    v->reg = reg;
    return ce_sens_register(reg, &v->slip_s);
}

void ce_canvss_unregister(ce_canvss *v)
{
    if (v->reg) {
        ce_sens_unregister(v->reg, &v->speed_s);
        ce_sens_unregister(v->reg, &v->slip_s);
    }
    v->reg = NULL;
}

/* the speed of a frame, km/h; 0 if the frame is too short or the type has no decoder */
static int decode(ce_canvss *v, const ce_can_frame *f, p_u32 now_ms, float *speed)
{
    int left, right, front_axle, rear_axle, front_l, front_r, rear_l, rear_r;
    p_u32 tmp;

    switch (v->tune->canVssNbcType) {
    case CE_VSS_BMW_E46:
        if (f->len < 8)
            return 0;
        /* average the rear wheels (the driven ones): integer arithmetic as in rusEFI */
        left = (int)ce_can_u16_lsb(f, 4);
        right = (int)ce_can_u16_lsb(f, 6);
        *speed = (float)((left + right) / (16 * 2));
        return 1;
    case CE_VSS_BMW_E90:
        if (f->len < 2)
            return 0;
        /* the speed is the low 12 bits; the upper nibble of byte 1 carries status flags */
        *speed = 0.1f * (float)(ce_can_u16_lsb(f, 0) & 0x0FFFu);
        return 1;
    case CE_VSS_W202:
        if (f->len < 4)
            return 0;
        tmp = ((p_u32)f->d[2] << 8) | (p_u32)f->d[3];
        *speed = (float)tmp * 0.0625f;
        return 1;
    case CE_VSS_HYUNDAI_PB:
        if (f->len < 8)
            return 0;
        front_l = (int)ce_can_bits_lsb(f->d, 16, 12);
        front_r = (int)ce_can_bits_lsb(f->d, 28, 12);
        rear_l = (int)ce_can_bits_lsb(f->d, 40, 12);
        rear_r = (int)ce_can_bits_lsb(f->d, 52, 12);
        front_axle = front_l + front_r;
        rear_axle = rear_l + rear_r;
        ce_stored_set(&v->slip, slip_ratio(front_axle, rear_axle), now_ms);
        *speed = (float)(front_axle / 2 / 8);     /* average, scale */
        return 1;
    case CE_VSS_NISSAN_350:
        if (f->len < 4)
            return 0;
        /* todo in rusEFI: which one is left and which is right */
        left = (int)ce_can_u16_msb(f, 0);
        right = (int)ce_can_u16_msb(f, 2);
        v->nissan_front = left + right;
        *speed = (float)v->nissan_front / (100.0f * 2.0f);
        return 1;
    default:
        return 0;
    }
}

void ce_canvss_rx(ce_canvss *v, const ce_can_frame *f, p_u32 now_ms)
{
    float speed;

    if (!CE_B(v->tune, enableCanVss) || !v->init || f->ext)
        return;
    if (f->id == v->vss_id) {
        if (decode(v, f, now_ms, &speed)) {
            speed *= CE_F_canVssScaling(v->tune);
            ce_stored_set(&v->speed, speed, now_ms);
            if (v->reg)
                ce_sens_set_valid(&v->speed_s, speed, v->reg->now_us);
        }
    }
    if (v->vss_id2 != 0u && f->id == v->vss_id2 && v->tune->canVssNbcType == CE_VSS_NISSAN_350 && f->len >= 4) {
        int left = (int)ce_can_u16_msb(f, 0);
        int right = (int)ce_can_u16_msb(f, 2);
        float slip = slip_ratio(v->nissan_front, left + right);

        ce_stored_set(&v->slip, slip, now_ms);
        if (v->reg)
            ce_sens_set_valid(&v->slip_s, slip, v->reg->now_us);
    }
}

static void on_rx(void *user, int bus, const ce_can_frame *f, p_u32 now_ms)
{
    (void)bus;
    ce_canvss_rx((ce_canvss *)user, f, now_ms);
}

int ce_canvss_listen(ce_cb *cb, ce_canvss *v)
{
    ce_cb_listener l;
    int ok = 1;
    if (!v->init)
        return 0;
    l.bus_mask = 0;
    l.decode = on_rx;
    l.request = NULL;
    l.req_delay_ms = 0;
    l.user = v;
    l.used = 0;
    l.id = v->vss_id;
    ok &= ce_cb_listen(cb, &l);
    if (v->vss_id2 != 0u) {
        l.id = v->vss_id2;
        ok &= ce_cb_listen(cb, &l);
    }
    return ok;
}

float ce_canvss_speed(const ce_canvss *v, p_u32 now_ms, int *ok)
{
    return ce_stored_get(&v->speed, now_ms, 0, ok);
}

float ce_canvss_slip(const ce_canvss *v, p_u32 now_ms, int *ok)
{
    return ce_stored_get(&v->slip, now_ms, 0, ok);
}
