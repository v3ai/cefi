/* ce_cecu.c - the ECU control packets (universal C). See ce_cecu.h.
 * Translated from rusEFI firmware/controllers/bench_test.cpp (processCanEcuControl and its
 * helpers) at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Deviations:
 *  - the frame must be a 29 bit id (as ce_bench_decode). Not a behaviour change: rusEFI
 *    compares CAN_EID(frame), which for a standard frame is the 11 bit id and can never equal
 *    0x77000C..0x770012, so a standard frame never matches there either; checking ext makes it explicit;
 *  - the float is copied into its bits assuming IEEE binary32 with the byte order of the
 *    integers (implementation-defined representation; as ce_cfg.c; asserted for the size only);
 *  - the hash and the float are written byte by byte, little endian, as the Cortex-M4 holds
 *    them in rusEFI's union FloatIntBytes, so the frames do not depend on the host;
 *  - a frame shorter than the packet needs (len < 1, or len < 6 for USER_CONTROL and
 *    REQ_CALIBRATION) is ignored; rusEFI reads data8[0] / the 2..5 bytes whatever the DLC,
 *    i.e. stale bytes of a short frame;
 *  - the TS command, the value lookup and the image size are the caller's (ce_cecu_ops);
 *  - rusEFI also logs a line per request/image info (efiPrintf): dropped. */
#include <string.h>
#include "ce_cecu.h"
#include "p_util.h"

P_STATIC_ASSERT(sizeof(float) == 4, cecu_float_size);

static void clear(ce_can_frame *f, p_u32 id)
{
    int i;
    f->id = id;
    f->ext = 1;
    f->len = 8;
    for (i = 0; i < 8; i++)
        f->d[i] = 0;
}

void ce_cecu_cal_reply(p_u32 hash, float value, ce_can_frame *f)
{
    p_u32 bits = 0;
    clear(f, CE_ECU_GET_CALIBRATION);
    /* the IEEE bits of the float, copied (representation assumption: see the header comment) */
    memcpy(&bits, &value, sizeof(bits) < sizeof(value) ? sizeof(bits) : sizeof(value));
    p_store_u32le(&f->d[4], bits);
    p_store_u32le(&f->d[0], hash);          /* first half: a copy of the hash, so a recipient knows */
}

void ce_cecu_image_info(int kind, p_u32 size, ce_can_frame *f)
{
    clear(f, CE_ECU_IMAGE_INFO);
    if (kind == 1 || kind == 2) {
        f->d[0] = (unsigned char)kind;
        p_store_u32le(&f->d[4], size);
    }
}

int ce_cecu_rx(const ce_can_frame *f, const ce_cecu_ops *ops, ce_can_frame *reply)
{
    p_u32 id = f->id;

    if (!f->ext || f->len < 1 || f->d[0] != CE_BENCH_HEADER)
        return 0;
    if (id == CE_ECU_SET_CALIBRATION) {
        return 0;
    } else if (id == CE_ECU_REQ_CALIBRATION) {
        p_u32 hash;
        if (ops == 0 || ops->get_value == 0 || f->len < 6)
            return 0;
        hash = (p_u32)f->d[2] | ((p_u32)f->d[3] << 8) | ((p_u32)f->d[4] << 16) |
               ((p_u32)f->d[5] << 24);
        ce_cecu_cal_reply(hash, ops->get_value(ops->user, hash), reply);
        return 1;
    } else if (id == CE_ECU_DASH_ALIVE) {
        ce_cecu_image_info(ops ? ops->image_kind : 0, ops ? ops->image_size : 0, reply);
        return 1;
    } else if (id == CE_ECU_USER_CONTROL) {
        if (ops != 0 && ops->user_control != 0 && f->len >= 6)
            ops->user_control(ops->user, (unsigned)f->d[2] | ((unsigned)f->d[3] << 8),
                              (unsigned)f->d[4] | ((unsigned)f->d[5] << 8));
        return 0;
    }
    return 0;
}

int ce_cecu_dispatch(ce_cb *cb, const ce_cecu_ops *ops, const ce_can_frame *f)
{
    ce_can_frame r;
    if (!ce_cecu_rx(f, ops, &r))
        return 0;
    return ce_cb_tx(cb, 0, CE_CB_CAT_BENCH, &r);
}
