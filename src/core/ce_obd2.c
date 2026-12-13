/* ce_obd2.c - OBD-II over CAN (universal C). See ce_obd2.h.
 * Translated from rusEFI firmware/controllers/can/obd2.cpp and obd2.h at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 * Deviations from rusEFI:
 *  - the supported-PID bitmaps also carry the "next range" bits (0x20, 0x40), which
 *    rusEFI leaves out, so a scan tool that reads PID 00 goes on to ask 20 and 40; and
 *    PID 0x10 (MAF), which rusEFI answers but does not list, is listed;
 *  - requests shorter than 3 bytes are ignored; cefi also answers the physical id 0x7E0
 *    (rusEFI only the functional 0x7DF);
 *  - modes 03, 07, 04 and 09 are implemented (rusEFI's handleDtcRequest is an empty stub);
 *  - efiRound (roundf, half away from zero) is ce_f2i_round; the PID 0x24 value is
 *    computed on integers, the shift of a 16 bit value by 16 stays in 32 bits. */
#include "ce_obd2.h"
#include "ce_cfg.h"
#include "ce_fmath.h"
#include "ce_math.h"
#include "p_util.h"

/* the PIDs of mode 01 that are answered, besides the three range requests */
static const unsigned char supported[] = {
    CE_PID_MONITOR_STATUS, CE_PID_FUEL_SYSTEM_STATUS, CE_PID_ENGINE_LOAD, CE_PID_COOLANT_TEMP,
    CE_PID_STFT_BANK1, CE_PID_STFT_BANK2, CE_PID_INTAKE_MAP, CE_PID_RPM, CE_PID_SPEED,
    CE_PID_TIMING_ADVANCE, CE_PID_INTAKE_TEMP, CE_PID_INTAKE_MAF, CE_PID_THROTTLE,
    CE_PID_FUEL_AIR_RATIO_1,
    CE_PID_CONTROL_UNIT_VOLTAGE, CE_PID_ETHANOL, CE_PID_OIL_TEMPERATURE, CE_PID_FUEL_RATE
};

/* obdWriteSupportedPids: bit (31 + offset - pid) of the 32 bit field for the range */
static p_u32 support_bits(int base)
{
    p_u32 v = 0;
    size_t i;
    int higher = 0;
    for (i = 0; i < sizeof(supported); i++) {
        int p = supported[i];
        if (p > base && p <= base + 0x20)
            v |= 1UL << (31 - (p - base - 1));
        else if (p > base + 0x20)
            higher = 1;
    }
    if (higher)
        v |= 1UL;                              /* the request id of the next range is bit 0 */
    return v;
}

/* obdSendValue: round, clamp to one or two bytes */
static p_u32 value(float v, int nbytes)
{
    p_s32 i = ce_f2i_round(v);
    p_s32 mx = nbytes == 1 ? 255L : 65535L;
    return (p_u32)ce_clamp(i, 0L, mx);
}

static void put(unsigned char *d, p_u32 v, int nbytes)
{
    int i;
    for (i = 0; i < nbytes; i++)
        d[i] = (unsigned char)((v >> (8 * (nbytes - 1 - i))) & 0xffu);
}

int ce_obd2_pid(const ce_obd_in *in, int pid, unsigned char *d)
{
    p_u32 v;
    int n = 1;
    float t, lam;

    switch (pid) {
    case CE_PID_SUPPORTED_01_20:
        v = support_bits(0x00);
        n = 4;
        break;
    case CE_PID_SUPPORTED_21_40:
        v = support_bits(0x20);
        n = 4;
        break;
    case CE_PID_SUPPORTED_41_60:
        v = support_bits(0x40);
        n = 4;
        break;
    case CE_PID_MONITOR_STATUS:
        v = 0;                                   /* todo in rusEFI too: statuses */
        n = 4;
        break;
    case CE_PID_FUEL_SYSTEM_STATUS:
        v = value((float)((2 << 8) | 0), 2);     /* 2 = closed loop, using oxygen sensor feedback */
        n = 2;
        break;
    case CE_PID_ENGINE_LOAD:
        v = value(in->fuel_load * CE_ODB_TPS_BYTE_PERCENT, 1);
        break;
    case CE_PID_COOLANT_TEMP:
        v = value(in->clt + (float)CE_ODB_TEMP_EXTRA, 1);
        break;
    case CE_PID_STFT_BANK1:
        v = value(128.0f * in->stft1, 1);
        break;
    case CE_PID_STFT_BANK2:
        v = value(128.0f * in->stft2, 1);
        break;
    case CE_PID_INTAKE_MAP:
        v = value(in->map_kpa, 1);
        break;
    case CE_PID_RPM:                             /* (A * 256 + B) / 4 */
        v = value(in->rpm * (float)CE_ODB_RPM_MULT, 2);
        n = 2;
        break;
    case CE_PID_SPEED:
        v = value(in->speed_kph, 1);
        break;
    case CE_PID_TIMING_ADVANCE:                  /* A / 2 - 64 deg before TDC */
        t = in->timing_deg;
        t = (t > 360.0f) ? (t - 720.0f) : t;
        v = value((t + 64.0f) * 2.0f, 1);
        break;
    case CE_PID_INTAKE_TEMP:
        v = value(in->iat + (float)CE_ODB_TEMP_EXTRA, 1);
        break;
    case CE_PID_INTAKE_MAF:                      /* (A * 256 + B) / 100 g/s */
        v = value(in->maf_gps * 100.0f, 2);
        n = 2;
        break;
    case CE_PID_THROTTLE:
        v = value(in->tps * CE_ODB_TPS_BYTE_PERCENT, 1);
        break;
    case CE_PID_FUEL_AIR_RATIO_1:                /* lambda * 32768 in two bytes, then two zero bytes */
        lam = ce_fclamp(in->lambda, 0.0f, 1.99f);
        v = ce_f2u(lam * 32768.0f) << 16;
        n = 4;
        break;
    case CE_PID_FUEL_RATE: {                     /* (A * 256 + B) / 20 L/h */
        float g_per_hour = in->fuel_gps * 3600.0f;
        float l_per_hour = g_per_hour * 0.00139f;
        v = value(l_per_hour * 20.0f, 2);
        n = 2;
        break;
    }
    case CE_PID_CONTROL_UNIT_VOLTAGE:            /* mV */
        v = value(1000.0f * in->vbat_v, 2);
        n = 2;
        break;
    case CE_PID_ETHANOL:
        v = value((255.0f / 100.0f) * in->ethanol_pct, 1);
        break;
    case CE_PID_OIL_TEMPERATURE:
        v = value(in->oil_temp + (float)CE_ODB_TEMP_EXTRA, 1);
        break;
    default:
        return 0;                                /* unhandled PIDs are ignored */
    }
    put(d, v, n);
    return n;
}

static void clear(ce_can_frame *f)
{
    int i;
    f->id = CE_OBD_RESPONSE;
    f->ext = 0;
    f->len = 8;
    for (i = 0; i < 8; i++)
        f->d[i] = 0;
}

void ce_obd2_packet(int mode, int pid, int nbytes, p_u32 v, ce_can_frame *out)
{
    unsigned char b[4];
    int i;
    clear(out);
    if (nbytes < 0)
        nbytes = 0;
    if (nbytes > 4)
        nbytes = 4;
    put(b, v, nbytes);
    out->d[0] = (unsigned char)(2 + nbytes);
    out->d[1] = (unsigned char)(0x40 + mode);
    out->d[2] = (unsigned char)pid;
    for (i = 0; i < nbytes; i++)
        out->d[3 + i] = b[i];
}

/* ---------------------------------------------------------------- the responder */

void ce_obd2_init(ce_obd2 *o, const ce_cfg *c, const char *cal_id)
{
    o->tune = c;
    o->cal_id = cal_id;
    o->in = NULL;
    o->cb = NULL;
    o->clear_req = 0;
    o->n_req = 0;
    ce_isotp_init(&o->tp, 0, CE_OBD_REQUEST1, CE_OBD_RESPONSE, o->txb, sizeof(o->txb), o->rxb, sizeof(o->rxb));
    /* cefi: the ISO-TP padding is 0 (rusEFI's obd2.cpp has no multi-frame answer; its TS serial link pads with 0x0A) */
    o->tp.pad = 0;
}

static void send_out(ce_obd2 *o, int bus, p_u32 now_ms)
{
    ce_can_frame out[8];
    int i, n;
    n = ce_isotp_poll(&o->tp, now_ms, out, 8);
    for (i = 0; i < n; i++)
        (void)ce_cb_tx(o->cb, bus, CE_CB_CAT_OBD, &out[i]);
}

/* a diagnostic answer through ISO-TP: one frame, or first frame + consecutive frames */
static void answer(ce_obd2 *o, int bus, const unsigned char *p, size_t n, p_u32 now_ms)
{
    /* the bus is taken only once the transport accepts the message: a request on another bus while an answer is
       waiting for flow control must not move the rest of that answer to its bus */
    if (ce_isotp_send(&o->tp, p, n, now_ms)) {
        o->tp.bus = bus;
        send_out(o, bus, now_ms);
    }
}

static void mode_dtc(ce_obd2 *o, int mode, p_u32 now_ms, int bus)
{
    unsigned char b[2 + 2 * CE_OBD_NDTC];
    int i, n = o->in->ndtc;
    if (n < 0)
        n = 0;
    if (n > CE_OBD_NDTC)
        n = CE_OBD_NDTC;
    b[0] = (unsigned char)(0x40 + mode);
    b[1] = (unsigned char)n;
    for (i = 0; i < n; i++) {                     /* stored and pending are not told apart (rusEFI: todo) */
        b[2 + 2 * i] = (unsigned char)((o->in->dtc[i] >> 8) & 0xffu);
        b[3 + 2 * i] = (unsigned char)(o->in->dtc[i] & 0xffu);
    }
    answer(o, bus, b, (size_t)(2 + 2 * n), now_ms);
}

static void mode_info(ce_obd2 *o, int pid, p_u32 now_ms, int bus)
{
    unsigned char b[3 + CE_OBD_VINLEN];
    int i, end, have_vin = o->tune->vinNumber[0] != 0u, have_cal = o->cal_id != NULL && o->cal_id[0] != '\0';

    b[0] = 0x49;
    b[1] = (unsigned char)pid;
    if (pid == 0x00) {                            /* supported: PID 02 is bit 30, PID 04 bit 28 */
        p_u32 v = (have_vin ? 0x40000000UL : 0UL) | (have_cal ? 0x10000000UL : 0UL);
        p_store_u32be(b + 2, v);
        answer(o, bus, b, 6u, now_ms);
    } else if (pid == 0x02 && have_vin) {
        b[2] = 1;                                 /* one message count */
        end = 0;                                  /* stop at the first NUL, pad with '0' */
        for (i = 0; i < CE_OBD_VINLEN; i++) {
            if (o->tune->vinNumber[i] == 0u)
                end = 1;
            b[3 + i] = (unsigned char)(end ? '0' : o->tune->vinNumber[i]);
        }
        answer(o, bus, b, (size_t)(3 + CE_OBD_VINLEN), now_ms);
    } else if (pid == 0x04 && have_cal) {
        unsigned char c[3 + 16];
        c[0] = 0x49;
        c[1] = 0x04;
        c[2] = 1;
        end = 0;                                  /* stop at the first NUL, pad with 0 */
        for (i = 0; i < 16; i++) {
            if (!end && o->cal_id[i] == '\0')
                end = 1;
            c[3 + i] = (unsigned char)(end ? 0 : o->cal_id[i]);
        }
        answer(o, bus, c, sizeof(c), now_ms);
    }
}

void ce_obd2_rx(ce_obd2 *o, int bus, const ce_can_frame *f, p_u32 now_ms)
{
    unsigned char d[4];
    ce_can_frame fc, r;
    int n;

    if (f->ext || o->in == NULL || o->cb == NULL)
        return;
    if (f->id == CE_OBD_REQUEST1 && f->len >= 1 && (f->d[0] >> 4) == CE_ISOTP_FLOW) {
        /* flow control of the tester for a multi-frame answer */
        if (ce_isotp_rx(&o->tp, f, now_ms, &fc))
            (void)ce_cb_tx(o->cb, bus, CE_CB_CAT_OBD, &fc);
        send_out(o, bus, now_ms);
        return;
    }
    if ((f->id != CE_OBD_REQUEST && f->id != CE_OBD_REQUEST1) || f->len < 2)
        return;
    o->n_req++;
    if (f->d[0] == 2 && f->d[1] == CE_OBD_CURRENT_DATA && f->len >= 3) {
        n = ce_obd2_pid(o->in, f->d[2], d);
        if (n > 0) {
            clear(&r);
            r.d[0] = (unsigned char)(2 + n);
            r.d[1] = 0x41;
            r.d[2] = f->d[2];
            r.d[3] = d[0];
            if (n > 1) r.d[4] = d[1];
            if (n > 2) r.d[5] = d[2];
            if (n > 3) r.d[6] = d[3];
            (void)ce_cb_tx(o->cb, bus, CE_CB_CAT_OBD, &r);   /* answered on the bus the request came from */
        }
    } else if (f->d[0] == 1 && (f->d[1] == CE_OBD_STORED_DTC || f->d[1] == CE_OBD_PENDING_DTC)) {
        mode_dtc(o, f->d[1], now_ms, bus);
    } else if (f->d[0] == 1 && f->d[1] == CE_OBD_CLEAR_DTC) {
        unsigned char ok = 0x44;
        o->clear_req = 1;
        answer(o, bus, &ok, 1u, now_ms);
    } else if (f->d[0] == 2 && f->d[1] == CE_OBD_VEHICLE_INFO && f->len >= 3) {
        mode_info(o, f->d[2], now_ms, bus);
    }
}

void ce_obd2_service(ce_obd2 *o, p_u32 now_ms)
{
    if (o->cb != NULL)
        send_out(o, o->tp.bus, now_ms);
}

static void on_rx(void *user, int bus, const ce_can_frame *f, p_u32 now_ms)
{
    ce_obd2_rx((ce_obd2 *)user, bus, f, now_ms);
}

int ce_obd2_attach(ce_obd2 *o, ce_cb *cb, const ce_obd_in *in)
{
    ce_cb_listener l;
    o->cb = cb;
    o->in = in;
    l.bus_mask = 0;
    l.decode = on_rx;
    l.request = NULL;
    l.req_delay_ms = 0;
    l.user = o;
    l.used = 0;
    l.id = CE_OBD_REQUEST;
    if (!ce_cb_listen(cb, &l))
        return 0;
    l.id = CE_OBD_REQUEST1;
    return ce_cb_listen(cb, &l);
}

/* ---------------------------------------------------------------- from the engine */

void ce_obd2_in_from_engine(ce_obd_in *in, const struct ce_engine *e)
{
    int i;
    in->fuel_load = (float)e->load10 / 10.0f;
    in->clt = (float)e->clt10 / 10.0f;
    in->iat = (float)e->iat10 / 10.0f;
    in->oil_temp = 0.0f;                         /* no oil temperature sensor on the tune page */
    in->stft1 = 1.0f + (float)e->stft10 / 1000.0f;
    in->stft2 = in->stft1;                       /* one trim for every bank */
    in->map_kpa = (float)e->map10 / 10.0f;
    in->rpm = (float)e->rpm;
    in->speed_kph = (float)e->speed10 / 10.0f;
    in->tps = (float)e->tps10 / 10.0f;
    in->lambda = e->lam_ok ? (float)e->lam_meas / 1000.0f : 0.0f;
    in->maf_gps = (float)e->maf10 / 10.0f;
    in->vbat_v = (float)e->vbat / 1000.0f;
    in->ethanol_pct = (float)e->eth;
    in->timing_deg = (float)e->cur.adv / 100.0f;
    in->fuel_gps = 0.0f;                         /* no consumption model yet */
    in->ndtc = 0;
    for (i = 0; i < CE_OBD_NDTC; i++)
        in->dtc[i] = 0;
}
