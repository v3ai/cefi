/* ce_cdash.c - CAN dashboard protocols: selector, helpers and the OE dashes (universal C).
 * Translated from rusEFI firmware/controllers/can/can_dash.cpp (BMW E46/E90, Fiat, VAG,
 * Mazda RX-8, W202, VAG MQB, Genesis Coupe, updateDash), can_dash_nissan.cpp,
 * can_dash_honda.cpp, can_bmw.h and can_vag.h at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Haltech is in ce_cdash_ht.c, AiM and the MS broadcast in ce_cdash_aim.c.
 *
 * Deviations from rusEFI, all in the conversions:
 *  - a float or int stored in a narrower integer saturates (floats) or wraps modulo 2^n
 *    (ints) where the C++ conversion is undefined (floats out of range) or implementation
 *    defined; for values in range the frames are identical;
 *  - rusEFI computes some constants in double ((clt + 48.373) / 0.75, rpm / 3.15, rpm * 6.4);
 *    here they are float (the core is single precision), except rpm / 3.15 which is
 *    computed as rpm * 20 / 63 (exact at the multiples of 3.15 a double would round);
 *  - the CAN driver (CanTxMessage, bus, transmit queue) is gone: frames are returned.
 */
#include "ce_cdash_i.h"

/* ---------------------------------------------------------------- helpers */

ce_can_frame *cd_new(ce_cdash_out *out, int n, p_u32 id, int len, int cat, int bus)
{
    ce_can_frame *f = &out[n].f;
    int i;

    f->id = id;
    f->ext = 0;
    f->len = len;
    for (i = 0; i < 8; i++)
        f->d[i] = 0;
    out[n].cat = (unsigned char)cat;
    out[n].bus = (unsigned char)bus;
    return f;
}

p_u32 cd_u16f(float v)
{
    p_s32 i = ce_f2i(v);
    return i < 0 ? 0u : (i > 65535 ? 65535u : (p_u32)i);
}

p_u32 cd_wrap16(p_s32 v)
{
    return (p_u32)v & 0xFFFFu;
}

unsigned char cd_wrap8(p_s32 v)
{
    return (unsigned char)((p_u32)v & 0xFFu);
}

unsigned char cd_u8f(float v)
{
    p_s32 i = ce_f2i(v);
    return (unsigned char)(i < 0 ? 0 : (i > 255 ? 255 : i));
}

unsigned char cd_i8f(float v)
{
    return cd_wrap8(ce_f2i(v));
}

p_u32 cd_i16f(float v)
{
    return cd_wrap16(ce_f2i(v));
}

void cd_le16(ce_can_frame *f, p_u32 v, int off)
{
    f->d[off] = (unsigned char)(v & 0xFFu);
    f->d[off + 1] = (unsigned char)((v >> 8) & 0xFFu);
}

void cd_be16(ce_can_frame *f, p_u32 v, int off)
{
    f->d[off] = (unsigned char)((v >> 8) & 0xFFu);
    f->d[off + 1] = (unsigned char)(v & 0xFFu);
}

p_u32 cd_sc_u16(float v, float mul)
{
    p_s32 i = ce_f2i_round(v * mul);
    return i < 0 ? 0u : (i > 65535 ? 65535u : (p_u32)i);
}

p_s32 cd_sc_s16(float v, float mul)
{
    return ce_clamp(ce_f2i_round(v * mul), -32768L, 32767L);
}

p_u32 cd_sc_u8(float v, float mul)
{
    p_s32 i = ce_f2i_round(v * mul);
    return i < 0 ? 0u : (i > 255 ? 255u : (p_u32)i);
}

/* ------------------------------------------------------------------ setup */

void ce_cdash_cfg_defaults(ce_cdash_cfg *c)
{
    c->nbc_type = CE_NBC_NONE;
    c->baud = CE_CAN_B500KBPS;   /* setDefaultCanSettings(): OBD-II default rate */
    c->aim_bus = 0;              /* canBroadcastUseChannel: CAN_BUS_FIRST */
    c->ms_base_id = 1512;        /* can_dash_ms.cpp: "TODO: get from settings" */
}

void ce_cdash_init(ce_cdash *s)
{
    s->rpmcounter = 0;
    s->seatbeltcnt = 0;
    s->abscounter = 0xF0;
    s->brakecnt_1 = 0xF0;
    s->brakecnt_2 = 0xF0;
    s->tmp_cnt = 0;
    s->gear_cnt = 0;
    s->mph_a = 0;
    s->mph_2a = 0;
    s->mph_last = 0;
    s->mph_counter = 0xF000u;
    s->mph_timer = 0;
    s->cluster_time_set = 0;
    s->nissan_roll = 0;
    s->honda_roll = 0;
}

p_u32 ce_cdash_flags(p_u32 n)
{
    p_u32 m = CE_CI_5MS;

    if (n % 2u == 0) m |= CE_CI_10MS;
    if (n % 4u == 0) m |= CE_CI_20MS;
    if (n % 10u == 0) m |= CE_CI_50MS;
    if (n % 20u == 0) m |= CE_CI_100MS;
    if (n % 40u == 0) m |= CE_CI_200MS;
    if (n % 50u == 0) m |= CE_CI_250MS;
    if (n % 100u == 0) m |= CE_CI_500MS;
    if (n % 200u == 0) m |= CE_CI_1000MS;
    return m;
}

/* ------------------------------------------------------------------ dashes */

/* canDashboardBmwE46: 0x316 (ASC: rpm), 0x329 (DME2: coolant) */
static int bmw_e46(const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n)
{
    ce_can_frame *f;

    if (!(fl & CE_CI_10MS))
        return n;
    f = cd_new(out, n++, 0x316, 8, CE_CANCAT_NBC, 0);
    f->d[0] = 0x05;                                  /* ASC message */
    f->d[1] = 0x0C;                                  /* indexed engine torque, TBD */
    cd_le16(f, cd_i16f(in->rpm * 6.4f), 2);
    f->d[4] = 0x0C;
    f->d[5] = 0x15;
    f->d[6] = 0x00;
    f->d[7] = 0x35;

    f = cd_new(out, n++, 0x329, 8, CE_CANCAT_NBC, 0);
    f->d[0] = 0x11;
    f->d[1] = cd_u8f((in->clt + 48.373f) / 0.75f);
    f->d[2] = 0x00;                                  /* baro sensor */
    f->d[3] = 0x08;
    return n;
}

/* canMazdaRX8 */
static int mazda_rx8(const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n)
{
    ce_can_frame *f;
    float clt = in->clt_valid ? in->clt : 0.0f;

    if (!(fl & CE_CI_50MS))
        return n;
    (void)cd_new(out, n++, 0x300, 8, CE_CANCAT_NBC, 0);   /* steering warning: all zero */

    f = cd_new(out, n++, 0x201, 8, CE_CANCAT_NBC, 0);
    /* rusEFI: setShortValue(SWAP_UINT16(...)), i.e. big-endian */
    cd_be16(f, cd_u16f(in->rpm * 4.0f), 0);
    cd_le16(f, 0xFFFFu, 2);
    cd_be16(f, cd_i16f(100.0f * in->vss + 10000.0f), 4);

    f = cd_new(out, n++, 0x212, 8, CE_CANCAT_NBC, 0);
    f->d[0] = 0xFE;
    f->d[1] = 0xFE;
    f->d[2] = 0xFE;
    f->d[3] = 0x34;                                  /* DSC OFF */
    f->d[4] = 0x00;
    f->d[5] = 0x40;                                  /* TCS */

    f = cd_new(out, n++, 0x420, 8, CE_CANCAT_NBC, 0);
    f->d[0] = cd_u8f(clt + 57.0f);                   /* temp gauge */
    f->d[4] = 0x01;                                  /* oil pressure (not really a gauge) */
    if (in->rpm > 0.0f && (in->vbat_valid ? in->vbat : CD_VBAT_FALLBACK) < 13.0f)
        f->d[6] |= 1u << 6;                          /* battery light */
    if (!in->clt_valid || in->clt > 105.0f)
        f->d[6] |= 1u << 1;                          /* coolant light (also on sensor failure) */
    return n;
}

/* canDashboardFiat */
static int fiat(const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n)
{
    ce_can_frame *f;

    if (!(fl & CE_CI_50MS))
        return n;
    f = cd_new(out, n++, 0x561, 8, CE_CANCAT_NBC, 0);
    cd_le16(f, cd_i16f(in->clt - 40.0f), 3);
    cd_le16(f, cd_u16f(in->rpm / 32.0f), 6);
    return n;
}

/* canDashboardVAG */
static int vag(const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n)
{
    ce_can_frame *f;
    p_u32 clt;

    if (!(fl & CE_CI_10MS))
        return n;
    clt = cd_i16f((in->clt + 48.373f) / 0.75f);
    f = cd_new(out, n++, 0x280, 8, CE_CANCAT_NBC, 0);        /* CAN_VAG_Motor_1 */
    cd_le16(f, cd_u16f(in->rpm * 4.0f), 2);
    f = cd_new(out, n++, 0x288, 8, CE_CANCAT_NBC, 0);        /* CAN_VAG_Motor_2 */
    cd_le16(f, clt, 1);
    f = cd_new(out, n++, 0x420, 8, CE_CANCAT_NBC, 0);        /* CAN_VAG_CLT_V2 */
    cd_le16(f, clt, 4);
    f = cd_new(out, n++, 0x3D0, 8, CE_CANCAT_NBC, 0);        /* CAN_VAG_IMMO */
    cd_le16(f, 0x80u, 1);
    return n;
}

/* canDashboardW202 */
static int w202(const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n)
{
    static const unsigned char s2[8] = { 0, 0x3D, 0x63, 0x41, 0x00, 0x05, 0x50, 0x00 };
    static const unsigned char alive[8] = { 0x0A, 0x18, 0x00, 0x00, 0xC0, 0x00, 0x00, 0x00 };
    static const unsigned char s3[8] = { 0x00, 0x00, 0x6D, 0x7B, 0x21, 0x07, 0x33, 0x05 };
    ce_can_frame *f;
    int i;

    if (fl & CE_CI_20MS) {
        f = cd_new(out, n++, 0x308, 8, CE_CANCAT_NBC, 0);    /* W202_STAT_1 */
        f->d[0] = 0x08;
        cd_be16(f, cd_u16f(in->rpm), 1);
    }
    if (fl & CE_CI_100MS) {
        f = cd_new(out, n++, 0x608, 8, CE_CANCAT_NBC, 0);    /* W202_STAT_2 */
        for (i = 1; i < 8; i++)
            f->d[i] = s2[i];
        f->d[0] = cd_i8f(in->clt + 40.0f);                   /* CLT, -40 offset */
    }
    if (fl & CE_CI_200MS) {
        f = cd_new(out, n++, 0x210, 8, CE_CANCAT_NBC, 0);    /* W202_ALIVE */
        for (i = 0; i < 8; i++)
            f->d[i] = alive[i];
        f = cd_new(out, n++, 0x310, 8, CE_CANCAT_NBC, 0);    /* W202_STAT_3 */
        for (i = 0; i < 8; i++)
            f->d[i] = s3[i];
    }
    return n;
}

/* canDashboardGenesisCoupe */
static int genesis(const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n)
{
    ce_can_frame *f;

    if (!(fl & CE_CI_50MS))
        return n;
    f = cd_new(out, n++, 0x316, 8, CE_CANCAT_NBC, 0);
    cd_be16(f, cd_u16f(in->rpm * 4.0f), 3);
    f = cd_new(out, n++, 0x329, 8, CE_CANCAT_NBC, 0);
    f->d[1] = cd_i8f(in->clt * 2.0f);
    return n;
}

/* canDashboardVagMqb */
static int mqb(const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n)
{
    ce_can_frame *f;

    if (!(fl & CE_CI_50MS))
        return n;
    f = cd_new(out, n++, 0x3C0, 4, CE_CANCAT_NBC, 0);        /* 'turn-on' */
    f->d[2] = 3;                                             /* ignition ON */
    f = cd_new(out, n++, 0x107, 8, CE_CANCAT_NBC, 0);        /* RPM */
    cd_le16(f, cd_u16f(in->rpm / 3.5f), 3);
    return n;
}

/* canDashboardBmwE90 */
static int bmw_e90(ce_cdash *s, const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n)
{
    ce_can_frame *f;

    if (fl & CE_CI_50MS) {
        f = cd_new(out, n++, 0x130, 5, CE_CANCAT_NBC, 0);    /* E90_T15, 'turn-on' */
        f->d[0] = 0x45;
        f->d[1] = 0x41;
        f->d[2] = 0x61;
        f->d[3] = 0x8F;
        f->d[4] = 0xFC;

        f = cd_new(out, n++, 0x34F, 2, CE_CANCAT_OBD, 0);    /* E90_EBRAKE */
        f->d[0] = 0xFD;
        f->d[1] = 0xFF;

        s->rpmcounter = (unsigned char)(s->rpmcounter + 1u);
        if (s->rpmcounter > 0xFE)
            s->rpmcounter = 0xF0;
        f = cd_new(out, n++, 0x175, 3, CE_CANCAT_OBD, 0);    /* E90_RPM */
        f->d[0] = s->rpmcounter;
        cd_le16(f, cd_u16f(in->rpm * 4.0f), 1);

        s->tmp_cnt = (unsigned char)(s->tmp_cnt + 1u);
        if (s->tmp_cnt >= 0x0F)
            s->tmp_cnt = 0x00;
        f = cd_new(out, n++, 0x1D0, 8, CE_CANCAT_OBD, 0);    /* E90_TEMP: all in C */
        f->d[0] = cd_i8f(in->clt + 49.0f);                   /* coolant */
        f->d[1] = cd_i8f(in->aux_temp1 + 49.0f);             /* oil (AuxTemp1) */
        f->d[2] = s->tmp_cnt;
        f->d[3] = 0xC8;
        f->d[4] = 0xA7;
        f->d[5] = 0xD3;
        f->d[6] = 0x0D;
        f->d[7] = 0xA8;
    }

    if (fl & CE_CI_100MS) {
        s->seatbeltcnt = (unsigned char)(s->seatbeltcnt + 1u);
        if (s->seatbeltcnt > 0xFE)
            s->seatbeltcnt = 0x00;
        f = cd_new(out, n++, 0x0D7, 2, CE_CANCAT_NBC, 0);    /* E90_SEATBELT_COUNTER */
        f->d[0] = s->seatbeltcnt;
        f->d[1] = 0xFF;

        s->brakecnt_1 = (unsigned char)(s->brakecnt_1 + 16u);
        s->brakecnt_2 = (unsigned char)(s->brakecnt_2 + 16u);
        if (s->brakecnt_1 > 0xEF)
            s->brakecnt_1 = 0x0F;
        if (s->brakecnt_2 > 0xF0)
            s->brakecnt_2 = 0xA0;
        f = cd_new(out, n++, 0x19E, 8, CE_CANCAT_NBC, 0);    /* E90_BRAKE_COUNTER */
        f->d[0] = 0x00;
        f->d[1] = 0xE0;
        f->d[2] = s->brakecnt_1;
        f->d[3] = 0xFC;
        f->d[4] = 0xFE;
        f->d[5] = 0x41;
        f->d[6] = 0x00;
        f->d[7] = s->brakecnt_2;

        s->abscounter = (unsigned char)(s->abscounter + 1u);
        if (s->abscounter > 0xFE)
            s->abscounter = 0xF0;
        f = cd_new(out, n++, 0x0C0, 2, CE_CANCAT_NBC, 0);    /* E90_ABS_COUNTER */
        f->d[0] = s->abscounter;
        f->d[1] = 0xFF;

        f = cd_new(out, n++, 0x349, 5, CE_CANCAT_NBC, 0);    /* E90_FUEL */
        f->d[0] = 0x76;
        f->d[1] = 0x0F;
        f->d[2] = 0xBE;
        f->d[3] = 0x1A;
        f->d[4] = 0x00;

        s->gear_cnt = (unsigned char)(s->gear_cnt + 1u);
        if (s->gear_cnt >= 0x0F)
            s->gear_cnt = 0x00;
        f = cd_new(out, n++, 0x1D2, 6, CE_CANCAT_NBC, 0);    /* E90_GEAR */
        f->d[0] = 0x78;
        f->d[1] = 0x0F;
        f->d[2] = 0xFF;
        f->d[3] = (unsigned char)(((unsigned)s->gear_cnt << 4) | 0x0Cu);
        f->d[4] = 0xF1;
        f->d[5] = 0xFF;

        {   /* E90_SPEED (compiled out of rusEFI's unit tests, real on the ECU) */
            float mph = in->vss * 0.6213712f;
            p_u32 ctr = (in->now_ms - s->mph_timer) / 50u;
            float a = (float)ctr * mph / 2.0f;

            /* rusEFI: static_cast<uint8_t>(float), out of range for a long gap (undefined);
             * both compilers rusEFI runs on give the low byte of the integer part */
            s->mph_a = (unsigned char)(ce_f2u(a) & 0xFFu);
            s->mph_2a = (unsigned char)((unsigned)s->mph_a + (unsigned)s->mph_last);
            s->mph_last = s->mph_2a;
            s->mph_counter = (p_u16)((s->mph_counter + ctr * 100u) & 0xFFFFu);
            if (s->mph_counter >= 0xFFF0u)
                s->mph_counter = 0xF000u;
            s->mph_timer = in->now_ms;
            f = cd_new(out, n++, 0x1A6, 8, CE_CANCAT_NBC, 0);
            cd_le16(f, s->mph_2a, 0);
            cd_le16(f, s->mph_2a, 2);
            cd_le16(f, s->mph_2a, 4);
            f->d[6] = (unsigned char)(s->mph_counter & 0xFFu);
            f->d[7] = (unsigned char)((s->mph_counter >> 8) | 0xF0u);   /* '| 0xF0' as rusEFI */
        }
    }

    if (!s->cluster_time_set) {                  /* sent once: the cluster clock */
        f = cd_new(out, n++, 0x39E, 8, CE_CANCAT_NBC, 0);    /* E90_TIME */
        f->d[0] = cd_wrap8(in->rtc_hour);
        f->d[1] = cd_wrap8(in->rtc_min);
        f->d[2] = cd_wrap8(in->rtc_sec);
        f->d[3] = cd_wrap8(in->rtc_day);
        f->d[4] = (unsigned char)((((p_u32)in->rtc_month << 4) | 0x0Fu) & 0xFFu)   /* unsigned: no signed overflow */;
        f->d[5] = cd_wrap8(in->rtc_year & 0xFF);
        f->d[6] = (unsigned char)((((p_u32)in->rtc_year >> 8) | 0xF0u) & 0xFFu);      /* collides CAN dash at 4096! */
        f->d[7] = 0xF2;
        s->cluster_time_set = 1;
    }
    return n;
}

/* canDashboardNissanVQ */
static int nissan_vq(ce_cdash *s, const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n)
{
    static const unsigned char magic[4] = { 0x03, 0x23, 0x42, 0x63 };
    ce_can_frame *f;

    if (!(fl & CE_CI_50MS))
        return n;
    f = cd_new(out, n++, 0x1F9, 8, CE_CANCAT_NBC, 0);        /* NISSAN_ENGINE_1_RPM */
    cd_be16(f, cd_u16f(in->rpm * 8.0f), 2);

    f = cd_new(out, n++, 0x551, 8, CE_CANCAT_OBD, 0);        /* NISSAN_ENGINE_5_CLT */
    f->d[0] = cd_wrap8(ce_f2i(in->clt) + 45);

    f = cd_new(out, n++, 0x23D, 8, CE_CANCAT_NBC, 0);        /* NISSAN_ENGINE_3 */
    s->nissan_roll = (s->nissan_roll + 1) % 4;
    f->d[0] = magic[s->nissan_roll];
    f->d[1] = cd_i8f(in->pedal * 255.0f / 100.0f);
    /* rusEFI: (int)(rpm / 3.15), a double division; rpm * 20 / 63 is the same quotient */
    cd_le16(f, cd_i16f(in->rpm * 20.0f / 63.0f), 3);
    f->d[7] = 0x70;
    return n;
}

unsigned char ce_cdash_honda_csum(unsigned id, int len, const unsigned char *d)
{
    int sum = 0, i;
    unsigned v;

    for (i = 0; i < len; i++) {
        /* only the upper nibble of the last byte is counted: the low one is the checksum */
        v = (i == len - 1) ? (d[i] & 0xF0u) : d[i];
        sum += (int)((v >> 4) & 0xFu);
        if (i < len - 1)
            sum += (int)(v & 0xFu);
    }
    sum += (int)((id >> 8) & 0xFu);
    sum += (int)((id >> 4) & 0xFu);
    sum += (int)(id & 0xFu);
    sum += 8;                                    /* rusEFI: "Magic number" */
    return (unsigned char)((0x10 - (sum & 0xF)) & 0xF);
}

/* one Honda frame: counter in the high nibble of the last byte, checksum in the low one */
static ce_can_frame *honda_frame(ce_cdash_out *out, int n, unsigned id, int len)
{
    return cd_new(out, n, id, len, CE_CANCAT_HONDA_NBC, 0);
}

static void honda_seal(ce_can_frame *f, int roll)
{
    unsigned char *last = &f->d[f->len - 1];

    *last = (unsigned char)((unsigned)roll << 4);
    *last = (unsigned char)(*last | (ce_cdash_honda_csum((unsigned)f->id, f->len, f->d) & 0xFu));
}

/* canDashboardHondaK */
static int honda_k(ce_cdash *s, const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n)
{
    ce_can_frame *f;
    p_u32 v;
    int n0 = n, i;

    if (!(fl & CE_CI_20MS))
        return n;
    s->honda_roll = (s->honda_roll + 1) & 3;

    f = honda_frame(out, n++, 0x1DC, 4);                     /* tach */
    f->d[0] = 0x02;                                          /* constant, "i think" */
    cd_be16(f, cd_u16f(in->rpm), 1);
    honda_seal(f, s->honda_roll);

    f = honda_frame(out, n++, 0x158, 8);                     /* speed */
    v = cd_u16f(in->vss * 160.0f);
    cd_be16(f, v, 0);
    cd_be16(f, v, 4);
    honda_seal(f, s->honda_roll);

    s->honda_roll = (s->honda_roll + 1) & 3;                 /* rusEFI bumps it again here */
    f = honda_frame(out, n++, 0x17C, 8);                     /* CEL */
    f->d[1] = 0xEA;
    honda_seal(f, s->honda_roll);

    f = honda_frame(out, n++, 0x166, 4);                     /* IMA */
    f->d[0] = 0x50;
    f->d[1] = 0x1D;
    f->d[2] = 0xEC;
    honda_seal(f, s->honda_roll);

    f = honda_frame(out, n++, 0x039, 2);                     /* airbag */
    honda_seal(f, s->honda_roll);

    f = honda_frame(out, n++, 0x18E, 3);                     /* EPS */
    honda_seal(f, s->honda_roll);

    f = honda_frame(out, n++, 0x333, 8);                     /* TPMS */
    honda_seal(f, s->honda_roll);

    f = honda_frame(out, n++, 0x1A4, 8);                     /* VSA */
    honda_seal(f, s->honda_roll);

    f = honda_frame(out, n++, 0x324, 8);                     /* temperatures */
    f->d[0] = cd_u8f(in->clt + 40.0f);
    f->d[1] = cd_u8f(in->iat + 40.0f);
    honda_seal(f, s->honda_roll);

    /* rusEFI keeps all nine CanTxMessage objects in one scope and a message is queued by
     * its destructor, so they go out in the reverse order: temperatures first, tach last */
    for (i = 0; i < 4; i++) {
        ce_cdash_out t = out[n0 + i];

        out[n0 + i] = out[n - 1 - i];
        out[n - 1 - i] = t;
    }
    return n;
}

/* ---------------------------------------------------------------- selector */

static int dispatch(ce_cdash *s, const ce_cdash_cfg *c, const ce_cdash_in *in, p_u32 counter,
                    ce_cdash_out *tmp)
{
    p_u32 fl = ce_cdash_flags(counter);
    int n = 0;

    switch (c->nbc_type) {
    case CE_NBC_NONE:
        break;
    case CE_NBC_BMW_E46:      n = bmw_e46(in, fl, tmp, n); break;
    case CE_NBC_HALTECH:
        if (c->baud != CE_CAN_B1MBPS)            /* criticalAssertVoid: Haltech requires 1Mbps */
            return -1;
        n = ce_cdash_haltech(in, fl, tmp, n);
        break;
    case CE_NBC_FIAT:         n = fiat(in, fl, tmp, n); break;
    case CE_NBC_VAG:          n = vag(in, fl, tmp, n); break;
    case CE_NBC_MAZDA_RX8:    n = mazda_rx8(in, fl, tmp, n); break;
    case CE_NBC_W202_C180:    n = w202(in, fl, tmp, n); break;
    case CE_NBC_BMW_E90:      n = bmw_e90(s, in, fl, tmp, n); break;
    case CE_NBC_MQB:          n = mqb(in, fl, tmp, n); break;
    case CE_NBC_NISSAN_VQ:    n = nissan_vq(s, in, fl, tmp, n); break;
    case CE_NBC_GENESIS_COUPE: n = genesis(in, fl, tmp, n); break;
    case CE_NBC_HONDA_K:      n = honda_k(s, in, fl, tmp, n); break;
    case CE_NBC_AIM:          n = ce_cdash_aim(c, in, fl, tmp, n); break;
    case CE_NBC_MS_SIMPLE:    n = ce_cdash_ms(c, in, fl, tmp, n); break;
    default:
        return -1;                               /* criticalError("Unsupported CAN dash type") */
    }
    return n;
}

/* A buffer of CE_CDASH_MAXOUT frames is written directly; only a smaller `max` (rare) goes
 * through a local copy, so the usual 5 ms call does not put about a kilobyte on the stack. */
static int update_small(ce_cdash *s, const ce_cdash_cfg *c, const ce_cdash_in *in, p_u32 counter,
                        ce_cdash_out *out, int max)
{
    ce_cdash_out tmp[CE_CDASH_MAXOUT];
    int n = dispatch(s, c, in, counter, tmp), i;

    if (n > max)
        n = max;
    for (i = 0; i < n; i++)
        out[i] = tmp[i];
    return n;
}

int ce_cdash_update(ce_cdash *s, const ce_cdash_cfg *c, const ce_cdash_in *in, p_u32 counter,
                    ce_cdash_out *out, int max)
{
    if (max < CE_CDASH_MAXOUT)
        return update_small(s, c, in, counter, out, max);
    return dispatch(s, c, in, counter, out);
}
