/* ce_cdash_ht.c - Haltech CAN broadcast protocol (universal C).
 * Translated from rusEFI firmware/controllers/can/can_dash_haltech.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. 1 Mbit/s, 11-bit ids, big-endian words.
 *
 * Deviations: frames rusEFI sends as constants (all-zero "todo" frames) are kept, so the
 * bus sees the same ids; values rusEFI takes from engine internals (injector duty, timing,
 * trigger counters, knock, brake/clutch/launch/AC/fan states) come in ce_cdash_in; float
 * to integer conversions saturate (see ce_cdash.c).
 */
#include "ce_cdash_i.h"

/* a frame of constant zeros (the "todo" frames) */
static int zero(ce_cdash_out *out, int n, p_u32 id, int len)
{
    (void)cd_new(out, n, id, len, CE_CANCAT_NBC, 0);
    return n + 1;
}

static ce_can_frame *nf(ce_cdash_out *out, int n, p_u32 id, int len)
{
    return cd_new(out, n, id, len, CE_CANCAT_NBC, 0);
}

int ce_cdash_haltech(const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n)
{
    ce_can_frame *f;
    float t;
    p_u32 v10;

    if (fl & CE_CI_20MS) {
        f = nf(out, n++, 0x360, 8);              /* 50 Hz */
        cd_be16(f, cd_u16f(in->rpm), 0);
        cd_be16(f, cd_u16f(in->map * 10.0f), 2);
        cd_be16(f, cd_u16f(in->tps1 * 10.0f), 4);         /* TPS y = x/10 */
        /* 6..7: coolant pressure */

        f = nf(out, n++, 0x361, 8);
        cd_be16(f, cd_u16f((in->fuel_press_low + CD_STD_ATMOSPHERE) * 10.0f), 0);
        cd_be16(f, cd_u16f((in->oil_press + CD_STD_ATMOSPHERE) * 10.0f), 2);
        cd_be16(f, cd_u16f(in->map), 4);                  /* engine demand */

        f = nf(out, n++, 0x362, 6);
        cd_be16(f, cd_u16f(in->inj_duty * 10.0f), 0);     /* stage 1 duty, y = x/10 */
        t = in->timing > 360.0f ? in->timing - 720.0f : in->timing;
        cd_be16(f, cd_wrap16(ce_clamp(ce_f2i(t * 10.0f), -32768L, 32767L)), 4);   /* ignition angle */

        n = zero(out, n, 0x3E5, 8);              /* ignition switch, turbo timer, steering, driveshaft */
        n = zero(out, n, 0x3EA, 8);
        n = zero(out, n, 0x3EB, 8);
        n = zero(out, n, 0x3EC, 8);
        n = zero(out, n, 0x3ED, 2);

        f = nf(out, n++, 0x471, 6);
        cd_be16(f, cd_u16f(in->pedal * 10.0f), 2);
    }

    if (fl & CE_CI_50MS) {
        n = zero(out, n, 0x363, 4);              /* 20 Hz: wheel slip, wheel diff */

        f = nf(out, n++, 0x368, 8);              /* wideband 1, 2 (3, 4 unused) */
        cd_be16(f, cd_u16f(in->lambda1 * 1000.0f), 0);
        cd_be16(f, cd_u16f(in->lambda2 * 1000.0f), 2);

        f = nf(out, n++, 0x369, 8);
        cd_be16(f, in->trig_errors, 0);          /* trigger system error count */
        cd_be16(f, in->trig_events, 2);          /* trigger counter */

        f = nf(out, n++, 0x36A, 4);
        v10 = cd_i16f(in->knock * 100.0f);       /* knock level 1 and 2 */
        cd_be16(f, v10, 0);
        cd_be16(f, v10, 2);

        n = zero(out, n, 0x36B, 8);

        f = nf(out, n++, 0x36C, 8);              /* wheel speeds */
        v10 = cd_u16f(in->vss * 10.0f);
        cd_be16(f, v10, 0);
        cd_be16(f, v10, 2);
        cd_be16(f, v10, 4);
        cd_be16(f, v10, 6);

        n = zero(out, n, 0x36D, 8);
        n = zero(out, n, 0x36E, 8);
        n = zero(out, n, 0x36F, 4);

        f = nf(out, n++, 0x370, 8);              /* vehicle speed */
        cd_be16(f, cd_u16f(in->vss * 10.0f), 0);

        n = zero(out, n, 0x3E6, 8);
        n = zero(out, n, 0x3E7, 8);
        n = zero(out, n, 0x3E8, 8);
        n = zero(out, n, 0x3E9, 8);
        n = zero(out, n, 0x3EE, 8);
        n = zero(out, n, 0x3EF, 8);

        f = nf(out, n++, 0x470, 8);
        f->d[7] = cd_u8f(in->gear);              /* rusEFI: Haltech's gear coding is an open question */

        n = zero(out, n, 0x472, 8);
    }

    if (fl & CE_CI_100MS) {
        n = zero(out, n, 0x371, 4);              /* 10 Hz: fuel flow */

        f = nf(out, n++, 0x372, 8);
        cd_be16(f, cd_u16f(in->vbat * 10.0f), 0);
        cd_be16(f, cd_u16f(in->baro * 10.0f), 6);

        f = nf(out, n++, 0x373, 8);              /* EGT 1..4 */
        cd_be16(f, cd_u16f(in->egt[0] * 10.0f), 0);
        cd_be16(f, cd_u16f(in->egt[1] * 10.0f), 2);
        cd_be16(f, cd_u16f(in->egt[2] * 10.0f), 4);
        cd_be16(f, cd_u16f(in->egt[3] * 10.0f), 6);

        n = zero(out, n, 0x374, 8);
        n = zero(out, n, 0x375, 8);
        n = zero(out, n, 0x376, 8);
    }

    if (fl & CE_CI_200MS) {
        f = nf(out, n++, 0x3E0, 8);              /* 5 Hz: temperatures in K, y = x/10 */
        cd_be16(f, cd_u16f((in->clt + CD_C_K_OFFSET) * 10.0f), 0);
        cd_be16(f, cd_u16f((in->iat + CD_C_K_OFFSET) * 10.0f), 2);
        cd_be16(f, cd_u16f((in->fuel_temp + CD_C_K_OFFSET) * 10.0f), 4);

        f = nf(out, n++, 0x3E1, 6);
        cd_be16(f, cd_u16f(in->ethanol * 10.0f), 4);      /* fuel composition */

        f = nf(out, n++, 0x3E2, 2);
        cd_be16(f, cd_u16f(in->fuel_level * 10.0f), 0);   /* fuel level */

        n = zero(out, n, 0x3E3, 8);              /* fuel trims */

        f = nf(out, n++, 0x3E4, 8);
        if (in->brake)     f->d[1] |= 1u << 2;
        if (in->clutch)    f->d[1] |= 1u << 1;
        if (in->launch)    f->d[2] |= 1u << 7;
        if (in->launch_sw) f->d[2] |= 1u << 6;
        if (in->ac_button) f->d[3] |= 1u << 5;
        if (in->ac_on)     f->d[3] |= 1u << 4;
        if (in->fan2)      f->d[3] |= 1u << 1;
        if (in->fan)       f->d[3] |= 1u << 0;
        if (in->rpm > 0.0f && (in->vbat_valid ? in->vbat : CD_VBAT_FALLBACK) < 13.0f)
            f->d[7] |= 1u << 6;                  /* battery light */
    }
    return n;
}
