/* ce_cdash_aim.c - AiM CAN dash (0x5F0-0x5F7) and MegaSquirt simple broadcast (universal C).
 * Translated from rusEFI firmware/controllers/can/can_dash.cpp (Aim5f0..Aim5f7,
 * canDashboardAim) and can_dash_ms.cpp (ms1512..ms1516, canDashboardTS) at 4185dc5,
 * (C) rusEFI contributors, GPL v3. AiM protocol: aimtechnologies.com AiM_CAN_101.
 *
 * rusEFI builds these frames as packed structs of scaled_channel fields (little-endian
 * on the STM32); here each field is stored at its byte offset with the same scale and
 * round-to-nearest, saturating where scaled_channel's cast would be undefined.
 */
#include "ce_cdash_i.h"
#include "ce_cfg.h"

static void put_u16(ce_can_frame *f, int off, float v, float mul)
{
    cd_le16(f, cd_sc_u16(v, mul), off);
}

static void put_s16(ce_can_frame *f, int off, float v, float mul)
{
    cd_le16(f, cd_wrap16(cd_sc_s16(v, mul)), off);
}

int ce_cdash_aim(const ce_cfg *c, const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n)
{
    ce_can_frame *f;
    float delta, lph;
    int bus = (int)c->canBroadcastUseChannel;

    if (!(fl & CE_CB_10MS))
        return n;

    f = cd_new(out, n++, 0x5F0, 8, CE_CB_CAT_NBC, bus);
    cd_le16(f, cd_u16f(in->rpm), 0);                 /* Rpm, scale 1 */
    put_u16(f, 2, in->tps1, 650.0f);                 /* Tps */
    put_u16(f, 4, in->pedal, 650.0f);                /* Pps */
    put_u16(f, 6, in->vss, 100.0f);                  /* Vss */

    (void)cd_new(out, n++, 0x5F1, 8, CE_CB_CAT_NBC, bus);   /* wheel speeds: not handled, 0 */

    f = cd_new(out, n++, 0x5F2, 8, CE_CB_CAT_NBC, bus);
    put_u16(f, 0, in->iat + 45.0f, 190.0f);
    put_u16(f, 2, in->clt + 45.0f, 190.0f);
    put_u16(f, 4, in->fuel_temp + 45.0f, 190.0f);
    put_u16(f, 6, in->oil_temp + 45.0f, 190.0f);

    f = cd_new(out, n++, 0x5F3, 8, CE_CB_CAT_NBC, bus);
    put_u16(f, 0, 10.0f * in->map, 10.0f);           /* MAP, Baro: millibar, 10 per kPa */
    put_u16(f, 2, 10.0f * in->baro, 10.0f);
    put_u16(f, 4, in->oil_press / 100.0f, 1000.0f);  /* oil, fuel: bar, 100 kPa per bar */
    put_u16(f, 6, in->fuel_press_inj / 100.0f, 20.0f);

    f = cd_new(out, n++, 0x5F4, 8, CE_CB_CAT_NBC, bus);
    delta = in->map - (in->baro_valid ? in->baro : CD_STD_ATMOSPHERE);
    put_u16(f, 0, delta / 100.0f, 10000.0f);         /* Boost, bar (negative saturates to 0) */
    put_u16(f, 2, in->vbat, 3200.0f);
    lph = in->fuel_gps * 3600.0f * 0.00139f;         /* g/s -> g/h -> L/h */
    put_u16(f, 4, 10.0f * lph, 10.0f);
    cd_le16(f, cd_wrap16(ce_clamp(ce_f2i(in->gear), -32768L, 32767L)), 6);   /* Gear */

    f = cd_new(out, n++, 0x5F5, 8, CE_CB_CAT_NBC, bus);
    put_u16(f, 6, in->fuel_level, 100.0f);           /* shift flag, gear time, TPS V: 0 */

    f = cd_new(out, n++, 0x5F6, 8, CE_CB_CAT_NBC, bus);
    put_u16(f, 0, in->lambda1, 2000.0f);
    put_u16(f, 2, in->lambda2, 2000.0f);             /* lambda temperatures: 0 */

    f = cd_new(out, n++, 0x5F7, 8, CE_CB_CAT_NBC, bus);
    put_u16(f, 4, in->target_lambda, 2000.0f);       /* lambda errors 0; both targets equal */
    put_u16(f, 6, in->target_lambda, 2000.0f);
    return n;
}

int ce_cdash_ms(const ce_cdash_in *in, p_u32 fl, ce_cdash_out *out, int n)
{
    ce_can_frame *f;
    p_u32 base = CE_MS_BASE_ID;
    float t;

    if (!(fl & CE_CB_10MS))
        return n;

    f = cd_new(out, n++, base, 8, CE_CB_CAT_NBC, 0);         /* ms1512 */
    put_s16(f, 0, in->map, 10.0f);                           /* kPa */
    cd_le16(f, cd_u16f(in->rpm), 2);
    put_s16(f, 4, in->clt * 9.0f / 5.0f + 32.0f, 10.0f);     /* Fahrenheit! */
    put_s16(f, 6, in->tps1, 10.0f);                          /* % */

    f = cd_new(out, n++, base + 1u, 8, CE_CB_CAT_NBC, 0);    /* ms1513 */
    put_u16(f, 0, in->inj_ms, 1000.0f);                      /* pw1, pw2: ms (TODO per bank in rusEFI) */
    put_u16(f, 2, in->inj_ms, 1000.0f);
    put_s16(f, 4, in->iat * 9.0f / 5.0f + 32.0f, 10.0f);     /* mat, Fahrenheit */
    t = in->timing > 360.0f ? in->timing - 720.0f : in->timing;
    put_s16(f, 6, t, 10.0f);                                 /* advance, deg */

    f = cd_new(out, n++, base + 2u, 8, CE_CB_CAT_NBC, 0);    /* ms1514 */
    f->d[0] = (unsigned char)cd_sc_u8(in->target_lambda * CD_STOICH, 10.0f);   /* afrtgt1 */
    f->d[1] = (unsigned char)cd_sc_u8(in->lambda1 * CD_STOICH, 10.0f);         /* AFR1 */
    put_s16(f, 2, in->stft, 10.0f);                          /* EGOcor1 (egt1 at 4: 0 in rusEFI) */
    put_s16(f, 6, in->inj_ms, 10.0f);                        /* pwseq1 */

    f = cd_new(out, n++, base + 3u, 8, CE_CB_CAT_NBC, 0);    /* ms1515 */
    put_u16(f, 0, in->vbat, 10.0f);                          /* sensor1, sensor2: 0 */
    f->d[6] = (unsigned char)cd_sc_u8(in->knock, 10.0f);     /* knk_rtd */

    f = cd_new(out, n++, base + 4u, 8, CE_CB_CAT_NBC, 0);    /* ms1516 */
    put_u16(f, 0, in->vss, 10.0f);                           /* VSS1 (tc_retard, launch_timing: 0) */
    return n;
}
