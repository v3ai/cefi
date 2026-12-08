/* ce_h7.c - the STM32H7 platform's arithmetic (universal C). New code, see ce_h7.h. */
#include "ce_h7.h"

int ce_h7_pll_fit(p_u32 in_mhz, p_u32 vco_mhz, p_u32 *m, p_u32 *n)
{
    p_u32 k, nn;

    if (in_mhz == 0u)
        return 0;
    for (k = (in_mhz + 1u) / 2u; k <= in_mhz && k <= 63u; k++) {
        if (k == 0u || (vco_mhz * k) % in_mhz != 0u)
            continue;
        nn = vco_mhz * k / in_mhz;
        if (nn < 4u || nn > 512u)
            continue;
        *m = k;
        *n = nn;
        return 1;
    }
    return 0;
}

p_u32 ce_h7_pll_rge(p_u32 in_mhz, p_u32 m)
{
    return in_mhz >= 2u * m ? 1u : 0u;
}

int ce_h7_fdcan_nbtp(p_u32 kernel_hz, p_u32 bitrate, p_u32 *nbtp)
{
    p_u32 brp, tq, best_brp = 0, best_tq = 0, best_err = 0;
    p_u32 sample, err, seg1, seg2, sjw;

    if (bitrate == 0u || bitrate > 8000000UL || kernel_hz < bitrate)
        return 0;
    for (brp = 1; brp <= 512u; brp++) {
        p_u32 per = bitrate * brp;                 /* kernel clocks per quantum x bitrate */

        if (per > kernel_hz || kernel_hz % per != 0u)
            continue;
        tq = kernel_hz / per;
        if (tq < 8u || tq > 25u)
            continue;
        sample = (7u * tq + 4u) / 8u;              /* sample point, in quanta, nearest 87.5 % */
        err = sample * 8u > 7u * tq ? sample * 8u - 7u * tq : 7u * tq - sample * 8u;
        if (best_tq == 0u || err < best_err || (err == best_err && tq > best_tq)) {
            best_brp = brp;
            best_tq = tq;
            best_err = err;
        }
    }
    if (best_tq == 0u)
        return 0;
    sample = (7u * best_tq + 4u) / 8u;
    seg1 = sample - 1u;                            /* after the 1 quantum of synchronisation */
    seg2 = best_tq - sample;
    sjw = seg2 < 4u ? seg2 : 4u;
    *nbtp = ((sjw - 1u) << 25) | ((best_brp - 1u) << 16) | ((seg1 - 1u) << 8) | (seg2 - 1u);
    return 1;
}

void ce_h7_fdcan_pack(const ce_can_frame *f, p_u32 w[4])
{
    p_u32 lo = 0, hi = 0;
    int i;

    for (i = 0; i < 4; i++) {
        lo |= (p_u32)f->d[i] << (8 * i);
        hi |= (p_u32)f->d[4 + i] << (8 * i);
    }
    w[0] = f->ext ? (p_u32)((f->id & 0x1FFFFFFFUL) | 0x40000000UL) : (p_u32)((f->id & 0x7FFUL) << 18);
    w[1] = ((p_u32)f->len & 0xFu) << 16;
    w[2] = lo;
    w[3] = hi;
}

void ce_h7_fdcan_unpack(const p_u32 w[4], ce_can_frame *f)
{
    p_u32 dlc = (w[1] >> 16) & 0xFu;
    int i;

    f->ext = (int)((w[0] >> 30) & 1u);
    f->id = f->ext ? (p_u32)(w[0] & 0x1FFFFFFFUL) : (p_u32)((w[0] >> 18) & 0x7FFUL);
    f->len = dlc > 8u ? 8 : (int)dlc;
    for (i = 0; i < 4; i++) {
        f->d[i] = (unsigned char)(w[2] >> (8 * i));
        f->d[4 + i] = (unsigned char)(w[3] >> (8 * i));
    }
}
