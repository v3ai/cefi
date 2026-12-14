/* ce_h7.c - the STM32H7 platform's arithmetic (universal C). New code, see ce_h7.h. */
#include "ce_h7.h"

/* |in - 5 m| = m x (how far the reference in / m is from 5 MHz) */
static p_u32 ref_dist(p_u32 in_mhz, p_u32 m)
{
    return in_mhz > 5u * m ? in_mhz - 5u * m : 5u * m - in_mhz;
}

int ce_h7_pll_fit(p_u32 in_mhz, p_u32 vco_mhz, p_u32 *m, p_u32 *n)
{
    p_u32 k, nn, best = 0, best_d = 0;

    if (in_mhz == 0u)
        return 0;
    /* A reference of 2..16 MHz, the one nearest 5 MHz (deviation from the first version:
       its 1..2 MHz references sat at the bottom of the range; ChibiOS takes whatever the
       board header says). */
    for (k = 1; k <= 63u; k++) {
        if (in_mhz < 2u * k || in_mhz > 16u * k || (vco_mhz * k) % in_mhz != 0u)
            continue;
        nn = vco_mhz * k / in_mhz;
        if (nn < 4u || nn > 512u)
            continue;
        if (best == 0u || ref_dist(in_mhz, k) * best < best_d * k) {   /* nearer 5 MHz, compared cross-wise */
            best = k;
            best_d = ref_dist(in_mhz, k);
        }
    }
    if (best == 0u) {                              /* else the 1..2 MHz references, as high as possible */
        for (k = (in_mhz + 1u) / 2u; k <= in_mhz && k <= 63u; k++) {
            if (k == 0u || (vco_mhz * k) % in_mhz != 0u)
                continue;
            nn = vco_mhz * k / in_mhz;
            if (nn < 4u || nn > 512u)
                continue;
            best = k;
            break;
        }
        if (best == 0u)
            return 0;
    }
    *m = best;
    *n = vco_mhz * best / in_mhz;
    return 1;
}

p_u32 ce_h7_pll_rge(p_u32 in_mhz, p_u32 m)
{
    if (in_mhz < 2u * m)
        return 0u;                                 /* 1..2 MHz */
    if (in_mhz < 4u * m)
        return 1u;                                 /* 2..4 */
    if (in_mhz < 8u * m)
        return 2u;                                 /* 4..8 */
    return 3u;                                     /* 8..16 */
}

/* Deviation from ChibiOS (hal_lld_type1.h picks by the VCO frequency alone, medium up to 420 MHz):
   RM0433 (RCC, the PLLs) and the datasheet give the medium-range VCO (150..420 MHz) for a reference
   of 1..2 MHz and the wide-range one (192..836 MHz) for 2..16 MHz. Both ranges hold PLL3's
   48 x Q >= 192 MHz. */
p_u32 ce_h7_pll_vcosel(p_u32 in_mhz, p_u32 m)
{
    return in_mhz < 2u * m ? 1u : 0u;
}

/* rusEFI's NBTP words for an 80 MHz FDCAN clock (hw_layer/ports/stm32/stm32_can.cpp,
   CAN_NBTP_33 .. CAN_NBTP_1k0), without the synchronisation jump width: bit rate, then
   NBRP << 16 | NTSEG1 << 8 | NTSEG2 (BRP, seg1 and seg2 less one). rusEFI's word carries
   a jump width of 4 (its SJW macro argument shifts by 24, not 25: 0x06 is NSJW = 3); the
   FDCAN needs SJW <= seg2, so it is min(4, seg2) here, which for the rates with a 2
   quanta seg2 is 2. */
static const struct { p_u32 rate, word; } nbtp_tab[] = {
    { 33333UL,   0x00950C01UL },
    { 50000UL,   0x001F1F10UL },
    { 83333UL,   0x001F1803UL },
    { 100000UL,  0x001F1402UL },
    { 125000UL,  0x001F0F02UL },
    { 250000UL,  0x00130C01UL },
    { 500000UL,  0x00090C01UL },
    { 666666UL,  0x00070B01UL },
    { 1000000UL, 0x00040C01UL }
};

int ce_h7_fdcan_nbtp(p_u32 kernel_hz, p_u32 bitrate, p_u32 *nbtp)
{
    p_u32 brp, tq, best_brp = 0, best_tq = 0, best_err = 0;
    p_u32 sample, err, seg1, seg2, sjw;
    unsigned i;

    if (bitrate == 0u || bitrate > 8000000UL || kernel_hz < bitrate)
        return 0;
    if (kernel_hz == 80000000UL) {
        for (i = 0; i < sizeof(nbtp_tab) / sizeof(nbtp_tab[0]); i++) {
            p_u32 r = nbtp_tab[i].rate;

            if (bitrate + r / 200u >= r && bitrate <= r + r / 200u) {   /* within 0.5 % */
                seg2 = (nbtp_tab[i].word & 0x7FUL) + 1u;
                sjw = seg2 < 4u ? seg2 : 4u;
                *nbtp = nbtp_tab[i].word | ((sjw - 1u) << 25);
                return 1;
            }
        }
    }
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
