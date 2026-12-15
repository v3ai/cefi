/* ce_at32.c - Artery AT32F435/437 platform arithmetic (universal C).
 * Translated from rusEFI firmware/hw_layer/ports/at32/at32_common.cpp (device table,
 * RAM size), firmware/hw_layer/ports/at32/at32_reset_cause.h (reset cause),
 * firmware/hw_layer/ports/at32/at32_can.cpp (CAN timing for 144 MHz) and, from the
 * ChibiOS tree rusEFI vendors, firmware/ChibiOS/os/hal/ports/AT32/AT32F4xx/hal_efl_lld.c
 * (flash geometry) and hal_lld_type1.h, with firmware/hw_layer/ports/at32/at32f4/cfg/
 * mcuconf.h (PLL limits and the 288 MHz setting), at 4185dc5, (C) rusEFI contributors,
 * GPL v3.
 * Changes: plain C89 integer code; the PLL is searched for instead of fixed for an
 * 8 MHz crystal; the CAN timing is computed (87.5 % sample point, SJW 1 tq,
 * 16 quanta, BRP 18) instead of rusEFI's fixed table (18 quanta: BRP 16, TS1 15, TS2 2,
 * 88.9 %; its SJW(18-1) writes 17 << 24, which leaves SJW = 1, i.e. 2 tq, and sets the reserved
 * bit 28: BTR 0x111E000F; ce_cb_btr_at32 is that table without the reserved bit, 0x011E000F). The computed value is kept because it also serves other clocks and
 * rates, and 87.5 % with 1 tq SJW is the common CiA 301 choice; both give 500 kbit/s; the tune region and the image check are new. */
#include "ce_at32.h"
#include "ce_cbus.h"

/* rusEFI at32f43x_types[] */
static const ce_at32_type types[] = {
    { 0x70084540u, "AT32F435ZMT7", 4032u, "LQFP144" },
    { 0x70083341u, "AT32F435ZGT7", 1024u, "LQFP144" },
    { 0x70084598u, "AT32F435ZDT7",  448u, "LQFP144" },
    { 0x70083242u, "AT32F435ZCT7",  256u, "LQFP144" },
    { 0x70084543u, "AT32F435VMT7", 4032u, "LQFP100" },
    { 0x70083344u, "AT32F435VGT7", 1024u, "LQFP100" },
    { 0x70084599u, "AT32F435VDT7",  448u, "LQFP100" },
    { 0x70083245u, "AT32F435VCT7",  256u, "LQFP100" },
    { 0x70084546u, "AT32F435RMT7", 4032u,  "LQFP64" },
    { 0x70083347u, "AT32F435RGT7", 1024u,  "LQFP64" },
    { 0x7008459Au, "AT32F435RDT7",  448u,  "LQFP64" },
    { 0x70083248u, "AT32F435RCT7",  256u,  "LQFP64" },
    { 0x70084549u, "AT32F435CMT7", 4032u,  "LQFP48" },
    { 0x7008334Au, "AT32F435CGT7", 1024u,  "LQFP48" },
    { 0x7008459Bu, "AT32F435CDT7",  448u,  "LQFP48" },
    { 0x7008324Bu, "AT32F435CCT7",  256u,  "LQFP48" },
    { 0x7008454Cu, "AT32F435CMU7", 4032u,   "QFN48" },
    { 0x7008334Du, "AT32F435CGU7", 1024u,   "QFN48" },
    { 0x7008459Cu, "AT32F435CDU7",  448u,   "QFN48" },
    { 0x7008324Eu, "AT32F435CCU7",  256u,   "QFN48" },
    { 0x7008454Fu, "AT32F437ZMT7", 4032u, "LQFP144" },
    { 0x70083350u, "AT32F437ZGT7", 1024u, "LQFP144" },
    { 0x7008459Du, "AT32F437ZDT7",  448u, "LQFP144" },
    { 0x70083251u, "AT32F437ZCT7",  256u, "LQFP144" },
    { 0x70084552u, "AT32F437VMT7", 4032u, "LQFP100" },
    { 0x70083353u, "AT32F437VGT7", 1024u, "LQFP100" },
    { 0x7008459Eu, "AT32F437VDT7",  448u, "LQFP100" },
    { 0x70083254u, "AT32F437VCT7",  256u, "LQFP100" },
    { 0x70084555u, "AT32F437RMT7", 4032u,  "LQFP64" },
    { 0x70083356u, "AT32F437RGT7", 1024u,  "LQFP64" },
    { 0x7008459Fu, "AT32F437RDT7",  448u,  "LQFP64" },
    { 0x70083257u, "AT32F437RCT7",  256u,  "LQFP64" }
};

const ce_at32_type *ce_at32_type_find(p_u32 id)
{
    size_t i;
    for (i = 0; i < sizeof(types) / sizeof(types[0]); i++)
        if (types[i].id == id)
            return &types[i];
    return NULL;
}

p_u32 ce_at32_ram_kb(p_u32 flash_kb, p_u32 eopb0)
{
    p_u32 e = eopb0 & 0xFFu;       /* rusEFI reads the 16-bit word into a uint8_t */

    switch (flash_kb) {
    case 256u:
        e &= 3u;
        if (e == 3u)
            e = 2u;
        return 512u - 64u * e;
    case 448u:
        e &= 7u;
        if (e > 5u)
            e = 5u;
        return 512u - 64u * e;
    case 1024u:
    case 4032u:
        e &= 7u;
        if (e > 6u)
            e = 6u;
        return 512u - 64u * e;
    default:
        return 0u;
    }
}

int ce_at32_flash_geom(p_u32 flash_kb, ce_at32_flash *g)
{
    switch (flash_kb) {
    case 4032u:                    /* 32 x 16 sectors, then 31 x 16 */
        g->sector = 4096u;
        g->bank_bytes[0] = 32u * 16u * 4096u;
        g->bank_bytes[1] = 31u * 16u * 4096u;
        return 0;
    case 1024u:                    /* 2 x (8 x 32 sectors of 2 KB) */
        g->sector = 2048u;
        g->bank_bytes[0] = 8u * 32u * 2048u;
        g->bank_bytes[1] = 8u * 32u * 2048u;
        return 0;
    case 448u:                     /* 7 x 16 sectors of 4 KB, one bank */
        g->sector = 4096u;
        g->bank_bytes[0] = 7u * 16u * 4096u;
        g->bank_bytes[1] = 0u;
        return 0;
    case 256u:                     /* 4 x 32 sectors of 2 KB, one bank */
        g->sector = 2048u;
        g->bank_bytes[0] = 4u * 32u * 2048u;
        g->bank_bytes[1] = 0u;
        return 0;
    default:
        return -1;
    }
}

p_u32 ce_at32_flash_total(const ce_at32_flash *g)
{
    return g->bank_bytes[0] + g->bank_bytes[1];
}

int ce_at32_flash_locate(const ce_at32_flash *g, p_u32 offset, int *bank, p_u32 *sector)
{
    if (offset >= ce_at32_flash_total(g))
        return -1;
    if (offset < g->bank_bytes[0]) {
        *bank = 0;
        *sector = offset / g->sector;
    } else {
        *bank = 1;
        *sector = (offset - g->bank_bytes[0]) / g->sector;
    }
    return 0;
}

int ce_at32_tune_region(const ce_at32_flash *g, p_u32 tune_bytes, p_u32 *offset)
{
    p_u32 total = ce_at32_flash_total(g);

    if (tune_bytes == 0u || tune_bytes % g->sector != 0u || tune_bytes > total / 2u)
        return -1;
    *offset = total - tune_bytes;
    return 0;
}

int ce_at32_image_fits(p_u32 flash_kb, p_u32 tune_bytes, p_u32 image_bytes)
{
    ce_at32_flash g;
    p_u32 off;

    if (ce_at32_flash_geom(flash_kb, &g) != 0 || ce_at32_tune_region(&g, tune_bytes, &off) != 0)
        return -1;
    return image_bytes <= off ? 0 : -1;
}

/* ---- clock ---- */

/* MISC2 USBDIV codes 0..12 divide the PLL clock by 1.5, 1, 2.5, 2, 3.5, 3, 4.5, 4, 5.5,
   5, 6.5, 6, 7; stored as twice the divider */
static const p_u8 usb_x2[13] = { 3, 2, 5, 4, 7, 6, 9, 8, 11, 10, 13, 12, 14 };

int ce_at32_pll_plan(p_u32 hse_hz, p_u32 want_hz, ce_at32_pll *p)
{
    p_u32 ms, ns, fp, in, vco, sys, err, best_err = 0xFFFFFFFFu, best_vco = 0u;
    p_u32 ns_max, d;
    int found = 0, i;

    if (want_hz > CE_AT32_SYSCLK_MAX)
        want_hz = CE_AT32_SYSCLK_MAX;
    for (ms = 1u; ms <= 15u; ms++) {
        if (hse_hz % ms != 0u)
            continue;
        in = hse_hz / ms;
        if (in < 2000000u || in > 16000000u)
            continue;
        ns_max = 1200000000u / in;      /* in * ns stays within 1.2 GHz: no overflow */
        if (ns_max > 500u)
            ns_max = 500u;
        for (ns = 31u; ns <= ns_max; ns++) {
            vco = in * ns;
            if (vco < 500000000u)
                continue;
            /* Artery allows PLL_FP /2 (fp 1) too, but ChibiOS's AT32 hal_lld_type1.h
               accepts only /4, /8, /16, /32: deviation kept to what rusEFI's tree uses */
            for (fp = 2u; fp <= 5u; fp++) {
                sys = vco >> fp;
                if (sys < 16000000u || sys > CE_AT32_SYSCLK_MAX)
                    continue;
                err = sys > want_hz ? sys - want_hz : want_hz - sys;
                if (!found || err < best_err || (err == best_err && vco > best_vco)) {
                    found = 1;
                    best_err = err;
                    best_vco = vco;
                    p->ms = ms;
                    p->ns = ns;
                    p->fp = fp;
                    p->in_hz = in;
                    p->vco_hz = vco;
                    p->sys_hz = sys;
                }
            }
        }
    }
    if (!found || best_err > want_hz / 100u)
        return -1;
    /* APB: the smallest divider that keeps PCLK at or below 144 MHz */
    p->apb_code = 0u;
    d = 1u;
    while (p->sys_hz / d > CE_AT32_PCLK_MAX) {
        d *= 2u;
        p->apb_code = p->apb_code == 0u ? 4u : p->apb_code + 1u;
    }
    p->apb_hz = p->sys_hz / d;
    p->tmr_hz = d == 1u ? p->apb_hz : 2u * p->apb_hz;
    /* USB: the divider that brings the PLL output nearest 48 MHz, kept if within 0.25 % */
    p->usb_div = 0xFFu;
    p->usb_hz = 0u;
    best_err = 0xFFFFFFFFu;
    for (i = 0; i < 13; i++) {
        p_u32 hz = (p->sys_hz * 2u + usb_x2[i] / 2u) / usb_x2[i];
        err = hz > 48000000u ? hz - 48000000u : 48000000u - hz;
        if (err < best_err) {
            best_err = err;
            p->usb_div = (p_u32)i;
            p->usb_hz = hz;
        }
    }
    if (best_err > 48000000u / 400u) {
        p->usb_div = 0xFFu;
        p->usb_hz = 0u;
    }
    return 0;
}

p_u32 ce_at32_adc_rate(p_u32 hclk_hz, p_u32 div_code, p_u32 sample_halfcycles)
{
    if (hclk_hz == 0u || sample_halfcycles == 0u || div_code > 15u)
        return 0u;
    return hclk_hz / (div_code + 2u) * 2u / sample_halfcycles;
}

p_u32 ce_at32_adc_div_code(p_u32 hclk_hz, p_u32 max_hz)
{
    p_u32 d;

    if (max_hz == 0u)
        return 0xFFu;
    d = (hclk_hz + max_hz - 1u) / max_hz;     /* divider, rounded up */
    if (d < 2u)
        d = 2u;
    return d > 17u ? 0xFFu : d - 2u;
}

p_u32 ce_at32_usart_div(p_u32 pclk_hz, p_u32 baud)
{
    p_u32 v;

    if (baud == 0u)
        return 0u;
    v = (pclk_hz + baud / 2u) / baud;
    return v >= 16u && v <= 0xFFFFu ? v : 0u;
}

int ce_at32_can_btr(p_u32 pclk_hz, p_u32 bitrate, p_u32 *btr)
{
    p_u32 tq, brp, ts1, ts2, sp, err, best_err = 0xFFFFFFFFu, best = 0u;
    int found = 0;

    if (bitrate == 0u || bitrate > pclk_hz / 8u)     /* fewer than 8 quanta; also no wrap below */
        return -1;
    for (tq = 8u; tq <= 25u; tq++) {
        if (bitrate > 0xFFFFFFFFu / tq)
            continue;
        if (pclk_hz % (bitrate * tq) != 0u)
            continue;
        brp = pclk_hz / (bitrate * tq);
        if (brp < 1u || brp > 1024u)
            continue;
        ts2 = (tq * 125u + 500u) / 1000u;
        if (ts2 < 1u)
            ts2 = 1u;
        if (ts2 > 8u)
            ts2 = 8u;
        ts1 = tq - 1u - ts2;
        if (ts1 < 1u || ts1 > 16u)
            continue;
        sp = (1u + ts1) * 1000u / tq;                 /* sample point, per mille */
        err = sp > 875u ? sp - 875u : 875u - sp;
        if (!found || err <= best_err) {                /* on a tie, more quanta */
            found = 1;
            best_err = err;
            best = ((brp - 1u) & 0x3FFu) | ((ts1 - 1u) << 16) | ((ts2 - 1u) << 20);
        }
    }
    if (!found)
        return -1;
    *btr = best;
    return 0;
}

p_u32 ce_cb_btr_at32(int baud)
{
    p_u32 brp;

    switch (baud) {
    case CE_CB_B50K:  brp = 160u; break;
    case CE_CB_B83K:  brp = 96u; break;              /* 83333 bit/s: "not accurate" in rusEFI */
    case CE_CB_B100K: brp = 80u; break;
    case CE_CB_B125K: brp = 64u; break;
    case CE_CB_B250K: brp = 32u; break;
    case CE_CB_B1M:   brp = 8u; break;
    case CE_CB_B500K:
    default:          brp = 16u; break;
    }
    return (brp - 1u) | ((15u - 1u) << 16) | ((2u - 1u) << 20) | ((p_u32)1u << 24);
}

int ce_at32_reset_cause(p_u32 flags)
{
    if (flags & (1u << 27))
        return CE_AT32_RST_POR;
    if (flags & (1u << 28))
        return CE_AT32_RST_SOFT;
    if (flags & (1u << 29))
        return CE_AT32_RST_IWDG;
    if (flags & (1u << 30))
        return CE_AT32_RST_WWDG;
    if (flags & (1u << 31))
        return CE_AT32_RST_ILLEGAL;
    if (flags & (1u << 26))
        return CE_AT32_RST_NRST;       /* internal reset sources can also assert it */
    return CE_AT32_RST_UNKNOWN;
}
