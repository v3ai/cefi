/* ce_bltgeom.c - flash geometry for the bootloader (universal C). See ce_bltgeom.h for the
 * rusEFI files this follows (4185dc5, (C) rusEFI contributors, GPL v3). Deviations: rusEFI
 * has one table per ChibiOS target and computes sector numbers inside flash_int.cpp; here
 * the maps are data, and the tune location rules of the cefi platforms are part of it, so the
 * bootloader never erases the tune: two sectors (ce_store.h, "two sectors, A/B"), sectors 10 and 11
 * at 0x080C0000 on every F4, the last two on the F7 and H7; on the AT32 the last 128 KB. */
#include <string.h>
#include "ce_bltgeom.h"

#define KB ((p_u32)1024)

static void add_run(ce_bltgeom *g, p_u32 start, p_u32 count, p_u32 size, p_u32 bank, p_u32 reg0)
{
    ce_bltg_run *r;

    if (count == 0u || g->nrun >= CE_BLTG_MAXRUN)
        return;
    r = &g->run[g->nrun++];
    r->start = start;
    r->count = count;
    r->size = size;
    r->bank = bank;
    r->reg0 = reg0;
}

/* the STM32F4 / F7-dual-bank bank: 4 x 16 KB, 1 x 64 KB, n x 128 KB */
static void f4_bank(ce_bltgeom *g, p_u32 start, p_u32 n128, p_u32 reg0)
{
    add_run(g, start, 4u, 16u * KB, 0u, reg0);
    add_run(g, start + 64u * KB, 1u, 64u * KB, 0u, reg0 + 4u);
    add_run(g, start + 128u * KB, n128, 128u * KB, 0u, reg0 + 5u);
}

int ce_bltg_init(ce_bltgeom *g, int mcu, p_u32 kb, int dual)
{
    p_u32 b = CE_BLTG_FLASH_BASE;
    p_u32 tmin = 0;                 /* the AT32 rule: the tune is this many bytes */
    p_u32 tfix = 0;                 /* the F4 rule: the tune is the two 128 KB sectors from this address */

    memset(g, 0, sizeof(*g));
    g->mcu = mcu;
    g->unit = 4u;
    g->loader = 32u * KB;                       /* STM32F4.ld, STM32F7.ld: 32k */
    switch (mcu) {
    case CE_BLTG_F4:
        /* deviation: 512 KB parts are refused. cefi's F4 platform keeps the tune in sectors 10
           and 11 (stm32f4/board_cfg.h TUNE_ADDR_A, TUNE_ADDR_B), which a 512 KB part does not have */
        if (kb == 1024u) {
            f4_bank(g, b, 7u, 0u);
        } else if (kb == 2048u) {               /* F427/429: two banks, SNB 0x10 | n in the second */
            f4_bank(g, b, 7u, 0u);
            f4_bank(g, b + 1024u * KB, 7u, 0x10u);
        } else {
            return -1;
        }
        tfix = 0x080C0000UL;                    /* sectors 10 and 11, in bank 1 on 2 MB parts too */
        break;
    case CE_BLTG_F7:
        if (kb != 1024u && kb != 2048u)
            return -1;
        if (dual) {                             /* two banks laid out like the F4's */
            p_u32 n = kb == 1024u ? 3u : 7u;

            f4_bank(g, b, n, 0u);
            f4_bank(g, b + kb * KB / 2u, n, 0x10u);
        } else {                                /* 4 x 32 KB, 128 KB, then 256 KB sectors */
            add_run(g, b, 4u, 32u * KB, 0u, 0u);
            add_run(g, b + 128u * KB, 1u, 128u * KB, 0u, 4u);
            add_run(g, b + 256u * KB, kb == 1024u ? 3u : 7u, 256u * KB, 0u, 5u);
        }
        break;
    case CE_BLTG_H7:
        g->loader = 128u * KB;                  /* FlashGetUserProgOffset(): STM32H7XX */
        g->unit = 32u;                          /* FLASH_ECC_LINE_SIZE: one 256-bit flash word */
        if (kb == 2048u) {                      /* H743: two banks, bank relative sector numbers */
            add_run(g, b, 8u, 128u * KB, 0u, 0u);
            add_run(g, b + 1024u * KB, 8u, 128u * KB, 1u, 0u);
        } else if (kb == 1024u) {               /* H723 class: rusEFI uses the bank 1 registers */
            add_run(g, b, 8u, 128u * KB, 0u, 0u);
        } else {
            return -1;
        }
        break;
    case CE_BLTG_AT32:
        if (kb == 4032u) {                      /* 2048 KB + 1984 KB, 4 KB sectors */
            add_run(g, b, 512u, 4u * KB, 0u, 0u);
            add_run(g, b + 2048u * KB, 496u, 4u * KB, 1u, 0u);
        } else if (kb == 1024u) {               /* two 512 KB banks, 2 KB sectors */
            add_run(g, b, 256u, 2u * KB, 0u, 0u);
            add_run(g, b + 512u * KB, 256u, 2u * KB, 1u, 0u);
        } else if (kb == 448u) {
            add_run(g, b, 112u, 4u * KB, 0u, 0u);
        } else if (kb == 256u) {
            add_run(g, b, 128u, 2u * KB, 0u, 0u);
        } else {
            return -1;
        }
        tmin = 128u * KB;
        break;
    default:
        return -1;
    }
    g->flash_kb = kb;
    g->base = b;
    g->size = kb * KB;

    /* where the tune is: cefi's platform code keeps its two copies in the last two sectors (the
       AT32: the last 128 KB, whole sectors, at most half the flash) */
    if (tfix != 0u) {
        g->tune_size = 256u * KB;
        g->tune_addr = tfix;
    } else if (tmin != 0u) {
        if (tmin > g->size / 2u)
            return -1;
        g->tune_size = tmin;
        g->tune_addr = b + g->size - tmin;
    } else {
        const ce_bltg_run *r = &g->run[g->nrun - 1u];

        g->tune_size = 2u * r->size;            /* the last run has at least three sectors */
        g->tune_addr = r->start + (r->count - 2u) * r->size;
    }
    g->app_base = b + g->loader;
    g->app_end = g->tune_addr;
    return ce_bltg_valid(g) ? 0 : -1;
}

p_u32 ce_bltg_nsectors(const ce_bltgeom *g)
{
    unsigned i;
    p_u32 n = 0;

    for (i = 0; i < g->nrun; i++)
        n += g->run[i].count;
    return n;
}

int ce_bltg_locate(const ce_bltgeom *g, p_u32 addr, ce_bltg_sector *s)
{
    unsigned i;
    p_u32 before = 0;

    for (i = 0; i < g->nrun; i++) {
        const ce_bltg_run *r = &g->run[i];

        if (addr >= r->start && addr - r->start < r->count * r->size) {
            p_u32 k = (addr - r->start) / r->size;

            s->index = before + k;
            s->start = r->start + k * r->size;
            s->size = r->size;
            s->bank = r->bank;
            s->reg = r->reg0 + k;
            return 0;
        }
        before += r->count;
    }
    return -1;
}

int ce_bltg_sector_at(const ce_bltgeom *g, p_u32 index, ce_bltg_sector *s)
{
    unsigned i;
    p_u32 left = index;

    for (i = 0; i < g->nrun; i++) {
        const ce_bltg_run *r = &g->run[i];

        if (left < r->count)
            return ce_bltg_locate(g, r->start + left * r->size, s);
        left -= r->count;
    }
    return -1;
}

int ce_bltg_span(const ce_bltgeom *g, p_u32 addr, p_u32 len, p_u32 *lo, p_u32 *hi)
{
    ce_bltg_sector a, z;

    if (len == 0u || len - 1u > 0xFFFFFFFFUL - addr)
        return -1;
    if (ce_bltg_locate(g, addr, &a) != 0 || ce_bltg_locate(g, addr + (len - 1u), &z) != 0)
        return -1;
    *lo = a.start;
    *hi = z.start + z.size;
    return 0;
}

p_u32 ce_bltg_vtor_align(p_u32 nirq)
{
    p_u32 bytes, a = 128u;

    if (nirq > 496u)                    /* absurd: no Cortex-M has more than 496 */
        return 0;
    bytes = 4u * (16u + nirq);
    while (a < bytes)
        a *= 2u;
    return a;
}

int ce_bltg_valid(const ce_bltgeom *g)
{
    ce_bltg_sector s;
    p_u32 loader_end = g->base + g->loader;

    if (g->nrun == 0u || g->loader == 0u || g->app_base >= g->app_end)
        return 0;
    /* each border must be the first byte of a sector */
    if (ce_bltg_locate(g, loader_end, &s) != 0 || s.start != loader_end)
        return 0;
    if (ce_bltg_locate(g, g->app_base, &s) != 0 || s.start != g->app_base)
        return 0;
    if (ce_bltg_locate(g, g->app_end, &s) != 0 || s.start != g->app_end)
        return 0;
    /* the tune lies inside the flash and ends at a sector border (the F4's 2 MB parts
       keep it in the middle, in sectors 10 and 11) */
    if (g->tune_addr + g->tune_size > g->base + g->size || g->app_end != g->tune_addr)
        return 0;
    if (g->tune_addr + g->tune_size != g->base + g->size &&
        (ce_bltg_locate(g, g->tune_addr + g->tune_size, &s) != 0 ||
         s.start != g->tune_addr + g->tune_size))
        return 0;
    /* a table of 240 interrupts (the most any supported part has) needs 1 KB */
    if (g->app_base % ce_bltg_vtor_align(240u) != 0u)
        return 0;
    return 1;
}

typedef struct ram_range {
    p_u32 lo, hi;
} ram_range;

/* 128 KB SRAM (192 KB on the 2 MB parts, the F427/429: SRAM3) and the 64 KB CCM */
static const ram_range ram_f4[] = { { 0x20000000UL, 0x20020000UL }, { 0x10000000UL, 0x10010000UL } };
static const ram_range ram_f4_2m[] = { { 0x20000000UL, 0x20030000UL }, { 0x10000000UL, 0x10010000UL } };
/* DTCM, SRAM1 and SRAM2 are contiguous from 0x20000000 (F746: 320 KB, F76x/77x: 512 KB) */
static const ram_range ram_f7[] = { { 0x20000000UL, 0x20080000UL } };
/* DTCM 128 KB, AXI SRAM 512 KB, SRAM1..3 288 KB, SRAM4 64 KB */
static const ram_range ram_h7[] = { { 0x20000000UL, 0x20020000UL }, { 0x24000000UL, 0x24080000UL },
                                    { 0x30000000UL, 0x30048000UL }, { 0x38000000UL, 0x38010000UL } };
/* 128 KB, up to 512 KB with the extended SRAM setting of the user system data (EOPB0) */
static const ram_range ram_at[] = { { 0x20000000UL, 0x20080000UL } };

int ce_bltg_vt_ok(const ce_bltgeom *g, p_u32 sp, p_u32 pc)
{
    const ram_range *r;
    unsigned n, i;
    int in_ram = 0;

    switch (g->mcu) {
    case CE_BLTG_F4: r = g->flash_kb == 2048u ? ram_f4_2m : ram_f4; n = 2u; break;
    case CE_BLTG_F7: r = ram_f7; n = 1u; break;
    case CE_BLTG_H7: r = ram_h7; n = 4u; break;
    default: r = ram_at; n = 1u; break;
    }
    for (i = 0; i < n; i++)
        if (sp > r[i].lo && sp <= r[i].hi)
            in_ram = 1;
    if (!in_ram || (sp & 3u) != 0u)
        return 0;
    if ((pc & 1u) == 0u)
        return 0;
    pc &= ~(p_u32)1u;
    return pc >= g->app_base && pc < g->app_end;
}
