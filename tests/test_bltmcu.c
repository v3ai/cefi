/* test_bltmcu.c - the bootloader on the other MCUs: flash geometry per MCU (ce_bltgeom) and
 * the update protocol (ce_blt over ce_bltflash) against a model of each flash.
 *
 * The model is a sector erased flash: erase gives 0xFF a whole sector at a time, a
 * programming unit (4 bytes; 32 bytes on the H7, whose ECC covers a whole flash word) must
 * be blank and is written once. It covers the first 512 KB of the flash and the tune
 * (wherever that is), which is all the update touches.
 *
 * rusEFI's own unit_tests/stm32_flash/test_driver.cpp (which runs the real flash_int.cpp
 * and openblt_flash.cpp against a register model, H743 and H723 variants; run here with
 * g++ -DSTM32H743xx / -DSTM32H723xx and passing at 4185dc5) is translated where its
 * checks are about the layout and the OpenBLT hooks: the application is at 128 KB (sector
 * 1), the bank 2 base is sector 8, an erase of 32 bytes at the application erases sector
 * 1 only and leaves the bootloader and the settings alone, an erase across the bank border
 * erases (bank 1, sector 7) then (bank 2, sector 0), a failing erase stops after the first
 * sector, a write that is misaligned or leaves the flash is refused without touching it, a
 * failing write is latched. The register level checks of that test (error flags, lock,
 * PVD) belong to src/plat/blt/h7/flash.c and are not modelled. */
#include <string.h>
#include "t.h"
#include "ce_blt.h"
#include "ce_bltgeom.h"
#include "ce_bltflash.h"
#include "ce_math.h"

#define KB ((p_u32)1024)
#define WIN_A ((p_u32)0x80000UL)            /* the modelled start of the flash: 512 KB */
#define WIN_B ((p_u32)0x80000UL)            /* room for the tune's two sectors (256 KB each at most) */

typedef struct mdl {
    ce_bltgeom g;
    p_u32 a_lo;                             /* window A: [a_lo, a_lo + WIN_A) */
    p_u32 b_lo, b_len;                      /* window B: the tune, 0 if inside A */
    unsigned unit;
    unsigned char a[WIN_A];
    unsigned char b[WIN_B];
    p_u32 log[16];                          /* sectors erased: start addresses */
    p_u32 logreg[16];                       /* (bank << 16) | register number of those */
    unsigned nlog;
    unsigned units;                         /* programming units written */
    unsigned nprog;                         /* program calls */
    int fail_erase, fail_prog;              /* the n-th (1 based) call fails; 0 = never */
    unsigned jumped;
    p_u32 jsp, jpc, jvtor;
    unsigned feeds;
} mdl;

static mdl M;

static unsigned char *mem(p_u32 addr, p_u32 len)
{
    if (addr >= M.a_lo && addr - M.a_lo <= WIN_A && len <= WIN_A - (addr - M.a_lo))
        return M.a + (addr - M.a_lo);
    if (M.b_len != 0u && addr >= M.b_lo && addr - M.b_lo <= M.b_len && len <= M.b_len - (addr - M.b_lo))
        return M.b + (addr - M.b_lo);
    return 0;
}

static int m_erase(void *ctx, const ce_bltg_sector *s)
{
    unsigned char *p;

    (void)ctx;
    if (M.fail_erase && (int)(M.nlog + 1u) == M.fail_erase) {
        M.nlog++;
        return 0;
    }
    p = mem(s->start, s->size);
    if (!p)
        return 0;
    memset(p, 0xFF, s->size);
    if (M.nlog < 16u) {
        M.log[M.nlog] = s->start;
        M.logreg[M.nlog] = (s->bank << 16) | s->reg;
    }
    M.nlog++;
    return 1;
}

static int m_program(void *ctx, p_u32 addr, const unsigned char *d, p_u32 len)
{
    unsigned char *p = mem(addr, len);
    p_u32 i, k;

    (void)ctx;
    M.nprog++;
    if (M.fail_prog && (int)M.nprog == M.fail_prog)
        return 0;
    if (!p || addr % M.unit != 0u || len % M.unit != 0u)
        return 0;
    for (i = 0; i < len; i += M.unit) {
        for (k = 0; k < M.unit; k++)        /* each unit is written once: it must be blank */
            if (p[i + k] != 0xFFu)
                return 0;
        memcpy(p + i, d + i, M.unit);
        M.units++;
    }
    return 1;
}

static int m_read(void *ctx, p_u32 addr, unsigned char *dst, p_u32 len)
{
    unsigned char *p = mem(addr, len);

    (void)ctx;
    if (!p)
        return 0;
    memcpy(dst, p, len);
    return 1;
}

static void m_feed(void *ctx)
{
    (void)ctx;
    M.feeds++;
}

static void m_jump(void *ctx, p_u32 vtor, p_u32 sp, p_u32 pc)
{
    (void)ctx;
    M.jumped++;
    M.jsp = sp;
    M.jpc = pc;
    M.jvtor = vtor;
}

static ce_bltf F;
static ce_blt B;
static ce_blt_hw HW;

/* one flash: geometry, model (every byte of the windows 0xFF, or fill if given) */
static int setup(int mcu, p_u32 kb, int dual, int fill, p_u32 win_lo)
{
    ce_bltf_ops ops;
    ce_blt_cfg c;

    memset(&M, 0, sizeof(M));
    if (ce_bltg_init(&M.g, mcu, kb, dual) != 0)
        return 0;
    M.unit = M.g.unit;
    M.a_lo = win_lo ? win_lo : M.g.base;
    memset(M.a, fill, sizeof(M.a));
    if (M.g.tune_addr < M.a_lo || M.g.tune_addr - M.a_lo >= WIN_A) {
        M.b_lo = M.g.tune_addr;
        M.b_len = M.g.tune_size;
        memset(M.b, fill ? 0xA5 : 0xFF, sizeof(M.b));
    }
    memset(&ops, 0, sizeof(ops));
    ops.erase = m_erase;
    ops.program = m_program;
    ops.read = m_read;
    ops.feed = m_feed;
    ops.jump = m_jump;
    if (ce_bltf_init(&F, &M.g, &ops) != 0)
        return 0;
    ce_blt_cfg_defaults(&c);
    ce_bltf_cfg(&F, &c);
    c.station = "cefi.test";
    ce_bltf_hw(&F, &B, &HW);
    ce_blt_init(&B, &c, &HW);
    F.blt = &B;
    return 1;
}

/* ================================================================ geometry */

typedef struct gcase {
    int mcu;
    p_u32 kb;
    int dual;
    p_u32 nsect;
    p_u32 app_base;
    p_u32 tune_addr, tune_size;
    p_u32 tune_reg;                         /* (bank << 16) | register of the tune's last sector */
    p_u32 unit;
} gcase;

/* the numbers are those of cefi's platform code and of rusEFI: the F4's tune sectors
   10 and 11 at 0x080C0000 (stm32f4/board_cfg.h), F7 f7_tune_geometry (stm32f7/flash_geom.h: the
   last two sectors, 2 x 256 KB with SNB 7 last on a 1 MB single bank part, 11 on 2 MB,
   2 x 128 KB with SNB 0x10 | last in dual bank), H7 the last two 128 KB sectors (of bank 2
   on the H743), AT32 ce_at32_tune_region (the last 128 KB) */
static const gcase gcases[] = {
    { CE_BLTG_F4,  1024u, 0, 12u, 0x08008000UL, 0x080C0000UL, 0x40000UL, 0x0000Bu, 4u },
    { CE_BLTG_F4,  2048u, 0, 24u, 0x08008000UL, 0x080C0000UL, 0x40000UL, 0x0000Bu, 4u },
    { CE_BLTG_F7,  1024u, 0,  8u, 0x08008000UL, 0x08080000UL, 0x80000UL, 0x00007u, 4u },
    { CE_BLTG_F7,  2048u, 0, 12u, 0x08008000UL, 0x08180000UL, 0x80000UL, 0x0000Bu, 4u },
    { CE_BLTG_F7,  1024u, 1, 16u, 0x08008000UL, 0x080C0000UL, 0x40000UL, 0x00017u, 4u },
    { CE_BLTG_F7,  2048u, 1, 24u, 0x08008000UL, 0x081C0000UL, 0x40000UL, 0x0001Bu, 4u },
    { CE_BLTG_H7,  2048u, 0, 16u, 0x08020000UL, 0x081C0000UL, 0x40000UL, 0x10007u, 32u },
    { CE_BLTG_H7,  1024u, 0,  8u, 0x08020000UL, 0x080C0000UL, 0x40000UL, 0x00007u, 32u },
    { CE_BLTG_AT32, 4032u, 0, 1008u, 0x08008000UL, 0x083D0000UL, 0x20000UL, 0x10000UL + 495u, 4u },
    { CE_BLTG_AT32, 1024u, 0,  512u, 0x08008000UL, 0x080E0000UL, 0x20000UL, 0x10000UL + 255u, 4u },
    { CE_BLTG_AT32,  448u, 0,  112u, 0x08008000UL, 0x08050000UL, 0x20000UL, 111u, 4u },
    { CE_BLTG_AT32,  256u, 0,  128u, 0x08008000UL, 0x08020000UL, 0x20000UL, 127u, 4u }
};

static void test_geometry(void)
{
    unsigned i;
    ce_bltgeom g;
    ce_bltg_sector s, t;
    p_u32 lo, hi, k, sum;

    for (i = 0; i < sizeof(gcases) / sizeof(gcases[0]); i++) {
        const gcase *c = &gcases[i];
        unsigned r;

        EQ(ce_bltg_init(&g, c->mcu, c->kb, c->dual), 0);
        EQ(ce_bltg_nsectors(&g), c->nsect);
        EQ(g.app_base, c->app_base);
        EQ(g.app_end, c->tune_addr);
        EQ(g.tune_size, c->tune_size);
        EQ(g.unit, c->unit);
        EQ(g.size, c->kb * KB);
        /* the runs add up to the flash and are contiguous */
        sum = 0;
        for (r = 0; r < g.nrun; r++) {
            CHECK(g.run[r].start == g.base + sum);
            sum += g.run[r].count * g.run[r].size;
        }
        EQ(sum, g.size);
        /* the tune is the last bytes of the flash, except on the F4, where it is sectors 10
           and 11 at 0x080C0000 on 1 MB and 2 MB parts alike */
        if (c->mcu == CE_BLTG_F4)
            EQ(g.tune_addr, 0x080C0000UL);
        else
            EQ(g.tune_addr + g.tune_size, g.base + g.size);
        EQ(ce_bltg_locate(&g, g.tune_addr + g.tune_size - 1u, &s), 0);
        EQ((s.bank << 16) | s.reg, c->tune_reg);
        /* the bootloader ends and the application starts on a sector border */
        EQ(ce_bltg_locate(&g, g.app_base, &s), 0);
        EQ(s.start, g.app_base);
        EQ(ce_bltg_locate(&g, g.base + g.size, &s), -1);
        EQ(ce_bltg_locate(&g, g.base - 1u, &s), -1);
        /* index <-> address agree for every sector */
        for (k = 0; k < ce_bltg_nsectors(&g); k++) {
            EQ(ce_bltg_sector_at(&g, k, &s), 0);
            EQ(s.index, k);
            EQ(ce_bltg_locate(&g, s.start, &t), 0);
            EQ(t.index, k);
            EQ(ce_bltg_locate(&g, s.start + s.size - 1u, &t), 0);
            EQ(t.index, k);
        }
        EQ(ce_bltg_sector_at(&g, ce_bltg_nsectors(&g), &s), -1);
        t_mix_u32(g.app_base);
        t_mix_u32(g.tune_addr);
        t_mix_u32(ce_bltg_nsectors(&g));
        (void)lo;
        (void)hi;
    }

    /* unsupported parts */
    EQ(ce_bltg_init(&g, CE_BLTG_F4, 768u, 0), -1);
    EQ(ce_bltg_init(&g, CE_BLTG_F4, 512u, 0), -1);          /* no sectors 10 and 11 for the tune */
    EQ(ce_bltg_vtor_align(0x1FFFFFF0UL), 0);                /* absurd interrupt counts end */
    EQ(ce_bltg_vtor_align(497u), 0);
    EQ(ce_bltg_vtor_align(496u), 2048);
    EQ(ce_bltg_init(&g, CE_BLTG_F7, 512u, 0), -1);
    EQ(ce_bltg_init(&g, CE_BLTG_H7, 128u, 0), -1);
    EQ(ce_bltg_init(&g, CE_BLTG_AT32, 512u, 0), -1);
    EQ(ce_bltg_init(&g, 9, 1024u, 0), -1);

    /* the sector maps themselves, address by address */
    EQ(ce_bltg_init(&g, CE_BLTG_F4, 1024u, 0), 0);          /* STM32F4: 16 KB x4, 64 KB, 128 KB x7 */
    EQ(ce_bltg_locate(&g, 0x0800FFFFUL, &s), 0);
    EQ(s.index, 3);
    EQ(s.size, 0x4000);
    EQ(ce_bltg_locate(&g, 0x08010000UL, &s), 0);
    EQ(s.index, 4);
    EQ(s.size, 0x10000);
    EQ(ce_bltg_locate(&g, 0x08020000UL, &s), 0);
    EQ(s.index, 5);
    EQ(s.size, 0x20000);
    EQ(s.reg, 5);
    EQ(g.app_base, g.base + 0x8000UL);                       /* sectors 0 and 1 are the bootloader */

    EQ(ce_bltg_init(&g, CE_BLTG_F7, 1024u, 0), 0);          /* F7 single bank: 32 KB x4, 128 KB, 256 KB x3 */
    EQ(ce_bltg_locate(&g, 0x08018000UL, &s), 0);
    EQ(s.index, 3);
    EQ(s.size, 0x8000);
    EQ(ce_bltg_locate(&g, 0x08020000UL, &s), 0);
    EQ(s.index, 4);
    EQ(s.size, 0x20000);
    EQ(ce_bltg_locate(&g, 0x08040000UL, &s), 0);
    EQ(s.index, 5);
    EQ(s.size, 0x40000);

    EQ(ce_bltg_init(&g, CE_BLTG_F7, 2048u, 1), 0);          /* F7 dual bank: bank 2 is 0x10 | n */
    EQ(ce_bltg_locate(&g, 0x08100000UL, &s), 0);
    EQ(s.index, 12);
    EQ(s.reg, 0x10);
    EQ(s.size, 0x4000);
    EQ(ce_bltg_locate(&g, 0x08110000UL, &s), 0);
    EQ(s.reg, 0x14);
    EQ(s.size, 0x10000);
    EQ(ce_bltg_locate(&g, 0x08120000UL, &s), 0);
    EQ(s.reg, 0x15);
    EQ(s.size, 0x20000);
    EQ(ce_bltg_locate(&g, 0x081FFFFFUL, &s), 0);
    EQ(s.reg, 0x1B);

    EQ(ce_bltg_init(&g, CE_BLTG_H7, 2048u, 0), 0);          /* rusEFI test_driver.cpp */
    EQ(ce_bltg_locate(&g, 0x08020000UL, &s), 0);            /* intFlashSectorAt(app) == 1 */
    EQ(s.index, 1);
    EQ(g.app_base, 0x08020000UL);                           /* FLASH_BANK1_BASE + 128 KB */
    EQ(ce_bltg_locate(&g, 0x08100000UL, &s), 0);            /* intFlashSectorAt(settings) == 8 */
    EQ(s.index, 8);
    EQ(s.start, 0x08100000UL);                              /* intFlashSectorBegin(8) */
    EQ(s.bank, 1);
    EQ(s.reg, 0);                                           /* SNB is bank relative */
    /* an erase of 64 bytes across the bank border: (bank 1, sector 7), (bank 2, sector 0) */
    EQ(ce_bltg_span(&g, 0x08100000UL - 32u, 64u, &lo, &hi), 0);
    EQ(lo, 0x080E0000UL);
    EQ(hi, 0x08120000UL);
    EQ(ce_bltg_span(&g, 0x08020000UL, 32u, &lo, &hi), 0);   /* 32 bytes at app: sector 1 only */
    EQ(lo, 0x08020000UL);
    EQ(hi, 0x08040000UL);
    EQ(ce_bltg_span(&g, 0x08020000UL, 0u, &lo, &hi), -1);
    EQ(ce_bltg_span(&g, 0x07FFFFFFUL, 1u, &lo, &hi), -1);   /* intFlashErase(FLASH_BASE - 1, 1) */
    EQ(ce_bltg_span(&g, 0x08200000UL - 32u, 64u, &lo, &hi), -1);   /* past the end */
    EQ(ce_bltg_span(&g, 0xFFFFFFF0UL, 0x20u, &lo, &hi), -1);

    EQ(ce_bltg_init(&g, CE_BLTG_AT32, 4032u, 0), 0);        /* bank 2 starts at 2048 KB */
    EQ(ce_bltg_locate(&g, 0x081FFFFFUL, &s), 0);
    EQ(s.bank, 0);
    EQ(s.index, 511);
    EQ(ce_bltg_locate(&g, 0x08200000UL, &s), 0);
    EQ(s.bank, 1);
    EQ(s.index, 512);
    EQ(ce_bltg_init(&g, CE_BLTG_AT32, 1024u, 0), 0);        /* 2 KB sectors */
    EQ(ce_bltg_locate(&g, 0x08000800UL, &s), 0);
    EQ(s.index, 1);
    EQ(s.size, 0x800);

    /* VTOR: the table must sit on a power of two of its size, at least 128 bytes */
    EQ(ce_bltg_vtor_align(0), 128);
    EQ(ce_bltg_vtor_align(82), 512);                        /* STM32F405: 82 interrupts */
    EQ(ce_bltg_vtor_align(109), 512);                       /* STM32F76x: 110 */
    EQ(ce_bltg_vtor_align(149), 1024);                      /* STM32H743: 150 */
    EQ(ce_bltg_vtor_align(240), 1024);
    EQ(ce_bltg_vtor_align(241), 2048);
}

/* ================================================================ vector table check */

static void test_vt(void)
{
    ce_bltgeom g;

    EQ(ce_bltg_init(&g, CE_BLTG_F7, 1024u, 0), 0);
    CHECK(ce_bltg_vt_ok(&g, 0x20080000UL, g.app_base + 0x101UL));
    CHECK(ce_bltg_vt_ok(&g, 0x20050000UL, g.app_end - 1u));         /* last halfword of the area */
    CHECK(!ce_bltg_vt_ok(&g, 0x20080004UL, g.app_base + 0x101UL));  /* past the RAM */
    CHECK(!ce_bltg_vt_ok(&g, 0x20000000UL, g.app_base + 0x101UL));  /* the start is not a stack top */
    CHECK(!ce_bltg_vt_ok(&g, 0x20020002UL, g.app_base + 0x101UL));  /* not word aligned */
    CHECK(!ce_bltg_vt_ok(&g, 0xFFFFFFFFUL, g.app_base + 0x101UL));  /* erased flash */
    CHECK(!ce_bltg_vt_ok(&g, 0x20020000UL, g.app_base + 0x100UL));  /* ARM state */
    CHECK(!ce_bltg_vt_ok(&g, 0x20020000UL, g.app_end + 1u));        /* in the tune sector */
    CHECK(!ce_bltg_vt_ok(&g, 0x20020000UL, 0x08000101UL));          /* in the bootloader */
    EQ(ce_bltg_init(&g, CE_BLTG_H7, 2048u, 0), 0);
    CHECK(ce_bltg_vt_ok(&g, 0x20020000UL, g.app_base + 0x201UL));   /* DTCM */
    CHECK(ce_bltg_vt_ok(&g, 0x24080000UL, g.app_base + 0x201UL));   /* AXI SRAM */
    CHECK(ce_bltg_vt_ok(&g, 0x30048000UL, g.app_base + 0x201UL));   /* SRAM1..3 */
    CHECK(!ce_bltg_vt_ok(&g, 0x20080000UL, g.app_base + 0x201UL));  /* the hole after the DTCM */
    CHECK(!ce_bltg_vt_ok(&g, 0x08020000UL, g.app_base + 0x201UL));
    EQ(ce_bltg_init(&g, CE_BLTG_AT32, 4032u, 0), 0);
    CHECK(ce_bltg_vt_ok(&g, 0x20020000UL, g.app_base + 0x101UL));
    CHECK(ce_bltg_vt_ok(&g, 0x20060000UL, g.app_base + 0x101UL));
    CHECK(ce_bltg_vt_ok(&g, 0x20080000UL, g.app_base + 0x101UL));   /* 512 KB SRAM (EOPB0) */
    CHECK(!ce_bltg_vt_ok(&g, 0x20080004UL, g.app_base + 0x101UL));
    EQ(ce_bltg_init(&g, CE_BLTG_F4, 1024u, 0), 0);
    CHECK(ce_bltg_vt_ok(&g, 0x20020000UL, g.app_base + 0x101UL));
    CHECK(ce_bltg_vt_ok(&g, 0x10010000UL, g.app_base + 0x101UL));   /* CCM */
    CHECK(!ce_bltg_vt_ok(&g, 0x20030000UL, g.app_base + 0x101UL));  /* no SRAM3 on a 1 MB part */
    EQ(ce_bltg_init(&g, CE_BLTG_F4, 2048u, 0), 0);
    CHECK(ce_bltg_vt_ok(&g, 0x20030000UL, g.app_base + 0x101UL));   /* F427/429: SRAM3 */
    CHECK(!ce_bltg_vt_ok(&g, 0x20030004UL, g.app_base + 0x101UL));
}

/* ================================================================ XCP helpers */

static unsigned char rep[CE_BLT_PKT_MAX + 1];

static unsigned xcp(int iface, const unsigned char *p, unsigned n)
{
    return ce_blt_rx(&B, iface, p, n, rep);
}

static int is_ok(unsigned n)
{
    return n == 1u && rep[0] == 0xFFu;
}

static void le32(unsigned char *p, p_u32 v)
{
    p[0] = (unsigned char)(v & 0xFFu);
    p[1] = (unsigned char)((v >> 8) & 0xFFu);
    p[2] = (unsigned char)((v >> 16) & 0xFFu);
    p[3] = (unsigned char)((v >> 24) & 0xFFu);
}

static unsigned set_mta(int iface, p_u32 a)
{
    unsigned char c[8];

    c[0] = 0xF6u; c[1] = 0u; c[2] = 0u; c[3] = 0u;
    le32(c + 4, a);
    return xcp(iface, c, 8);
}

static unsigned prog_clear(int iface, p_u32 len)
{
    unsigned char c[8];

    c[0] = 0xD1u; c[1] = 0u; c[2] = 0u; c[3] = 0u;
    le32(c + 4, len);
    return xcp(iface, c, 8);
}

/* PROGRAM of len bytes at addr as BootCommander chunks it (see test_blt.c write_data) */
static int write_data(int iface, p_u32 addr, const unsigned char *d, unsigned len, unsigned cto)
{
    unsigned char c[CE_BLT_PKT_MAX + 1];
    unsigned off = 0, n;

    if (!is_ok(set_mta(iface, addr)))
        return 0;
    while (len > 0u) {
        n = len % (cto - 1u);
        if (n == 0u)
            n = cto - 1u;
        if (n < cto - 1u) {
            c[0] = 0xD0u;
            c[1] = (unsigned char)n;
            memcpy(c + 2, d + off, n);
            if (!is_ok(xcp(iface, c, n + 2u)))
                return 0;
        } else {
            c[0] = 0xC9u;
            memcpy(c + 1, d + off, n);
            if (!is_ok(xcp(iface, c, n + 1u)))
                return 0;
        }
        len -= n;
        off += n;
    }
    return 1;
}

#define IMG_MAX 160000u
static unsigned char img[IMG_MAX];

/* an application image: stack top, reset vector in the application, pseudo-random code,
   signed (size and CRC in the vector table) */
static void make_image(unsigned n, unsigned seed, p_u32 sp)
{
    unsigned i, x = seed;

    for (i = 0; i < n; i++) {
        x = x * 1103515245u + 12345u;
        img[i] = (unsigned char)((x >> 16) & 0xFFu);
    }
    le32(img, sp);
    le32(img + 4, M.g.app_base + 0x101UL);
    le32(img + CE_BLT_IMG_CRC, 0);
    le32(img + CE_BLT_IMG_SIZE, 0);
    (void)ce_blt_image_sign(img, n);
}

static p_u32 ram_top(int mcu)
{
    if (mcu == CE_BLTG_F7)
        return 0x20080000UL;
    return 0x20020000UL;
}

/* connect, program, end, reset: BootCommander's whole session */
static int session(int iface, unsigned cto, unsigned n)
{
    static const unsigned char connect[2] = { 0xFFu, 0x00u };
    unsigned char c[8];

    if (xcp(iface, connect, 2) != 8u || rep[0] != 0xFFu)
        return 0;
    c[0] = 0xD2u;                                   /* PROGRAM_START */
    if (xcp(iface, c, 1) != 7u || rep[0] != 0xFFu)
        return 0;
    if (!is_ok(set_mta(iface, M.g.app_base)))
        return 0;
    if (!is_ok(prog_clear(iface, n)))
        return 0;
    if (!write_data(iface, M.g.app_base, img, n, cto))
        return 0;
    c[0] = 0xD0u;                                   /* PROGRAM with no data: end of programming */
    c[1] = 0u;
    if (!is_ok(xcp(iface, c, 2)))
        return 0;
    c[0] = 0xCFu;                                   /* PROGRAM_RESET: starts the application */
    return is_ok(xcp(iface, c, 1));
}

/* ================================================================ the update, per MCU */

typedef struct ucase {
    int mcu;
    p_u32 kb;
    int dual;
    unsigned n;                  /* image bytes */
    unsigned nerase;             /* sectors the image spans */
    p_u32 first;                 /* start of the first of them */
    p_u32 reg0;                  /* its (bank << 16) | register */
} ucase;

/* what each update must erase: the sectors from the application base to the image's end.
   F4 (1 MB): 0x8000 is sector 2 (16 KB), 0xC000 sector 3, 0x10000 the 64 KB sector 4 holds
   the end of a 50000 byte image; F7 single bank: 0x8000 sector 1 (32 KB), 0x10000 sector 2;
   F7 dual bank: like the F4; H7: sector 1 at 0x20000 (bank 1) and 2 hold a 150000 byte image;
   AT32: 4 KB sectors, 20000 bytes from 0x8000 end in the sector at 0xC000 (5 sectors; 2 KB
   sectors on the 1024 KB part: 10 sectors) */
static const ucase ucases[] = {
    { CE_BLTG_F4,   1024u, 0, 50000u,  3u, 0x08008000UL, 0x2u },
    { CE_BLTG_F4,   2048u, 0, 50000u,  3u, 0x08008000UL, 0x2u },
    { CE_BLTG_F7,   1024u, 0, 50000u,  2u, 0x08008000UL, 0x1u },
    { CE_BLTG_F7,   2048u, 0, 50000u,  2u, 0x08008000UL, 0x1u },
    { CE_BLTG_F7,   1024u, 1, 50000u,  3u, 0x08008000UL, 0x2u },
    { CE_BLTG_F7,   2048u, 1, 50000u,  3u, 0x08008000UL, 0x2u },
    { CE_BLTG_H7,   2048u, 0, 150000u, 2u, 0x08020000UL, 0x1u },
    { CE_BLTG_H7,   1024u, 0, 150000u, 2u, 0x08020000UL, 0x1u },
    { CE_BLTG_AT32, 4032u, 0, 20000u,  5u, 0x08008000UL, 0x8u },
    { CE_BLTG_AT32, 1024u, 0, 20000u, 10u, 0x08008000UL, 0x10u },
    { CE_BLTG_AT32,  448u, 0, 20000u,  5u, 0x08008000UL, 0x8u },
    { CE_BLTG_AT32,  256u, 0, 20000u, 10u, 0x08008000UL, 0x10u }
};

static int all_eq(const unsigned char *p, p_u32 n, unsigned char v)
{
    p_u32 i;

    for (i = 0; i < n; i++)
        if (p[i] != v)
            return 0;
    return 1;
}

static void test_update(void)
{
    unsigned i, k;
    int pass;

    for (i = 0; i < sizeof(ucases) / sizeof(ucases[0]); i++) {
        const ucase *u = &ucases[i];

        for (pass = 0; pass < 2; pass++) {
            int iface = pass ? CE_BLT_IF_SERIAL : CE_BLT_IF_CAN;
            unsigned cto = pass ? 240u : 8u;
            unsigned char *p;

            /* the flash holds an old program (not blank) so the erase is needed; the
               bootloader's bytes are 0x5A, the tune's 0xA5 */
            CHECK(setup(u->mcu, u->kb, u->dual, 0x33, 0));
            p = mem(M.g.base, M.g.loader);
            CHECK(p != 0);
            memset(p, 0x5A, M.g.loader);
            make_image(u->n, 7u + i, ram_top(u->mcu));
            CHECK(session(iface, cto, u->n));

            /* the application is there, byte for byte, and was started once */
            p = mem(M.g.app_base, u->n);
            CHECK(p != 0 && memcmp(p, img, u->n) == 0);
            EQ(M.jumped, 1);
            EQ(M.jsp, ram_top(u->mcu));
            EQ(M.jpc, M.g.app_base + 0x101UL);
            EQ(M.jvtor, M.g.app_base);                  /* VTOR points at the application */
            /* the bootloader and the tune were not touched */
            CHECK(all_eq(mem(M.g.base, M.g.loader), M.g.loader, 0x5A));
            CHECK(all_eq(mem(M.g.tune_addr, M.g.tune_size), M.g.tune_size, M.b_len ? 0xA5 : 0x33));
            /* the sectors erased are those of the image, in order, each once */
            EQ(M.nlog, u->nerase);
            EQ(M.log[0], u->first);
            EQ(M.logreg[0], u->reg0);
            for (k = 1; k < M.nlog && k < 16u; k++)
                CHECK(M.log[k] > M.log[k - 1u]);
            CHECK(M.feeds >= M.nlog);
            /* the units written: the image rounded up to the unit; each exactly once (the
               model refuses a unit that is not blank) */
            EQ(M.units, (u->n + M.unit - 1u) / M.unit);
            EQ(F.failed, 0);
            t_mix(img, 64);
            t_mix_u32(M.nlog);
            t_mix_u32(M.units);
            if (pass == 0)
                t_mix_u32(M.logreg[M.nlog - 1u]);
        }
    }

    /* a blank flash needs no erase at all (rusEFI: erase only what is not blank) */
    CHECK(setup(CE_BLTG_F7, 1024u, 0, 0xFF, 0));
    make_image(5000u, 3u, ram_top(CE_BLTG_F7));
    CHECK(session(CE_BLT_IF_CAN, 8u, 5000u));
    EQ(M.nlog, 0);
    EQ(M.jumped, 1);
}

/* ================================================================ protection and failures */

/* the bank a sector belongs to is the geometry's: that is what flash.c programs with
   (rusEFI test_driver.cpp: a write at 0x08100000 goes to bank 2, one before it to bank 1) */
static void test_banks(void)
{
    ce_bltgeom g;
    ce_bltg_sector s;

    EQ(ce_bltg_init(&g, CE_BLTG_H7, 2048u, 0), 0);
    EQ(ce_bltg_locate(&g, 0x08100000UL - 32u, &s), 0);
    EQ(s.bank, 0);
    EQ(s.reg, 7);
    EQ(ce_bltg_locate(&g, 0x08100000UL, &s), 0);
    EQ(s.bank, 1);
    EQ(s.reg, 0);
    /* the tune is in bank 2 */
    EQ(ce_bltg_locate(&g, g.tune_addr, &s), 0);
    EQ(s.bank, 1);
    EQ(ce_bltg_init(&g, CE_BLTG_H7, 1024u, 0), 0);
    EQ(ce_bltg_locate(&g, 0x08100000UL, &s), -1);
    /* F4 2 MB: bank 2 starts at 0x08100000 with SNB 0x10 */
    EQ(ce_bltg_init(&g, CE_BLTG_F4, 2048u, 0), 0);
    EQ(ce_bltg_locate(&g, 0x08100000UL, &s), 0);
    EQ(s.reg, 0x10);
}

/* the F4's tune is sectors 10 and 11 from 0x080C0000 also on a 2 MB part: nothing may write or
   erase them, and the update stops before it */
static void test_f4_tune(void)
{
    static const unsigned char connect[2] = { 0xFFu, 0x00u }, start[1] = { 0xD2u };
    unsigned char w[4] = { 1, 2, 3, 4 };
    unsigned k;

    CHECK(setup(CE_BLTG_F4, 2048u, 0, 0x33, 0));
    EQ(F.g.app_end, 0x080C0000UL);
    for (k = 0; k < 2u; k++) {
        p_u32 at = (p_u32)(0x080C0000UL + (unsigned long)k * 0x20000UL);

        EQ(ce_bltf_write(&F, at, w, 4u), 0);
        EQ(ce_bltf_write(&F, at - 4u, w, 8u), 0);
        EQ(ce_bltf_erase(&F, at, 4u), 0);
        EQ(ce_bltf_erase(&F, at - 4u, 8u), 0);
        EQ(ce_bltf_erase(&F, at, 128u * 1024u), 0);
        EQ(M.nprog, 0);
        EQ(M.nlog, 0);
        /* by the protocol: in a programming session the same clear works on the application */
        EQ(xcp(CE_BLT_IF_CAN, connect, 2), 8);
        EQ(xcp(CE_BLT_IF_CAN, start, 1), 7);
        EQ(rep[0], 0xFF);
        CHECK(is_ok(set_mta(CE_BLT_IF_CAN, at)));
        CHECK(!is_ok(prog_clear(CE_BLT_IF_CAN, 16u)));
        EQ(M.nlog, 0);
        EQ(mem(at, 1)[0], 0xA5);
    }
    CHECK(is_ok(set_mta(CE_BLT_IF_CAN, F.g.app_base)));
    CHECK(is_ok(prog_clear(CE_BLT_IF_CAN, 16u)));
    EQ(M.nlog, 1);
}

static void test_protect(void)
{
    unsigned char w[32];
    unsigned char c[8];
    p_u32 i;

    for (i = 0; i < sizeof(w); i++)
        w[i] = (unsigned char)(i + 1u);

    /* H743, the layout of rusEFI's test_driver.cpp: window over 0x080E0000..0x08160000 */
    CHECK(setup(CE_BLTG_H7, 2048u, 0, 0x5A, 0x080E0000UL));
    EQ(F.g.app_base, 0x08020000UL);
    /* erase of 32 bytes at the application: sector 1 only (the window has no sector 1) */
    CHECK(setup(CE_BLTG_H7, 2048u, 0, 0x5A, 0x08020000UL));
    CHECK(ce_bltf_erase(&F, 0x08020000UL, 32u));
    EQ(M.nlog, 1);
    EQ(M.log[0], 0x08020000UL);
    EQ(M.logreg[0], 1);                           /* bank 1, sector 1 */
    EQ(mem(0x08020000UL, 1)[0], 0xFF);
    EQ(mem(0x0803FFFFUL, 1)[0], 0xFF);
    EQ(mem(0x08040000UL, 1)[0], 0x5A);            /* the next sector survives */
    CHECK(ce_bltf_blank(&F, 0x08020000UL, 128u * KB));
    /* an erase across the bank border: (bank 1, sector 7), then (bank 2, sector 0) */
    CHECK(setup(CE_BLTG_H7, 2048u, 0, 0x5A, 0x080E0000UL));
    CHECK(ce_bltf_erase(&F, 0x08100000UL - 32u, 64u));
    EQ(M.nlog, 2);
    EQ(M.log[0], 0x080E0000UL);
    EQ(M.logreg[0], 7);
    EQ(M.log[1], 0x08100000UL);
    EQ(M.logreg[1], 0x10000);
    EQ(mem(0x080DFFFFUL + 1u, 1)[0], 0xFF);
    EQ(mem(0x08120000UL, 1)[0], 0x5A);
    /* "Return each programming error, stop before the second word": a failing program */
    CHECK(setup(CE_BLTG_H7, 2048u, 0, 0xFF, 0));
    M.fail_prog = 1;
    ce_blt_nvm_reinit(&B);
    EQ(ce_bltf_write(&F, F.g.app_base, img, 64u), 0);
    EQ(M.nprog, 1);
    CHECK(ce_bltf_blank(&F, F.g.app_base + 32u, 32u));
    /* eraseError: the first sector fails, nothing more is erased */
    CHECK(setup(CE_BLTG_H7, 2048u, 0, 0x5A, 0x08020000UL));
    M.fail_erase = 1;
    EQ(ce_bltf_erase(&F, F.g.app_base, 256u * KB), 0);
    EQ(M.nlog, 1);
    /* a write that is misaligned, empty, or leaves the flash is refused untouched */
    CHECK(setup(CE_BLTG_H7, 2048u, 0, 0xFF, 0));
    EQ(ce_bltf_write(&F, F.g.app_base + 1u, w, 32u), 0);
    EQ(ce_bltf_write(&F, F.g.app_base, w, 31u), 0);
    EQ(ce_bltf_write(&F, F.g.app_base, w, 0u), 0);
    EQ(ce_bltf_write(&F, F.g.base + F.g.size, w, 32u), 0);
    EQ(ce_bltf_write(&F, F.g.base + F.g.size - 32u, w, 64u), 0);
    EQ(ce_bltf_write(&F, 0xFFFFFFF0UL, w, 32u), 0);
    EQ(ce_bltf_erase(&F, F.g.app_base, 0u), 1);
    EQ(ce_bltf_erase(&F, F.g.base - 1u, 1u), 0);
    EQ(ce_bltf_erase(&F, F.g.base + F.g.size - 32u, 64u), 0);
    EQ(M.nprog, 0);
    EQ(M.nlog, 0);

    /* on every MCU: the bootloader and the tune are out of reach, by the protocol too */
    {
        static const int mcus[4] = { CE_BLTG_F4, CE_BLTG_F7, CE_BLTG_H7, CE_BLTG_AT32 };
        static const p_u32 kbs[4] = { 1024u, 1024u, 2048u, 4032u };
        unsigned m;

        for (m = 0; m < 4u; m++) {
            unsigned char *p;
            unsigned u;

            CHECK(setup(mcus[m], kbs[m], 0, 0x33, 0));
            u = M.unit;
            EQ(ce_bltf_write(&F, F.g.app_base - u, w, u), 0);          /* last unit of the bootloader */
            EQ(ce_bltf_write(&F, F.g.base, w, u), 0);
            EQ(ce_bltf_write(&F, F.g.app_end, w, u), 0);               /* first unit of the tune */
            EQ(ce_bltf_write(&F, F.g.app_end - u, w, 2u * u), 0);      /* straddling its start */
            EQ(ce_bltf_erase(&F, F.g.base, 16u), 0);
            EQ(ce_bltf_erase(&F, F.g.app_base - 4u, 8u), 0);
            EQ(ce_bltf_erase(&F, F.g.app_end, 16u), 0);
            EQ(ce_bltf_erase(&F, F.g.app_end - 4u, 8u), 0);
            EQ(M.nprog, 0);
            EQ(M.nlog, 0);
            /* the protocol's own range check says the same */
            ce_blt_nvm_reinit(&B);
            CHECK(!ce_blt_nvm_write(&B, F.g.app_end, w, u) || !ce_blt_nvm_done(&B));
            EQ(M.nprog, 0);
            c[0] = 0xFFu; c[1] = 0u;
            EQ(xcp(CE_BLT_IF_CAN, c, 2), 8);
            c[0] = 0xD2u;
            EQ(xcp(CE_BLT_IF_CAN, c, 1), 7);
            CHECK(!is_ok(set_mta(CE_BLT_IF_CAN, F.g.app_end)) || !is_ok(prog_clear(CE_BLT_IF_CAN, 16u)));
            EQ(M.nlog, 0);
            CHECK(!is_ok(set_mta(CE_BLT_IF_CAN, F.g.base)) || !is_ok(prog_clear(CE_BLT_IF_CAN, 16u)));
            EQ(M.nlog, 0);
            p = mem(F.g.tune_addr, 1);
            CHECK(p != 0 && *p == (M.b_len ? 0xA5 : 0x33));
        }
    }
}

static void test_boot_checks(void)
{
    unsigned char c[8];
    unsigned n = 3000u;

    /* a program whose vector table is not plausible is not started, though its CRC is fine */
    CHECK(setup(CE_BLTG_H7, 2048u, 0, 0xFF, 0));
    make_image(n, 5u, 0x20020000UL);
    EQ(session(CE_BLT_IF_SERIAL, 240u, n), 1);
    EQ(M.jumped, 1);

    CHECK(setup(CE_BLTG_H7, 2048u, 0, 0xFF, 0));
    make_image(n, 5u, 0x10000000UL);               /* the stack in no RAM of the H7 */
    EQ(session(CE_BLT_IF_SERIAL, 240u, n), 1);     /* answered, not started */
    EQ(M.jumped, 0);

    CHECK(setup(CE_BLTG_F7, 1024u, 0, 0xFF, 0));
    make_image(n, 5u, 0x20080000UL);
    le32(img + 4, F.g.app_base + 0x100UL);         /* ARM state */
    (void)ce_blt_image_sign(img, n);
    EQ(session(CE_BLT_IF_CAN, 8u, n), 1);
    EQ(M.jumped, 0);

    /* an image damaged after the update: not started either */
    CHECK(setup(CE_BLTG_AT32, 4032u, 0, 0xFF, 0));
    make_image(n, 9u, 0x20020000UL);
    EQ(session(CE_BLT_IF_CAN, 8u, n), 1);
    EQ(M.jumped, 1);
    M.a[F.g.app_base - M.a_lo + 100u] = 0u;
    c[0] = 0xCFu;
    EQ(xcp(CE_BLT_IF_CAN, c, 1), 1);
    EQ(M.jumped, 1);

    /* a failing program latches: the session reports it and the application is not started */
    CHECK(setup(CE_BLTG_F7, 1024u, 1, 0xFF, 0));
    make_image(n, 5u, 0x20080000UL);
    M.fail_prog = 3;
    EQ(session(CE_BLT_IF_CAN, 8u, n), 0);
    EQ(M.jumped, 0);
    CHECK(F.failed != 0u);
}

void test_bltmcu(void)
{
    test_geometry();
    test_vt();
    test_update();
    test_protect();
    test_banks();
    test_f4_tune();
    test_boot_checks();
}
