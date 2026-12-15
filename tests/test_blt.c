/* test_blt.c - the OpenBLT bootloader target (ce_blt), TunerStudio over CAN (ce_tscan)
 * and the wideband controller update over CAN (ce_wbc).
 *
 * The XCP sessions replay the packets OpenBLT's host library (libopenblt xcploader.c, what
 * BootCommander runs) sends, in its order and with its chunking, and check the bytes
 * of every answer against what OpenBLT's target (xcp.c, as rusEFI configures it)
 * produces. The CAN frame tests, the flash buffering tests and the ISO-TP tests are
 * rusEFI's own (unit_tests/tests/controllers/can/test_can_rx.cpp, unit_tests/stm32_flash/
 * test_openblt.cpp, unit_tests/tests/controllers/can/test_can_serial.cpp) translated, with
 * rusEFI's expected values; see the comments at each. */
#include <string.h>
#include "t.h"
#include "ce_blt.h"
#include "ce_tscan.h"
#include "ce_wbc.h"
#include "ce_ts.h"
#include "ce_math.h"
#include "p_util.h"

/* ================================================================ simulated flash */

#define SIM_BASE   ((p_u32)0x08008000UL)
#define SIM_SIZE   ((p_u32)0x20000UL)             /* 128 KB for the application */
#define SIM_SECTOR ((p_u32)0x4000UL)              /* 16 KB sectors, as the STM32F4's first ones */

typedef struct sim {
    unsigned char mem[SIM_SIZE];
    unsigned writes, erases, started;
    int fail_write;                       /* the next write fails (a flash fault) */
    int image_ok_at_start;
    ce_blt *b;
} sim;

static sim S;

static int sim_in(p_u32 addr, p_u32 len)
{
    return addr >= SIM_BASE && addr - SIM_BASE <= SIM_SIZE && len <= SIM_SIZE - (addr - SIM_BASE);
}

static int sim_write(void *ctx, p_u32 addr, const unsigned char *d, p_u32 len)
{
    sim *s = (sim *)ctx;
    p_u32 i;

    s->writes++;
    if (!sim_in(addr, len) || s->fail_write)
        return 0;
    for (i = 0; i < len; i++) {           /* flash only clears bits: the word must be blank */
        if (s->mem[addr - SIM_BASE + i] != 0xFFu)
            return 0;
        s->mem[addr - SIM_BASE + i] = d[i];
    }
    return 1;
}

static int sim_erase(void *ctx, p_u32 addr, p_u32 len)
{
    sim *s = (sim *)ctx;
    p_u32 a, e;

    s->erases++;
    if (!sim_in(addr, len))
        return 0;
    a = (addr - SIM_BASE) / SIM_SECTOR * SIM_SECTOR;
    e = addr - SIM_BASE + len;
    for (; a < e; a += SIM_SECTOR)
        memset(s->mem + a, 0xFF, SIM_SECTOR);
    return 1;
}

static int sim_is_erased(void *ctx, p_u32 addr, p_u32 len)
{
    sim *s = (sim *)ctx;
    p_u32 i;

    if (!sim_in(addr, len))
        return 0;
    for (i = 0; i < len; i++)
        if (s->mem[addr - SIM_BASE + i] != 0xFFu)
            return 0;
    return 1;
}

static int sim_read(void *ctx, p_u32 addr, unsigned char *dst, p_u32 len)
{
    sim *s = (sim *)ctx;

    if (!sim_in(addr, len))
        return 0;
    memcpy(dst, s->mem + (addr - SIM_BASE), len);
    return 1;
}

static void sim_start(void *ctx)
{
    sim *s = (sim *)ctx;

    /* CpuStartUserProgram: only a valid image is started (and then does not return) */
    if (ce_blt_image_ok(s->b))
        s->started++;
}

static ce_blt B;

static void blt_setup(unsigned unit, int upload)
{
    ce_blt_cfg c;
    ce_blt_hw hw;

    memset(&S, 0xFF, sizeof(S.mem));
    S.writes = S.erases = S.started = 0;
    S.fail_write = 0;
    ce_blt_cfg_defaults(&c);
    c.app_base = SIM_BASE;
    c.app_end = SIM_BASE + SIM_SIZE;
    c.station = "cefi.test";
    c.unit = unit;
    c.upload = upload;
    hw.ctx = &S;
    hw.write = sim_write;
    hw.erase = sim_erase;
    hw.is_erased = sim_is_erased;
    hw.read = sim_read;
    hw.start_app = sim_start;
    ce_blt_init(&B, &c, &hw);
    S.b = &B;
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

static int is_err(unsigned n, unsigned code)
{
    return n == 2u && rep[0] == 0xFEu && rep[1] == code;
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

/* a test application image: a vector table with the stack, then pseudo-random code */
static unsigned char img[1000];

static void make_image(unsigned char *p, unsigned n, unsigned seed)
{
    unsigned i;
    unsigned x = seed;

    for (i = 0; i < n; i++) {
        x = x * 1103515245u + 12345u;
        p[i] = (unsigned char)((x >> 16) & 0xFFu);
    }
    le32(p, 0x20020000UL);               /* initial stack */
    le32(p + 4, SIM_BASE + 0x101UL);     /* reset vector */
    le32(p + CE_BLT_IMG_CRC, 0);         /* the reserved vector slots */
    le32(p + CE_BLT_IMG_SIZE, 0);
    (void)ce_blt_image_sign(p, n);
}

/* BootCommander's programming of `len` bytes at `addr`, as XcpLoaderWriteData does it:
   the remainder first as PROGRAM, then full PROGRAM_MAX packets. Returns 1 if every answer
   was a plain acknowledge. */
static int write_data(int iface, p_u32 addr, const unsigned char *d, unsigned len,
                      unsigned max_prog_cto)
{
    unsigned char c[CE_BLT_PKT_MAX + 1];
    unsigned off = 0, n;

    if (!is_ok(set_mta(iface, addr)))
        return 0;
    while (len > 0u) {
        n = len % (max_prog_cto - 1u);
        if (n == 0u)
            n = max_prog_cto - 1u;
        if (n < max_prog_cto - 1u) {
            c[0] = 0xD0u;                /* PROGRAM */
            c[1] = (unsigned char)n;
            memcpy(c + 2, d + off, n);
            if (!is_ok(xcp(iface, c, n + 2u)))
                return 0;
        } else {
            c[0] = 0xC9u;                /* PROGRAM_MAX */
            memcpy(c + 1, d + off, n);
            if (!is_ok(xcp(iface, c, n + 1u)))
                return 0;
        }
        len -= n;
        off += n;
    }
    return 1;
}

/* the whole BootCommander session: connect, program, end, reset */
static void session(int iface, unsigned cto)
{
    static const unsigned char connect[2] = { 0xFFu, 0x00u };
    unsigned char c[8];
    unsigned n;

    /* nothing is answered before CONNECT */
    c[0] = 0xFDu;
    EQ(xcp(iface, c, 1), 0);

    n = xcp(iface, connect, 2);
    EQ(n, 8);
    EQ(rep[0], 0xFF);
    EQ(rep[1], 0x10);                    /* the programming resource */
    EQ(rep[2], 0x00);                    /* Intel byte order, no block mode */
    EQ(rep[3], cto);                     /* max CTO */
    EQ(rep[4] + (rep[5] << 8), cto);     /* max DTO */
    EQ(rep[6], 1);
    EQ(rep[7], 1);
    CHECK(ce_blt_connected(&B));

    c[0] = 0xFDu;                        /* GET_STATUS: nothing protected */
    n = xcp(iface, c, 1);
    EQ(n, 6);
    CHECK(memcmp(rep, "\xFF\x00\x00\x00\x00\x00", 6) == 0);

    c[0] = 0xD2u;                        /* PROGRAM_START */
    n = xcp(iface, c, 1);
    EQ(n, 7);
    EQ(rep[0], 0xFF);
    EQ(rep[3], cto);
    EQ(rep[1] | rep[2] | rep[4] | rep[5] | rep[6], 0);

    n = set_mta(iface, SIM_BASE);
    CHECK(is_ok(n));
    n = prog_clear(iface, sizeof(img));
    CHECK(is_ok(n));
    CHECK(write_data(iface, SIM_BASE, img, sizeof(img), cto));
    c[0] = 0xD0u;                        /* PROGRAM with no data: end of programming */
    c[1] = 0u;
    CHECK(is_ok(xcp(iface, c, 2)));
    CHECK(memcmp(S.mem, img, sizeof(img)) == 0);
    CHECK(ce_blt_image_ok(&B));
    c[0] = 0xCFu;                        /* PROGRAM_RESET: starts the application */
    n = xcp(iface, c, 1);
    CHECK(is_ok(n));
    EQ(S.started, 1);
}

static void test_session(void)
{
    unsigned char c[8];

    make_image(img, sizeof(img), 7u);
    /* over CAN: 8-byte packets, 6 or 7 bytes of data each */
    blt_setup(4u, 0);
    session(CE_BLT_IF_CAN, 8u);
    t_mix(S.mem, sizeof(img));
    t_mix(rep, 1);
    /* over the USB serial port: 240-byte packets */
    blt_setup(4u, 0);
    session(CE_BLT_IF_SERIAL, 240u);
    t_mix(S.mem, sizeof(img));
    /* a 32-byte flash unit (H7) gets the same bytes */
    blt_setup(32u, 0);
    session(CE_BLT_IF_CAN, 8u);

    /* rusEFI's signer: hex2dfu.bin -c 0x0800801C on a 1024-byte image (byte i =
       (i*7+3)&0xFF, linked at 0x08008000) writes size 0x400 at 0x20 and CRC 0x766659B6 at
       0x1C, so the size word is covered by the CRC and only the CRC word is left out */
    blt_setup(4u, 0);
    {
        unsigned i;

        for (i = 0; i < 1024u; i++)
            S.mem[i] = (unsigned char)((i * 7u + 3u) & 0xFFu);
        le32(S.mem + CE_BLT_IMG_CRC, 0x766659B6UL);
        le32(S.mem + CE_BLT_IMG_SIZE, 0x400UL);
        CHECK(ce_blt_image_ok(&B));
        EQ(ce_blt_image_crc(S.mem, 1024u), 0x766659B6UL);
        S.mem[0x20] = 0x04u;             /* a different size word breaks it */
        CHECK(!ce_blt_image_ok(&B));
    }

    /* a corrupt image is not started, and the bootloader says so with the image check */
    blt_setup(4u, 0);
    memcpy(S.mem, img, sizeof(img));
    CHECK(ce_blt_image_ok(&B));
    S.mem[300] = (unsigned char)(S.mem[300] ^ 0x01u);
    CHECK(!ce_blt_image_ok(&B));
    S.mem[300] = (unsigned char)(S.mem[300] ^ 0x01u);
    CHECK(ce_blt_image_ok(&B));
    EQ(xcp(CE_BLT_IF_CAN, (const unsigned char *)"\xFF\x00", 2), 8);
    c[0] = 0xCFu;
    S.mem[0] = (unsigned char)(S.mem[0] ^ 0x80u);
    EQ(xcp(CE_BLT_IF_CAN, c, 1), 1);       /* answered, but not started */
    EQ(S.started, 0);

    /* blank flash, a size that is impossible, an image shorter than its header */
    blt_setup(4u, 0);
    CHECK(!ce_blt_image_ok(&B));
    memcpy(S.mem, img, sizeof(img));
    le32(S.mem + CE_BLT_IMG_SIZE, 0x00200000UL);
    CHECK(!ce_blt_image_ok(&B));
    le32(S.mem + CE_BLT_IMG_SIZE, 8);
    CHECK(!ce_blt_image_ok(&B));
    le32(S.mem + CE_BLT_IMG_SIZE, SIM_SIZE + 4u);
    CHECK(!ce_blt_image_ok(&B));
    /* the biggest image that fits is fine */
    {
        static unsigned char big[SIM_SIZE];

        make_image(big, (unsigned)SIM_SIZE, 99u);
        memcpy(S.mem, big, SIM_SIZE);
        CHECK(ce_blt_image_ok(&B));
        t_mix_u32(ce_blt_image_crc(big, (p_u32)SIM_SIZE));
    }
    EQ(ce_blt_image_crc(img, 8), 0);
    EQ(ce_blt_image_sign(img, 10), 0);      /* not a multiple of 4 */
    EQ(ce_blt_image_sign(img, 20), 0);      /* too short */
    t_mix(img + CE_BLT_IMG_CRC, 8);
}

/* ================================================================ protocol details */

static void test_xcp(void)
{
    unsigned char c[16];
    unsigned n;
    unsigned i;
    static const unsigned char connect[2] = { 0xFFu, 0x00u };

    make_image(img, sizeof(img), 11u);

    /* --- errors, and what OpenBLT leaves out --- */
    blt_setup(4u, 0);
    (void)xcp(CE_BLT_IF_CAN, connect, 2);
    c[0] = 0xFCu;                                  /* SYNCH */
    CHECK(is_err(xcp(CE_BLT_IF_CAN, c, 1), 0x00));
    c[0] = 0xF8u; c[1] = 0u; c[2] = 0x10u;         /* GET_SEED: seed/key is not built in */
    CHECK(is_err(xcp(CE_BLT_IF_CAN, c, 3), 0x20));
    c[0] = 0xF7u;                                  /* UNLOCK */
    CHECK(is_err(xcp(CE_BLT_IF_CAN, c, 2), 0x20));
    c[0] = 0xF0u;                                  /* DOWNLOAD: no calibration resource */
    CHECK(is_err(xcp(CE_BLT_IF_CAN, c, 2), 0x20));
    c[0] = 0xEBu;                                  /* SET_CAL_PAGE: no paging */
    CHECK(is_err(xcp(CE_BLT_IF_CAN, c, 4), 0x20));
    c[0] = 0xCCu;                                  /* PROGRAM_PREPARE */
    CHECK(is_err(xcp(CE_BLT_IF_CAN, c, 1), 0x31));
    c[0] = 0x12u;
    CHECK(is_err(xcp(CE_BLT_IF_CAN, c, 1), 0x20));
    /* PROGRAM longer than the packet allows (CAN: 6 bytes) */
    c[0] = 0xD0u; c[1] = 7u;
    CHECK(is_err(xcp(CE_BLT_IF_CAN, c, 2), 0x22));
    /* UPLOAD longer than the answer packet */
    c[0] = 0xF5u; c[1] = 8u;
    CHECK(is_err(xcp(CE_BLT_IF_CAN, c, 2), 0x22));

    /* the bootloader itself and the area after the application cannot be written or erased */
    CHECK(is_ok(set_mta(CE_BLT_IF_CAN, SIM_BASE - 4u)));
    CHECK(is_err(prog_clear(CE_BLT_IF_CAN, 16), 0x31));
    c[0] = 0xD0u; c[1] = 4u; memset(c + 2, 0, 4);
    CHECK(is_err(xcp(CE_BLT_IF_CAN, c, 6), 0x31));
    CHECK(is_ok(set_mta(CE_BLT_IF_CAN, SIM_BASE + SIM_SIZE - 4u)));
    CHECK(is_ok(xcp(CE_BLT_IF_CAN, c, 6)));      /* ends exactly at app_end: allowed */
    CHECK(is_ok(set_mta(CE_BLT_IF_CAN, SIM_BASE + SIM_SIZE - 3u)));
    CHECK(is_err(xcp(CE_BLT_IF_CAN, c, 6), 0x31));   /* one unit further: refused */
    CHECK(is_ok(set_mta(CE_BLT_IF_CAN, 0x080C0000UL)));
    CHECK(is_err(prog_clear(CE_BLT_IF_CAN, 0x20000UL), 0x31));   /* the tune sectors, 10 and 11 */
    CHECK(is_ok(set_mta(CE_BLT_IF_CAN, 0x080E0000UL)));
    CHECK(is_err(prog_clear(CE_BLT_IF_CAN, 0x20000UL), 0x31));
    {
        ce_blt_cfg dc;

        ce_blt_cfg_defaults(&dc);            /* the F4 layout: 32 KB bootloader, the tune from sector 10 */
        EQ(dc.app_base, 0x08008000UL);
        EQ(dc.app_end, 0x080C0000UL);
    }
    CHECK(is_ok(set_mta(CE_BLT_IF_CAN, SIM_BASE + SIM_SIZE - 8u)));
    CHECK(is_err(prog_clear(CE_BLT_IF_CAN, 16), 0x31));          /* runs past the end */
    CHECK(is_ok(set_mta(CE_BLT_IF_CAN, 0xFFFFFFF0UL)));
    CHECK(is_err(prog_clear(CE_BLT_IF_CAN, 0x40), 0x31));        /* address overflow */
    EQ(S.erases, 0);

    /* writing to flash that was not erased fails, and stays failed until the next session */
    blt_setup(4u, 0);
    (void)xcp(CE_BLT_IF_CAN, connect, 2);
    memset(S.mem, 0x55, 64);
    CHECK(!write_data(CE_BLT_IF_CAN, SIM_BASE, img, 64, 8u));
    CHECK(is_ok(set_mta(CE_BLT_IF_CAN, SIM_BASE + 0x4000UL)));
    c[0] = 0xD0u; c[1] = 4u; memset(c + 2, 0, 4);
    CHECK(is_err(xcp(CE_BLT_IF_CAN, c, 6), 0x31));               /* latched */
    (void)xcp(CE_BLT_IF_CAN, connect, 2);                        /* new session */
    CHECK(is_ok(set_mta(CE_BLT_IF_CAN, SIM_BASE + 0x4000UL)));
    CHECK(is_ok(xcp(CE_BLT_IF_CAN, c, 6)));
    c[0] = 0xD0u; c[1] = 0u;
    CHECK(is_ok(xcp(CE_BLT_IF_CAN, c, 2)));

    /* erase is skipped when the area is blank already; done is refused after a failed write */
    blt_setup(4u, 0);
    (void)xcp(CE_BLT_IF_CAN, connect, 2);
    CHECK(is_ok(set_mta(CE_BLT_IF_CAN, SIM_BASE)));
    CHECK(is_ok(prog_clear(CE_BLT_IF_CAN, 1000)));
    EQ(S.erases, 0);
    S.mem[5] = 0u;
    CHECK(is_ok(prog_clear(CE_BLT_IF_CAN, 1000)));
    EQ(S.erases, 1);
    CHECK(S.mem[5] == 0xFFu);
    S.fail_write = 1;
    c[0] = 0xD0u; c[1] = 4u; memset(c + 2, 0x11, 4);
    CHECK(is_ok(set_mta(CE_BLT_IF_CAN, SIM_BASE)));
    CHECK(is_err(xcp(CE_BLT_IF_CAN, c, 6), 0x31));
    S.fail_write = 0;
    c[0] = 0xD0u; c[1] = 0u;
    CHECK(is_err(xcp(CE_BLT_IF_CAN, c, 2), 0x31));               /* NvmDone: failed */

    /* an unaligned, uneven stream makes complete words in order, the last one padded */
    blt_setup(4u, 0);
    (void)xcp(CE_BLT_IF_CAN, connect, 2);
    CHECK(is_ok(set_mta(CE_BLT_IF_CAN, SIM_BASE + 1u)));
    c[0] = 0xD0u; c[1] = 6u;
    for (i = 0; i < 6u; i++)
        c[2 + i] = (unsigned char)(0xA0u + i);
    CHECK(is_ok(xcp(CE_BLT_IF_CAN, c, 8)));
    c[0] = 0xD0u; c[1] = 0u;
    CHECK(is_ok(xcp(CE_BLT_IF_CAN, c, 2)));
    CHECK(S.mem[0] == 0xFFu && S.mem[1] == 0xA0u && S.mem[6] == 0xA5u && S.mem[7] == 0xFFu);
    /* a host that skips the closing PROGRAM still gets its last bytes written */
    blt_setup(4u, 0);
    (void)xcp(CE_BLT_IF_CAN, connect, 2);
    CHECK(is_ok(set_mta(CE_BLT_IF_CAN, SIM_BASE)));
    c[0] = 0xD0u; c[1] = 2u; c[2] = 0x12u; c[3] = 0x34u;
    CHECK(is_ok(xcp(CE_BLT_IF_CAN, c, 4)));
    CHECK(S.mem[0] == 0xFFu);                              /* still in the buffer */
    c[0] = 0xCFu;
    CHECK(is_ok(xcp(CE_BLT_IF_CAN, c, 1)));
    CHECK(S.mem[0] == 0x12u && S.mem[1] == 0x34u && S.mem[2] == 0xFFu);
    EQ(S.started, 0);                                      /* no valid image: not started */

    /* --- upload is off by default (zeros), on when configured --- */
    blt_setup(4u, 0);
    memcpy(S.mem, img, 64);
    (void)xcp(CE_BLT_IF_SERIAL, connect, 2);
    CHECK(is_ok(set_mta(CE_BLT_IF_SERIAL, SIM_BASE)));
    c[0] = 0xF5u; c[1] = 16u;
    n = xcp(CE_BLT_IF_SERIAL, c, 2);
    EQ(n, 17);
    for (i = 1; i < 17u; i++)
        EQ(rep[i], 0);
    blt_setup(4u, 1);
    memcpy(S.mem, img, 64);
    (void)xcp(CE_BLT_IF_SERIAL, connect, 2);
    CHECK(is_ok(set_mta(CE_BLT_IF_SERIAL, SIM_BASE)));
    c[0] = 0xF5u; c[1] = 16u;
    n = xcp(CE_BLT_IF_SERIAL, c, 2);
    EQ(n, 17);
    CHECK(memcmp(rep + 1, img, 16) == 0);
    n = xcp(CE_BLT_IF_SERIAL, c, 2);                 /* the MTA moved on */
    EQ(n, 17);
    CHECK(memcmp(rep + 1, img + 16, 16) == 0);
    c[0] = 0xF4u; c[1] = 4u; c[2] = 0u; c[3] = 0u;   /* SHORT_UPLOAD */
    le32(c + 4, SIM_BASE + 8u);
    n = xcp(CE_BLT_IF_SERIAL, c, 8);
    EQ(n, 5);
    CHECK(memcmp(rep + 1, img + 8, 4) == 0);
    c[0] = 0xF3u; c[1] = 0u; c[2] = 0u; c[3] = 0u;   /* BUILD_CHECKSUM: ADD11 */
    le32(c + 4, 64);
    CHECK(is_ok(set_mta(CE_BLT_IF_SERIAL, SIM_BASE)));
    n = xcp(CE_BLT_IF_SERIAL, c, 8);
    EQ(n, 8);
    {
        unsigned sum = 0;
        for (i = 0; i < 64u; i++)
            sum = (sum + img[i]) & 0xFFu;
        EQ(rep[0], 0xFF);
        EQ(rep[1], 0x01);
        EQ(rep[4], sum);
        EQ(rep[5] | rep[6] | rep[7], 0);
    }
    c[0] = 0xFAu;                                    /* GET_ID: the station id by UPLOAD */
    n = xcp(CE_BLT_IF_SERIAL, c, 1);
    EQ(n, 8);
    EQ(rep[4], 9);                                   /* "cefi.test" */
    c[0] = 0xF5u; c[1] = 9u;
    n = xcp(CE_BLT_IF_SERIAL, c, 2);
    EQ(n, 10);
    CHECK(memcmp(rep + 1, "cefi.test", 9) == 0);

    /* --- rusEFI's one-byte commands, with and without a session --- */
    blt_setup(4u, 0);
    c[0] = 0x3Fu;                                    /* '?' */
    n = xcp(CE_BLT_IF_SERIAL, c, 1);
    EQ(n, 12);
    CHECK(memcmp(rep, "blt 1.16.0\r\n", 12) == 0);
    c[0] = 0xBFu;
    n = xcp(CE_BLT_IF_SERIAL, c, 1);
    EQ(n, 10);
    CHECK(rep[0] == 0xFF && memcmp(rep + 1, "cefi.test", 9) == 0);
    n = xcp(CE_BLT_IF_CAN, c, 1);                    /* CAN packets hold 8 bytes */
    EQ(n, 8);
    CHECK(rep[0] == 0xFF && memcmp(rep + 1, "cefi.te", 7) == 0);
    c[0] = 0x3Fu; c[1] = 0u;                         /* only as a one-byte packet */
    EQ(xcp(CE_BLT_IF_SERIAL, c, 2), 0);

    /* disconnect, and connecting again resets the write session */
    (void)xcp(CE_BLT_IF_CAN, connect, 2);
    c[0] = 0xFEu;
    CHECK(is_ok(xcp(CE_BLT_IF_CAN, c, 1)));
    CHECK(!ce_blt_connected(&B));
    c[0] = 0xFDu;
    EQ(xcp(CE_BLT_IF_CAN, c, 1), 0);
    EQ(xcp(-1, c, 1), 0);
    EQ(xcp(CE_BLT_IF_CAN, c, 0), 0);
}

/* ================================================================ rusEFI's tests */

/* rusEFI unit_tests/stm32_flash/test_openblt.cpp (a 32-byte flash line, the H7's), with
   rusEFI's assertions */
typedef struct line_sim {
    unsigned calls;
    int result;
    unsigned char written[256];
    unsigned nw;
} line_sim;
static line_sim L;

static int line_write(void *ctx, p_u32 addr, const unsigned char *d, p_u32 len)
{
    (void)ctx;
    (void)addr;
    L.calls++;
    if (L.nw + len <= sizeof(L.written)) {
        memcpy(L.written + L.nw, d, len);
        L.nw += (unsigned)len;
    }
    return L.result;
}

static int line_erase(void *ctx, p_u32 a, p_u32 n)
{
    (void)ctx; (void)a; (void)n;
    return 1;
}

static int line_blank(void *ctx, p_u32 a, p_u32 n)
{
    (void)ctx; (void)a; (void)n;
    return 1;
}

static void test_openblt_flash(void)
{
    ce_blt b;
    ce_blt_cfg c;
    ce_blt_hw hw;
    unsigned char data[64];
    unsigned i;
    p_u32 app;

    ce_blt_cfg_defaults(&c);
    c.unit = 32u;
    c.app_base = 0x08020000UL;               /* FLASH_BASE + 128 KB: the H7 build */
    c.app_end = 0x08100000UL;
    app = c.app_base;
    memset(&hw, 0, sizeof(hw));
    hw.write = line_write;
    hw.erase = line_erase;
    hw.is_erased = line_blank;
    ce_blt_init(&b, &c, &hw);
    for (i = 0; i < sizeof(data); i++)
        data[i] = (unsigned char)i;

    /* a failing write: reported, latched, nothing more is tried */
    ce_blt_nvm_reinit(&b);
    L.calls = 0; L.nw = 0; L.result = 0;
    EQ(ce_blt_nvm_write(&b, app, data, sizeof(data)), 0);
    EQ(L.calls, 1);
    EQ(ce_blt_nvm_done(&b), 0);
    EQ(ce_blt_nvm_write(&b, app + 64u, data, 32), 0);
    EQ(L.calls, 1);                          /* "Failure stays latched until a new session." */

    ce_blt_nvm_reinit(&b);
    EQ(ce_blt_nvm_write(&b, app, data, 16), 1);
    EQ(ce_blt_nvm_done(&b), 0);
    EQ(L.calls, 2);
    EQ(ce_blt_nvm_done(&b), 0);
    EQ(L.calls, 2);

    ce_blt_nvm_reinit(&b);
    L.result = 1;
    L.calls = 0;
    L.nw = 0;
    /* "Uneven transport packets must produce complete flash words in order." */
    EQ(ce_blt_nvm_write(&b, app, data, 7), 1);
    EQ(ce_blt_nvm_write(&b, app + 7u, data + 7, 42), 1);
    EQ(ce_blt_nvm_write(&b, app + 49u, data + 49, 15), 1);
    EQ(ce_blt_nvm_done(&b), 1);
    EQ(L.calls, 2);
    EQ(L.nw, 64);
    CHECK(memcmp(L.written, data, 64) == 0);
    EQ(ce_blt_nvm_done(&b), 1);
    EQ(L.calls, 2);

    ce_blt_nvm_reinit(&b);
    L.nw = 0;
    EQ(ce_blt_nvm_write(&b, app, data, 3), 1);
    EQ(ce_blt_nvm_done(&b), 1);
    EQ(L.nw, 32);
    CHECK(memcmp(L.written, data, 3) == 0);
    for (i = 3; i < 32u; i++)
        EQ(L.written[i], 0xFF);
    EQ(ce_blt_nvm_write(&b, app - 32u, data, 32), 0);   /* the bootloader is protected */
    EQ(ce_blt_nvm_erase(&b, app - 32u, 32), 0);
    t_mix(L.written, 32);
}

/* rusEFI unit_tests/tests/controllers/can/test_can_rx.cpp OpenBltCanFrame.*: the 2-byte CONNECT
   on id BOOT_COM_CAN_RX_MSG_ID & 0x1FFFFFFF is the reboot trigger (the RTR case cannot occur:
   cefi's CAN driver drops remote frames) */
static void test_can_detect(void)
{
    ce_can_frame f;

    memset(&f, 0, sizeof(f));
    f.ext = 1;
    f.id = 0x10667UL;
    f.len = 2;
    f.d[0] = 0xFFu;
    f.d[1] = 0x00u;
    CHECK(ce_blt_can_is_connect(&f));                 /* MatchesExtendedConnect */
    f.ext = 0;
    f.id = 0x10667UL & 0x7FFUL;
    CHECK(!ce_blt_can_is_connect(&f));                /* RejectsStandardFrame */
    f.ext = 1;
    f.id = 0x10667UL;
    f.len = 1;
    CHECK(!ce_blt_can_is_connect(&f));                /* RejectsWrongLength */
    f.len = 8;
    CHECK(!ce_blt_can_is_connect(&f));
    f.len = 2;
    f.d[0] = 0xFEu;
    CHECK(!ce_blt_can_is_connect(&f));                /* RejectsWrongPayload */
    f.d[0] = 0xFFu;
    f.d[1] = 0x01u;
    CHECK(!ce_blt_can_is_connect(&f));
    f.d[1] = 0x00u;
    f.id++;
    CHECK(!ce_blt_can_is_connect(&f));                /* RejectsWrongId */
    f.id = 0x107E1UL;                                 /* our own answers are not a request */
    CHECK(!ce_blt_can_is_connect(&f));
}

/* ids and bytes on the wire for the CAN transport */
static void test_can_transport(void)
{
    ce_can_frame f, r;
    static const unsigned char exp_connect[8] = { 0xFF, 0x10, 0x00, 0x08, 0x08, 0x00, 0x01, 0x01 };

    blt_setup(4u, 0);
    memset(&f, 0, sizeof(f));
    f.id = 0x10667UL;
    f.ext = 1;
    f.len = 2;
    f.d[0] = 0xFFu;
    CHECK(ce_blt_can_rx(&B, &f, &r));
    EQ(r.id, 0x107E1);
    EQ(r.ext, 1);
    EQ(r.len, 8);
    CHECK(memcmp(r.d, exp_connect, 8) == 0);
    t_mix(r.d, 8);
    /* other ids, standard frames and the answer id itself are ignored */
    f.ext = 0;
    CHECK(!ce_blt_can_rx(&B, &f, &r));
    f.ext = 1;
    f.id = 0x107E1UL;
    CHECK(!ce_blt_can_rx(&B, &f, &r));
    f.id = 0x10667UL;
    f.len = 0;
    CHECK(!ce_blt_can_rx(&B, &f, &r));
    /* GET_STATUS: a 6-byte answer in an 8-byte frame, zero padded */
    f.len = 1;
    f.d[0] = 0xFDu;
    CHECK(ce_blt_can_rx(&B, &f, &r));
    EQ(r.len, 6);
    CHECK(memcmp(r.d, "\xFF\x00\x00\x00\x00\x00\x00\x00", 8) == 0);
}

/* the serial framing of OpenBLT's RS232 interface over the USB port */
static void test_serial(void)
{
    ce_blt_ser s;
    unsigned char out[CE_BLT_PKT_MAX + 1];
    unsigned n, i;
    static const unsigned char pkt[2] = { 0xFFu, 0x00u };

    ce_blt_ser_init(&s);
    /* [len][data]: delivered byte by byte */
    EQ(ce_blt_ser_byte(&s, 2, 10, 240), 0);
    EQ(ce_blt_ser_byte(&s, 0xFF, 11, 240), 0);
    EQ(ce_blt_ser_byte(&s, 0x00, 12, 240), 2);
    CHECK(memcmp(s.pkt, pkt, 2) == 0);
    /* a length of 0 or above the maximum is not a packet start */
    EQ(ce_blt_ser_byte(&s, 0, 20, 240), 0);
    EQ(ce_blt_ser_byte(&s, 241, 21, 240), 0);
    EQ(s.ignored, 2);
    EQ(ce_blt_ser_byte(&s, 1, 22, 240), 0);
    EQ(ce_blt_ser_byte(&s, 0x3F, 23, 240), 1);
    /* a packet that stalls for more than 100 ms is dropped; the late byte starts over */
    EQ(ce_blt_ser_byte(&s, 4, 100, 240), 0);
    EQ(ce_blt_ser_byte(&s, 1, 101, 240), 0);
    EQ(ce_blt_ser_byte(&s, 2, 250, 240), 0);          /* 150 ms later: a length byte now */
    EQ(ce_blt_ser_byte(&s, 7, 251, 240), 0);
    EQ(ce_blt_ser_byte(&s, 8, 252, 240), 2);
    /* exactly 100 ms is still in time */
    EQ(ce_blt_ser_byte(&s, 2, 1000, 240), 0);
    EQ(ce_blt_ser_byte(&s, 9, 1100, 240), 0);
    EQ(ce_blt_ser_byte(&s, 9, 1100, 240), 2);
    /* 240 bytes */
    EQ(ce_blt_ser_byte(&s, 240, 2000, 240), 0);
    for (i = 0; i < 239u; i++)
        EQ(ce_blt_ser_byte(&s, (unsigned char)i, 2001, 240), 0);
    EQ(ce_blt_ser_byte(&s, 0xEE, 2002, 240), 240);
    EQ(s.pkt[0], 0);
    EQ(s.pkt[238], 238);
    EQ(s.pkt[239], 0xEE);
    n = ce_blt_ser_frame(out, pkt, 2);
    EQ(n, 3);
    CHECK(memcmp(out, "\x02\xFF\x00", 3) == 0);
    t_mix(out, 3);
}

/* the boot decision (bootloader_main.cpp's loop, BOOT_BACKDOOR_ENTRY_TIMEOUT_MS) */
static void test_boot(void)
{
    ce_blt_boot s;
    ce_blt_cfg c;

    ce_blt_cfg_defaults(&c);
    memset(&s, 0, sizeof(s));
    EQ(ce_blt_boot_poll(&s, &c, 0, 0), CE_BLT_WAIT);
    EQ(ce_blt_boot_poll(&s, &c, 0, 199), CE_BLT_WAIT);
    EQ(ce_blt_boot_poll(&s, &c, 0, 200), CE_BLT_START);
    EQ(s.waited, 1);
    /* a host that connected in time keeps the bootloader, even after it disconnects */
    memset(&s, 0, sizeof(s));
    EQ(ce_blt_boot_poll(&s, &c, 1, 100), CE_BLT_WAIT);
    EQ(ce_blt_boot_poll(&s, &c, 0, 5000), CE_BLT_WAIT);
    /* a request (or a reset loop) stays whatever the time */
    memset(&s, 0, sizeof(s));
    s.stay = 1;
    EQ(ce_blt_boot_poll(&s, &c, 0, 100000UL), CE_BLT_WAIT);
    /* a board that sets no timeout starts at once */
    memset(&s, 0, sizeof(s));
    c.timeout_ms = 0;
    EQ(ce_blt_boot_poll(&s, &c, 0, 0), CE_BLT_START);
}

/* shared parameters and the reset counters */
static void test_shared(void)
{
    unsigned char sp[CE_BLT_SP_SIZE];
    unsigned char v;
    int wd, i, loop;

    memset(sp, 0xA5, sizeof(sp));                    /* RAM after a power on: garbage */
    CHECK(!ce_blt_sp_valid(sp));
    EQ(ce_blt_sp_read(sp, 0, &v), 0);
    EQ(ce_blt_sp_write(sp, 0, 1), 0);
    ce_blt_sp_init(sp);
    CHECK(ce_blt_sp_valid(sp));
    EQ(sp[0], 0xBE); EQ(sp[1], 0xBA); EQ(sp[2], 0xFE); EQ(sp[3], 0xCA);   /* 0xCAFEBABE */
    for (i = 4; i < 14; i++)
        EQ(sp[i], 0);
    /* the checksum is the two's complement of the byte sum: 0xBE+0xBA+0xFE+0xCA = 0x340 */
    EQ(sp[14] + (sp[15] << 8), 0x10000 - 0x340);
    EQ(ce_blt_sp_read(sp, 0, &v), 1);
    EQ(v, 0);
    EQ(ce_blt_sp_read(sp, 10, &v), 0);               /* only 10 data bytes */
    EQ(ce_blt_sp_read(sp, 0, 0), 0);
    EQ(ce_blt_sp_write(sp, 10, 1), 0);
    EQ(ce_blt_sp_write(sp, 2, 0x7F), 1);
    EQ(sp[14] + (sp[15] << 8), 0x10000 - 0x340 - 0x7F);
    t_mix(sp, sizeof(sp));
    /* init keeps a valid area (a running program set it up) */
    ce_blt_sp_init(sp);
    EQ(ce_blt_sp_read(sp, 2, &v), 1);
    EQ(v, 0x7F);
    /* a flipped bit invalidates it, and init clears it */
    sp[7] = (unsigned char)(sp[7] ^ 4u);
    CHECK(!ce_blt_sp_valid(sp));
    ce_blt_sp_init(sp);
    EQ(ce_blt_sp_read(sp, 2, &v), 1);
    EQ(v, 0);

    /* the application asks, the bootloader sees it once */
    EQ(ce_blt_boot_requested(sp), 0);
    ce_blt_request_boot(sp);
    EQ(sp[4], 1);
    EQ(ce_blt_boot_requested(sp), 1);
    EQ(ce_blt_boot_requested(sp), 0);
    memset(sp, 0, sizeof(sp));                       /* even from a cold, blank area */
    ce_blt_request_boot(sp);
    EQ(ce_blt_boot_requested(sp), 1);

    /* reset loops: more than 10 watchdog resets or 15 software resets in a row */
    ce_blt_sp_init(sp);
    for (i = 1; i <= 10; i++) {
        loop = ce_blt_reset_loop(sp, CE_BLT_RST_WDG, &wd);
        EQ(loop, 0);
        EQ(wd, 1);
    }
    EQ(ce_blt_reset_loop(sp, CE_BLT_RST_WDG, &wd), 1);   /* the 11th */
    ce_blt_reset_counters(sp);                           /* the application ran 3 s */
    EQ(ce_blt_reset_loop(sp, CE_BLT_RST_SOFT, &wd), 0);
    EQ(wd, 0);
    for (i = 2; i <= 15; i++)
        EQ(ce_blt_reset_loop(sp, CE_BLT_RST_SOFT, 0), 0);
    EQ(ce_blt_reset_loop(sp, CE_BLT_RST_SOFT, 0), 1);    /* the 16th */
    EQ(ce_blt_reset_loop(sp, CE_BLT_RST_OTHER, 0), 0);   /* a power on starts over */
    EQ(ce_blt_sp_read(sp, 1, &v), 1);
    EQ(v, 0);
    EQ(ce_blt_sp_read(sp, 2, &v), 1);
    EQ(v, 0);
    for (i = 0; i < 300; i++)                            /* the counters stop at 255 */
        (void)ce_blt_reset_loop(sp, CE_BLT_RST_WDG, 0);
    EQ(ce_blt_sp_read(sp, 1, &v), 1);
    EQ(v, 255);
}

/* ================================================================ TunerStudio queries */

static size_t ts_frame(unsigned char *buf, const unsigned char *cmd, size_t n)
{
    ce_wr16be(buf, (p_u32)n);
    memcpy(buf + 2, cmd, n);
    p_store_u32be(buf + 2 + n, ce_crc32(0, cmd, n));
    return n + 6;
}

static int ts_blt_openblt(void *ctx)
{
    (void)ctx;
    return CE_TS_BOOTLOADER_OPENBLT;
}

static void ts_och_nop(void *ctx, unsigned char *buf, size_t off, size_t n)
{
    (void)ctx; (void)off;
    memset(buf, 0, n);
}

static void test_ts_query(void)
{
    static ce_ts s;
    ce_ts_hooks h;
    unsigned char buf[32], cmd[1];
    size_t n;

    memset(&h, 0, sizeof(h));
    h.signature = "x";
    h.och = ts_och_nop;
    ce_ts_init(&s, &h);
    cmd[0] = 'L';
    n = ts_frame(buf, cmd, 1);
    EQ(ce_ts_rx(&s, buf, n, 1), n);
    EQ(s.txn, 8);                                    /* [00 03][status 00][00 = none][crc] */
    EQ(s.tx[2], CE_TS_OK);
    EQ(s.tx[3], CE_TS_BOOTLOADER_NONE);
    s.txn = 0;
    h.bootloader = ts_blt_openblt;
    ce_ts_init(&s, &h);
    n = ts_frame(buf, cmd, 1);
    EQ(ce_ts_rx(&s, buf, n, 1), n);
    EQ(s.txn, 8);
    EQ(s.tx[2], CE_TS_OK);
    EQ(s.tx[3], CE_TS_BOOTLOADER_OPENBLT);
    CHECK(p_load_u32be(s.tx + 4) == ce_crc32(0, s.tx + 2, 2));
    t_mix(s.tx, s.txn);
}

/* ================================================================ ISO-TP, TunerStudio over CAN */

typedef struct tpf {
    ce_can_frame f[100];
    int n;
} tpf;

/* run the sender: poll for frames, answering a first frame (or each block) with `fc`
   (3 bytes, or NULL for no answer), collecting the data frames in order */
static void tp_run(ce_tscan *s, tpf *out, const unsigned char *fc, p_u32 *ms, int max_ms)
{
    ce_can_frame f, a;
    int i;

    for (i = 0; i < max_ms; i++) {
        while (ce_tscan_poll(s, *ms, &f)) {
            if (f.id == CE_TSCAN_ANNOUNCE)
                continue;
            if (out->n < 100)
                out->f[out->n++] = f;
            if (fc && (f.d[0] >> 4) == 1) {          /* a first frame: the host answers */
                memset(&a, 0, sizeof(a));
                a.id = s->cfg.rx_id;
                a.ext = 0;
                a.len = 3;
                a.d[0] = fc[0]; a.d[1] = fc[1]; a.d[2] = fc[2];
                ce_tscan_rx(s, &a, *ms);
            }
        }
        (*ms)++;
    }
}

static int tp_is(const ce_can_frame *f, const unsigned char *want)
{
    return f->len == 8 && memcmp(f->d, want, 8) == 0;
}

/* a message of `n` bytes sent and looped back into the receive side: the bytes must
   come out as they went in (rusEFI TestCanStreamerState::test) */
static void tp_loopback(const unsigned char *data, size_t n, int pad, int expect_frames)
{
    static ce_tscan s;
    ce_tscan_cfg c;
    tpf t;
    unsigned char back[CE_TSCAN_RXQ];
    size_t got = 0, k;
    p_u32 ms = 1000;
    int i;

    ce_tscan_cfg_defaults(&c);
    c.rx_id = c.tx_id = 10;                          /* rusEFI's test uses (10, 10) */
    c.pad = (unsigned char)pad;
    ce_tscan_init(&s, &c);
    EQ(ce_tscan_write(&s, data, n), 1);
    memset(&t, 0, sizeof(t));
    for (i = 0; i < 30; i++) {
        ce_can_frame f;

        while (ce_tscan_poll(&s, ms, &f)) {
            if (f.id == CE_TSCAN_ANNOUNCE)
                continue;
            if (t.n < 100)
                t.f[t.n++] = f;
            ce_tscan_rx(&s, &f, ms);               /* the loop: our frames come back */
        }
        ms++;
    }
    /* the first frames of each message are answered by the receive side of the same
       object (a flow control frame addressed to ourselves) */
    {
        int data_frames = 0;

        for (i = 0; i < t.n; i++)
            if ((t.f[i].d[0] >> 4) != 3)
                data_frames++;
        EQ(data_frames, expect_frames);
    }
    while ((k = ce_tscan_read(&s, back + got, sizeof(back) - got)) > 0)
        got += k;
    EQ(got, n);
    CHECK(memcmp(back, data, n) == 0);
    EQ(s.rq_n, 0);
    EQ(ce_tscan_busy(&s), 0);
    for (i = 0; i < t.n; i++)
        t_mix(t.f[i].d, 8);
}

/* the data frames of the tests below, without the flow control ones */
static void tp_data_frames(ce_tscan *s, const unsigned char *data, size_t n, int pad,
                           ce_can_frame *out, int *count)
{
    ce_tscan_cfg c;
    tpf t;
    p_u32 ms = 1000;
    unsigned char fc[3];
    int i, k = 0;

    ce_tscan_cfg_defaults(&c);
    c.pad = (unsigned char)pad;
    ce_tscan_init(s, &c);
    EQ(ce_tscan_write(s, data, n), 1);
    memset(&t, 0, sizeof(t));
    fc[0] = 0x30; fc[1] = 0; fc[2] = 0;
    tp_run(s, &t, fc, &ms, 40);
    for (i = 0; i < t.n; i++)
        out[k++] = t.f[i];
    *count = k;
}

static void test_tscan_frames(void)
{
    static ce_tscan s;
    ce_can_frame fr[100];
    int n;
    static const unsigned char one[8] = { 0x01, '1', 0, 0, 0, 0, 0, 0 };
    static const unsigned char seven[8] = { 0x07, '0', '1', '2', '3', '4', '5', '6' };
    static const unsigned char two1[8] = { 0x10, 0x08, '0', '1', '2', '3', '4', '5' };
    static const unsigned char two2[8] = { 0x21, '6', '7', 0, 0, 0, 0, 0 };
    static const unsigned char l11a[8] = { 0x10, 0x0B, '0', '1', '2', '3', '4', '5' };
    static const unsigned char l11b[8] = { 0x21, '6', '7', '8', '9', 'A', 0, 0 };
    static const unsigned char l14a[8] = { 0x10, 0x0E, '0', '1', '2', '3', '4', '5' };
    static const unsigned char l14b[8] = { 0x21, '6', 'A', 'B', 'C', 'D', 'E', 'F' };
    static const unsigned char l14c[8] = { 0x22, 'G', 0, 0, 0, 0, 0, 0 };
    static const unsigned char l26a[8] = { 0x10, 0x1A, 'a', 'b', 'c', 'd', 'e', 'f' };
    static const unsigned char l26b[8] = { 0x21, 'g', 'h', 'i', 'j', 'k', 'l', 'm' };
    static const unsigned char l26c[8] = { 0x22, 'n', 'o', 'p', 'q', 'r', 's', 't' };
    static const unsigned char l26d[8] = { 0x23, 'u', 'v', 'w', 'x', 'y', 'z', 0x0A };
    unsigned char big[71];
    unsigned i;

    /* rusEFI testCanSerial.test1Frame (padding 0): "1" is one single frame */
    tp_data_frames(&s, (const unsigned char *)"1", 1, 0, fr, &n);
    EQ(n, 1);
    CHECK(tp_is(&fr[0], one));
    EQ(fr[0].id, 0x720);
    EQ(fr[0].ext, 0);
    /* "0123456": one 8-byte frame, padding 0x0A irrelevant (full) */
    tp_data_frames(&s, (const unsigned char *)"0123456", 7, 0x0A, fr, &n);
    EQ(n, 1);
    CHECK(tp_is(&fr[0], seven));
    /* test2Frames: 8 bytes -> first frame (6) + one consecutive frame (2) */
    tp_data_frames(&s, (const unsigned char *)"01234567", 8, 0, fr, &n);
    EQ(n, 2);
    CHECK(tp_is(&fr[0], two1));
    CHECK(tp_is(&fr[1], two2));
    tp_data_frames(&s, (const unsigned char *)"0123456789A", 11, 0, fr, &n);
    EQ(n, 2);
    CHECK(tp_is(&fr[0], l11a));
    CHECK(tp_is(&fr[1], l11b));
    /* 14 bytes: written as "0123456" + "ABCDEFG" in rusEFI, one stream here */
    tp_data_frames(&s, (const unsigned char *)"0123456ABCDEFG", 14, 0, fr, &n);
    EQ(n, 3);
    CHECK(tp_is(&fr[0], l14a));
    CHECK(tp_is(&fr[1], l14b));
    CHECK(tp_is(&fr[2], l14c));
    /* testLongMessage: padding 0x0A */
    tp_data_frames(&s, (const unsigned char *)"abcdefghijklmnopqrstuvwxyz", 26, 0x0A, fr, &n);
    EQ(n, 4);
    CHECK(tp_is(&fr[0], l26a));
    CHECK(tp_is(&fr[1], l26b));
    CHECK(tp_is(&fr[2], l26c));
    CHECK(tp_is(&fr[3], l26d));

    /* test64_7Message: 71 bytes, byte 0 = 1, byte 70 = 4: 0x10 0x47, 6 + 10 * 7 bytes */
    memset(big, 0, sizeof(big));
    big[0] = 1;
    big[70] = 4;
    tp_data_frames(&s, big, 71, 0x0A, fr, &n);
    EQ(n, 11);
    EQ(fr[0].d[0], 0x10);
    EQ(fr[0].d[1], 0x47);
    EQ(fr[0].d[2], 0x01);
    for (i = 1; i < 10u; i++)
        EQ(fr[i].d[0], 0x20 + i);
    EQ(fr[10].d[0], 0x2A);
    EQ(fr[10].d[1], 0x00);
    EQ(fr[10].d[2], 0x04);
    for (i = 3; i < 8u; i++)
        EQ(fr[10].d[i], 0x0A);
    t_mix(fr[10].d, 8);

    /* the same bytes through loopback (the receive path puts them together) */
    tp_loopback((const unsigned char *)"1", 1, 0, 1);
    tp_loopback((const unsigned char *)"0123456", 7, 0x0A, 1);
    tp_loopback((const unsigned char *)"0123456789A", 11, 0, 2);
    tp_loopback((const unsigned char *)"abcdefghijklmnopqrstuvwxyz", 26, 0x0A, 4);
    tp_loopback(big, 71, 0x0A, 11);
    /* 300 bytes: cut into messages of 76, 76, 76, 72: first frames carry 0x4C, 0x48 */
    {
        unsigned char lng[300];

        for (i = 0; i < sizeof(lng); i++)
            lng[i] = (unsigned char)(i * 7u + 1u);
        tp_data_frames(&s, lng, sizeof(lng), 0x0A, fr, &n);
        EQ(fr[0].d[0], 0x10);
        EQ(fr[0].d[1], 0x4C);
        tp_loopback(lng, sizeof(lng), 0x0A, 44);
    }
}

static void fc_frame(ce_can_frame *a, unsigned st, unsigned bs, unsigned stmin, int len)
{
    memset(a, 0, sizeof(*a));
    a->id = CE_TSCAN_RX_ID;
    a->len = len;
    a->d[0] = (unsigned char)(0x30u | st);
    a->d[1] = (unsigned char)bs;
    a->d[2] = (unsigned char)stmin;
}

static void test_tscan_flow(void)
{
    static ce_tscan s;
    ce_tscan_cfg c;
    ce_can_frame f, a;
    unsigned char payload[10], p125[76];
    unsigned char in[16];
    unsigned i;
    p_u32 ms = 5000;
    int cf;

    for (i = 0; i < sizeof(payload); i++)
        payload[i] = (unsigned char)(i + 1u);
    ce_tscan_cfg_defaults(&c);

    /* rusEFI IsoTpFlowControl.AcknowledgementDuringFirstTransmitIsNotMissed: 10 bytes ->
       0x10 0x0a 1..6, then 0x21 7 8 9 10 0a 0a 0a 0a after the flow control */
    ce_tscan_init(&s, &c);
    EQ(ce_tscan_write(&s, payload, 10), 1);
    EQ(ce_tscan_write(&s, payload, 10), 0);          /* busy */
    CHECK(ce_tscan_poll(&s, ms, &f));
    CHECK(memcmp(f.d, "\x10\x0a\x01\x02\x03\x04\x05\x06", 8) == 0);
    EQ(f.id, 0x720);
    EQ(f.len, 8);
    CHECK(!ce_tscan_poll(&s, ms + 1u, &f) || f.id == CE_TSCAN_ANNOUNCE);   /* nothing but the announcement */
    fc_frame(&a, 0, 0, 0, 3);
    ce_tscan_rx(&s, &a, ms + 2u);
    CHECK(ce_tscan_poll(&s, ms + 2u, &f));
    CHECK(memcmp(f.d, "\x21\x07\x08\x09\x0a\x0a\x0a\x0a", 8) == 0);
    EQ(ce_tscan_busy(&s), 0);
    CHECK(!ce_tscan_poll(&s, ms + 3u, &f) || f.id == CE_TSCAN_ANNOUNCE);

    /* StaleAcknowledgementDoesNotAuthorizeNextResponse: a flow control before the first
       frame is ignored; with no answer the sender gives up (MissingAcknowledgementStops...) */
    ce_tscan_init(&s, &c);
    fc_frame(&a, 0, 0, 0, 8);
    ce_tscan_rx(&s, &a, ms);
    EQ(ce_tscan_write(&s, payload, 10), 1);
    CHECK(ce_tscan_poll(&s, ms, &f));
    EQ(f.d[0], 0x10);
    EQ(ce_tscan_poll(&s, ms + 999u, &f) && f.id != CE_TSCAN_ANNOUNCE, 0);
    EQ(ce_tscan_busy(&s), 1);
    (void)ce_tscan_poll(&s, ms + 1000u, &f);              /* the timeout */
    EQ(ce_tscan_busy(&s), 0);
    EQ(s.tx_aborts, 1);
    EQ(s.tx_frames, 1);

    /* ReceiverAbortStopsAfterFirstFrame */
    ce_tscan_init(&s, &c);
    EQ(ce_tscan_write(&s, payload, 10), 1);
    CHECK(ce_tscan_poll(&s, ms, &f));
    fc_frame(&a, 2, 0, 0, 8);
    ce_tscan_rx(&s, &a, ms);
    EQ(ce_tscan_busy(&s), 0);
    EQ(s.tx_frames, 1);

    /* ReceiverWaitThenContinueCompletesResponse; a truncated flow control is not one
       (ListenerRejectsTruncatedAcknowledgements) */
    ce_tscan_init(&s, &c);
    EQ(ce_tscan_write(&s, payload, 10), 1);
    CHECK(ce_tscan_poll(&s, ms, &f));
    for (i = 0; i < 3u; i++) {
        fc_frame(&a, 0, 0, 0, (int)i);
        ce_tscan_rx(&s, &a, ms);
        CHECK(!ce_tscan_poll(&s, ms, &f) || f.id == CE_TSCAN_ANNOUNCE);
    }
    fc_frame(&a, 1, 0, 0, 8);
    ce_tscan_rx(&s, &a, ms + 10u);
    fc_frame(&a, 0, 0, 0, 3);                              /* unpadded but complete */
    ce_tscan_rx(&s, &a, ms + 11u);
    CHECK(ce_tscan_poll(&s, ms + 11u, &f));
    EQ(f.d[0], 0x21);
    /* too many waits end it */
    ce_tscan_init(&s, &c);
    EQ(ce_tscan_write(&s, payload, 10), 1);
    CHECK(ce_tscan_poll(&s, ms, &f));
    fc_frame(&a, 1, 0, 0, 8);
    ce_tscan_rx(&s, &a, ms);
    ce_tscan_rx(&s, &a, ms);
    ce_tscan_rx(&s, &a, ms);            /* 3 WAITs: sendDataTimeout keeps going */
    EQ(ce_tscan_busy(&s), 1);
    ce_tscan_rx(&s, &a, ms);            /* the 4th ends it */
    EQ(ce_tscan_busy(&s), 0);

    /* blocks and the separation time: 76 bytes = first frame (6) + 10 consecutive frames;
       block size 4 with 2 ms between frames asks for 3 flow controls */
    for (i = 0; i < sizeof(p125); i++)
        p125[i] = (unsigned char)i;
    ce_tscan_init(&s, &c);
    EQ(ce_tscan_write(&s, p125, sizeof(p125)), 1);
    CHECK(ce_tscan_poll(&s, ms, &f));
    EQ(f.d[0], 0x10);
    EQ(f.d[1], 76);
    cf = 0;
    for (i = 0; i < 100u; i++) {
        p_u32 t = ms + 1u + i;

        if (s.tx_state == CE_TSCAN_TX_WAIT_FC) {
            fc_frame(&a, 0, 4, 2, 8);
            ce_tscan_rx(&s, &a, t);
        }
        while (ce_tscan_poll(&s, t, &f)) {
            if (f.id == CE_TSCAN_ANNOUNCE)
                continue;
            EQ(f.d[0], 0x20 + ((cf + 1) & 15));
            cf++;
            t_mix(f.d, 8);
        }
    }
    EQ(cf, 10);
    EQ(ce_tscan_busy(&s), 0);
    /* with 2 ms separation the 4 frames of a block are 2 ms apart */
    ce_tscan_init(&s, &c);
    EQ(ce_tscan_write(&s, p125, sizeof(p125)), 1);
    CHECK(ce_tscan_poll(&s, ms, &f));
    fc_frame(&a, 0, 0, 2, 8);
    ce_tscan_rx(&s, &a, ms);
    CHECK(ce_tscan_poll(&s, ms, &f));
    CHECK(!ce_tscan_poll(&s, ms + 1u, &f) || f.id == CE_TSCAN_ANNOUNCE);
    CHECK(ce_tscan_poll(&s, ms + 2u, &f));
    EQ(f.d[0], 0x22);

    /* MissingConsecutiveFrameRecovery: a first frame of 20 bytes, then frame 2 instead
       of 1: the 6 bytes are dropped; a single frame after it comes through whole */
    ce_tscan_init(&s, &c);
    memset(&a, 0, sizeof(a));
    a.id = CE_TSCAN_RX_ID;
    a.len = 8;
    a.d[0] = 0x10; a.d[1] = 20;
    for (i = 2; i < 8u; i++)
        a.d[i] = (unsigned char)(i - 1u);
    ce_tscan_rx(&s, &a, ms);
    CHECK(ce_tscan_poll(&s, ms, &f));                      /* the flow control it owes */
    EQ(f.d[0], 0x30);
    EQ(f.d[1], 0);
    EQ(f.d[2], 0);
    EQ(f.len, 8);
    EQ(f.id, 0x720);
    EQ(ce_tscan_read(&s, in, sizeof(in)), 0);              /* the message is not complete */
    EQ(s.rq_n, 6);
    a.d[0] = 0x22;
    ce_tscan_rx(&s, &a, ms);
    EQ(s.rq_n, 0);
    EQ(s.waiting_bytes, 0);
    EQ(s.waiting_idx, 0);
    memset(&a, 0, sizeof(a));
    a.id = CE_TSCAN_RX_ID;
    a.len = 3;
    a.d[0] = 0x02; a.d[1] = 0x55; a.d[2] = 0x66;
    ce_tscan_rx(&s, &a, ms);
    EQ(ce_tscan_read(&s, in, sizeof(in)), 2);
    EQ(in[0], 0x55);
    EQ(in[1], 0x66);

    /* a response going out while a command is being received do not disturb each other
       (WaitPreservesPartiallyReceivedCommandAndCompletesResponse) */
    ce_tscan_init(&s, &c);
    memset(&a, 0, sizeof(a));
    a.id = CE_TSCAN_RX_ID;
    a.len = 8;
    a.d[0] = 0x10; a.d[1] = 10;
    for (i = 2; i < 8u; i++)
        a.d[i] = (unsigned char)(i - 1u);
    ce_tscan_rx(&s, &a, ms);
    EQ(s.waiting_bytes, 4);
    EQ(s.waiting_idx, 1);
    CHECK(ce_tscan_poll(&s, ms, &f));                      /* our flow control for it */
    EQ(f.d[0], 0x30);
    EQ(ce_tscan_write(&s, payload, 10), 1);
    CHECK(ce_tscan_poll(&s, ms, &f));
    EQ(f.d[0], 0x10);
    fc_frame(&a, 0, 0, 0, 8);
    ce_tscan_rx(&s, &a, ms);
    CHECK(ce_tscan_poll(&s, ms, &f));
    EQ(f.d[0], 0x21);
    EQ(s.waiting_bytes, 4);
    memset(&a, 0, sizeof(a));
    a.id = CE_TSCAN_RX_ID;
    a.len = 5;
    a.d[0] = 0x21; a.d[1] = 7; a.d[2] = 8; a.d[3] = 9; a.d[4] = 10;
    ce_tscan_rx(&s, &a, ms);
    EQ(ce_tscan_read(&s, in, sizeof(in)), 10);
    for (i = 0; i < 10u; i++)
        EQ(in[i], i + 1);

    /* singleFrameLengthIsBoundedByDlc / ...PayloadSize: a length of 15 in a full frame or
       in one that claims more than 8 bytes gives the 7 that exist */
    ce_tscan_init(&s, &c);
    memset(&a, 0, sizeof(a));
    a.id = CE_TSCAN_RX_ID;
    a.len = 8;
    a.d[0] = 0x0F;
    ce_tscan_rx(&s, &a, ms);
    EQ(ce_tscan_read(&s, in, sizeof(in)), 7);
    a.len = 15;
    ce_tscan_rx(&s, &a, ms);
    EQ(ce_tscan_read(&s, in, sizeof(in)), 7);
    a.len = 4;                                             /* and by the DLC */
    ce_tscan_rx(&s, &a, ms);
    EQ(ce_tscan_read(&s, in, sizeof(in)), 3);
    /* other ids and a zero-length frame are not ours */
    a.id = 0x711;
    a.len = 8;
    ce_tscan_rx(&s, &a, ms);
    EQ(ce_tscan_read(&s, in, sizeof(in)), 0);
    a.id = CE_TSCAN_RX_ID;
    a.ext = 1;
    ce_tscan_rx(&s, &a, ms);
    EQ(ce_tscan_read(&s, in, sizeof(in)), 0);

    /* the announcement (ts_can_channel.cpp): ext 0x770017, tx id then rx id, every 250 ms;
       and the quiet time after traffic */
    ce_tscan_init(&s, &c);
    EQ(ce_tscan_quiet(&s, ms), 0);
    CHECK(ce_tscan_poll(&s, ms, &f));
    EQ(f.id, 0x770017);
    EQ(f.ext, 1);
    EQ(f.len, 8);
    CHECK(memcmp(f.d, "\x20\x07\x00\x00\x10\x07\x00\x00", 8) == 0);
    t_mix(f.d, 8);
    CHECK(!ce_tscan_poll(&s, ms + 249u, &f));
    CHECK(ce_tscan_poll(&s, ms + 250u, &f));
    EQ(f.id, 0x770017);
    memset(&a, 0, sizeof(a));
    a.id = CE_TSCAN_RX_ID;
    a.len = 2;
    a.d[0] = 0x01;
    ce_tscan_rx(&s, &a, ms);
    EQ(ce_tscan_quiet(&s, ms + 9999u), 1);
    EQ(ce_tscan_quiet(&s, ms + 10001u), 0);
    /* the latch is dropped once the pause ran out: 2^31 ms later it is not "ahead" again */
    ce_tscan_init(&s, &c);
    ce_tscan_rx(&s, &a, 0u);
    (void)ce_tscan_poll(&s, 20000u, &f);
    EQ(ce_tscan_quiet(&s, 0x80000000UL + 20000u), 0);
}

/* a full TunerStudio exchange over CAN: the signature query, framed, sent as an ISO-TP
   single frame; the answer comes back framed ([len][status + signature][crc], 76-byte
   messages) */

static void test_ts_over_can(void)
{
    static ce_ts ts;
    static ce_tscan s;
    ce_ts_hooks h;
    ce_tscan_cfg c;
    ce_can_frame a, f;
    unsigned char cmd[1], fr[16], in[64], got[400];
    size_t n, k, total = 0;
    p_u32 ms = 100;
    int i, guard;

    memset(&h, 0, sizeof(h));
    h.signature = "cefi test signature";
    h.och = ts_och_nop;
    ce_ts_init(&ts, &h);
    ce_tscan_cfg_defaults(&c);
    ce_tscan_init(&s, &c);

    /* the host sends 'Q' framed: 00 01 51 crc32 = 0x0001 51 xx xx xx xx, 7 bytes: one single frame */
    cmd[0] = 'Q';
    n = ts_frame(fr, cmd, 1);
    EQ(n, 7);
    memset(&a, 0, sizeof(a));
    a.id = CE_TSCAN_RX_ID;
    a.len = 8;
    a.d[0] = 0x07;
    memcpy(a.d + 1, fr, 7);
    ce_tscan_rx(&s, &a, ms);
    k = ce_tscan_read(&s, in, sizeof(in));
    EQ(k, 7);
    EQ(ce_ts_rx(&ts, in, k, ms), 7);
    EQ(ts.txn, 2 + 1 + 19 + 4);
    EQ(ce_tscan_write(&s, ts.tx, ts.txn), 1);
    ts.txn = 0;
    guard = 0;
    while (guard++ < 50) {
        while (ce_tscan_poll(&s, ms, &f)) {
            if (f.id == CE_TSCAN_ANNOUNCE)
                continue;
            for (i = 0; i < 8; i++)
                if (total < sizeof(got))
                    got[total++] = f.d[i];
            if ((f.d[0] >> 4) == 1) {
                memset(&a, 0, sizeof(a));
                a.id = CE_TSCAN_RX_ID;
                a.len = 3;
                a.d[0] = 0x30;
                ce_tscan_rx(&s, &a, ms);
            }
        }
        ms++;
    }
    /* 26 bytes: first frame 0x10 0x1A, 6 + 7 + 7 + 6 bytes, padding 0x0A at the end */
    EQ(total, 32);
    EQ(got[0], 0x10);
    EQ(got[1], 26);
    EQ(got[8], 0x21);
    EQ(got[16], 0x22);
    EQ(got[24], 0x23);
    EQ(got[2], 0x00);                                      /* length 20: status + 19 */
    EQ(got[3], 20);
    EQ(got[4], 0x00);                                      /* status OK */
    CHECK(memcmp(got + 5, "cefi te", 3) == 0);
    t_mix(got, total);
}

/* A TunerStudio host on the CAN bus, for ce_tscan_serve: it sends a framed command in a single
   frame, answers the ECU's first frames with flow control (or never, fc 0) and puts the messages
   back together. */
typedef struct tshost {
    int fc;                     /* answer a first frame: continue, no block limit, stmin ms apart */
    unsigned stmin;
    unsigned char got[1200];
    size_t n;
    int left;                   /* bytes of the message still to come */
    int first, cons;
} tshost;

static void tsh_send(ce_tscan *c, int cmd, p_u32 ms)
{
    ce_can_frame a;
    unsigned char b[1], fr[16];
    size_t n;

    b[0] = (unsigned char)cmd;
    n = ts_frame(fr, b, 1);
    memset(&a, 0, sizeof(a));
    a.id = CE_TSCAN_RX_ID;
    a.len = 8;
    a.d[0] = (unsigned char)n;
    memcpy(a.d + 1, fr, n);
    ce_tscan_rx(c, &a, ms);
}

/* one main-loop pass of the firmware (can_service) and what the host does with the frames */
static void tsh_pass(ce_tscan *c, ce_ts *ts, tshost *h, p_u32 ms)
{
    ce_can_frame f, a;
    int k;

    ce_tscan_serve(c, ts, ms);
    while (ce_tscan_poll(c, ms, &f)) {
        if (f.id == CE_TSCAN_ANNOUNCE)
            continue;
        if ((f.d[0] >> 4) == 1) {
            h->first++;
            h->left = (((f.d[0] & 0xF) << 8) | f.d[1]) - 6;
            k = 6;
            if (h->n + 6u <= sizeof(h->got))
                memcpy(h->got + h->n, f.d + 2, 6);
            h->n += 6;
            if (h->fc) {
                memset(&a, 0, sizeof(a));
                a.id = CE_TSCAN_RX_ID;
                a.len = 3;
                a.d[0] = 0x30;
                a.d[2] = (unsigned char)h->stmin;
                ce_tscan_rx(c, &a, ms);
            }
        } else if ((f.d[0] >> 4) == 2 && h->left > 0) {
            h->cons++;
            k = h->left < 7 ? h->left : 7;
            if (h->n + (size_t)k <= sizeof(h->got))
                memcpy(h->got + h->n, f.d + 1, (size_t)k);
            h->n += (size_t)k;
            h->left -= k;
        } else if ((f.d[0] >> 4) == 0) {
            k = f.d[0] & 0xF;
            memcpy(h->got + h->n, f.d + 1, (size_t)k);
            h->n += (size_t)k;
        }
    }
}

static void tsh_och(void *ctx, unsigned char *buf, size_t off, size_t n)
{
    size_t i;

    (void)ctx;
    for (i = 0; i < n; i++)
        buf[i] = (unsigned char)((off + i) * 7u + 3u);
}

/* The session as the firmware runs it (ce_tscan_serve). A host that asks for the output channels and
   stops after the first frame (no flow control): one abort after 1 s, the protocol drops the rest of
   the answer and the channel is free; when the host comes back its next request gets exactly its own
   answer, not the tail of the old one (2 first frames, 1 abort in all). A host that asks again while
   the sender still waits for flow control of a short answer gets the answer to its retry once the
   old one is aborted (it is not dropped with it). A slow host that asks for
   127 ms between frames (the most ISO-TP allows) gets all of a long answer: every frame restarts the
   protocol's 1 s stall limit, which would otherwise end the answer while a piece of about 40 frames
   waits behind the one on the bus. */
static void test_tscan_session(void)
{
    static ce_ts ts, ref;
    static ce_tscan c;
    static tshost h;
    ce_ts_hooks hk;
    ce_tscan_cfg cc;
    unsigned char fr[16], b[1];
    size_t n, i;
    p_u32 ms = 5000u, errs;

    memset(&hk, 0, sizeof(hk));
    hk.signature = "rusEFI cefi.can.session";
    hk.och = tsh_och;
    hk.och_size = 1024;
    ce_ts_init(&ts, &hk);
    ce_tscan_cfg_defaults(&cc);
    ce_tscan_init(&c, &cc);
    memset(&h, 0, sizeof(h));

    tsh_send(&c, 'A', ms);
    for (i = 0; i < 3000u; i++)
        tsh_pass(&c, &ts, &h, ms++);
    EQ(h.first, 1);
    EQ(h.cons, 0);
    EQ(c.tx_aborts, 1);
    EQ(ts.txn, 0);
    EQ(ce_ts_more(&ts), 0);
    EQ(ce_tscan_busy(&c), 0);

    h.fc = 1;
    h.n = 0;
    tsh_send(&c, 'S', ms);
    for (i = 0; i < 200u; i++)
        tsh_pass(&c, &ts, &h, ms++);
    EQ(h.first, 2);
    EQ(c.tx_aborts, 1);
    ce_ts_init(&ref, &hk);
    b[0] = 'S';
    n = ts_frame(fr, b, 1);
    EQ(ce_ts_rx(&ref, fr, n, 1), n);
    EQ(h.n, ref.txn);
    CHECK(h.n == ref.txn && memcmp(h.got, ref.tx, ref.txn) == 0);
    t_mix(h.got, h.n);

    /* a host that comes back during the flow-control wait: a short answer (one piece) with no
       flow control, the same request again 300 ms later with flow control. The first answer is
       aborted after 1 s; the retry's answer, already with the protocol, must not go with it. */
    ce_ts_init(&ts, &hk);
    ce_tscan_init(&c, &cc);
    memset(&h, 0, sizeof(h));
    tsh_send(&c, 'S', ms);
    for (i = 0; i < 300u; i++)
        tsh_pass(&c, &ts, &h, ms++);
    EQ(h.first, 1);
    EQ(c.tx_aborts, 0);
    EQ(ce_ts_more(&ts), 0);
    h.fc = 1;
    h.n = 0;
    tsh_send(&c, 'S', ms);
    for (i = 0; i < 1200u; i++)
        tsh_pass(&c, &ts, &h, ms++);
    EQ(h.first, 2);
    EQ(c.tx_aborts, 1);
    EQ(ts.txn, 0);
    EQ(ce_tscan_busy(&c), 0);
    EQ(h.n, ref.txn);
    CHECK(h.n == ref.txn && memcmp(h.got, ref.tx, ref.txn) == 0);
    t_mix(h.got, h.n);

    /* the slow host: 1024 bytes of channels, about 150 frames, 19 s */
    ce_ts_init(&ts, &hk);
    ce_tscan_init(&c, &cc);
    memset(&h, 0, sizeof(h));
    h.fc = 1;
    h.stmin = 127;
    errs = ts.st.err_other;
    tsh_send(&c, 'A', ms);
    for (i = 0; i < 30000u && (h.n < 1031u || h.left > 0); i++)
        tsh_pass(&c, &ts, &h, ms++);
    EQ(h.n, 2u + 1u + 1024u + 4u);
    EQ(c.tx_aborts, 0);
    EQ(ts.st.err_other, errs);
    CHECK(h.first >= 14);                                /* a message of at most 76 bytes, each piece cut on its own */
    CHECK(i > 15000u);                                   /* it did take that long */
    EQ(ce_rd16be(h.got), 1025);
    EQ(h.got[2], CE_TS_OK);
    for (i = 0; i < 1024u; i++)
        if (h.got[3 + i] != (unsigned char)(i * 7u + 3u))
            break;
    EQ(i, 1024);
    EQ(p_load_u32be(h.got + 3 + 1024), ce_crc32(0, h.got + 2, 1025));
    t_mix(h.got, h.n);
}

/* ================================================================ wideband update */

typedef struct wbsim {
    unsigned char flash[512];
    int erased, rebooted, entered;
    int silent_from;           /* stop answering from this frame number on (-1: never) */
    int nframes;
    int in_boot;
} wbsim;

static wbsim W;

/* the controller: acknowledges everything in order (or stops) */
static int wb_answer(const ce_can_frame *f, ce_can_frame *ack)
{
    W.nframes++;
    if (W.silent_from >= 0 && W.nframes > W.silent_from)
        return 0;
    if ((f->id & 0x0FFF0000UL) == 0x0EF00000UL) {
        W.entered++;
    } else if ((f->id & 0x0FFF0000UL) == 0x0EF10000UL) {
        if ((f->id & 0xFFFFu) == 0x5A5Au) {
            memset(W.flash, 0xFF, sizeof(W.flash));
            W.erased++;
        }
    } else if ((f->id & 0x0FFF0000UL) == 0x0EF20000UL) {
        p_u32 off = f->id & 0xFFFFu;

        if (off + 8u <= sizeof(W.flash))
            memcpy(W.flash + off, f->d, 8);
    } else if ((f->id & 0x0FFF0000UL) == 0x0EF30000UL) {
        W.rebooted++;
    }
    memset(ack, 0, sizeof(*ack));
    ack->id = 0x727573UL;
    ack->ext = 1;
    ack->len = 0;
    return 1;
}

static void test_wbc(void)
{
    static ce_wbc w;
    ce_wbc_cfg c;
    ce_can_frame f, a;
    unsigned char image[203];
    p_u32 ms = 0;
    unsigned i, frames = 0;
    int guard;

    for (i = 0; i < sizeof(image); i++)
        image[i] = (unsigned char)(i * 3u + 1u);
    ce_wbc_cfg_defaults(&c);
    EQ(c.ack_ms, 1000);
    EQ(c.reboot_ms, 200);

    /* an update of a controller with hardware index 2: the first enter has the index */
    memset(&W, 0, sizeof(W));
    W.silent_from = -1;
    ce_wbc_init(&w, &c);
    EQ(w.status, CE_WBC_IDLE);
    ce_wbc_start(&w, image, sizeof(image), 2, ms);
    EQ(w.status, CE_WBC_BUSY);
    guard = 0;
    while (w.status == CE_WBC_BUSY && guard++ < 5000) {
        while (ce_wbc_poll(&w, ms, &f)) {
            if (frames == 0) {                              /* the first frame */
                EQ(f.id, 0x0EF00000);
                EQ(f.ext, 1);
                EQ(f.len, 1);
                EQ(f.d[0], 2);
            } else if (frames == 1) {                       /* then the plain one, 200 ms on */
                EQ(f.id, 0x0EF00000);
                EQ(f.len, 0);
                EQ(ms, 200);
            } else if (frames == 2) {                       /* the erase, 200 ms later */
                EQ(f.id, 0x0EF15A5A);
                EQ(f.len, 0);
                EQ(ms, 400);
            }
            frames++;
            t_mix_u32(f.id);
            t_mix(f.d, 8);
            if (wb_answer(&f, &a))
                ce_wbc_rx(&w, &a, ms);
        }
        ms++;
    }
    EQ(w.status, CE_WBC_DONE);
    EQ(w.error, CE_WBC_E_NONE);
    /* 2 enters, erase, 26 data frames (203 / 8 rounded up), reboot */
    EQ(frames, 2 + 1 + 26 + 1);
    EQ(W.entered, 2);
    EQ(W.erased, 1);
    EQ(W.rebooted, 1);
    CHECK(memcmp(W.flash, image, sizeof(image)) == 0);
    for (i = (unsigned)sizeof(image); i < 208u; i++)
        EQ(W.flash[i], 0xFF);                              /* padded with erased flash */
    EQ(ce_wbc_percent(&w), 100);

    /* any controller: the first enter has no payload; no answer from the application:
       failed after the 1 s timeout */
    memset(&W, 0, sizeof(W));
    W.silent_from = 0;
    ce_wbc_init(&w, &c);
    ce_wbc_start(&w, image, sizeof(image), CE_WBC_ANY, 0);
    ms = 0;
    CHECK(ce_wbc_poll(&w, ms, &f));
    EQ(f.len, 0);
    CHECK(!ce_wbc_poll(&w, 999, &f));
    EQ(w.status, CE_WBC_BUSY);
    CHECK(!ce_wbc_poll(&w, 1000, &f));
    EQ(w.status, CE_WBC_FAILED);
    EQ(w.error, CE_WBC_E_ENTER1);
    CHECK(!ce_wbc_poll(&w, 5000, &f));

    /* each later step has its own error: the bootloader (2nd enter), erase, data, reboot */
    for (i = 2; i <= 5u; i++) {
        static const int want[4] = { CE_WBC_E_ENTER2, CE_WBC_E_ERASE, CE_WBC_E_DATA, CE_WBC_E_REBOOT };
        int silent = i == 2u ? 1 : (i == 3u ? 2 : (i == 4u ? 4 : 2 + 1 + 26));

        memset(&W, 0, sizeof(W));
        W.silent_from = silent;
        ce_wbc_init(&w, &c);
        ce_wbc_start(&w, image, sizeof(image), CE_WBC_ANY, 0);
        for (ms = 0, guard = 0; w.status == CE_WBC_BUSY && guard < 20000; ms++, guard++) {
            while (ce_wbc_poll(&w, ms, &f))
                if (wb_answer(&f, &a))
                    ce_wbc_rx(&w, &a, ms);
        }
        EQ(w.status, CE_WBC_FAILED);
        EQ(w.error, want[i - 2u]);
        if (i == 4u)
            CHECK(ce_wbc_percent(&w) >= 0 && ce_wbc_percent(&w) < 100);
    }

    /* no image, too large for the 16-bit offset, no reader */
    ce_wbc_init(&w, &c);
    ce_wbc_start(&w, 0, 100, CE_WBC_ANY, 0);
    EQ(w.status, CE_WBC_FAILED);
    EQ(w.error, CE_WBC_E_IMAGE);
    ce_wbc_start(&w, image, 0x10001UL, CE_WBC_ANY, 0);
    EQ(w.status, CE_WBC_FAILED);
    ce_wbc_start(&w, image, 0, CE_WBC_ANY, 0);
    EQ(w.status, CE_WBC_FAILED);
    ce_wbc_start_read(&w, 0, 0, 100, CE_WBC_ANY, 0);
    EQ(w.status, CE_WBC_FAILED);

    /* acknowledges nobody asked for, and frames that are not acknowledges, change nothing */
    ce_wbc_init(&w, &c);
    memset(&a, 0, sizeof(a));
    a.id = 0x727573UL;
    a.ext = 1;
    ce_wbc_rx(&w, &a, 0);
    a.len = 3;
    ce_wbc_rx(&w, &a, 0);
    a.len = 0;
    a.ext = 0;
    ce_wbc_rx(&w, &a, 0);
    EQ(w.acks, 1);
    EQ(w.status, CE_WBC_IDLE);
    /* a ping answer: version and date */
    a.ext = 1;
    a.len = 8;
    a.d[0] = 3; a.d[1] = 0xA1; a.d[2] = 25; a.d[3] = 12; a.d[4] = 8;
    ce_wbc_rx(&w, &a, 0);
    EQ(w.pong, 1);
    EQ(w.pong_hw, 3);
    EQ(w.pong_version, 0xA1);
    EQ(w.pong_year, 2025);
    EQ(w.pong_month, 12);
    EQ(w.pong_day, 8);
    ce_wbc_ping_frame(&f, 3);
    EQ(f.id, 0x0EF60000);
    EQ(f.ext, 1);
    EQ(f.len, 1);
    EQ(f.d[0], 3);
}

/* the SD card file path: the image comes from a callback in pieces */
static int wb_file_read(void *ctx, p_u32 off, unsigned char *dst)
{
    const unsigned char *file = (const unsigned char *)ctx;
    unsigned i, n = 0;

    /* the file is 21 bytes, behind a 6 K-style header the caller skipped */
    for (i = 0; i < 8u && off + i < 21u; i++) {
        dst[i] = file[off + i];
        n++;
    }
    return (int)n;
}

static void test_wbc_file(void)
{
    static ce_wbc w;
    ce_wbc_cfg c;
    ce_can_frame f, a;
    unsigned char file[21];
    p_u32 ms;
    unsigned i;
    int guard;

    for (i = 0; i < sizeof(file); i++)
        file[i] = (unsigned char)(0x40u + i);
    ce_wbc_cfg_defaults(&c);
    memset(&W, 0, sizeof(W));
    W.silent_from = -1;
    ce_wbc_init(&w, &c);
    ce_wbc_start_read(&w, wb_file_read, file, sizeof(file), 0, 0);
    for (ms = 0, guard = 0; w.status == CE_WBC_BUSY && guard < 5000; ms++, guard++)
        while (ce_wbc_poll(&w, ms, &f))
            if (wb_answer(&f, &a))
                ce_wbc_rx(&w, &a, ms);
    EQ(w.status, CE_WBC_DONE);
    CHECK(memcmp(W.flash, file, sizeof(file)) == 0);
    for (i = (unsigned)sizeof(file); i < 24u; i++)
        EQ(W.flash[i], 0xFF);
}

void test_blt(void)
{
    /* rusEFI's crc32: the bootloader's check uses it (firmware/libfirmware/util/test/test_crc.cpp) */
    {
        const char *line = "AbcDEFGF";
        p_u32 crc;

        EQ(ce_crc32(0, (const unsigned char *)"A", 1), 0xd3d99e8bUL);
        EQ(ce_crc32(0, (const unsigned char *)line, 8), 0x4775a7b1UL);
        crc = ce_crc32(0, (const unsigned char *)line, 1);
        crc = ce_crc32(crc, (const unsigned char *)line + 1, 7);
        EQ(crc, 0x4775a7b1UL);
    }
    test_shared();
    test_boot();
    test_serial();
    test_can_detect();
    test_can_transport();
    test_openblt_flash();
    test_xcp();
    test_session();
    test_ts_query();
    test_tscan_frames();
    test_tscan_flow();
    test_ts_over_can();
    test_tscan_session();
    test_wbc();
    test_wbc_file();
}
