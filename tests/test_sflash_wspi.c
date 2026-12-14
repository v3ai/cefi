/* test_sflash_wspi.c - the quad SPI (WSPI) mode of ce_sflash against an emulated W25Q
 * and SST26F. rusEFI has no unit test for the flash drivers (they need the ChibiOS WSPI
 * driver), so the expected command sequences are read off hw_layer/drivers/flash/w25q/
 * hal_flash_device.c (W25Q_BUS_MODE_WSPI4L, W25Q_SWITCH_WIDTH) and flash/sst26f/
 * hal_flash_device.c (JEDEC_BUS_MODE_WSPI4L) at 4185dc5 together with ChibiOS'
 * hal_serial_nor.c bus_cmd*() helpers: every command is checked for its opcode, line
 * counts, address, dummy cycles and alternate bytes. The emulated chip only answers a
 * command given with the line count of the mode it is in (1 line, or 4 in QPI). */
#include <string.h>
#include "t.h"
#include "ce_sflash.h"

#define WF_SIZE 131072u
#define WF_LOG 64

typedef struct wf_emu {
    int sst;
    p_u8 mem[WF_SIZE];
    p_u8 jedec[3];
    int qpi;                    /* the chip is in QPI mode */
    int re;                     /* reset enable received */
    int wel;
    int busy_after;
    int busy_polls;
    int fail_at;                /* 1-based call number that fails (0 = none) */
    int bad;                    /* commands whose phases used inconsistent line counts */
    int resets;
    int calls;
    ce_wspi_cmd log[WF_LOG];
    size_t lognb[WF_LOG];
    p_u8 sfdp[128];
    p_u8 cfg;
    int unlocked;
} wf_emu;

static void wf_wait(unsigned ms)
{
    (void)ms;
}

static int wf_xfer(void *ctx, int dev, const ce_wspi_cmd *c, const p_u8 *tx, p_u8 *rx, size_t n)
{
    wf_emu *e = (wf_emu *)ctx;
    size_t i;
    p_u8 lines = e->qpi ? 4 : 1;
    p_u32 a = c->addr;

    if (dev != 7)
        return -1;
    if (e->calls < WF_LOG) {
        e->log[e->calls] = *c;
        e->lognb[e->calls] = n;
    }
    e->calls++;
    if (e->fail_at == e->calls)
        return -1;
    if (rx)
        for (i = 0; i < n; i++)
            rx[i] = 0xFF;
    if (c->cmd_lines != lines)
        return 0;               /* not in the chip's current mode: ignored */
    switch (c->cmd) {
    case 0x66:
        e->re = 1;
        return 0;
    case 0x99:
        if (e->re) {
            e->qpi = 0;
            e->resets++;
            e->busy_polls = 0;
        }
        e->re = 0;
        return 0;
    default:
        break;
    }
    e->re = 0;
    if ((c->addr_lines && c->addr_lines != lines && c->cmd != 0xEB) ||
        (c->data_lines && c->data_lines != lines && c->cmd != 0xEB && c->cmd != 0x3B))
        e->bad++;
    switch (c->cmd) {
    case 0xFF:
        e->qpi = 0;
        break;
    case 0x38:
        if (!e->sst)
            e->qpi = 1;
        break;
    case 0x9F:
        for (i = 0; i < n && i < 3; i++)
            rx[i] = e->jedec[i];
        break;
    case 0x05:
        rx[0] = e->busy_polls > 0 ? (p_u8)(e->sst ? 0x80 : 0x01) : 0;
        if (e->busy_polls > 0)
            e->busy_polls--;
        break;
    case 0x35:
        rx[0] = e->cfg;
        break;
    case 0x01:
        if (n == 2)
            e->cfg = tx[1];
        break;
    case 0x06:
        e->wel = 1;
        break;
    case 0x98:
        e->unlocked = e->wel;
        e->wel = 0;
        break;
    case 0x5A:
        if (c->dummy != 8)
            break;
        for (i = 0; i < n; i++)
            rx[i] = (a + i) < sizeof(e->sfdp) ? e->sfdp[a + i] : 0xFF;
        break;
    case 0x0B:
        if (c->dummy != (e->sst ? 8 : 2) || c->alt_lines != 0)
            break;
        for (i = 0; i < n; i++)
            rx[i] = e->mem[(a + i) % WF_SIZE];
        break;
    case 0x02:
        if (!e->wel)
            break;
        for (i = 0; i < n; i++) {
            size_t pa = (a & ~(p_u32)255) | ((a + i) & 255u);
            e->mem[pa % WF_SIZE] = (p_u8)(e->mem[pa % WF_SIZE] & tx[i]);
        }
        e->wel = 0;
        e->busy_polls = e->busy_after;
        break;
    case 0x20:
        if (!e->wel)
            break;
        memset(e->mem + (a & ~(p_u32)4095) % WF_SIZE, 0xFF, 4096);
        e->wel = 0;
        e->busy_polls = e->busy_after;
        break;
    case 0xC7:
        if (!e->wel)
            break;
        memset(e->mem, 0xFF, WF_SIZE);
        e->wel = 0;
        e->busy_polls = e->busy_after;
        break;
    default:
        break;
    }
    return 0;
}

static void wf_setup(wf_emu *e, ce_wspi *bus, int sst)
{
    memset(e, 0, sizeof(*e));
    memset(e->mem, 0xFF, sizeof(e->mem));
    e->sst = sst;
    if (sst) {
        e->jedec[0] = 0xBF; e->jedec[1] = 0x26; e->jedec[2] = 0x43;
        memcpy(e->sfdp, "SFDP", 4);
        e->sfdp[4] = 6; e->sfdp[5] = 1; e->sfdp[6] = 1;
        e->sfdp[8] = 0x00; e->sfdp[11] = 0x10;
        e->sfdp[12] = 0x30;
        e->sfdp[0x30 + 4] = 0xFF; e->sfdp[0x30 + 5] = 0xFF; e->sfdp[0x30 + 6] = 0x07;
        e->sfdp[0x30 + 28] = 12; e->sfdp[0x30 + 29] = 0x20;
    } else {
        e->jedec[0] = 0xEF; e->jedec[1] = 0x40; e->jedec[2] = 0x11;   /* 128 KB */
    }
    bus->ctx = e;
    bus->xfer = wf_xfer;
}

/* one expected call: opcode, command lines, address lines, data lines, dummy, n */
static void wf_call(const wf_emu *e, int k, int cmd, int cl, int al, int dl, int dummy, int n)
{
    CHECK(k < WF_LOG);
    EQ(e->log[k].cmd, cmd);
    EQ(e->log[k].cmd_lines, cl);
    EQ(e->log[k].addr_lines, al);
    EQ(e->log[k].data_lines, dl);
    EQ(e->log[k].dummy, dummy);
    EQ(e->lognb[k], n);
}

static void test_w25q_quad(void)
{
    wf_emu e;
    ce_wspi bus;
    ce_sflash f;
    ce_sflash_cfg cfg;
    p_u8 buf[600], rd[600];
    int i;

    ce_sflash_defaults(&cfg);
    cfg.dev = 7;
    EQ(cfg.wspi_lines, 4);
    EQ(cfg.read_dummy, 2);

    /* chip in SPI mode: the exact sequence of snor_device_init */
    wf_setup(&e, &bus, 0);
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), 0);
    EQ(e.calls, 9);
    EQ(e.log[0].cmd_lines, 0);              /* snor_reset_xip: no command phase */
    EQ(e.log[0].addr_lines, 4); EQ(e.log[0].addr_bytes, 3); EQ(e.log[0].addr, 0);
    EQ(e.log[0].alt_lines, 4); EQ(e.log[0].alt_bytes, 1); EQ(e.log[0].alt, 0xFF);
    EQ(e.log[0].dummy, 2); EQ(e.log[0].data_lines, 4); EQ(e.lognb[0], 1);
    wf_call(&e, 1, 0x06, 4, 0, 0, 0, 0);    /* write enable, SNOR_WSPI_CFG_CMD on 4 lines */
    wf_call(&e, 2, 0xFF, 4, 0, 0, 0, 0);    /* w25q_exit_qpi */
    wf_call(&e, 3, 0x66, 4, 0, 0, 0, 0);    /* reset enable x4 */
    wf_call(&e, 4, 0x99, 4, 0, 0, 0, 0);
    wf_call(&e, 5, 0x66, 1, 0, 0, 0, 0);    /* reset enable x1 */
    wf_call(&e, 6, 0x99, 1, 0, 0, 0, 0);
    wf_call(&e, 7, 0x9F, 1, 0, 1, 0, 3);    /* read ID on one line */
    wf_call(&e, 8, 0x38, 1, 0, 0, 0, 0);    /* enter QPI */
    EQ(e.qpi, 1);
    EQ(e.resets, 1);                        /* the 1x reset happened, the 4x was ignored */
    EQ(f.size, WF_SIZE);
    EQ(f.sector_size, 4096);
    EQ(f.jedec[2], 0x11);

    /* read: 0x0B, address on 4 lines, 2 dummy cycles, data on 4 lines */
    e.calls = 0;
    for (i = 0; i < 4; i++)
        e.mem[0x1234 + i] = (p_u8)(0x10 + i);
    EQ(ce_sflash_read(&f, 0x1234, rd, 4), 0);
    EQ(e.calls, 1);
    wf_call(&e, 0, 0x0B, 4, 4, 4, 2, 4);
    EQ(e.log[0].addr, 0x1234); EQ(e.log[0].addr_bytes, 3); EQ(e.log[0].alt_lines, 0);
    EQ(rd[0], 0x10); EQ(rd[3], 0x13);

    /* program 600 bytes from 200: 4 pages, each write enable + program + status poll */
    for (i = 0; i < 600; i++)
        buf[i] = (p_u8)(i * 7);
    e.busy_after = 2;
    e.calls = 0;
    EQ(ce_sflash_program(&f, 200, buf, 600), 0);
    wf_call(&e, 0, 0x06, 4, 0, 0, 0, 0);
    wf_call(&e, 1, 0x02, 4, 4, 4, 0, 56);   /* 200..255 */
    EQ(e.log[1].addr, 200);
    wf_call(&e, 2, 0x05, 4, 0, 4, 0, 1);    /* busy twice, then free */
    wf_call(&e, 3, 0x05, 4, 0, 4, 0, 1);
    wf_call(&e, 4, 0x05, 4, 0, 4, 0, 1);
    EQ(e.bad, 0);
    EQ(ce_sflash_read(&f, 200, rd, 600), 0);
    CHECK(memcmp(rd, buf, 600) == 0);

    /* sector erase and verify: 0x20 on 4 lines with the address, no data */
    e.calls = 0;
    EQ(ce_sflash_erase_sector(&f, 0), 0);
    wf_call(&e, 0, 0x06, 4, 0, 0, 0, 0);
    wf_call(&e, 1, 0x20, 4, 4, 0, 0, 0);
    EQ(e.log[1].addr, 0);
    EQ(ce_sflash_verify_erased(&f, 0), 0);
    EQ(ce_sflash_erase_all(&f), 0);
    EQ(e.bad, 0);

    /* a chip still in QPI after a CPU reset: exit QPI at 4 lines works, same result */
    wf_setup(&e, &bus, 0);
    e.qpi = 1;
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), 0);
    EQ(e.qpi, 1);
    EQ(f.size, WF_SIZE);

    /* the read dummy cycles come from the config */
    wf_setup(&e, &bus, 0);
    cfg.read_dummy = 5;
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), 0);
    e.calls = 0;
    EQ(ce_sflash_read(&f, 0, rd, 2), 0);
    wf_call(&e, 0, 0x0B, 4, 4, 4, 5, 2);
    cfg.read_dummy = 0;
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), CE_SF_ERR_RANGE);
    cfg.read_dummy = 16;
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), CE_SF_ERR_RANGE);
    cfg.read_dummy = 2;
    cfg.wspi_lines = 3;
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), CE_SF_ERR_RANGE);

    /* one line (W25Q_BUS_MODE_WSPI1L): the 2 line reset, no QPI entry, commands on 1 line */
    ce_sflash_defaults(&cfg);
    cfg.dev = 7;
    cfg.wspi_lines = 1;
    wf_setup(&e, &bus, 0);
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), 0);
    EQ(e.calls, 8);
    EQ(e.log[0].addr_lines, 1); EQ(e.log[0].data_lines, 1); EQ(e.log[0].alt_lines, 4);
    wf_call(&e, 1, 0x06, 1, 0, 0, 0, 0);
    wf_call(&e, 2, 0xFF, 4, 0, 0, 0, 0);
    wf_call(&e, 3, 0x66, 2, 0, 0, 0, 0);
    wf_call(&e, 4, 0x99, 2, 0, 0, 0, 0);
    wf_call(&e, 5, 0x66, 1, 0, 0, 0, 0);
    wf_call(&e, 6, 0x99, 1, 0, 0, 0, 0);
    wf_call(&e, 7, 0x9F, 1, 0, 1, 0, 3);
    EQ(e.qpi, 0);
    e.calls = 0;
    EQ(ce_sflash_read(&f, 0, rd, 3), 0);
    wf_call(&e, 0, 0x0B, 1, 1, 1, 2, 3);
    cfg.wspi_lines = 2;                     /* W25Q_BUS_MODE_WSPI2L: same reset, 2 line commands */
    wf_setup(&e, &bus, 0);
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), 0);
    EQ(e.calls, 8);
    wf_call(&e, 1, 0x06, 2, 0, 0, 0, 0);
    wf_call(&e, 3, 0x66, 2, 0, 0, 0, 0);
    /* SNOR_WSPI_CFG_CMD_ADDR_DATA is one line in that mode, the other phase sets two lines */
    e.calls = 0;
    EQ(ce_sflash_read(&f, 0x100, rd, 3), 0);
    wf_call(&e, 0, 0x0B, 1, 1, 1, 2, 3);
    e.calls = 0;
    (void)ce_sflash_program(&f, 0, buf, 5);
    wf_call(&e, 0, 0x06, 2, 0, 0, 0, 0);
    wf_call(&e, 1, 0x02, 1, 1, 1, 0, 5);
    wf_call(&e, 2, 0x05, 2, 0, 2, 0, 1);
    e.calls = 0;
    EQ(ce_sflash_start_erase_sector(&f, 1), 0);
    wf_call(&e, 0, 0x06, 2, 0, 0, 0, 0);
    wf_call(&e, 1, 0x20, 2, 2, 0, 0, 0);

    /* failures: the ID read, QPI entry */
    ce_sflash_defaults(&cfg);
    cfg.dev = 7;
    wf_setup(&e, &bus, 0);
    e.fail_at = 8;
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), CE_SF_ERR_BUS);
    EQ(f.size, 0);
    wf_setup(&e, &bus, 0);
    e.fail_at = 9;
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), CE_SF_ERR_BUS);
    EQ(f.size, 0);
    EQ(ce_sflash_read(&f, 0, rd, 1), CE_SF_ERR_RANGE);
    wf_setup(&e, &bus, 0);
    e.jedec[0] = 0x00;                      /* unknown chip: storage unavailable, no QPI */
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), CE_SF_ERR_ID);
    EQ(e.calls, 8);
    EQ(f.size, 0);
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, 0), CE_SF_ERR_NOWAIT);
}

static void test_sst26f_wspi(void)
{
    wf_emu e;
    ce_wspi bus;
    ce_sflash f;
    ce_sflash_cfg cfg;
    p_u8 buf[300], rd[300];
    int i;

    ce_sflash_defaults(&cfg);
    ce_sflash_set_type(&cfg, CE_SFLASH_SST26F);
    cfg.dev = 7;
    wf_setup(&e, &bus, 1);
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), 0);
    /* jedec_reset_memory (4 lines, then 1 line), config read and write, write enable, unlock,
     * the SFDP header, one parameter header and the table (each with 8 dummy cycles) */
    EQ(e.calls, 11);
    wf_call(&e, 0, 0x66, 4, 0, 0, 0, 0);
    wf_call(&e, 1, 0x99, 4, 0, 0, 0, 0);
    wf_call(&e, 2, 0x66, 1, 0, 0, 0, 0);
    wf_call(&e, 3, 0x99, 1, 0, 0, 0, 0);
    wf_call(&e, 4, 0x35, 1, 0, 1, 0, 1);
    wf_call(&e, 5, 0x01, 1, 0, 1, 0, 2);
    wf_call(&e, 6, 0x06, 1, 0, 0, 0, 0);
    wf_call(&e, 7, 0x98, 1, 0, 0, 0, 0);
    wf_call(&e, 8, 0x5A, 1, 1, 1, 8, 8);
    EQ(e.log[8].addr, 0);
    wf_call(&e, 9, 0x5A, 1, 1, 1, 8, 8);
    EQ(e.log[9].addr, 8);
    wf_call(&e, 10, 0x5A, 1, 1, 1, 8, 64);
    EQ(e.log[10].addr, 0x30);
    EQ(e.resets, 1);                        /* the 4 line reset was ignored by a chip in SPI mode */
    EQ(e.unlocked, 1);
    EQ(e.cfg, 0x02);                        /* cfg | 2, bit 7 cleared */
    EQ(f.size, 65536);
    EQ(f.sector_size, 4096);
    EQ(f.jedec[0], 0);                      /* rusEFI does not read the ID in WSPI mode */

    /* read: 1-1-1 0x0B with 8 dummy cycles (rusEFI's `if (1)` fallback) */
    for (i = 0; i < 300; i++)
        buf[i] = (p_u8)(i * 3);
    e.calls = 0;
    EQ(ce_sflash_read(&f, 0x40, rd, 4), 0);
    wf_call(&e, 0, 0x0B, 1, 1, 1, 8, 4);
    EQ(e.log[0].addr, 0x40); EQ(e.log[0].alt_lines, 0);
    e.busy_after = 1;
    EQ(ce_sflash_program(&f, 10, buf, 300), 0);
    EQ(ce_sflash_read(&f, 10, rd, 300), 0);
    CHECK(memcmp(rd, buf, 300) == 0);
    EQ(ce_sflash_erase_sector(&f, 0), 0);
    EQ(ce_sflash_verify_erased(&f, 0), 0);
    EQ(e.bad, 0);

    /* 2 line bus mode: rusEFI's reset has only the 1 line pair (dead #elif) */
    cfg.wspi_lines = 2;
    wf_setup(&e, &bus, 1);
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), 0);
    EQ(e.calls, 9);
    wf_call(&e, 0, 0x66, 1, 0, 0, 0, 0);
    wf_call(&e, 1, 0x99, 1, 0, 0, 0, 0);
    cfg.wspi_lines = 4;

    /* the SFDP advertised read commands (cfg.sst_sfdp_read) */
    cfg.sst_sfdp_read = 1;
    wf_setup(&e, &bus, 1);
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), 0);       /* nothing advertised: 1-1-1 */
    EQ(f.rd.cmd, 0x0B); EQ(f.rd.dummy, 8); EQ(f.rd.data_lines, 1);
    wf_setup(&e, &bus, 1);
    e.sfdp[0x30 + 2] = 0x20;                /* 1-4-4 */
    e.sfdp[0x30 + 8] = 0x44;                /* 2 mode clocks, 4 dummy */
    e.sfdp[0x30 + 9] = 0xEB;
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), 0);
    EQ(f.rd.cmd, 0xEB); EQ(f.rd.cmd_lines, 1); EQ(f.rd.addr_lines, 4); EQ(f.rd.data_lines, 4);
    EQ(f.rd.alt_lines, 4); EQ(f.rd.alt_bytes, 1); EQ(f.rd.dummy, 4);
    e.calls = 0;
    EQ(ce_sflash_read(&f, 0x20, rd, 5), 0);
    wf_call(&e, 0, 0xEB, 1, 4, 4, 4, 5);
    EQ(e.log[0].alt_lines, 4); EQ(e.log[0].alt_bytes, 1); EQ(e.log[0].alt, 0);
    wf_setup(&e, &bus, 1);
    e.sfdp[0x30 + 2] = 0x01;                /* 1-1-2 */
    e.sfdp[0x30 + 12] = 8;                  /* no mode clocks, 8 dummy */
    e.sfdp[0x30 + 13] = 0x3B;
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), 0);
    EQ(f.rd.cmd, 0x3B); EQ(f.rd.addr_lines, 1); EQ(f.rd.data_lines, 2); EQ(f.rd.alt_lines, 0);
    EQ(f.rd.dummy, 8);
    wf_setup(&e, &bus, 1);
    e.sfdp[0x30 + 2] = 0x40;                /* 1-1-4 with 3 mode clocks: no whole byte */
    e.sfdp[0x30 + 10] = 0x60;
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), CE_SF_ERR_SFDP);

    /* a failed SFDP read and a chip that is not SFDP */
    ce_sflash_defaults(&cfg);
    ce_sflash_set_type(&cfg, CE_SFLASH_SST26F);
    cfg.dev = 7;
    wf_setup(&e, &bus, 1);
    e.fail_at = 9;
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), CE_SF_ERR_BUS);
    wf_setup(&e, &bus, 1);
    e.sfdp[0] = 'X';
    EQ(ce_sflash_init_wspi(&f, &bus, &cfg, wf_wait), CE_SF_ERR_SFDP);
    EQ(f.size, 0);
}

void test_sflash_wspi(void)
{
    test_w25q_quad();
    test_sst26f_wspi();
}
