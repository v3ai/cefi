/* ce_sflash.c - external SPI NOR flash (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/flash/w25q/hal_flash_device.c and .h
 * and flash/sst26f/hal_flash_device.c and .h at 4185dc5, (C) rusEFI contributors,
 * GPL v3. rusEFI drives both chips through ChibiOS' WSPI (quad) or SPI bus drivers
 * and the HAL flash interface; here the SPI-mode command sequences are issued
 * through ce_spi_xfer8, and the WSPI (quad SPI) command sequences through a ce_wspi
 * callback (ce_sflash_init_wspi): W25Q reset of XIP / QPI / memory, ID read on one line,
 * QPI entry and the 0x0B fast read with its dummy cycles on 4 lines (w25q_quad_spi.mk,
 * W25Q_BUS_MODE_WSPI4L), SST26F reset in 4 then 1 line, SFDP read with 8 dummy cycles and
 * the 0x0B fast read (subaru_eg33: JEDEC_BUS_MODE_WSPI4L; its data phases are one line in
 * rusEFI too). Kept from rusEFI: the W25Q JEDEC ID white list (manufacturer
 * 0xEF, type 0x40 or 0x60, capacity code 0x11..0x1E), the retry sequence of the SPI mode
 * for a chip left in an unknown state (wait for busy, 0x66/0x99 reset, up to 3 ID reads),
 * 4 KB sectors and 256 byte pages for W25Q, polling for 100 ms after a program, the
 * start_erase / query_erase split, and for the SST26F the configuration register change,
 * global block unlock and SFDP geometry. Deviations: in SPI mode the SST26F runs in plain
 * SPI (rusEFI uses WSPI only for it: no mode switch, no chip reset); in WSPI mode a bus
 * error of the ID read, of QPI entry or of any command is returned (rusEFI ignores the
 * wspi* return values) and the resets are fire and forget as in rusEFI; the W25Q WSPI
 * ID check does not retry (rusEFI's retry loop is SPI mode only); rusEFI overwrites the
 * SST26F SFDP-selected read command with 1-1-1 FAST_READ through an unconditional
 * `if (1)`: that is the default here, cfg.sst_sfdp_read applies the SFDP selected
 * command instead (an alternate byte size that cannot be computed is CE_SF_ERR_SFDP, an
 * osalDbgAssert in rusEFI); the SST26F program poll is bounded (rusEFI loops forever),
 * ce_sflash_erase_* are blocking conveniences on top of start/query with their own time
 * limits (rusEFI's HAL layer has none), and the usable size is clamped to 16 MB (3-byte
 * addresses; rusEFI's SPI mode wraps silently above that).
 * cfg.wspi_lines 2 (W25Q_BUS_MODE_WSPI2L) uses two lines for a command alone, with an address or with data, and one line for
 * a command with both, as rusEFI's SNOR_WSPI_CFG_* do; no rusEFI board selects that mode (w25q_quad_spi.mk is the four line one).
 * Not translated: memory-mapped reads (WSPI_SUPPORTS_MEMMAP, snor_memmap_read) and the
 * XIP activation (snor_activate_xip is empty in both rusEFI drivers): they configure the
 * MCU's QUADSPI peripheral, a platform job. */
#include "ce_sflash.h"

/* one WSPI command; -1 without a bus */
static int wspi_xfer(const ce_wspi *b, int dev, const ce_wspi_cmd *c, const p_u8 *tx, p_u8 *rx, size_t n)
{
    return b->xfer ? b->xfer(b->ctx, dev, c, tx, rx, n) : -1;
}

/* ChibiOS hal_serial_nor.c bus_cmd*() equivalents: the same operation is one SPI frame or
 * one WSPI command (with the line count the device is in, f->lines). */
static void wzero(ce_wspi_cmd *w, p_u8 c, p_u8 cmd_lines)
{
    w->cmd = c;
    w->cmd_lines = cmd_lines;
    w->addr_lines = 0;
    w->addr_bytes = 0;
    w->addr = 0;
    w->alt_lines = 0;
    w->alt_bytes = 0;
    w->alt = 0;
    w->dummy = 0;
    w->data_lines = 0;
}

/* a command with no address and no data on `lines` lines (WSPI only) */
static int wcmd(ce_sflash *f, p_u8 c, p_u8 lines)
{
    ce_wspi_cmd w;
    wzero(&w, c, lines);
    return wspi_xfer(&f->wbus, f->cfg.dev, &w, 0, 0, 0);
}

static int cmd(ce_sflash *f, p_u8 c)
{
    if (f->use_wspi)
        return wcmd(f, c, f->lines);
    return ce_spi_xfer8(f->bus, &c, 0, 1);
}

/* command, 24-bit address, `dummy` clock cycles (a multiple of 8 in SPI mode), then n
 * bytes in or out */
static int cmd_addr(ce_sflash *f, p_u8 c, p_u32 addr, unsigned dummy, const p_u8 *out,
                    p_u8 *in, size_t n)
{
    p_u8 buf[4 + 1 + CE_SFLASH_PAGE];
    p_u8 rx[4 + 1 + CE_SFLASH_PAGE];
    size_t hdr = 4u + dummy / 8u, i;

    if (n > CE_SFLASH_PAGE)
        return CE_SF_ERR_RANGE;
    if (f->use_wspi) {
        ce_wspi_cmd w;
        /* SNOR_WSPI_CFG_CMD_ADDR_DATA: address and data on one line in the two line mode */
        p_u8 lines = (n && f->lines == 2) ? (p_u8)1 : f->lines;
        wzero(&w, c, lines);
        w.addr_lines = lines;
        w.addr_bytes = 3;
        w.addr = addr & 0xFFFFFFu;
        w.dummy = (p_u8)dummy;
        w.data_lines = n ? lines : 0;
        return wspi_xfer(&f->wbus, f->cfg.dev, &w, out, in, n) != 0 ? CE_SF_ERR_BUS : 0;
    }
    buf[0] = c;
    buf[1] = (p_u8)((addr >> 16) & 0xFFu);
    buf[2] = (p_u8)((addr >> 8) & 0xFFu);
    buf[3] = (p_u8)(addr & 0xFFu);
    if (dummy)
        buf[4] = 0;
    for (i = 0; i < n; i++)
        buf[hdr + i] = out ? out[i] : 0;
    if (ce_spi_xfer8(f->bus, buf, in ? rx : 0, hdr + n) != 0)
        return CE_SF_ERR_BUS;
    for (i = 0; in && i < n; i++)
        in[i] = rx[hdr + i];
    return 0;
}

/* command then n reply bytes */
static int cmd_recv(ce_sflash *f, p_u8 c, p_u8 *in, size_t n)
{
    p_u8 tx[4];
    p_u8 rx[4];
    size_t i;
    if (n > 3)
        return CE_SF_ERR_RANGE;
    if (f->use_wspi) {
        ce_wspi_cmd w;
        wzero(&w, c, f->lines);
        w.data_lines = f->lines;
        return wspi_xfer(&f->wbus, f->cfg.dev, &w, 0, in, n) != 0 ? CE_SF_ERR_BUS : 0;
    }
    tx[0] = c;
    tx[1] = tx[2] = tx[3] = 0;
    if (ce_spi_xfer8(f->bus, tx, rx, 1 + n) != 0)
        return CE_SF_ERR_BUS;
    for (i = 0; i < n; i++)
        in[i] = rx[1 + i];
    return 0;
}

/* command then two data bytes */
static int cmd_send2(ce_sflash *f, p_u8 c, p_u8 b0, p_u8 b1)
{
    p_u8 tx[3];
    if (f->use_wspi) {
        ce_wspi_cmd w;
        tx[0] = b0;
        tx[1] = b1;
        wzero(&w, c, f->lines);
        w.data_lines = f->lines;
        return wspi_xfer(&f->wbus, f->cfg.dev, &w, tx, 0, 2) != 0 ? CE_SF_ERR_BUS : 0;
    }
    tx[0] = c;
    tx[1] = b0;
    tx[2] = b1;
    return ce_spi_xfer8(f->bus, tx, 0, 3) != 0 ? CE_SF_ERR_BUS : 0;
}

/* one read of up to a page: 0x03 in SPI mode, the WSPI read command otherwise */
static int read_chunk(ce_sflash *f, p_u32 offset, p_u8 *buf, size_t n)
{
    if (f->use_wspi) {
        ce_wspi_cmd w;
        wzero(&w, f->rd.cmd, f->rd.cmd_lines);
        w.addr_lines = f->rd.addr_lines;
        w.addr_bytes = 3;
        w.addr = offset & 0xFFFFFFu;
        w.alt_lines = f->rd.alt_lines;
        w.alt_bytes = f->rd.alt_bytes;
        w.dummy = f->rd.dummy;
        w.data_lines = f->rd.data_lines;
        return wspi_xfer(&f->wbus, f->cfg.dev, &w, 0, buf, n) != 0 ? CE_SF_ERR_BUS : 0;
    }
    return cmd_addr(f, CE_SF_CMD_READ, offset, 0, 0, buf, n);
}

void ce_sflash_defaults(ce_sflash_cfg *cfg)
{
    cfg->type = CE_SFLASH_W25Q;
    cfg->dev = 0;
    cfg->program_ms = 100;      /* rusEFI: polls for 100 ms after a page program */
    cfg->sector_erase_ms = 400; /* W25Q datasheet max for 4 KB */
    cfg->chip_erase_ms = 200000;/* W25Q128 max 200 s */
    cfg->wspi_lines = 4;        /* W25Q_BUS_MODE_WSPI4L (w25q_quad_spi.mk), JEDEC_BUS_MODE_WSPI4L */
    cfg->read_dummy = 2;        /* W25Q_READ_DUMMY_CYCLES */
    cfg->sst_sfdp_read = 0;     /* rusEFI always ends up with the 1-1-1 fast read */
}

void ce_sflash_set_type(ce_sflash_cfg *cfg, p_u8 type)
{
    cfg->type = type;
    if (type == CE_SFLASH_SST26F) {
        cfg->sector_erase_ms = 100; /* datasheet max 25 ms */
        cfg->chip_erase_ms = 200;   /* datasheet max 50 ms */
    } else {
        cfg->sector_erase_ms = 400;
        cfg->chip_erase_ms = 200000;
    }
}

int ce_sflash_busy(ce_sflash *f)
{
    p_u8 st;
    if (cmd_recv(f, CE_SF_CMD_READ_STATUS, &st, 1) != 0)
        return -1;
    /* W25Q busy bit 0, SST26 busy bit 7 (JEDEC_FLAGS_STS_BUSY) */
    return (st & (f->cfg.type == CE_SFLASH_SST26F ? 0x80u : 0x01u)) ? 1 : 0;
}

/* wait until not busy, reading the status every 1 ms for at most `ms` ms */
static int poll(ce_sflash *f, p_u32 ms)
{
    p_u32 t;
    for (t = 0; ; t++) {
        int b = ce_sflash_busy(f);
        if (b < 0)
            return CE_SF_ERR_BUS;
        if (!b)
            return 0;
        if (t >= ms)
            return CE_SF_ERR_TIMEOUT;
        f->wait(1);
    }
}

#define SF_MAX_SIZE 0x1000000u      /* 3-byte addresses */

static int w25q_id_valid(const p_u8 id[3])
{
    return id[0] == 0xEFu && (id[1] == 0x40u || id[1] == 0x60u) && id[2] >= 0x11u &&
           id[2] <= 0x1Eu;
}

static p_u32 le32(const p_u8 *p)
{
    return (p_u32)p[0] | ((p_u32)p[1] << 8) | ((p_u32)p[2] << 16) | ((p_u32)p[3] << 24);
}

static int sst_read_cmd(ce_sflash *f, const p_u8 *tab);

static int sst_init(ce_sflash *f)
{
    p_u8 hdr[8], ph[8], tab[64];
    p_u8 cfgreg;
    p_u32 i, nph, ptr, size;
    int found = 0;

    /* SST26VF specific: configuration register */
    if (cmd_recv(f, CE_SF_CMD_READ_CONFIG, &cfgreg, 1) != 0)
        return CE_SF_ERR_BUS;
    cfgreg = (p_u8)(cfgreg | 0x02u);          /* disable WP and HOLD */
    cfgreg = (p_u8)(cfgreg & ~0x80u);         /* WP# disable */
    if (cmd_send2(f, CE_SF_CMD_WRITE_STATUS, 0, cfgreg) != 0)
        return CE_SF_ERR_BUS;
    /* Global Block Protection Unlock */
    if (cmd(f, CE_SF_CMD_WRITE_ENABLE) != 0 || cmd(f, CE_SF_CMD_UNLOCK) != 0)
        return CE_SF_ERR_BUS;

    /* SFDP header: signature, number of parameter headers */
    if (cmd_addr(f, CE_SF_CMD_SFDP, 0, 8, 0, hdr, 8) != 0)
        return CE_SF_ERR_BUS;
    if (hdr[0] != 0x53 || hdr[1] != 0x46 || hdr[2] != 0x44 || hdr[3] != 0x50)
        return CE_SF_ERR_SFDP;                /* "SFDP" */
    nph = hdr[6];                             /* rusEFI loops over this many headers */
    ptr = 0;
    for (i = 0; i < nph; i++) {
        p_u32 len;
        if (cmd_addr(f, CE_SF_CMD_SFDP, 8u + i * 8u, 8, 0, ph, 8) != 0)
            return CE_SF_ERR_BUS;
        if (ph[0] != 0x00)
            continue;                         /* vendor specific */
        ptr = (p_u32)ph[4] | ((p_u32)ph[5] << 8) | ((p_u32)ph[6] << 16);
        len = (p_u32)ph[3] * 4u;
        if (len != 0x40u)
            continue;
        if (cmd_addr(f, CE_SF_CMD_SFDP, ptr, 8, 0, tab, 64) != 0)
            return CE_SF_ERR_BUS;
        found = 1;
        break;
    }
    if (!found)
        return CE_SF_ERR_SFDP;

    if (le32(tab + 4) & 0x80000000u) {
        p_u32 e = (le32(tab + 4) & 0x7FFFFFFFu) - 3u;
        size = e < 32u ? (p_u32)1 << e : 0;
    } else {
        size = (le32(tab + 4) + 1u) >> 3;     /* density in bits */
    }
    f->sector_size = (p_u32)1 << (le32(tab + 28) & 0xFFu);
    if (size == 0 || f->sector_size == 0 || (le32(tab + 28) & 0xFFu) > 24u)
        return CE_SF_ERR_SFDP;
    f->size = size > SF_MAX_SIZE ? SF_MAX_SIZE : size;     /* 3-byte addressing only */
    f->sectors = f->size / f->sector_size;
    if (f->use_wspi)
        return sst_read_cmd(f, tab);
    return 0;
}

static void rd_set(ce_sflash *f, p_u8 c, p_u8 al, p_u8 dl, p_u8 dummy)
{
    f->rd.cmd = c;
    f->rd.cmd_lines = 1;
    f->rd.addr_lines = al;
    f->rd.data_lines = dl;
    f->rd.alt_lines = 0;
    f->rd.alt_bytes = 0;
    f->rd.dummy = dummy;
}

/* The WSPI read command of the SST26F (snor_device_init). rusEFI computes the fastest
 * command the SFDP table advertises (1-4-4, 1-1-4, 1-2-2, 1-1-2, with the mode bits sent
 * as alternate bytes) and then, because of an unconditional `if (1)`, overwrites it with
 * the 1-1-1 FAST_READ (0x0B, 8 dummy cycles). The default here is rusEFI's result; with
 * cfg.sst_sfdp_read the fallback applies only when the table advertises nothing. */
static int sst_read_cmd(ce_sflash *f, const p_u8 *tab)
{
    p_u32 d0 = le32(tab), d2 = le32(tab + 8), d3 = le32(tab + 12);
    p_u8 al = 0, dl = 0, op = 0, mc = 0, dm = 0, mb = 0;

    rd_set(f, 0x0Bu, 1, 1, 8);                /* JEDEC_CMD_FAST_READ, 8 cycles */
    if (!f->cfg.sst_sfdp_read)
        return 0;
    if (d0 & ((p_u32)1 << 21)) {              /* 1-4-4 */
        al = 4; dl = 4;
        op = (p_u8)((d2 >> 8) & 0xFFu); mc = (p_u8)((d2 >> 5) & 7u); dm = (p_u8)(d2 & 0x1Fu);
    } else if (d0 & ((p_u32)1 << 22)) {       /* 1-1-4 */
        al = 1; dl = 4;
        op = (p_u8)((d2 >> 24) & 0xFFu); mc = (p_u8)((d2 >> 21) & 7u); dm = (p_u8)((d2 >> 16) & 0x1Fu);
    } else if (d0 & ((p_u32)1 << 20)) {       /* 1-2-2 */
        al = 2; dl = 2;
        op = (p_u8)((d3 >> 24) & 0xFFu); mc = (p_u8)((d3 >> 21) & 7u); dm = (p_u8)((d3 >> 16) & 0x1Fu);
    } else if (d0 & ((p_u32)1 << 16)) {       /* 1-1-2 */
        al = 1; dl = 2;
        op = (p_u8)((d3 >> 8) & 0xFFu); mc = (p_u8)((d3 >> 5) & 7u); dm = (p_u8)(d3 & 0x1Fu);
    } else {
        return 0;
    }
    if (mc) {
        /* the alternate bytes use the address lines: clocks * lines / 8 bytes */
        mb = (p_u8)(al == 1 ? mc / 8 : (al == 2 ? mc / 4 : mc / 2));
        if (mb < 1 || mb > 4)
            return CE_SF_ERR_SFDP;            /* rusEFI: osalDbgAssert */
    }
    rd_set(f, op, al, dl, dm);
    f->rd.alt_lines = mc ? al : 0;
    f->rd.alt_bytes = mb;
    return 0;
}

/* ---- WSPI initialisation (the SNOR_BUS_DRIVER_WSPI branches of snor_device_init) ---- */

/* W25Q: reset XIP, leave QPI, reset the memory from whatever mode it is in, read the ID on
 * one line, enter QPI when 4 lines are used */
static int w25q_init_wspi(ce_sflash *f)
{
    ce_wspi_cmd w;
    p_u8 id[3], dummy_rx[1];
    p_u8 lines = f->cfg.wspi_lines;

    f->lines = lines;
    /* snor_reset_xip: one byte read without the XIP confirmation bit (no command phase,
     * alternate byte 0xFF on 4 lines, address 0), then write enable */
    wzero(&w, 0, 0);
    w.addr_lines = lines;
    w.addr_bytes = 3;
    w.alt_lines = 4;
    w.alt_bytes = 1;
    w.alt = 0xFFu;
    w.dummy = f->cfg.read_dummy;
    w.data_lines = lines;
    wspi_xfer(&f->wbus, f->cfg.dev, &w, 0, dummy_rx, 1);
    cmd(f, CE_SF_CMD_WRITE_ENABLE);
    /* w25q_exit_qpi */
    wcmd(f, 0xFFu, 4);
    /* w25q_reset_memory: the reset in the multi-line mode (accepted only if the chip is in
     * it), then in one line mode */
    {
        p_u8 ml = lines == 4 ? 4 : 2;
        wcmd(f, CE_SF_CMD_RESET_ENABLE, ml);
        wcmd(f, CE_SF_CMD_RESET, ml);
    }
    wcmd(f, CE_SF_CMD_RESET_ENABLE, 1);
    wcmd(f, CE_SF_CMD_RESET, 1);
    /* the ID read (w25q_cmd_read_id, W25Q_SWITCH_WIDTH): one line */
    wzero(&w, CE_SF_CMD_JEDEC_ID, 1);
    w.data_lines = 1;
    if (wspi_xfer(&f->wbus, f->cfg.dev, &w, 0, id, 3) != 0)
        return CE_SF_ERR_BUS;
    f->jedec[0] = id[0];
    f->jedec[1] = id[1];
    f->jedec[2] = id[2];
    if (!w25q_id_valid(id))
        return CE_SF_ERR_ID;
    f->sector_size = 0x1000u;
    f->size = (p_u32)1 << id[2];
    if (f->size > SF_MAX_SIZE)
        f->size = SF_MAX_SIZE;
    f->sectors = f->size / f->sector_size;
    /* w25q_enter_qpi, on one line */
    if (lines == 4 && wcmd(f, 0x38u, 1) != 0) {
        f->size = f->sector_size = f->sectors = 0;
        return CE_SF_ERR_BUS;
    }
    /* the fast read of snor_device_read */
    if (lines == 2)
        lines = 1;              /* SNOR_WSPI_CFG_CMD_ADDR_DATA of W25Q_BUS_MODE_WSPI2L */
    rd_set(f, 0x0Bu, lines, lines, f->cfg.read_dummy);
    f->rd.cmd_lines = lines;
    return 0;
}

/* SST26F: jedec_reset_memory (reset in 4 lines, then in 1 line; the 2 line branch of rusEFI
 * is dead code behind a typo'd #elif), then the common SFDP based init on one line. Unlike
 * the SPI path rusEFI does not read the JEDEC ID here. */
static int sst_init_wspi(ce_sflash *f)
{
    f->lines = 1;
    if (f->cfg.wspi_lines == 4) {
        wcmd(f, CE_SF_CMD_RESET_ENABLE, 4);
        wcmd(f, CE_SF_CMD_RESET, 4);
    }
    wcmd(f, CE_SF_CMD_RESET_ENABLE, 1);
    wcmd(f, CE_SF_CMD_RESET, 1);
    return sst_init(f);
}

static int init_common(ce_sflash *f, const ce_sflash_cfg *cfg, void (*wait_ms)(unsigned ms))
{
    int attempt;
    p_u8 id[3];

    f->cfg = *cfg;
    f->wait = wait_ms;
    f->size = 0;
    f->sector_size = 0;
    f->sectors = 0;
    f->lines = 1;
    f->jedec[0] = f->jedec[1] = f->jedec[2] = 0;
    if (!wait_ms)
        return CE_SF_ERR_NOWAIT;
    id[0] = id[1] = id[2] = 0;
    if (f->use_wspi) {
        if (cfg->wspi_lines != 1 && cfg->wspi_lines != 2 && cfg->wspi_lines != 4)
            return CE_SF_ERR_RANGE;
        if (cfg->type == CE_SFLASH_SST26F)
            return sst_init_wspi(f);
        if (cfg->read_dummy < 1 || cfg->read_dummy > 15)
            return CE_SF_ERR_RANGE;       /* #error "invalid W25Q_READ_DUMMY_CYCLES" */
        return w25q_init_wspi(f);
    }

    if (cfg->type == CE_SFLASH_SST26F) {
        if (cmd_recv(f, CE_SF_CMD_JEDEC_ID, id, 3) != 0)
            return CE_SF_ERR_BUS;
        f->jedec[0] = id[0];
        f->jedec[1] = id[1];
        f->jedec[2] = id[2];
        return sst_init(f);
    }

    /* An MCU reset does not reset the chip: it may still be busy finishing an erase or
     * program, or have its command decoder out of sync, so the first ID read can be
     * garbage. Wait for busy to clear, software reset, retry. */
    for (attempt = 0; ; attempt++) {
        if (cmd_recv(f, CE_SF_CMD_JEDEC_ID, id, 3) != 0)
            return CE_SF_ERR_BUS;
        if (w25q_id_valid(id) || attempt >= 2)
            break;
        {
            int wait_ms_n;
            for (wait_ms_n = 0; wait_ms_n < 500; wait_ms_n++) {
                p_u8 sts = 0xFF;
                if (cmd_recv(f, CE_SF_CMD_READ_STATUS, &sts, 1) != 0)
                    return CE_SF_ERR_BUS;
                if ((sts & 0x01u) == 0)
                    break;
                wait_ms(1);
            }
        }
        cmd(f, CE_SF_CMD_RESET_ENABLE);
        cmd(f, CE_SF_CMD_RESET);
        wait_ms(2);               /* tRST is 30 us, margin for a reset during an erase */
    }
    f->jedec[0] = id[0];
    f->jedec[1] = id[1];
    f->jedec[2] = id[2];
    /* an unknown chip degrades to "storage unavailable" instead of an error halt */
    if (!w25q_id_valid(id))
        return CE_SF_ERR_ID;
    f->sector_size = 0x1000u;
    /* capacity code is log2 of the size in bytes */
    f->size = (p_u32)1 << id[2];
    if (f->size > SF_MAX_SIZE)
        f->size = SF_MAX_SIZE;      /* W25Q256 and larger need 4-byte addresses */
    f->sectors = f->size / f->sector_size;
    return 0;
}

int ce_sflash_init(ce_sflash *f, const ce_spi_ops *bus, const ce_sflash_cfg *cfg,
                   void (*wait_ms)(unsigned ms))
{
    f->bus = bus;
    f->use_wspi = 0;
    return init_common(f, cfg, wait_ms);
}

int ce_sflash_init_wspi(ce_sflash *f, const ce_wspi *bus, const ce_sflash_cfg *cfg,
                        void (*wait_ms)(unsigned ms))
{
    f->wbus = *bus;
    f->use_wspi = 1;
    return init_common(f, cfg, wait_ms);
}

int ce_sflash_read(ce_sflash *f, p_u32 offset, p_u8 *buf, size_t n)
{
    if (f->size == 0 || offset > f->size || n > (size_t)(f->size - offset))
        return CE_SF_ERR_RANGE;
    while (n > 0) {
        size_t chunk = n > CE_SFLASH_PAGE ? CE_SFLASH_PAGE : n;
        int r = read_chunk(f, offset, buf, chunk);
        if (r != 0)
            return r;
        offset += (p_u32)chunk;
        buf += chunk;
        n -= chunk;
    }
    return 0;
}

int ce_sflash_program(ce_sflash *f, p_u32 offset, const p_u8 *buf, size_t n)
{
    if (f->size == 0 || offset > f->size || n > (size_t)(f->size - offset))
        return CE_SF_ERR_RANGE;
    /* data is programmed page by page */
    while (n > 0) {
        size_t chunk = (size_t)(((offset | (CE_SFLASH_PAGE - 1u)) + 1u) - offset);
        int r;
        if (chunk > n)
            chunk = n;
        if (cmd(f, CE_SF_CMD_WRITE_ENABLE) != 0)
            return CE_SF_ERR_BUS;
        r = cmd_addr(f, CE_SF_CMD_PAGE_PROGRAM, offset, 0, buf, 0, chunk);
        if (r != 0)
            return r;
        r = poll(f, f->cfg.program_ms);
        if (r != 0)
            return r;
        offset += (p_u32)chunk;
        buf += chunk;
        n -= chunk;
    }
    return 0;
}

int ce_sflash_start_erase_sector(ce_sflash *f, p_u32 sector)
{
    if (f->size == 0 || sector >= f->sectors)
        return CE_SF_ERR_RANGE;
    if (cmd(f, CE_SF_CMD_WRITE_ENABLE) != 0)
        return CE_SF_ERR_BUS;
    return cmd_addr(f, CE_SF_CMD_SECTOR_ERASE, sector * f->sector_size, 0, 0, 0, 0);
}

int ce_sflash_start_erase_all(ce_sflash *f)
{
    if (f->size == 0)
        return CE_SF_ERR_RANGE;
    if (cmd(f, CE_SF_CMD_WRITE_ENABLE) != 0 || cmd(f, CE_SF_CMD_BULK_ERASE) != 0)
        return CE_SF_ERR_BUS;
    return 0;
}

int ce_sflash_query_erase(ce_sflash *f, unsigned *retry_ms)
{
    int b = ce_sflash_busy(f);
    if (b < 0)
        return CE_SF_ERR_BUS;
    if (b) {
        if (retry_ms)
            *retry_ms = 1;      /* snor_device_query_erase: retry in 1 ms */
        return 1;
    }
    return 0;
}

int ce_sflash_erase_sector(ce_sflash *f, p_u32 sector)
{
    int r = ce_sflash_start_erase_sector(f, sector);
    return r != 0 ? r : poll(f, f->cfg.sector_erase_ms);
}

int ce_sflash_erase_all(ce_sflash *f)
{
    int r = ce_sflash_start_erase_all(f);
    return r != 0 ? r : poll(f, f->cfg.chip_erase_ms);
}

int ce_sflash_verify_erased(ce_sflash *f, p_u32 sector)
{
    p_u8 b[CE_SFLASH_PAGE];
    p_u32 off, end, i;
    if (f->size == 0 || sector >= f->sectors)
        return CE_SF_ERR_RANGE;
    off = sector * f->sector_size;
    end = off + f->sector_size;
    for (; off < end; off += CE_SFLASH_PAGE) {
        int r = ce_sflash_read(f, off, b, CE_SFLASH_PAGE);
        if (r != 0)
            return r;
        for (i = 0; i < CE_SFLASH_PAGE; i++)
            if (b[i] != 0xFFu)
                return CE_SF_ERR_VERIFY;
    }
    return 0;
}
