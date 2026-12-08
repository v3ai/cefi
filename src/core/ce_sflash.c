/* ce_sflash.c - external SPI NOR flash (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/flash/w25q/hal_flash_device.c and .h
 * and flash/sst26f/hal_flash_device.c and .h at 4185dc5, (C) rusEFI contributors,
 * GPL v3. rusEFI drives both chips through ChibiOS' WSPI (quad) or SPI bus drivers
 * and the HAL flash interface; here the SPI-mode command sequences are issued
 * through a ce_spi callback. Kept from rusEFI: the W25Q JEDEC ID white list (manufacturer
 * 0xEF, type 0x40 or 0x60, capacity code 0x11..0x1E), the retry sequence for a chip left
 * in an unknown state (wait for busy, 0x66/0x99 reset, up to 3 ID reads), 4 KB sectors
 * and 256 byte pages for W25Q, polling for 100 ms after a program, the start_erase / query_erase split, and for the SST26F the
 * configuration register change, global block unlock and SFDP geometry. Deviations:
 * SST26F in rusEFI is quad WSPI only; here it runs in plain SPI mode (no mode
 * switch, no chip reset), the SST26F program poll is bounded (rusEFI loops forever),
 * ce_sflash_erase_* are blocking conveniences on top of start/query with their own
 * time limits (rusEFI's HAL layer has none), and the usable size is clamped to 16 MB
 * (3-byte addresses; rusEFI's SPI mode wraps silently above that). */
#include "ce_sflash.h"

static int cmd(ce_sflash *f, p_u8 c)
{
    return ce_spi_xfer(&f->bus, f->cfg.dev, &c, 0, 1);
}

/* command, 24-bit address, optionally `dummy` bytes, then n bytes in or out */
static int cmd_addr(ce_sflash *f, p_u8 c, p_u32 addr, unsigned dummy, const p_u8 *out,
                    p_u8 *in, size_t n)
{
    p_u8 buf[4 + 1 + CE_SFLASH_PAGE];
    p_u8 rx[4 + 1 + CE_SFLASH_PAGE];
    size_t hdr = 4u + dummy, i;

    if (n > CE_SFLASH_PAGE)
        return CE_SF_ERR_RANGE;
    buf[0] = c;
    buf[1] = (p_u8)((addr >> 16) & 0xFFu);
    buf[2] = (p_u8)((addr >> 8) & 0xFFu);
    buf[3] = (p_u8)(addr & 0xFFu);
    if (dummy)
        buf[4] = 0;
    for (i = 0; i < n; i++)
        buf[hdr + i] = out ? out[i] : 0;
    if (ce_spi_xfer(&f->bus, f->cfg.dev, buf, in ? rx : 0, hdr + n) != 0)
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
    tx[0] = c;
    tx[1] = tx[2] = tx[3] = 0;
    if (ce_spi_xfer(&f->bus, f->cfg.dev, tx, rx, 1 + n) != 0)
        return CE_SF_ERR_BUS;
    for (i = 0; i < n; i++)
        in[i] = rx[1 + i];
    return 0;
}

void ce_sflash_defaults(ce_sflash_cfg *cfg)
{
    cfg->type = CE_SFLASH_W25Q;
    cfg->dev = 0;
    cfg->program_ms = 100;      /* rusEFI: polls for 100 ms after a page program */
    cfg->sector_erase_ms = 400; /* W25Q datasheet max for 4 KB */
    cfg->chip_erase_ms = 200000;/* W25Q128 max 200 s */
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
    {
        p_u8 tx[3];
        tx[0] = CE_SF_CMD_WRITE_STATUS;
        tx[1] = 0;
        tx[2] = cfgreg;
        if (ce_spi_xfer(&f->bus, f->cfg.dev, tx, 0, 3) != 0)
            return CE_SF_ERR_BUS;
    }
    /* Global Block Protection Unlock */
    if (cmd(f, CE_SF_CMD_WRITE_ENABLE) != 0 || cmd(f, CE_SF_CMD_UNLOCK) != 0)
        return CE_SF_ERR_BUS;

    /* SFDP header: signature, number of parameter headers */
    if (cmd_addr(f, CE_SF_CMD_SFDP, 0, 1, 0, hdr, 8) != 0)
        return CE_SF_ERR_BUS;
    if (hdr[0] != 0x53 || hdr[1] != 0x46 || hdr[2] != 0x44 || hdr[3] != 0x50)
        return CE_SF_ERR_SFDP;                /* "SFDP" */
    nph = hdr[6];                             /* rusEFI loops over this many headers */
    ptr = 0;
    for (i = 0; i < nph; i++) {
        p_u32 len;
        if (cmd_addr(f, CE_SF_CMD_SFDP, 8u + i * 8u, 1, 0, ph, 8) != 0)
            return CE_SF_ERR_BUS;
        if (ph[0] != 0x00)
            continue;                         /* vendor specific */
        ptr = (p_u32)ph[4] | ((p_u32)ph[5] << 8) | ((p_u32)ph[6] << 16);
        len = (p_u32)ph[3] * 4u;
        if (len != 0x40u)
            continue;
        if (cmd_addr(f, CE_SF_CMD_SFDP, ptr, 1, 0, tab, 64) != 0)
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
    return 0;
}

int ce_sflash_init(ce_sflash *f, const ce_spi *bus, const ce_sflash_cfg *cfg,
                   void (*wait_ms)(unsigned ms))
{
    int attempt;
    p_u8 id[3];

    f->bus = *bus;
    f->cfg = *cfg;
    f->wait = wait_ms;
    f->size = 0;
    f->sector_size = 0;
    f->sectors = 0;
    if (!wait_ms)
        return CE_SF_ERR_NOWAIT;
    id[0] = id[1] = id[2] = 0;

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

int ce_sflash_read(ce_sflash *f, p_u32 offset, p_u8 *buf, size_t n)
{
    if (f->size == 0 || offset > f->size || n > (size_t)(f->size - offset))
        return CE_SF_ERR_RANGE;
    while (n > 0) {
        size_t chunk = n > CE_SFLASH_PAGE ? CE_SFLASH_PAGE : n;
        int r = cmd_addr(f, CE_SF_CMD_READ, offset, 0, 0, buf, chunk);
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
