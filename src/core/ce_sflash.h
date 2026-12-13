/* ce_sflash.h - external SPI NOR flash: Winbond W25Q (MRE, premium 176 module) and
 * Microchip SST26VF (subaru_eg33), single-line SPI or quad SPI (WSPI) (universal C). It is a
 * storage backend: read, program (page by page), erase by sector or chip, with the
 * geometry found from the chip's JEDEC ID (W25Q) or SFDP table (SST26F) as rusEFI's
 * hal_flash_device.c files do. */
#ifndef CE_SFLASH_H
#define CE_SFLASH_H

#include "ce_hwio.h"
#include "ce_spi.h"

P_BEGIN_DECLS

#define CE_SFLASH_W25Q 0
#define CE_SFLASH_SST26F 1

#define CE_SFLASH_PAGE 256u

/* hal_flash_device.h command codes */
#define CE_SF_CMD_RESET_ENABLE 0x66u
#define CE_SF_CMD_RESET 0x99u
#define CE_SF_CMD_JEDEC_ID 0x9Fu
#define CE_SF_CMD_SFDP 0x5Au
#define CE_SF_CMD_READ 0x03u
#define CE_SF_CMD_WRITE_ENABLE 0x06u
#define CE_SF_CMD_READ_STATUS 0x05u
#define CE_SF_CMD_WRITE_STATUS 0x01u
#define CE_SF_CMD_READ_CONFIG 0x35u
#define CE_SF_CMD_PAGE_PROGRAM 0x02u
#define CE_SF_CMD_SECTOR_ERASE 0x20u           /* 4 KB */
#define CE_SF_CMD_BULK_ERASE 0xC7u
#define CE_SF_CMD_UNLOCK 0x98u                 /* SST26 global block protection unlock */

typedef struct ce_sflash_cfg {
    p_u8 type;                  /* CE_SFLASH_W25Q or CE_SFLASH_SST26F */
    p_u8 dev;                   /* WSPI mode: chip select index passed to the WSPI callback */
    p_u32 program_ms;           /* page program busy limit (rusEFI: 100 ms) */
    p_u32 sector_erase_ms;      /* blocking sector erase limit (W25Q max 400 ms, SST26 25 ms) */
    p_u32 chip_erase_ms;        /* blocking chip erase limit (W25Q128 max 200 s, SST26 50 ms) */
    /* WSPI mode only (ce_sflash_init_wspi) */
    p_u8 wspi_lines;            /* 1, 2 or 4: W25Q_BUS_MODE / JEDEC_BUS_MODE (rusEFI: 4) */
    p_u8 read_dummy;            /* W25Q_READ_DUMMY_CYCLES 1..15 (rusEFI: 2) */
    p_u8 sst_sfdp_read;         /* SST26F: use the SFDP advertised read (rusEFI: 0, see .c) */
} ce_sflash_cfg;

/* the WSPI read command in use */
typedef struct ce_sflash_rd {
    p_u8 cmd, cmd_lines, addr_lines, data_lines, alt_lines, alt_bytes, dummy;
} ce_sflash_rd;

typedef struct ce_sflash {
    const ce_spi_ops *bus;
    ce_wspi wbus;
    int use_wspi;
    p_u8 lines;                 /* line count of commands in WSPI mode */
    ce_sflash_rd rd;
    ce_sflash_cfg cfg;
    p_u32 size;                 /* bytes; 0 = chip missing or not recognised */
    p_u32 sector_size;
    p_u32 sectors;
    p_u8 jedec[3];
    void (*wait)(unsigned ms);  /* the wait_ms given to init, used while polling */
} ce_sflash;

typedef enum { CE_SF_OK = 0, CE_SF_ERR_BUS = -1, CE_SF_ERR_ID = -2, CE_SF_ERR_RANGE = -3,
               CE_SF_ERR_TIMEOUT = -4, CE_SF_ERR_SFDP = -5, CE_SF_ERR_VERIFY = -6,
               CE_SF_ERR_NOWAIT = -7 } ce_sf_err;     /* no wait_ms given */

/* Defaults for a W25Q (type, limits). */
void ce_sflash_defaults(ce_sflash_cfg *cfg);
/* Sets the type and the datasheet erase/program limits that go with it. */
void ce_sflash_set_type(ce_sflash_cfg *cfg, p_u8 type);
/* snor_device_init: finds and checks the chip. Returns 0, or an error with size left 0
 * ("storage unavailable"). `wait_ms` is REQUIRED (CE_SF_ERR_NOWAIT otherwise): the limits
 * above are in milliseconds and it is the time base, called for 1 ms and 2 ms waits.
 * The usable size is clamped to 16 MB: commands carry 3 address bytes (4-byte addressing
 * of W25Q256 and larger is not implemented; rusEFI's SPI mode has the same limit).
 * Calling context: main loop / one thread only; nothing here is interrupt safe. */
int ce_sflash_init(ce_sflash *f, const ce_spi_ops *bus, const ce_sflash_cfg *cfg,
                   void (*wait_ms)(unsigned ms));
/* The same for a quad-SPI (WSPI) bus: the command sequences of rusEFI's WSPI build
 * (W25Q in QPI with 4 lines, SST26F with its 4 line reset). Everything else (read,
 * program, erase, busy, verify) works as in SPI mode. */
int ce_sflash_init_wspi(ce_sflash *f, const ce_wspi *bus, const ce_sflash_cfg *cfg,
                        void (*wait_ms)(unsigned ms));
int ce_sflash_read(ce_sflash *f, p_u32 offset, p_u8 *buf, size_t n);
int ce_sflash_program(ce_sflash *f, p_u32 offset, const p_u8 *buf, size_t n);
/* Blocking erase: start, then poll every 1 ms up to sector_erase_ms / chip_erase_ms
 * (CE_SF_ERR_TIMEOUT). A chip erase can take minutes on a W25Q: for a responsive system
 * use the start/query pair below instead. */
int ce_sflash_erase_sector(ce_sflash *f, p_u32 sector);
int ce_sflash_erase_all(ce_sflash *f);
/* snor_device_start_erase_sector / _start_erase_all: issue the erase and return. */
int ce_sflash_start_erase_sector(ce_sflash *f, p_u32 sector);
int ce_sflash_start_erase_all(ce_sflash *f);
/* snor_device_query_erase: 0 when finished, 1 when still busy (`*retry_ms` is set to 1:
 * call again after that long), or a negative error. */
int ce_sflash_query_erase(ce_sflash *f, unsigned *retry_ms);
/* snor_device_verify_erase: 0 when the whole sector reads 0xFF, else CE_SF_ERR_VERIFY. */
int ce_sflash_verify_erased(ce_sflash *f, p_u32 sector);
/* 1 while a program or erase runs (status register busy bit), 0 idle, -1 bus error. */
int ce_sflash_busy(ce_sflash *f);

P_END_DECLS

#endif
