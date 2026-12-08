/* ce_sflash.h - external SPI NOR flash: Winbond W25Q (MRE, premium 176 module) and
 * Microchip SST26VF (subaru_eg33), plain single-line SPI (universal C). It is a
 * storage backend: read, program (page by page), erase by sector or chip, with the
 * geometry found from the chip's JEDEC ID (W25Q) or SFDP table (SST26F) as rusEFI's
 * hal_flash_device.c files do. */
#ifndef CE_SFLASH_H
#define CE_SFLASH_H

#include "ce_hwio.h"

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
    p_u8 dev;                   /* chip select index passed to the SPI callback */
    p_u32 poll_limit;           /* status polls before a program/erase gives up */
} ce_sflash_cfg;

typedef struct ce_sflash {
    ce_spi bus;
    ce_sflash_cfg cfg;
    p_u32 size;                 /* bytes; 0 = chip missing or not recognised */
    p_u32 sector_size;
    p_u32 sectors;
    p_u8 jedec[3];
    void (*wait)(unsigned ms);  /* the wait_ms given to init, used while polling */
} ce_sflash;

typedef enum { CE_SF_OK = 0, CE_SF_ERR_BUS = -1, CE_SF_ERR_ID = -2, CE_SF_ERR_RANGE = -3,
               CE_SF_ERR_TIMEOUT = -4, CE_SF_ERR_SFDP = -5, CE_SF_ERR_VERIFY = -6 } ce_sf_err;

void ce_sflash_defaults(ce_sflash_cfg *cfg);
/* snor_device_init: finds and checks the chip. Returns 0, or an error with size left 0
 * ("storage unavailable"). `wait_ms` (may be 0) is called for the 1 ms and 2 ms waits. */
int ce_sflash_init(ce_sflash *f, const ce_spi *bus, const ce_sflash_cfg *cfg,
                   void (*wait_ms)(unsigned ms));
int ce_sflash_read(ce_sflash *f, p_u32 offset, p_u8 *buf, size_t n);
int ce_sflash_program(ce_sflash *f, p_u32 offset, const p_u8 *buf, size_t n);
int ce_sflash_erase_sector(ce_sflash *f, p_u32 sector);
int ce_sflash_erase_all(ce_sflash *f);
/* snor_device_verify_erase: 0 when the whole sector reads 0xFF, else CE_SF_ERR_VERIFY. */
int ce_sflash_verify_erased(ce_sflash *f, p_u32 sector);
/* 1 while a program or erase runs (status register busy bit), 0 idle, -1 bus error. */
int ce_sflash_busy(ce_sflash *f);

P_END_DECLS

#endif
