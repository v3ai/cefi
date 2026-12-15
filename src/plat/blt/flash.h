/* flash.h - internal flash driver of the bootloader (flash.c). Platform code. */
#ifndef BLT_FLASH_H
#define BLT_FLASH_H

#include <stdint.h>

int blt_flash_blank(uint32_t addr, uint32_t len);                 /* 1 if all 0xFF */
int blt_flash_erase(uint32_t addr, uint32_t len);                 /* the sectors overlapping; 1 ok */
int blt_flash_write(uint32_t addr, const uint8_t *data, uint32_t len);   /* words, verified */

#endif
