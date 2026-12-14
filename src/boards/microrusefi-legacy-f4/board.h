/* board.h - rusEFI microRusEFI, legacy STM32F4 build (mre-legacy_f4: meta-info-mre-legacy_f4.env,
 * BOARD_HAS_EXT_FLASH=yes: settings in the W25Q SPI flash on SPI2, no SD card). The pin map is
 * in ../microrusefi-f4/mre.h. Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "microrusefi-legacy-f4"
/* STATIC_BOARD_ID_MRE_F4 0xF000 + 28 (same as mre_f4: board.mk) */
#define BOARD_STATIC_ID 0xF01Cu
#define MRE_LEGACY 1

#include "../microrusefi-f4/mre.h"

#endif
