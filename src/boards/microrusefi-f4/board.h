/* board.h - rusEFI microRusEFI, STM32F4 build (mre_f4: meta-info-mre_f4.env, STM32F4 with the
 * SD card on SPI2). The pin map is in mre.h. Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "microrusefi-f4"
/* STATIC_BOARD_ID_MRE_F4 0xF000 + 28 */
#define BOARD_STATIC_ID 0xF01Cu
/* the smart chips this board has, for the size of ce_chips (build.sh reads these lines, ce_chips.h) */
#define CE_CHIPS_N_TLE9104 0
#define CE_CHIPS_HAVE_TLE8888 1
#define CE_CHIPS_HAVE_MC33810 0
#define CE_CHIPS_HAVE_L9779 0
#define CE_CHIPS_HAVE_TLE6240 0

#include "mre.h"

#endif
