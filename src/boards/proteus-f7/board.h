/* board.h - rusEFI Proteus, F7 build (rusEFI's proteus_f7: STM32F767, meta-info-proteus_f7.env).
 * The Proteus is one PCB for the F4 and F7 core modules: the connectors, outputs,
 * inputs, analog channels, SD card, CAN and LEDs are the same pins, so this header is the
 * F4 one (rusEFI's proteus/board_configuration.cpp, the connector yaml files) under another name.
 * The differences are in the platform: src/plat/stm32f7 (216 MHz, F7 flash sectors, F7
 * SPI/USART), selected by the `plat` file next to this header. rusEFI's F7 build adds
 * a second SD-capable SPI (SPI5 PF7/PF8/PF9), which cefi does not use. Not yet run on a Proteus. Included through board_cfg.h. */
#ifndef BOARD_F7_H
#define BOARD_F7_H

#include "../proteus-f4/board.h"

#undef BOARD_NAME
#define BOARD_NAME   "proteus-f7"
#define BOARD_LUA_SIZE 48000          /* the Lua script page: LUA_SCRIPT_SIZE in rusEFI's proteus/prepend_proteus_f7.txt */
/* no TunerStudio UART: rusEFI's proteus/board.mk builds the USART2 port (PD5 / PD6) "only on F4" */
#undef BOARD_TS_UART1

#endif
