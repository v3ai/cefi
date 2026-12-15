/* shared.h - the RAM parameters shared by the application and the bootloader on the AT32F435: the
 * bootloader's own definition (src/plat/blt/blt_shared.h, 32 bytes at the start of the SRAM, section
 * ".shared"), under the name the shared main.c and periph.c use on every platform (the F4 has its
 * own copy, src/plat/stm32f4/shared.h). Only built into firmware built with the bootloader
 * (build.sh BLT=1, which puts src/plat/blt on the include path). Platform code. */
#ifndef SHARED_H
#define SHARED_H

#include "blt_shared.h"

#endif
