/* shared.h - the RAM parameters shared by the application and the bootloader
 * (rusEFI hw_layer/openblt/shared_params.c: 16 bytes at the start of RAM, section
 * ".shared", not initialised by the start-up code and not cleared by a reset). The layout
 * and the checks are ce_blt.h's ce_blt_sp_*. Only built into firmware built with the
 * bootloader (build.sh BLT=1) and into the bootloader. Platform code. */
#ifndef SHARED_H
#define SHARED_H

#include "ce_blt.h"

extern unsigned char blt_shared[CE_BLT_SP_SIZE];

#endif
