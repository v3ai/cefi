/* blt_shared.h - the RAM parameters shared by the application and the bootloader on the
 * STM32F7, STM32H7 and AT32F435 (what stm32f4/shared.h is for the F4): ce_blt.h's
 * ce_blt_sp_* work on this array, the linker puts it in the .shared section (the first bytes
 * of RAM that the bootloader's and the application's scripts both keep out of .data, .bss
 * and the stack, 32 bytes as rusEFI's STM32F7.ld reserves). Platform code. */
#ifndef BLT_SHARED_H
#define BLT_SHARED_H

#include "ce_blt.h"

extern unsigned char blt_shared[CE_BLT_SP_SIZE];

/* The application's side of the reboot request (rusEFI jump_to_openblt(): SharedParamsInit,
   byte 0 = 1, reset). boot: stay in the OpenBLT bootloader; dfu: go to the ST ROM
   bootloader (not on the AT32). Call it before the reset the application then performs. */
void blt_app_request(unsigned boot, unsigned dfu);
/* the application has run long enough: clear the reset counters
   (errorHandlerResetCounters) */
void blt_app_ok(void);

#endif
