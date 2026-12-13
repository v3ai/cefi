/* shared.c - see shared.h. Platform code. */
#include "shared.h"

/* The linker script puts this at 0x20000000 (the SHARED region, 16 bytes) in the
   application and in the bootloader alike. */
unsigned char blt_shared[CE_BLT_SP_SIZE] __attribute__((section(".shared"), aligned(4)));
