/* blt_shared.c - see blt_shared.h. Platform code. */
#include "blt_shared.h"

/* The linker scripts put this at the start of RAM (the SHARED region) in the application
   and in the bootloader alike. */
unsigned char blt_shared[CE_BLT_SP_SIZE] __attribute__((section(".shared"), aligned(4)));

void blt_app_request(unsigned boot, unsigned dfu)
{
    ce_blt_sp_init(blt_shared);
    (void)ce_blt_sp_write(blt_shared, CE_BLT_SP_BOOT, (unsigned char)(boot ? 1u : 0u));
    (void)ce_blt_sp_write(blt_shared, CE_BLT_SP_DFU, (unsigned char)(dfu ? 1u : 0u));
}

void blt_app_ok(void)
{
    ce_blt_reset_counters(blt_shared);
}
