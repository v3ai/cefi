/* ce_bltflash.h - the flash side of the bootloader, the same for every MCU (universal C):
 * ce_blt's hardware hooks (write, erase, blank check, read, start) built from a geometry
 * (ce_bltgeom.h) and the three things only the MCU knows: erase one sector, program a run
 * of flash units, read memory. It keeps the bootloader and the tune out of reach, erases
 * whole sectors only when something is in them, reads every write back, feeds
 * the watchdog between sectors and starts the application only if its image checksum and its
 * first two vector words pass.
 *
 * Translated from rusEFI (4185dc5) firmware/bootloader/openblt_chibios/openblt_flash.cpp
 * (FlashWrite / FlashErase: lower bound check, erase only what is not blank) and the
 * checks of hw_layer/ports/stm32/flash_int.cpp (intFlashWrite / intFlashErase: range inside
 * the flash, alignment), (C) rusEFI contributors, GPL v3. Deviations, all additions:
 * the upper bound (the tune sector is never written or erased: rusEFI checks the lower bound
 * only), read-back after every program (rusEFI trusts the controller's flags there; the
 * cefi F4 bootloader reads back as well; erase verification is rusEFI's: intFlashSectorErase
 * calls intFlashIsErased and returns FLASH_RETURN_BAD_FLASH), the vector table check before
 * the jump. */
#ifndef CE_BLTFLASH_H
#define CE_BLTFLASH_H

#include "ce_blt.h"
#include "ce_bltgeom.h"

P_BEGIN_DECLS

typedef struct ce_bltf_ops {
    void *ctx;
    /* erase one whole sector (the controller's flags checked); 1 = ok */
    int (*erase)(void *ctx, const ce_bltg_sector *s);
    /* program len bytes at addr: addr and len are multiples of the unit, the unit being
       blank; 1 = ok */
    int (*program)(void *ctx, p_u32 addr, const unsigned char *data, p_u32 len);
    /* copy len bytes of memory at addr (flash) to dst; 1 = ok */
    int (*read)(void *ctx, p_u32 addr, unsigned char *dst, p_u32 len);
    /* feed the watchdog (may be 0) */
    void (*feed)(void *ctx);
    /* leave the bootloader for the application whose vector table is at vtor (app_base): put the
       chip back as reset left it, set VTOR, load SP and jump. Does not return. */
    void (*jump)(void *ctx, p_u32 vtor, p_u32 sp, p_u32 pc);
} ce_bltf_ops;

typedef struct ce_bltf {
    ce_bltgeom g;
    ce_bltf_ops ops;
    ce_blt *blt;                /* for the image check, set by ce_bltf_hw */
    unsigned failed;            /* operations refused (range, alignment) or failed */
} ce_bltf;

/* 0, or -1 if the geometry is not valid */
int ce_bltf_init(ce_bltf *f, const ce_bltgeom *g, const ce_bltf_ops *ops);
/* app_base, app_end and the unit into the protocol's configuration */
void ce_bltf_cfg(const ce_bltf *f, ce_blt_cfg *c);
/* the hooks for ce_blt_init, and tell f which ce_blt it serves (for the image check) */
void ce_bltf_hw(ce_bltf *f, ce_blt *b, ce_blt_hw *hw);

/* the same operations, for the tests and the platform's boot code */
int ce_bltf_write(ce_bltf *f, p_u32 addr, const unsigned char *data, p_u32 len);
int ce_bltf_erase(ce_bltf *f, p_u32 addr, p_u32 len);
int ce_bltf_blank(ce_bltf *f, p_u32 addr, p_u32 len);
/* CpuStartUserProgram: checks the image (CRC and size), then the vector table, then calls
   ops.jump. Returns if either check fails (the bootloader stays). */
void ce_bltf_start(ce_bltf *f);

P_END_DECLS

#endif /* CE_BLTFLASH_H */
