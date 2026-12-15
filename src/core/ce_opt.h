/* ce_opt.h - STM32F4 option bytes (universal C): decoding FLASH_OPTCR for the report
 * rusEFI's console prints, the brown-out reset level and the write-protection bits.
 * Only arithmetic on register values here; the unlock/program sequence is in
 * src/plat/stm32f4/opt.c. See ce_opt.c for the rusEFI files. */
#ifndef CE_OPT_H
#define CE_OPT_H

#include "port.h"

/* FLASH_OPTCR bits (RM0090 section 3.9) */
#define CE_OPT_OPTLOCK   0x00000001UL
#define CE_OPT_OPTSTRT   0x00000002UL
#define CE_OPT_BOR_SHIFT 2
#define CE_OPT_BOR_MASK  0x0000000CUL
#define CE_OPT_WDG_SW    0x00000020UL
#define CE_OPT_NRST_STOP 0x00000040UL
#define CE_OPT_NRST_STDBY 0x00000080UL
#define CE_OPT_RDP_SHIFT 8
#define CE_OPT_NWRP_SHIFT 16
#define CE_OPT_NWRP_MASK 0x0FFF0000UL

/* the BOR_LEV field, as the register holds it (ChibiOS/ST HAL OB_BOR_*: level 3 = 0x00) */
#define CE_BOR_LEVEL3 0         /* reset below 2.70 V (VBOR3) */
#define CE_BOR_LEVEL2 1         /* 2.40 V */
#define CE_BOR_LEVEL1 2         /* 2.10 V: rusEFI's choice, "one step above the default" */
#define CE_BOR_OFF    3         /* the reset default: only the POR/PDR threshold (1.8 V) */

typedef struct ce_opt_info {
    unsigned bor;               /* CE_BOR_* */
    unsigned rdp;               /* the RDP byte */
    int      rdp_level;         /* 0, 1 or 2 */
    p_u32    nwrp;              /* nWRP bits, 12 per bank pair: bit n = 1 sector n is NOT protected */
    p_u32    nwrp1;             /* sectors 12..23 on the F42x/F43x (OPTCR1), else 0xFFF */
    p_u8     wdg_sw, nrst_stop, nrst_stdby;     /* user byte */
    p_u8     any_wrp;           /* some sector is write protected */
} ce_opt_info;

/* decode OPTCR (and OPTCR1 on an F42x/F43x: has_optcr1, else pass 0) */
void ce_opt_decode(p_u32 optcr, p_u32 optcr1, int has_optcr1, ce_opt_info *info);
/* BOR_Get */
unsigned ce_opt_bor_get(p_u32 optcr);
/* BOR_Set: the OPTCR to program to select level (0..3); *change is 0 if it already is
   that level (nothing to program), 1 if not. Only the BOR bits differ from optcr, and
   the OPTSTRT/OPTLOCK bits are left out. */
p_u32 ce_opt_bor_set(p_u32 optcr, unsigned level, int *change);
/* removeWRP: the OPTCR value with every sector of the bank unprotected (nWRP all ones);
   *change as above */
p_u32 ce_opt_wrp_clear(p_u32 optcr, int *change);
/* the same for OPTCR1 (F42x/F43x, sectors 12..23) */
p_u32 ce_opt_wrp1_clear(p_u32 optcr1, int *change);
/* printWRPBits: "OPTCR: 0fffaaed WRP: fff" (dst has room for 40 bytes) */
void  ce_opt_wrp_text(p_u32 optcr, char *dst);

/* TunerStudio 'Z' CE_CMD_SYS idx: remove the write protection (console remove_wrp) */
#define CE_SYS_WRP_REMOVE 18

#endif
