/* ce_opt.c - STM32F4 option bytes (universal C).
 * Translated from rusEFI firmware/hw_layer/ports/stm32/stm32_opt.cpp (printWRPBits,
 * printOptBytes, removeWRP), the BOR_Get/BOR_Set functions of firmware/hw_layer/ports/
 * stm32/stm32_common.cpp and, for the field layout, ST's HAL flash driver
 * (stm32f4xx_hal_flash_ex.c) as rusEFI uses it, at 4185dc5, (C) rusEFI contributors,
 * GPL v3.
 * Changes: the HAL calls (HAL_FLASHEx_OBGetConfig, OBProgram) become arithmetic on the
 * OPTCR value; the programming sequence itself is src/plat/stm32f4/opt.c. rusEFI's
 * AT32 port has BOR_Get/BOR_Set as stubs (at32_common.cpp: "TODO: Artery"), so there is
 * nothing to carry over for the AT32 boards. */
#include "ce_opt.h"

static const char hexd[] = "0123456789abcdef";

unsigned ce_opt_bor_get(p_u32 optcr)
{
    return (unsigned)((optcr & (p_u32)CE_OPT_BOR_MASK) >> CE_OPT_BOR_SHIFT);
}

void ce_opt_decode(p_u32 optcr, p_u32 optcr1, int has_optcr1, ce_opt_info *info)
{
    info->bor = ce_opt_bor_get(optcr);
    info->rdp = (unsigned)((optcr >> CE_OPT_RDP_SHIFT) & 0xFFu);
    /* 0xAA = level 0, 0xCC = level 2 (permanent), anything else level 1 */
    info->rdp_level = info->rdp == 0xAAu ? 0 : (info->rdp == 0xCCu ? 2 : 1);
    info->nwrp = (optcr >> CE_OPT_NWRP_SHIFT) & 0xFFFu;
    info->nwrp1 = has_optcr1 ? ((optcr1 >> CE_OPT_NWRP_SHIFT) & 0xFFFu) : 0xFFFu;
    info->wdg_sw = (p_u8)((optcr & (p_u32)CE_OPT_WDG_SW) ? 1u : 0u);
    info->nrst_stop = (p_u8)((optcr & (p_u32)CE_OPT_NRST_STOP) ? 1u : 0u);
    info->nrst_stdby = (p_u8)((optcr & (p_u32)CE_OPT_NRST_STDBY) ? 1u : 0u);
    info->any_wrp = (p_u8)((info->nwrp != 0xFFFu || info->nwrp1 != 0xFFFu) ? 1u : 0u);
}

p_u32 ce_opt_bor_set(p_u32 optcr, unsigned level, int *change)
{
    p_u32 r;

    level &= 3u;
    *change = ce_opt_bor_get(optcr) != level;
    r = optcr & ~(p_u32)(CE_OPT_BOR_MASK | CE_OPT_OPTSTRT | CE_OPT_OPTLOCK);
    return r | ((p_u32)level << CE_OPT_BOR_SHIFT);
}

p_u32 ce_opt_wrp_clear(p_u32 optcr, int *change)
{
    p_u32 r = optcr | (p_u32)CE_OPT_NWRP_MASK;

    *change = r != optcr;
    return r & ~(p_u32)(CE_OPT_OPTSTRT | CE_OPT_OPTLOCK);
}

p_u32 ce_opt_wrp1_clear(p_u32 optcr1, int *change)
{
    p_u32 r = optcr1 | (p_u32)CE_OPT_NWRP_MASK;

    *change = r != optcr1;
    return r;
}

void ce_opt_wrp_text(p_u32 optcr, char *dst)
{
    unsigned i;
    p_u32 wrp = (optcr >> CE_OPT_NWRP_SHIFT) & 0xFFFu;
    const char *p = "OPTCR: ";

    while (*p)
        *dst++ = *p++;
    for (i = 0; i < 8u; i++)
        *dst++ = hexd[(optcr >> (28u - 4u * i)) & 0xFu];
    p = " WRP: ";
    while (*p)
        *dst++ = *p++;
    *dst++ = hexd[(wrp >> 8) & 0xFu];
    *dst++ = hexd[(wrp >> 4) & 0xFu];
    *dst++ = hexd[wrp & 0xFu];
    *dst = 0;
}
