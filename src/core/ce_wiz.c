/* ce_wiz.c - configuration wizard: the VIN strategy (universal C).
 * Translated from rusEFI firmware/controllers/modules/configuration_wizard/
 * configuration_wizard.cpp and strategies/vin_strategy.cpp, and djb2lowerCase of
 * firmware/util/efilib.cpp, at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Changes: the strings and the panel are parameters; the hash is computed in 32 bits
 * and converted to p_s32 by value (rusEFI narrows an unsigned long to int);
 * "changed" is returned for the caller to trigger the TunerStudio refresh. */
#include "ce_wiz.h"
#include "ce_str.h"

p_s32 ce_djb2_lower(const char *str)
{
    p_u32 hash = 5381u;
    while (*str) {
        hash = ((hash << 5) + hash) + (p_u32)(unsigned char)ce_tolower(*str);   /* hash * 33 + c */
        str++;
    }
    /* two's complement value of the 32 bits, without an out-of-range conversion */
    return hash >= 0x80000000u ? (p_s32)(hash - 0x80000000u) - 2147483647L - 1L : (p_s32)hash;
}

p_bool ce_wiz_on_config(const char *vin, p_s32 *panel, p_bool running_on_burn)
{
    p_bool vin_filled;
    p_s32 vin_wizard;
    if (running_on_burn)
        return P_FALSE;
    vin_filled = ce_strnlen(vin, CE_WIZ_VIN_SIZE) > 0 ? P_TRUE : P_FALSE;
    vin_wizard = ce_djb2_lower(CE_WIZ_DIALOG_VEHICLE_INFORMATION);
    /* the check of the panel against -1 is for not overriding an existing panel */
    if (!vin_filled && *panel == CE_WIZ_NO_PANEL) {
        *panel = vin_wizard;
        return P_TRUE;
    } else if (vin_filled && *panel == vin_wizard) {
        *panel = CE_WIZ_NO_PANEL;
        return P_TRUE;
    }
    /* only a real change asks for a page refresh: an unconditional one made TS reload
       page 1 on every CRC check and drop pending edits (rusEFI comment) */
    return P_FALSE;
}
