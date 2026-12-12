/* ce_p4_second.c - tune page 4 (rusEFI page4_s, the second tables): defaults and checks. */
#include "ce_cfg.h"

/* rusEFI secondTablesSetDefaults: ZERO_STRUCT, then the primary VE and ignition tables and axes
   copied over, the blend curves setLinearCurve(0, 100). The torque table stays zero (rusEFI's
   ZERO_STRUCT). The torque axes: setDefaultBaseEngine sets setRpmTableBin and a linear 0..100 load
   axis, but in rusEFI 4185dc5 resetConfigurationExt runs it before resetExtraPages, whose ZERO_STRUCT
   clears them, so rusEFI's torque axes are zero after a reset. cefi keeps the intended axes (PARITY
   D7): an all-zero axis makes the table degenerate. */
void ce_p4_defaults(ce_cfg *c)
{
    static const p_u16 torque_rpm[6] = { 650u, 800u, 2200u, 3600u, 5000u, 7000u };   /* setRpmBin(800, 7000) */
    int i;

    ce_cfg4_zero(c);
    for (i = 0; i < 256; i++) {
        c->secondVeTable[i] = (p_u16)c->ve[i];
        c->secondIgnitionTable[i] = c->ign[i];
    }
    for (i = 0; i < 16; i++) {
        c->secondVeRpmBins[i] = (p_u16)c->ve_rpm[i];
        c->secondIgnitionRpmBins[i] = (p_u16)c->ign_rpm[i];
        /* the primary load axes are in 0.1 kPa, the second ones in whole units */
        c->secondVeLoadBins[i] = (p_u16)((c->ve_map[i] + 5) / 10);
        c->secondIgnitionLoadBins[i] = (p_u16)((c->ign_map[i] + 5) / 10);
    }
    for (i = 0; i < 8; i++) {
        c->secondVeBlendBins[i] = ce_blend_bins_default[i];
        c->secondVeBlendValues[i] = ce_blend_values_default[i];
        c->secondIgnitionBlendBins[i] = ce_blend_bins_default[i];
        c->secondIgnitionBlendValues[i] = ce_blend_values_default[i];
    }
    for (i = 0; i < 6; i++) {
        c->torqueRpmBins[i] = torque_rpm[i];
        c->torqueLoadBins[i] = (p_u16)(20 * i);           /* setLinearCurve(0, 100, 1) */
    }
    c->tune4_layout = CE_P4_LAYOUT;
    c->tune4_rev = CE_TUNE_REV;
}

/* every number is within its limits (ce_cfg_check); rusEFI needs nothing more */
const char *ce_p4_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}
