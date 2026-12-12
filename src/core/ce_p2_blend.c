/* ce_p2_blend.c - tune page 2, area "blend": defaults, checks. The 14 rusEFI blend_table_s instances. */
#include "ce_cfg.h"
#include "ce_engine.h"

/* rusEFI's defaults (default_ignition.cpp, default_fuel.cpp): the ignition and VE blends get
   loadBins setLinearCurve(0, 100, 10), rpmBins setLinearCurve(0, 7000), blendBins and blendValues
   setLinearCurve(0, 100); the target AFR blends the last three; the boost blends and every table are
   zero, the parameter and the y-axis override are "Zero". The linear curves are rusEFI's float
   interpolation rounded to 0.01 (efiRound) and stored in the channel's scale (raw = round(value * 10) for
   blendBins, round(value * 2) for blendValues), as the table of integers below. */
static const p_u16 load_bins[8] = { 0u, 10u, 30u, 40u, 60u, 70u, 90u, 100u };
const p_s16 ce_blend_bins_default[8] = { 0, 143, 286, 429, 571, 714, 857, 1000 };
const p_u8 ce_blend_values_default[8] = { 0u, 29u, 57u, 86u, 114u, 143u, 171u, 200u };

#define BL_RPM(P) \
    for (i = 0; i < 8; i++) { \
        c->P##_rpmBins[i] = (p_u16)(1000 * i); \
        c->P##_blendBins[i] = ce_blend_bins_default[i]; \
        c->P##_blendValues[i] = ce_blend_values_default[i]; \
    }
#define BL_LOAD(P) \
    for (i = 0; i < 8; i++) \
        c->P##_loadBins[i] = load_bins[i]; \
    BL_RPM(P)

void ce_p2_blend_defaults(ce_cfg *c)
{
    int i;

    BL_LOAD(ignBlends1) BL_LOAD(ignBlends2) BL_LOAD(ignBlends3) BL_LOAD(ignBlends4)
    BL_LOAD(veBlends1) BL_LOAD(veBlends2) BL_LOAD(veBlends3) BL_LOAD(veBlends4)
    BL_RPM(targetAfrBlends1) BL_RPM(targetAfrBlends2)
}

/* every number is within its limits (ce_cfg_check); rusEFI needs nothing more */
const char *ce_p2_blend_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

void ce_p2_blend_och(const ce_engine *e, unsigned char *b)
{
    P_UNUSED(e);
    P_UNUSED(b);
}
