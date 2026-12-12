/* ce_p2_trigio.c - tune page 2, area "trigio": defaults, checks, output channels.
 * Defaults: rusEFI's engine_configuration.cpp (triggerSimulatorRpm) and controllers/sensors/vr_pwm.cpp
 * (setDefaultVrThresholds: setRpmTableBin(rpmBins), setLinearCurve(values, 0.6, 1.2, 0.1)), the
 * rest zero as in rusEFI. (C) rusEFI contributors, GPL v3. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_fmath.h"
#include "ce_fuel.h"

#define DEFAULT_SELT_STIM_RPM 1200
#define DEFAULT_RPM_AXIS_HIGH_VALUE 7000.0f

/* rusEFI: efiRound(value, precision) = roundf(value / precision) * precision */
static float efi_round(float v, float precision)
{
    return (float)ce_f2i_round(v / precision) * precision;
}

/* setDefaultVrThresholds, one curve, in the tune's bytes (rpm in steps of 50, volts of 0.01) */
static void vr_defaults(ce_t_U08 *rpm, ce_t_U08 *volts)
{
    int i;
    float step, v;

    /* setRpmTableBin: setRpmBin(array, 6, 800, DEFAULT_RPM_AXIS_HIGH_VALUE): the first cell is
       idle - 150; the step is rounded to 50 and loses 150 */
    rpm[0] = (ce_t_U08)((800.0f - 150.0f) / 50.0f);
    step = efi_round((DEFAULT_RPM_AXIS_HIGH_VALUE - 800.0f) / 4.0f, 50.0f) - 150.0f;
    for (i = 1; i < 5; i++)
        rpm[i] = (ce_t_U08)((800.0f + (float)ce_f2i(step) * (float)(i - 1)) / 50.0f);
    rpm[5] = (ce_t_U08)(DEFAULT_RPM_AXIS_HIGH_VALUE / 50.0f);
    /* setLinearCurve(values, 0.6, 1.2, 0.1) */
    for (i = 0; i < 6; i++) {
        v = ce_fx_interp_line(0.0f, 0.6f, 5.0f, 1.2f, (float)i);
        volts[i] = (ce_t_U08)ce_f2i_round(efi_round(v, 0.1f) * 100.0f);
    }
}

void ce_p2_trigio_defaults(ce_cfg *c)
{
    c->triggerSimulatorRpm = DEFAULT_SELT_STIM_RPM;
    vr_defaults(c->vrThreshold1_rpmBins, c->vrThreshold1_values);
    vr_defaults(c->vrThreshold2_rpmBins, c->vrThreshold2_values);
}

const char *ce_p2_trigio_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;      /* every combination is usable: the pins are the board's, a pin that is not wired does nothing */
}

static void put16(unsigned char *b, int off, p_s32 v)
{
    b[off] = (unsigned char)((p_u32)v & 0xFFu);
    b[off + 1] = (unsigned char)(((p_u32)v >> 8) & 0xFFu);
}

static p_s32 sat16(float v)
{
    return ce_clamp(ce_f2i_round(v), -32768L, 32767L);
}

void ce_p2_trigio_och(const ce_engine *e, unsigned char *b)
{
    const ce_tcam *k = &e->trig.rf.cam;
    int i;

    /* the cam channels' positions (rusEFI getVVTPosition, 0 until full sync), bank 1 intake is vvt_pos10 */
    put16(b, 992, sat16(ce_tcam_vvt(k, 0, 1) * 10.0f));
    put16(b, 994, sat16(ce_tcam_vvt(k, 1, 0) * 10.0f));
    put16(b, 996, sat16(ce_tcam_vvt(k, 1, 1) * 10.0f));
    put16(b, 998, (p_s32)(k->cam_counter > 65535u ? 65535u : k->cam_counter));
    put16(b, 1000, sat16(k->map_at_point * 10.0f));
    put16(b, 1002, sat16(k->map_at_diff * 10.0f));
    b[1004] = (unsigned char)(p_s32)ce_clamp((p_s32)k->map_cycle_count, -128L, 127L);
    b[1005] = (unsigned char)(k->map_syncs > 255u ? 255u : k->map_syncs);
    b[1006] = 0;
    for (i = 0; i < CE_TCAM_INPUTS; i++)
        if (k->level[i])
            b[1006] = (unsigned char)(b[1006] | (1u << i));
}
