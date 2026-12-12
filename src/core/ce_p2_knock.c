/* ce_p2_knock.c - tune page 2, area "knock": defaults, checks, output channels.
 * Defaults: rusEFI's default_base_engine.cpp and engine_configuration.cpp (setDefaultEngineNoiseTable,
 * the knock settings, setRpmTableBin for the rpm axes), (C) rusEFI contributors, GPL v3. */
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_fmath.h"

/* rusEFI: a float stored in a scaled_channel<T, mul, div>: roundf(val * mul / div), in the range of the byte */
static ce_t_U08 u8_scaled(float v)
{
    p_s32 r = ce_f2i_round(v);

    return (ce_t_U08)(r < 0 ? 0 : (r > 255 ? 255 : r));
}

static ce_t_S08 s8_scaled(float v)
{
    p_s32 r = ce_f2i_round(v);

    return (ce_t_S08)(r < -128 ? -128 : (r > 127 ? 127 : r));
}

/* rusEFI: setRpmBin(array, size, 800, 7000): the first cell is idle - 150, then a round step, the last the
   top; as the integer type it is stored in (truncated) */
static float rpm_bin(int i, int size)
{
    float step_f;
    p_s32 step;

    /* efiRound(x, 50): roundf(x / 50) * 50 */
    step_f = (float)ce_f2i_round(((7000.0f - 800.0f) / (float)(size - 2)) / 50.0f) * 50.0f;
    step = ce_f2i(step_f) - 150;
    if (i == 0)
        return 650.0f;
    if (i == size - 1)
        return 7000.0f;
    return 800.0f + (float)(step * (i - 1));
}

void ce_p2_knock_defaults(ce_cfg *c)
{
    int i, j;

    c->knockRetardAggression = u8_scaled(20.0f * 10.0f);
    c->knockRetardReapplyRate = u8_scaled(3.0f * 10.0f);
    c->knockFuelTrimAggression = 0u;
    c->knockFuelTrimReapplyRate = 0u;
    c->knockFuelTrim = 0u;
    c->knockSuppressMinTps = 10u;
    for (i = 0; i < CE_KNOCK_NOISE; i++) {
        /* a plain uint16: the float is truncated */
        c->knockNoiseRpmBins[i] = (ce_t_U16)ce_f2u(rpm_bin(i, CE_KNOCK_NOISE));
        c->knockBaseNoise[i] = s8_scaled(-20.0f * 2.0f);        /* setDefaultEngineNoiseTable */
    }
    for (i = 0; i < CE_KNOCK_TABLE; i++) {
        /* setLinearCurve(bins, 0, 100, 1) is 0, 20, ..., 100 */
        c->knockGainLoadBins[i] = u8_scaled((float)(20 * i) / 10.0f);
        c->maxKnockRetardLoadBins[i] = (ce_t_U08)(20 * i);
        /* setRpmTableBin: scaled by 1/100, rounded */
        c->knockGainRpmBins[i] = u8_scaled(rpm_bin(i, CE_KNOCK_TABLE) / 100.0f);
        c->maxKnockRetardRpmBins[i] = u8_scaled(rpm_bin(i, CE_KNOCK_TABLE) / 100.0f);
        for (j = 0; j < CE_KNOCK_TABLE; j++)
            c->maxKnockRetardTable[i * CE_KNOCK_TABLE + j] = u8_scaled(2.0f * 4.0f);   /* setTable(maxKnockRetardTable, 2) */
    }
    /* the gain tables are 0. engine_configuration.cpp: the sampling window */
    c->knockDetectionWindowStart = 15.0f + 5.0f;
    c->knockSamplingDuration = 45;
    c->knockFrequency = 0.0f;
    c->knockSpectrumSensitivity = 1.0f;
    c->cylinderBore = 0.0f;
    CE_SETB(c, knockDetectionUseDoubleFrequency, 1);     /* default_base_engine.cpp: the second harmonic */
}

/* every number is within its limits (ce_cfg_check); the controller is total for any combination: bins that do not
   ascend are handled by ce_tab, and the retard and the trim are clamped */
const char *ce_p2_knock_check(const ce_cfg *c)
{
    P_UNUSED(c);
    return 0;
}

static void put16(unsigned char *b, int off, p_u32 v)
{
    b[off] = (unsigned char)(v & 0xFFu);
    b[off + 1] = (unsigned char)((v >> 8) & 0xFFu);
}

static void put32(unsigned char *b, int off, p_u32 v)
{
    put16(b, off, v & 0xFFFFu);
    put16(b, off + 2, (v >> 16) & 0xFFFFu);
}

/* rusEFI: knock_controller_s (output_channels.txt): the controller's state, and the software knock's spectrum */
void ce_p2_knock_och(const ce_engine *e, unsigned char *b)
{
    const ce_knockc *k = &e->knockc;
    int i;

    if (!CE_B(e->cfg, enableSoftwareKnock))
        return;                 /* the controller does not run (and its start-up threshold of 100 is not a reading) */
    put32(b, 128, ce_f32_to_bits(k->level));
    put32(b, 132, ce_f32_to_bits(k->retard));
    put32(b, 136, ce_f32_to_bits(k->threshold));
    put32(b, 140, ce_f32_to_bits(k->max_retard));
    put32(b, 144, ce_f32_to_bits(k->fuel_trim_mult));
    put32(b, 148, ce_f32_to_bits(e->swk.freq_step));
    put32(b, 152, k->count);
    put16(b, 156, e->swk.freq_start);
    put16(b, 158, e->swk.spectrum_chan_cyl);
    for (i = 0; i < CE_KNOCK_MAX_CYL; i++)
        b[160 + i] = (unsigned char)k->cyl[i];
    b[172] = (unsigned char)((k->has_knock_recently ? CE_KNOCK_FL_RECENT : 0u) |
                             (k->has_retard_now ? CE_KNOCK_FL_RETARD : 0u));
    for (i = 0; i < CE_SWKNOCK_WORDS; i++)
        put32(b, 1024 + 4 * i, e->swk.spectrum[i]);
}
