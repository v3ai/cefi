/* test_dsp.c - TinyMT32, biquad, exponential average, CRC-8 Honda K (ce_dsp.c).
 *
 * TinyMT known answers come from rusEFI's own util/tinymt32.c (4185dc5) compiled and run
 * with TinyMT's reference parameters (mat1 0x8f7011ee, mat2 0xfc78ff1f, tmat 0x3793fdff):
 * seed 1 gives 2545341989 981918433 3715302833 ..., the values of TinyMT's published check
 * output. The biquad tests are rusEFI's unit_tests/tests/util/test_biquad.cpp (the engine
 * fixture only supplied verboseQuad, and criticalError becomes a 0 return); rusEFI's
 * binary passes the same ones (util.biQuad, Biquad.*). */
#include <string.h>
#include "t.h"
#include "ce_dsp.h"
#include "ce_fmath.h"

#define FN(got, want, tol) \
    t_check(ce_fabs((float)(got) - (float)(want)) <= (float)(tol), #got " ~ " #want, __FILE__, __LINE__)

static p_u32 fbits(float f)
{
    p_u32 u = 0;

    memcpy(&u, &f, sizeof u);
    return u;
}

static void tinymt(void)
{
    ce_tinymt t;
    static const p_u32 seed1[6] = { 2545341989UL, 981918433UL, 3715302833UL, 2387538352UL,
                                    3591001365UL, 3820442102UL };
    static const p_u32 arr[6] = { 2232995230UL, 2465444613UL, 2487097978UL, 776378178UL,
                                  1403555842UL, 146953611UL };
    static const p_u32 rus[6] = { 2960685068UL, 65035503UL, 2423092371UL, 2723972088UL,
                                  2313977896UL, 3157409932UL };
    static const p_u32 key[4] = { 1UL, 2UL, 3UL, 4UL };
    int i;
    float f;

    ce_tinymt_set_params(&t, CE_TINYMT_MAT1, CE_TINYMT_MAT2, CE_TINYMT_TMAT);
    ce_tinymt_init(&t, 1UL);
    for (i = 0; i < 6; i++) {
        p_u32 u = ce_tinymt_u32(&t);

        CHECK(u == seed1[i]);
        t_mix_u32(u);
    }
    ce_tinymt_init_by_array(&t, key, 4);
    for (i = 0; i < 6; i++) {
        p_u32 u = ce_tinymt_u32(&t);

        CHECK(u == arr[i]);
        t_mix_u32(u);
    }
    /* what rusEFI's launch control gets: the parameters are never set (zero), seed 1345135 */
    ce_tinymt_init_rusefi(&t, 1345135UL);
    for (i = 0; i < 6; i++) {
        p_u32 u = ce_tinymt_u32(&t);

        CHECK(u == rus[i]);
        t_mix_u32(u);
    }
    EQ(fbits(ce_tinymt_float(&t)), 0x3ef67a2cL);
    EQ(fbits(ce_tinymt_float(&t)), 0x3ea447e0L);
    EQ(fbits(ce_tinymt_float(&t)), 0x3eca7dfaL);

    /* the float generators, bit for bit as rusEFI's (union based) ones give them */
    ce_tinymt_set_params(&t, CE_TINYMT_MAT1, CE_TINYMT_MAT2, CE_TINYMT_TMAT);
    ce_tinymt_init(&t, 1UL);
    EQ(fbits(ce_tinymt_float(&t)), 0x3f17b6d6L);
    EQ(fbits(ce_tinymt_float(&t)), 0x3e6a1b88L);
    EQ(fbits(ce_tinymt_float(&t)), 0x3f5d7305L);
    EQ(fbits(ce_tinymt_float12(&t)), 0x3fc72778L);
    EQ(fbits(ce_tinymt_float12(&t)), 0x3feb052aL);
    EQ(fbits(ce_tinymt_float12(&t)), 0x3ff1dba8L);
    EQ(fbits(ce_tinymt_float01(&t)), 0x3efc0e60L);
    EQ(fbits(ce_tinymt_float01(&t)), 0x3f02e5deL);
    EQ(fbits(ce_tinymt_float01(&t)), 0x3f25e6b2L);
    EQ(fbits(ce_tinymt_float_oo(&t)), 0x3e364778L);
    EQ(fbits(ce_tinymt_float_oo(&t)), 0x3e195888L);
    EQ(fbits(ce_tinymt_float_oo(&t)), 0x3ed93fbcL);
    EQ(fbits(ce_tinymt_float_oc(&t)), 0x3ca7bc00L);
    EQ(fbits(ce_tinymt_float_oc(&t)), 0x3e7b6568L);
    EQ(fbits(ce_tinymt_float_oc(&t)), 0x3d93d630L);

    /* ranges over a long run, and the mean of a uniform generator */
    ce_tinymt_init_rusefi(&t, 1345135UL);
    {
        float sum = 0.0f;

        for (i = 0; i < 10000; i++) {
            f = ce_tinymt_float(&t);
            CHECK(f >= 0.0f && f < 1.0f);
            sum += f;
        }
        FN(sum / 10000.0f, 0.5f, 0.02f);
        t_mix_u32(fbits(sum));
    }
}

static float dc_gain(float fs, float fc, float input, int steady)
{
    ce_biquad b;
    float out = 0.0f;
    int i;

    ce_biquad_init(&b);
    CHECK(ce_biquad_lowpass(&b, fs, fc, CE_BIQUAD_DEFAULT_Q));
    if (steady)
        ce_biquad_cook_steady_state(&b, input);
    for (i = 0; i < 100000; i++)
        out = ce_biquad_filter(&b, input);
    return out / input;
}

static void biquad(void)
{
    ce_biquad b;
    static const float ins[5] = { 1.0f, 2.5f, 25.0f, 100.0f, -10.0f };
    float filtered = 0.0f, out, mx = 0.0f;
    int i, s;

    /* util.biQuad */
    ce_biquad_init(&b);
    CHECK(ce_biquad_lowpass(&b, 1.0f, 0.01f, CE_BIQUAD_DEFAULT_Q));
    for (i = 0; i < 10000; i++)
        filtered = ce_biquad_filter(&b, 25.0f);
    FN(filtered, 25.0f, 0.1f);
    t_mix_u32(fbits(filtered));

    /* Biquad.LowpassSensorScale */
    for (i = 0; i < 5; i++)
        for (s = 0; s < 2; s++)
            FN(dc_gain(1000.0f, 1.0f, ins[i], s), 1.0f, 1e-3f);

    /* Biquad.LowpassDcGain */
    FN(dc_gain(500.0f, 200.0f, 2.5f, 1), 1.0f, 1e-3f);
    FN(dc_gain(500.0f, 10.0f, 2.5f, 1), 1.0f, 1e-3f);
    FN(dc_gain(500.0f, 2.0f, 2.5f, 1), 1.0f, 1e-3f);
    FN(dc_gain(500.0f, 0.5f, 2.5f, 1), 1.0f, 1e-3f);
    FN(dc_gain(1000.0f, 2.0f, 2.5f, 1), 1.0f, 1e-3f);
    FN(dc_gain(1000.0f, 1.0f, 2.5f, 1), 1.0f, 1e-3f);
    FN(dc_gain(1.0f, 0.35f, 2.5f, 1), 1.0f, 1e-3f);
    FN(dc_gain(1.0f, 0.001f, 2.5f, 1), 1.0f, 1e-3f);

    /* Biquad.LowpassSettles: a step stays within [0, 1.01] for a million samples */
    ce_biquad_init(&b);
    CHECK(ce_biquad_lowpass(&b, 1000.0f, 1.0f, CE_BIQUAD_DEFAULT_Q));
    for (i = 0; i < 1000000; i++) {
        out = ce_biquad_filter(&b, 1.0f);
        CHECK(out >= 0.0f && out <= 1.01f);
        if (out > mx)
            mx = out;
    }
    FN(ce_biquad_filter(&b, 1.0f), 1.0f, 1e-3f);
    t_mix_u32(fbits(mx));

    /* Biquad.RejectsUnsupportedCutoff (rusEFI: a fatal error; here 0 and no change) */
    ce_biquad_init(&b);
    for (i = 0; i < 3; i++) {
        static const float bad[3] = { 0.0f, 0.1f, 401.0f };

        CHECK(!ce_biquad_lowpass(&b, 1000.0f, bad[i], CE_BIQUAD_DEFAULT_Q));
        CHECK(!ce_biquad_highpass(&b, 1000.0f, bad[i], CE_BIQUAD_DEFAULT_Q));
        CHECK(!ce_biquad_bandpass(&b, 1000.0f, bad[i], 3.0f));
    }
    FN(b.a0, 1.0f, 0.0f);                   /* still the pass-through */
    FN(ce_biquad_filter(&b, 7.0f), 7.0f, 0.0f);
    {
        float nanf;
        p_u32 nb = 0x7FC00000UL;

        memcpy(&nanf, &nb, sizeof nanf);
        CHECK(!ce_biquad_lowpass(&b, 1000.0f, nanf, CE_BIQUAD_DEFAULT_Q));   /* NaN is rejected */
        CHECK(!ce_biquad_lowpass(&b, nanf, 10.0f, CE_BIQUAD_DEFAULT_Q));
    }

    /* Biquad.AcceptsCutoffBoundaries */
    for (i = 0; i < 2; i++) {
        float fc = i ? 400.0f : 1.0f;

        CHECK(ce_biquad_lowpass(&b, 1000.0f, fc, CE_BIQUAD_DEFAULT_Q));
        CHECK(ce_biquad_highpass(&b, 1000.0f, fc, CE_BIQUAD_DEFAULT_Q));
        CHECK(ce_biquad_bandpass(&b, 1000.0f, fc, 3.0f));
        t_mix_u32(fbits(b.a0));
        t_mix_u32(fbits(b.b1));
        t_mix_u32(fbits(b.b2));
    }

    /* highpass and bandpass kill DC, tan is rusEFI's Taylor series */
    ce_biquad_init(&b);
    CHECK(ce_biquad_highpass(&b, 1000.0f, 10.0f, CE_BIQUAD_DEFAULT_Q));
    for (i = 0; i < 20000; i++)
        out = ce_biquad_filter(&b, 5.0f);
    FN(out, 0.0f, 1e-3f);
    ce_biquad_init(&b);
    CHECK(ce_biquad_bandpass(&b, 1000.0f, 10.0f, 3.0f));
    for (i = 0; i < 20000; i++)
        out = ce_biquad_filter(&b, 5.0f);
    FN(out, 0.0f, 1e-3f);
    FN(ce_ftan_taylor(0.0f), 0.0f, 0.0f);
    FN(ce_ftan_taylor(0.7853982f), 1.0f, 0.001f);
    t_mix_u32(fbits(ce_ftan_taylor(0.5f)));
}

static void expavg_crc(void)
{
    ce_expavg e;
    static const p_u8 s[9] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };

    /* a fresh average takes the first value, then smooths with alpha */
    ce_expavg_reset(&e);
    FN(ce_expavg_init_or_average(&e, 10.0f), 10.0f, 0.0f);
    FN(ce_expavg_init_or_average(&e, 20.0f), 15.0f, 0.0f);   /* alpha 0.5 */
    ce_expavg_init(&e, 3);                                    /* 2 / (3 + 1) = 0.5 */
    FN(e.alpha, 0.5f, 0.0f);
    ce_expavg_init(&e, 9);                                    /* 0.2 */
    FN(e.alpha, 0.2f, 0.00001f);
    ce_expavg_reset(&e);
    ce_expavg_set_alpha(&e, 0.25f);
    FN(ce_expavg_average(&e, 8.0f), 2.0f, 0.0f);
    FN(ce_expavg_average(&e, 8.0f), 3.5f, 0.0f);
    t_mix_u32(fbits(e.current));

    /* CRC-8 Honda K: the published check value of "123456789" */
    EQ(ce_crc8_hondak(s, 9UL), 0x68);
    EQ(ce_crc8_hondak(s, 0UL), 0x00);                         /* ~0xff */
    t_mix_u32((p_u32)ce_crc8_hondak(s, 5UL));
}

void test_dsputil(void)
{
    tinymt();
    biquad();
    expavg_crc();
}
