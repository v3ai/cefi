/* test_tinymt.c - TinyMT32, exponential average, CRC-8 Honda K (ce_tinymt.c, ce_sens.c, ce_crc8.c). The biquad tests of this
 * file (rusEFI's test_biquad.cpp) are tests/test_dspk.c's, on the shared ce_biquad.
 *
 * TinyMT known answers come from rusEFI's own util/tinymt32.c (4185dc5) compiled and run
 * with TinyMT's reference parameters (mat1 0x8f7011ee, mat2 0xfc78ff1f, tmat 0x3793fdff):
 * seed 1 gives 2545341989 981918433 3715302833 ..., the values of TinyMT's published check
 * output. The biquad tests are rusEFI's unit_tests/tests/util/test_biquad.cpp (the engine
 * fixture only supplied verboseQuad, and criticalError becomes a 0 return); rusEFI's
 * binary passes the same ones (util.biQuad, Biquad.*). */
#include <string.h>
#include "t.h"
#include "ce_tinymt.h"
#include "ce_sens.h"
#include "ce_crc8.h"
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

static void expavg_crc(void)
{
    ce_expavg e;
    static const p_u8 s[9] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };

    /* a fresh average takes the first value, then smooths with alpha */
    ce_expavg_init(&e);
    FN(ce_expavg_init_or_avg(&e, 10.0f), 10.0f, 0.0f);
    FN(ce_expavg_init_or_avg(&e, 20.0f), 15.0f, 0.0f);       /* alpha 0.5 */
    ce_expavg_init(&e);
    ce_expavg_alpha(&e, 0.25f);
    FN(ce_expavg_avg(&e, 8.0f), 2.0f, 0.0f);
    FN(ce_expavg_avg(&e, 8.0f), 3.5f, 0.0f);
    t_mix_u32(fbits(e.current));

    /* CRC-8 Honda K: the published check value of "123456789" */
    EQ(ce_crc8_hondak(s, 9UL), 0x68);
    EQ(ce_crc8_hondak(s, 0UL), 0x00);                         /* ~0xff */
    t_mix_u32((p_u32)ce_crc8_hondak(s, 5UL));
}

void test_tinymt(void)
{
    tinymt();
    expavg_crc();
}
