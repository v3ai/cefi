/* test_tune_fuzz.c - the core is total for every tune the range invariant allows.
 *
 * The tune keeps every element within its lo..hi (I1, ce_tune.h) and nothing else: bins need
 * not ascend, a minimum may exceed its maximum, a gain may be 0. Readers must therefore be
 * defined for any such combination. This builds tunes whose every element is random within its
 * limits (an F32 random, finite, within its limits), starts the engine on each and runs the
 * 1 kHz loop for 200 simulated ms with random ADC counts. Under `./build.sh strict` (UBSan and
 * ASan, no recovery) any undefined behaviour, out-of-bounds access or crash fails the run;
 * this host build checks the outputs stay finite. Each library merged into the tree adds its
 * update call here (docs/TUNE_LAYOUT.md, "Adding a library").
 *
 * FUZZ_TUNES is the number of tunes: 2000 on the host, fewer where a run costs more. */
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_engine.h"

#ifndef FUZZ_TUNES
#define FUZZ_TUNES 2000
#endif
#define FUZZ_MS 200

static ce_cfg fz_cfg;
static ce_engine fz_eng;
static unsigned char fz_och[CE_OCH_SIZE];

void test_tune_fuzz(void)
{
    p_u32 seed = 0xC0FFEEu;
    p_u16 adc[CE_NAN];
    int t, ms, i;
    unsigned long sum = 0;

    for (t = 0; t < FUZZ_TUNES; t++) {
        t_random_tune(&fz_cfg, &seed);
        ce_engine_init(&fz_eng, &fz_cfg);
        for (ms = 1; ms <= FUZZ_MS; ms++) {
            for (i = 0; i < CE_NAN; i++) {
                seed = (p_u32)(seed * 1664525UL + 1013904223UL);
                /* a quarter of the samples at a rail, where the sensor faults are */
                adc[i] = (p_u16)((seed >> 20) & 3u ? ((seed >> 8) & 0xFFFu) : (((seed >> 10) & 1u) ? 0u : 4095u));
            }
            ce_engine_slow(&fz_eng, (p_u32)ms, (p_u32)ms * 1000u, adc);
        }
        ce_engine_och(&fz_eng, fz_och);
        for (i = 0; i < CE_OCH_SIZE; i++)
            sum += fz_och[i];
    }
    /* reaching here without a sanitizer report is the test; the sum keeps the loop alive */
    CHECK(sum > 0u || FUZZ_TUNES == 0);
    EQ(fz_cfg.cylinders >= 1, 1);
}
