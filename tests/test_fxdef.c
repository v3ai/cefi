/* test_fxdef.c - the factory tune's ignition, idle, boost and VVT settings are the defaults of the ignidle libraries
 * (port-ignidle's ce_igx_defaults, ce_ix_defaults, ce_bx_defaults, ce_vx_defaults and ce_vl_defaults, which are rusEFI's
 * setDefault* values; tests/fx_ignidle.c), as the tune stores them. The one difference is idleMode: rusEFI's default is
 * IM_MANUAL (open loop) and so is the tune's; the old library defaulted to AUTO. */
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_cfg2.h"
#include "ce_tune.h"
#include "fx_ignidle.h"

static unsigned char pa[CE_PAGE2_SIZE], pb[CE_PAGE2_SIZE];

void test_fxdef(void)
{
    static ce_cfg a, b;
    static ce_igx_cfg gi;
    static ce_ix_cfg ix;
    static ce_bx_cfg bx;
    static ce_vx_cfg vx;
    static ce_vl_cfg vl;
    static const char *const area[4] = { "ign", "idle", "boost", "vvt" };
    const ce_field *im = &ce_cfg_fields[ce_tune_find("idleMode")];
    int i, j, diff = 0;

    ce_cfg_defaults(&a);
    ce_cfg_defaults(&b);
    ce_igx_defaults(&gi);
    ce_ix_defaults(&ix);
    ce_bx_defaults(&bx);
    ce_vx_defaults(&vx);
    ce_vl_defaults(&vl);
    fx_inexact = 0;
    fx_igx_sync(&b, &gi);
    fx_ix_sync(&b, &ix);
    fx_bx_sync(&b, &bx);
    fx_vx_sync(&b, &vx);
    fx_vl_sync(&b, &vl);
    CE_SETB(&b, idleMode, 1);                  /* the one deliberate difference */
    memset(pa, 0, sizeof(pa));
    memset(pb, 0, sizeof(pb));
    ce_cfg2_encode(&a, pa);
    ce_cfg2_encode(&b, pb);
    for (i = 0; i < 4; i++) {
        for (j = 0; j < CE_P2_NAREAS; j++) {
            int k;

            if (strcmp(ce_p2_areas[j].id, area[i]) != 0)
                continue;
            for (k = ce_p2_areas[j].off; k < ce_p2_areas[j].off + ce_p2_areas[j].size; k++)
                if (pa[k] != pb[k]) {
                    diff++;
                    printf("default differs: area %s byte %d: tune %d, fixture %d\n", area[i], k, pa[k], pb[k]);
                }
        }
    }
    EQ(diff, 0);
    (void)im;
    /* the values the old structs held that the storage rounds: rusEFI's own roundings (the blend curves of
       setLinearCurve(0, 100), the idle targets in steps of 20 rpm, the byte-sized rpm axes) and the two cefi-invented
       multiplier-table axes above the byte's 2550 rpm */
    CHECK(fx_inexact > 0 && fx_inexact < 80);
    t_mix_u32((p_u32)fx_inexact);
}
