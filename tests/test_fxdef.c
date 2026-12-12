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
#include "fx_prot.h"
#include "fx_f2.h"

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

/* the protection, launch, torque reduction, nitrous, antilag, DFCO and long-term trim settings of the factory tune are the
   defaults of the protfuel libraries (port-protfuel's ce_*_cfg_defaults, rusEFI's setDefault* values; tests/fx_prot.c),
   as the tune stores them: the fields are the libraries' own, in the prot, ign (launch, traction control and antilag
   fields that the ignition library declared first), gdi and fuel2 areas */
void test_fxdef_prot(void)
{
    static ce_cfg a, b;
    static ce_limp_cfg lc;
    static ce_launch_cfg la;
    static ce_trq_cfg tq;
    static ce_nos_cfg nc;
    static ce_als_cfg al;
    static ce_tc_cfg tc;
    static ce_dfco_cfg df;
    static ce_ltft_cfg lt;
    static const char *const area[4] = { "prot", "ign", "gdi", "fuel2" };
    int i, j, diff = 0;

    ce_cfg_defaults(&a);
    ce_cfg_defaults(&b);
    ce_limp_cfg_defaults(&lc);
    ce_launch_cfg_defaults(&la);
    ce_trq_cfg_defaults(&tq);
    ce_nos_cfg_defaults(&nc);
    ce_als_cfg_defaults(&al);
    ce_tc_cfg_defaults(&tc);
    ce_dfco_cfg_defaults(&df);
    ce_ltft_cfg_defaults(&lt);
    la.trq = &tq;
    fx_ce_limp_cfg_sync(&b, &lc);
    fx_ce_launch_cfg_sync(&b, &la);
    fx_ce_nos_cfg_sync(&b, &nc);
    fx_ce_als_cfg_sync(&b, &al);
    fx_ce_tc_cfg_sync(&b, &tc);
    fx_ce_dfco_cfg_sync(&b, &df);
    fx_ce_ltft_cfg_sync(&b, &lt);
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
}

/* the staging, injection phase, short-term trim, lambda monitor, rolling launch and secondary injector settings of the factory tune
   are the defaults of the fuel2 libraries (port-fuel2's ce_*_cfg_defaults and ce_inj_cfg_defaults, rusEFI's setDefault* values;
   tests/fx_f2.c), as the tune stores them (the injector's lag table to the storage's 0.01 ms, the bins to 0.01 V and 0.1 kPa) */
void test_fxdef_f2(void)
{
    static ce_cfg a, b;
    static ce_stage_cfg sg;
    static ce_injph_cfg ip;
    static ce_stft_cfg st;
    static ce_lmon_cfg lm;
    static ce_roll_cfg rl;
    static ce_inj_cfg ij, iv;
    static const char *const area[2] = { "fuel2", "prot" };
    int i, j, diff = 0;

    ce_cfg_defaults(&a);
    ce_cfg_defaults(&b);
    ce_stage_cfg_defaults(&sg);
    ce_injph_cfg_defaults(&ip);
    ce_stft_cfg_defaults(&st);
    ce_lmon_cfg_defaults(&lm);
    ce_roll_cfg_defaults(&rl);
    fx_ce_stage_cfg_sync(&b, &sg);
    fx_ce_injph_cfg_sync(&b, &ip);
    fx_ce_stft_cfg_sync(&b, &st);
    fx_ce_lmon_cfg_sync(&b, &lm);
    fx_ce_roll_cfg_sync(&b, &rl);
    memset(pa, 0, sizeof(pa));
    memset(pb, 0, sizeof(pb));
    ce_cfg2_encode(&a, pa);
    ce_cfg2_encode(&b, pb);
    for (i = 0; i < 2; i++) {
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
    ce_inj_cfg_defaults(&ij, 1);
    ce_inj_configure_secondary(&iv, &a);
    FLT_EQ(iv.flow, ij.flow);
    for (i = 0; i < CE_INJ_LAG_BATT; i++)
        FLT_NEAR(iv.batt_bins[i], ij.batt_bins[i], 0.0051f);
    for (i = 0; i < CE_INJ_LAG_PRESS; i++) {
        FLT_NEAR(iv.press_bins[i], ij.press_bins[i], 0.051f);
        for (j = 0; j < CE_INJ_LAG_BATT; j++)
            FLT_NEAR(iv.lag[i][j], ij.lag[i][j], 0.0051f);
    }
}
