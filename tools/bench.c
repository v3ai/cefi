/* bench.c - cost of one trigger tooth in the engine core, in instructions.
 *
 * Runs engines at 8000 rpm and times ce_engine_edge() with the SysTick counter: a
 * 12-cylinder coil-on-plug, sequential-fuel engine on a 60-2 wheel with a cam tooth (the
 * reference case), then the same wheels, a Subaru 36-2-2-2 and the Miata NA through
 * cefi's own decoders and through rusEFI's shapes and decoder (CE_TRIG_RUSEFI), tooth
 * for tooth. Also the one-off cost of setting up a rusEFI shape (building it and finding
 * its sync point), which runs when the engine core is (re)initialised, never per tooth.
 * Built for the Cortex-M4 and run in QEMU with -icount shift=0, one instruction takes one
 * nanosecond of virtual time and SysTick counts that time. The ticks per instruction
 * are calibrated on a block of nops first, so the result is in instructions.
 * Run it with ./build.sh bench. Not part of the firmware or the tests. */
#include <stdio.h>
#include <string.h>
#include "ce_engine.h"
#include "ce_trigrf.h"
#include "ce_trigtab.h"
#include "ce_tt.h"

#define SYST_CSR  (*(volatile unsigned long *)0xE000E010UL)
#define SYST_RVR  (*(volatile unsigned long *)0xE000E014UL)
#define SYST_CVR  (*(volatile unsigned long *)0xE000E018UL)

#define MAXEDGE (2 * CE_TW_MAX_PHASE)
#define US_CYCLE 15000UL                /* 8000 rpm */
#define T_START 1000000UL

static ce_cfg cfg;
static ce_engine eng;
static ce_trig scratch;
static ce_stim_pat sp;
static ce_stim_edge pat[MAXEDGE];
static int npat;
static unsigned long cal;

static unsigned long ticks(void)
{
    return (0xFFFFFFUL - SYST_CVR) & 0xFFFFFFUL;   /* counts down from the reload value */
}

#define N10 "nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n"
#define N100 N10 N10 N10 N10 N10 N10 N10 N10 N10 N10

static void nops_1000(void)
{
    __asm__ volatile (N100 N100 N100 N100 N100 N100 N100 N100 N100 N100);
}

static unsigned long instr(unsigned long t)
{
    return cal ? (unsigned long)((p_u64)t * 20000u / cal) : 0UL;
}

static void set_order(int n)
{
    static const unsigned char order12[12] = { 1, 7, 5, 11, 3, 9, 6, 12, 2, 8, 4, 10 };
    static const unsigned char order4[4] = { 1, 3, 4, 2 };
    int i;

    memset(cfg.firing_order, 0, sizeof(cfg.firing_order));
    for (i = 0; i < n; i++)
        cfg.firing_order[i] = n == 12 ? order12[i] : order4[i];
    cfg.cylinders = (p_u8)n;
}

/* the factory tune, made to run at 8000 rpm */
static void base(int cyl, int seq)
{
    int i;

    ce_cfg_defaults(&cfg);
    cfg.ase_time = 0;
    cfg.rev_limit = 12000;              /* the default limits would cut the fuel at 8000 rpm */
    for (i = 0; i < 8; i++)
        cfg.clt_rev[i] = 12000;
    cfg.dfco_on = 0;
    set_order(cyl);
    cfg.ign_mode = seq ? CE_IGN_COP : CE_IGN_WASTED;
    cfg.inj_mode = seq ? CE_INJ_SEQ : CE_INJ_BATCH;
}

static void take(void)
{
    int i;

    for (i = 0; i < sp.n && i < MAXEDGE; i++)
        pat[i] = sp.e[i];
    npat = i;
}

/* the edges of a rusEFI shape, from the library, at trigger_offset off (cdeg) */
static void lib_pattern(int type, int on_cam, p_s32 off)
{
    ce_trig_init(&scratch, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    ce_trig_rusefi(&scratch, type, on_cam, 0, 0);
    npat = ce_trigrf_edges(&scratch, off, pat, MAXEDGE);
    if (npat < 0)
        npat = 0;
}

static void add_edge(p_s32 ang, int ch, int lvl)
{
    int j = npat;

    if (npat >= MAXEDGE)
        return;
    npat++;
    while (j > 0 && pat[j - 1].ang > ang) {
        pat[j] = pat[j - 1];
        j--;
    }
    pat[j].ang = ang;
    pat[j].ch = ch;
    pat[j].lvl = lvl;
}

/* a cam on channel 1: a rusEFI cam shape (type) with its sync event `after` cdeg past
   the crank shape's sync point (the crank pattern must be lib_pattern's, at off); type
   < 0: one tooth there */
static void lib_cam(int type, p_s32 off, p_s32 after)
{
    static ce_trig cam;
    static ce_stim_edge ce[MAXEDGE];
    p_s32 at = ce_wrap(ce_trigrf_phase(&scratch.rf, 0) + off + after, CE_CYCLE);
    int i, n;

    if (type < 0) {
        add_edge(at, 1, 1);
        add_edge(ce_wrap(at + 2000L, CE_CYCLE), 1, 0);
        return;
    }
    ce_trig_init(&cam, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    ce_trig_rusefi(&cam, type, 1, 0, 0);
    n = ce_trigrf_edges(&cam, at - ce_trigrf_phase(&cam.rf, 0), ce, MAXEDGE);
    for (i = 0; i < n; i++)
        add_edge(ce[i].ang, 1, ce[i].lvl);
}

static void run_case(const char *what)
{
    p_u16 adc[CE_NAN];
    p_u32 now, next_slow = T_START, t, te;
    unsigned long t0, t1, cost = 0, teeth = 0, ccost = 0, cams = 0;
    const char *why = ce_cfg_check(&cfg);
    ce_act a;
    int pi = 0, cyc = 0, r;

    if (why || npat == 0) {
        printf("%-40s not run: %s\n", what, why ? why : "no edges");
        return;
    }
    memset(adc, 0, sizeof(adc));
    adc[CE_AN_VBAT] = 2968u;
    adc[CE_AN_VIGN] = 2968u;
    adc[CE_AN_MAP] = 363u;
    adc[CE_AN_CLT] = 416u;
    adc[CE_AN_IAT] = 1748u;
    adc[CE_AN_TPS] = 398u;
    ce_engine_init(&eng, &cfg);

    /* 40 cycles at 8000 rpm; the last 20 are counted */
    while (cyc < 40) {
        p_s32 ea = cyc * CE_CYCLE + pat[pi].ang;

        te = (p_u32)(T_START + 5000UL + (unsigned long)((p_u64)(p_u32)ea * US_CYCLE / (p_u64)CE_CYCLE));
        for (;;) {
            if (ce_q_next(&eng.q, &t) && !ce_time_before(te, t) && !ce_time_before(next_slow, t)) {
                ce_q_pop_due(&eng.q, t, &a);
            } else if (!ce_time_before(te, next_slow)) {
                now = next_slow;
                ce_engine_slow(&eng, (now - (p_u32)T_START) / 1000u, now, adc);
                ce_engine_publish(&eng, now);
                ce_engine_stall(&eng, now);
                next_slow += 1000u;
            } else {
                break;
            }
        }
        t0 = ticks();
        r = ce_engine_edge(&eng, pat[pi].ch, pat[pi].lvl, te);
        t1 = ticks();
        if (cyc >= 20 && r == CE_TRIG_TOOTH && eng.trig.sync != CE_SYNC_NONE) {
            cost += (t1 - t0) & 0xFFFFFFUL;
            teeth++;
        } else if (cyc >= 20 && pat[pi].ch == 1) {
            ccost += (t1 - t0) & 0xFFFFFFUL;
            cams++;
        }
        if (++pi == npat) {
            pi = 0;
            cyc++;
        }
    }
    printf("%-40s sync=%d rpm=%lu teeth/cycle=%lu", what, eng.trig.sync, (unsigned long)eng.rpm,
           teeth / 20u);
    if (teeth)
        printf(" instructions/tooth=%lu", instr(cost) / teeth);
    if (cams)
        printf(" /cam edge=%lu", instr(ccost) / cams);
    printf("\n");
}

/* setting up a rusEFI shape: building it and finding its sync point */
static void init_cost(int type)
{
    unsigned long t0, t1;

    ce_trig_init(&scratch, CE_TRIG_RUSEFI, 0, 0, 0, 0);
    t0 = ticks();
    ce_trig_rusefi(&scratch, type, 0, 0, 0);
    t1 = ticks();
    printf("set-up of %-30s %lu instructions (%d events per cycle)\n", ce_tt_name(type),
           instr((t1 - t0) & 0xFFFFFFUL), scratch.rf.len);
}

int main(void)
{
    unsigned long t0;
    int i;

    SYST_RVR = 0xFFFFFFUL;
    SYST_CVR = 0;
    SYST_CSR = 5;                       /* enabled, processor clock, no interrupt */
    nops_1000();                        /* let the counter load */

    t0 = ticks();
    for (i = 0; i < 20; i++)
        nops_1000();
    cal = (ticks() - t0) & 0xFFFFFFUL;                 /* ticks for about 20000 instructions */
    printf("calibration: %lu ticks per 20000 instructions\n", cal);

    /* the reference: 12 cylinders COP/seq, 60-2 crank wheel + one-tooth cam */
    base(12, 1);
    cfg.trigger_type = CE_TRIG_WHEEL;
    cfg.trig_teeth = 60;
    cfg.trig_missing = 2;
    cfg.trig_cam = 1;
    cfg.trigger_offset = 200;
    cfg.cam_sync_angle = 3000;
    (void)ce_stim_pat_wheel(&sp, 60, 2, 0, 2000, 30000, 0);
    take();
    run_case("cefi 60-2 + cam, 12 cyl COP/seq");

    /* the same through rusEFI's 60-2 and its cam side (ce_tcam, one-tooth cam) */
    base(12, 1);
    cfg.trigger_type = CE_TRIG_RUSEFI;
    cfg.trig_rusefi = CE_TT_TOOTHED_WHEEL_60_2;
    cfg.trigger_offset = 200;
    cfg.vvt_cam_in1 = 1;
    cfg.vvt_cam_mode1 = CE_VVT_SINGLE_TOOTH;
    lib_pattern(CE_TT_TOOTHED_WHEEL_60_2, 0, 2000);
    lib_cam(-1, 2000, 28000);
    run_case("rusEFI 60-2 + cam, 12 cyl COP/seq");

    /* 60-2 on the cam, 12 cylinders COP/seq */
    base(12, 1);
    cfg.trigger_type = CE_TRIG_WHEEL;
    cfg.trig_teeth = 60;
    cfg.trig_missing = 2;
    cfg.trig_on_cam = 1;
    cfg.trigger_offset = 200;
    (void)ce_stim_pat_wheel(&sp, 60, 2, 1, 2000, -1, 0);
    take();
    run_case("cefi 60-2 on cam, 12 cyl COP/seq");
    base(12, 1);
    cfg.trigger_type = CE_TRIG_RUSEFI;
    cfg.trig_rusefi = CE_TT_TOOTHED_WHEEL_60_2;
    cfg.trig_rf_cam = 1;
    cfg.trigger_offset = 200;
    lib_pattern(CE_TT_TOOTHED_WHEEL_60_2, 1, 2000);
    run_case("rusEFI 60-2 on cam, 12 cyl COP/seq");

    /* 60-2 crank only, 4 cylinders wasted/batch */
    base(4, 0);
    cfg.trigger_type = CE_TRIG_WHEEL;
    cfg.trig_teeth = 60;
    cfg.trig_missing = 2;
    cfg.trigger_offset = 200;
    (void)ce_stim_pat_wheel(&sp, 60, 2, 0, 2000, -1, 0);
    take();
    run_case("cefi 60-2 crank, 4 cyl wasted/batch");
    base(4, 0);
    cfg.trigger_type = CE_TRIG_RUSEFI;
    cfg.trig_rusefi = CE_TT_TOOTHED_WHEEL_60_2;
    cfg.trigger_offset = 200;
    lib_pattern(CE_TT_TOOTHED_WHEEL_60_2, 0, 2000);
    run_case("rusEFI 60-2 crank, 4 cyl wasted/batch");

    /* Subaru 36-2-2-2 crank, 4 cylinders wasted/batch: cefi's table shape, rusEFI's */
    base(4, 0);
    cfg.trigger_type = CE_TRIG_SHAPE;
    cfg.trig_shape = CE_SHAPE_SUBARU_36_2_2_2;
    cfg.trigger_offset = -800;
    lib_pattern(CE_TT_36_2_2_2, 0, -8000);
    run_case("cefi table 36-2-2-2, 4 cyl wasted/batch");
    base(4, 0);
    cfg.trigger_type = CE_TRIG_RUSEFI;
    cfg.trig_rusefi = CE_TT_36_2_2_2;
    cfg.trigger_offset = -800;
    lib_pattern(CE_TT_36_2_2_2, 0, -8000);
    run_case("rusEFI 36-2-2-2, 4 cyl wasted/batch");

    /* Miata NA, 4 cylinders COP/seq: cefi's NA decoder, rusEFI's NA shape */
    base(4, 1);
    ce_stim_pat_na(&sp);
    take();
    run_case("cefi Miata NA, 4 cyl COP/seq");
    base(4, 1);
    cfg.trigger_type = CE_TRIG_RUSEFI;
    cfg.trig_rusefi = CE_TT_MAZDA_MIATA_NA;
    lib_pattern(CE_TT_MAZDA_MIATA_NA, 0, (p_s32)cfg.trigger_offset * 10);
    run_case("rusEFI Miata NA, 4 cyl COP/seq");

    /* Miata NB2, 4 cylinders COP/seq: cefi's NB decoder, rusEFI's TT_MIATA_VVT crank with
       the VVT_MIATA_NB cam (symmetrical: no position before the cam) */
    base(4, 1);
    cfg.trigger_type = CE_TRIG_NB;
    ce_stim_pat_nb(&sp, (p_s32)cfg.cam_sync_angle * 10, 0);
    take();
    run_case("cefi Miata NB, 4 cyl COP/seq");
    base(4, 1);
    cfg.trigger_type = CE_TRIG_RUSEFI;
    cfg.trig_rusefi = CE_TT_MIATA_VVT;
    cfg.vvt_cam_in1 = 1;
    cfg.vvt_cam_mode1 = CE_VVT_MIATA_NB;
    lib_pattern(CE_TT_MIATA_VVT, 0, (p_s32)cfg.trigger_offset * 10);
    lib_cam(CE_TT_VVT_MIATA_NB, (p_s32)cfg.trigger_offset * 10, 9000);
    run_case("rusEFI NB2 crank + cam, 4 cyl COP/seq");

    init_cost(CE_TT_TOOTHED_WHEEL_60_2);
    init_cost(CE_TT_36_2_2_2);
    init_cost(CE_TT_MAZDA_MIATA_NA);
    init_cost(CE_TT_RENIX_66_2_2_2);
    return 0;
}
