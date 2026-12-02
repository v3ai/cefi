/* bench.c - cost of one trigger tooth in the engine core, in instructions.
 *
 * Runs a 12-cylinder coil-on-plug, sequential-fuel engine on a 60-2 wheel with a cam
 * tooth at 8000 rpm and times ce_engine_edge() with the SysTick counter. Built for the
 * Cortex-M4 and run in QEMU with -icount shift=0, one instruction takes one
 * nanosecond of virtual time and SysTick counts that time. The ticks per instruction
 * are calibrated on a block of nops first, so the result is in instructions.
 * Run it with ./build.sh bench. Not part of the firmware or the tests. */
#include <stdio.h>
#include <string.h>
#include "ce_engine.h"

#define SYST_CSR  (*(volatile unsigned long *)0xE000E010UL)
#define SYST_RVR  (*(volatile unsigned long *)0xE000E014UL)
#define SYST_CVR  (*(volatile unsigned long *)0xE000E018UL)

#define NTOOTH 58
#define MAXEDGE (2 * NTOOTH * 2 + 4)
#define US_CYCLE 15000UL                /* 8000 rpm */
#define T_START 1000000UL

typedef struct { p_s32 ang; int ch, lvl; } edge;

static ce_cfg cfg;
static ce_engine eng;
static edge pat[MAXEDGE];
static int npat;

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

static void add_edge(p_s32 ang, int ch, int lvl)
{
    int j = npat++;

    while (j > 0 && pat[j - 1].ang > ang) {
        pat[j] = pat[j - 1];
        j--;
    }
    pat[j].ang = ang;
    pat[j].ch = ch;
    pat[j].lvl = lvl;
}

static void build_pattern(void)
{
    int k, r;
    p_s32 a;

    for (r = 0; r < 2; r++)
        for (k = 0; k < NTOOTH; k++) {
            a = 2000 + (p_s32)k * CE_REV / 60 + (p_s32)r * CE_REV;
            add_edge(a, 0, 1);
            add_edge(a + CE_REV / 60 / 2, 0, 0);
        }
    add_edge(30000, 1, 1);
    add_edge(32000, 1, 0);
}

static void set_order(void)
{
    static const unsigned char order[12] = { 1, 7, 5, 11, 3, 9, 6, 12, 2, 8, 4, 10 };
    int i;

    memset(cfg.firing_order, 0, sizeof(cfg.firing_order));
    for (i = 0; i < 12; i++)
        cfg.firing_order[i] = order[i];
}

int main(void)
{
    p_u16 adc[CE_NAN];
    p_u32 now, next_slow = T_START, t, te;
    unsigned long t0, t1, cal, cost = 0, teeth = 0;
    ce_act a;
    int i, pi = 0, cyc = 0, r;

    SYST_RVR = 0xFFFFFFUL;
    SYST_CVR = 0;
    SYST_CSR = 5;                       /* enabled, processor clock, no interrupt */
    nops_1000();                        /* let the counter load */

    t0 = ticks();
    for (i = 0; i < 20; i++)
        nops_1000();
    cal = (ticks() - t0) & 0xFFFFFFUL;                 /* ticks for about 20000 instructions */

    ce_cfg_defaults(&cfg);
    cfg.ase_time = 0;
    cfg.rev_limit = 12000;              /* the default limits would cut the fuel at 8000 rpm */
    for (i = 0; i < 8; i++)
        cfg.clt_rev[i] = 12000;
    cfg.dfco_on = 0;
    cfg.trigger_type = CE_TRIG_WHEEL;
    cfg.trig_teeth = 60;
    cfg.trig_missing = 2;
    cfg.trig_on_cam = 0;
    cfg.trig_cam = 1;
    cfg.trigger_offset = 200;
    cfg.cam_sync_angle = 3000;
    cfg.cylinders = 12;
    set_order();
    cfg.ign_mode = CE_IGN_COP;
    cfg.inj_mode = CE_INJ_SEQ;
    if (ce_cfg_check(&cfg)) {
        printf("bench: tune refused: %s\n", ce_cfg_check(&cfg));
        return 2;
    }
    memset(adc, 0, sizeof(adc));
    adc[CE_AN_VBAT] = 2968u;
    adc[CE_AN_VIGN] = 2968u;
    adc[CE_AN_MAP] = 363u;
    adc[CE_AN_CLT] = 416u;
    adc[CE_AN_IAT] = 1748u;
    adc[CE_AN_TPS] = 398u;
    build_pattern();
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
        if (cyc >= 20 && r == CE_TRIG_TOOTH && eng.trig.sync == CE_SYNC_FULL) {
            cost += (t1 - t0) & 0xFFFFFFUL;
            teeth++;
        }
        if (++pi == npat) {
            pi = 0;
            cyc++;
        }
    }
    printf("sync=%d rpm=%lu\n", eng.trig.sync, (unsigned long)eng.rpm);
    printf("fuel_cut=%d status=%lx revlim=%d lam_cut=%d ob=%d key=%d tune=%d\n", (int)eng.cur.fuel_cut, (unsigned long)eng.status, (int)eng.revlim, (int)eng.lam_cut, (int)eng.ob_cut, (int)eng.key_on, (int)eng.tune_ok);
    printf("teeth=%lu ticks=%lu calib=%lu\n", teeth, cost, cal);
    if (teeth && cal)
        printf("instructions per tooth: %lu\n", (unsigned long)((p_u64)cost * 20000u / cal / teeth));
    return 0;
}
