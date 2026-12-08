/* test_tws.c - the trigger library translated from rusEFI (ce_tw, ce_tws_*, ce_tdec).
 *
 * The full check against rusEFI is tests/triggers_test.sh (every trigger type, byte for
 * byte against the triggers.txt rusEFI's own test writes). This test runs the same work
 * inside the test binary so that its results (every angle and gap ratio, as float bits)
 * go into the digest: `./build.sh armtest` then proves the Cortex-M4 gives the same
 * shapes as the host, and so the same as rusEFI. It also pins a few values from
 * tests/fixtures/rusefi_triggers.txt directly. */
#include <string.h>
#include "t.h"
#include "ce_tw.h"
#include "ce_tws_init.h"
#include "ce_tdec.h"
#include "ce_tt.h"
#include "ce_fmath.h"

#define BITS_OK (sizeof(float) == 4 && sizeof(p_u32) == 4)
#define GAPLOG (CE_TW_MAX_PHASE * 6)

static ce_tw s;
static ce_tdec d;
static ce_tw_angles a;
static float gap[GAPLOG];
static p_bool gap_set[GAPLOG];

static void mix_f(float f)
{
    p_u32 u = 0;
    if (BITS_OK) {
        memcpy(&u, &f, 4);
        t_mix_u32(u);
    }
}

/* shape, sync point and angles of a type, as trigdump makes them; 0 if the shape is bad */
static int build(int type)
{
    int i;
    for (i = 0; i < GAPLOG; i++)
        gap_set[i] = P_FALSE;
    ce_tw_reset(&s);
    ce_tws_init(&s, type, CE_OM_CAM, 0, 0);
    d.ticks_per_s = 100000000UL;
    d.trigger_type = type;
    d.gap_log = gap;
    d.gap_log_set = gap_set;
    d.gap_log_n = GAPLOG;
    if (!s.def_error)
        (void)ce_tdec_find_sync(&d, &s);
    if (s.def_error)
        return 0;
    ce_tw_prepare_angles(&s, &a);
    return 1;
}

/* value * scale, rounded: how the fixture's printed decimals are compared */
static long dec(float v, float scale)
{
    return (long)ce_f2i_round(v * scale);
}

static void all_types(void)
{
    int type, i, good = 0;
    for (type = 1; type < CE_TT_COUNT; type++) {
        int ok = build(type);
        t_mix_u32((p_u32)type);
        t_mix_u32((p_u32)ok);
        if (!ok)
            continue;
        good++;
        t_mix_u32((p_u32)ce_tw_length(&s));
        t_mix_u32((p_u32)s.sync_index);
        mix_f(s.tdc_position);
        for (i = 0; i < ce_tw_length(&s); i++) {
            mix_f(a.a[i]);
            t_mix_u32((p_u32)gap_set[i]);
            if (gap_set[i])
                mix_f(gap[i]);
        }
    }
    /* rusEFI 4185dc5: every type from 1 to TT_UNUSED builds and syncs */
    EQ(good, CE_TT_COUNT - 1);
}

static void miata(void)
{
    /* TRIGGERTYPE 3 12 TT_MAZDA_MIATA_NA 5.18 */
    CHECK(build(CE_TT_MAZDA_MIATA_NA));
    EQ(ce_tw_length(&s), 12);
    EQ(dec(s.tdc_position, 100.0f), 518);
    EQ(s.gap_len, 2);
    EQ(s.sync_edge, CE_SE_BOTH);
    /* event 4 0 1 288.215820 4.007341 */
    NEAR(dec(a.a[4], 1000.0f), 288216, 1);
    CHECK(gap_set[4]);
    NEAR(dec(gap[4], 1.0e6f), 4007341, 1);
    /* event 0 0 0 0.000000 0.331595 */
    NEAR(dec(gap[0], 1.0e6f), 331595, 1);
    CHECK(!gap_set[1]);

    /* TRIGGERTYPE 33 16 TT_MIATA_VVT 715.00: the NB2 crank, its own sync rule */
    CHECK(build(CE_TT_MIATA_VVT));
    EQ(ce_tw_length(&s), 16);
    EQ(dec(s.tdc_position, 100.0f), 71500);
    EQ(s.mode, CE_OM_SYM_CRANK);
    /* event 2 0 1 110.000000 1.571429 */
    NEAR(dec(a.a[2], 1000.0f), 110000, 1);
    NEAR(dec(gap[2], 1.0e6f), 1571429, 1);

    /* TRIGGERTYPE 43 6 TT_VVT_MIATA_NB 0.00: the NB cam */
    CHECK(build(CE_TT_VVT_MIATA_NB));
    EQ(ce_tw_length(&s), 6);
    /* event 2 0 1 319.000000 0.886111 */
    NEAR(dec(a.a[2], 1000.0f), 319000, 1);
    NEAR(dec(gap[2], 1.0e6f), 886111, 1);
}

/* the decoder on a moving engine: the NA trigger at 1000 rpm syncs at the sync point,
   then reports every event index in order; a stall loses sync */
static void decoder(void)
{
    int i, n, synced_at = -1;
    p_u32 idx = 0, want = 0;
    p_bool order_ok = P_TRUE;

    CHECK(build(CE_TT_MAZDA_MIATA_NA));
    ce_tdec_reset(&d);
    d.ticks_per_s = 1000000UL;            /* 1 MHz */
    d.rpm = 1000.0f;
    n = ce_tw_size(&s);
    /* 1000 rpm: a 720 degree cycle is 120 ms; feed 4 cycles at that speed */
    for (i = 0; i < 4 * n; i++) {
        int st = i % n, pv = (st + n - 1) % n, w;
        p_u32 t = (p_u32)ce_f2i(120000.0f * ((float)(i / n) + s.switch_time[st])) + 1000u;
        for (w = 0; w < CE_TW_WHEELS; w++) {
            int cur = ce_tw_channel_state(&s, w, st), ev;
            if (ce_tw_channel_state(&s, w, pv) == cur)
                continue;
            ev = (w ? 2 : 0) + (cur == CE_TV_RISE ? 1 : 0);
            if (ce_tdec_event(&d, &s, ev, t, &idx)) {
                if (synced_at < 0) {
                    synced_at = i;
                    want = idx;
                } else if (idx != want) {
                    order_ok = P_FALSE;
                }
                want = (idx + 1u) % (p_u32)n;
            }
        }
    }
    /* the first gap after start-up is unknown (0), so the gap pattern first completes in
       the second cycle: at the shape's sync point, as rusEFI's own search finds it */
    EQ(synced_at, s.sync_index + n);
    CHECK(order_ok);
    EQ(d.total_errors, 0);
    CHECK(d.sync_counter >= 2);
    t_mix_u32(d.last_rev);
    EQ(d.last_rev, 120000);

    /* a stall: the next edge 2 s later is not synced */
    CHECK(!ce_tdec_event(&d, &s, CE_EV_PRIMARY_RISE, d.prev_time + 2000000u, &idx));
    CHECK(!d.synced);
}

/* TT_TOOTHED_WHEEL (0) takes its tooth counts from the tune and is not in rusEFI's export;
   as 60-2 it is the same call as TT_TOOTHED_WHEEL_60_2, which the export checks */
static void custom_wheel(void)
{
    static ce_tw_angles a0;
    int i, len, sync, same = 1;

    ce_tw_reset(&s);
    ce_tws_init(&s, CE_TT_TOOTHED_WHEEL, CE_OM_CAM, 60, 2);
    d.trigger_type = CE_TT_TOOTHED_WHEEL;
    CHECK(!s.def_error);
    (void)ce_tdec_find_sync(&d, &s);
    CHECK(!s.def_error);
    ce_tw_prepare_angles(&s, &a0);
    len = ce_tw_length(&s);
    sync = s.sync_index;
    CHECK(build(CE_TT_TOOTHED_WHEEL_60_2));
    EQ(len, ce_tw_length(&s));
    EQ(sync, s.sync_index);
    for (i = 0; i < len; i++)
        if (!(a0.a[i] >= a.a[i] && a0.a[i] <= a.a[i]))
            same = 0;
    CHECK(same);
    /* no teeth is a shape error, not a crash */
    ce_tw_reset(&s);
    ce_tws_init(&s, CE_TT_TOOTHED_WHEEL, CE_OM_CAM, 0, 0);
    CHECK(s.def_error);
}

void test_tws(void)
{
    all_types();
    miata();
    decoder();
    custom_wheel();
}
