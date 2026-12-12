/* test_trigio.c - trigger input/output infrastructure: the trigger emulator (ce_temu), four
 * cam inputs through the engine's trigger (ce_trigrf_cam_edge), the ADC-sampled VR input
 * (ce_tadc), the comparator VR input (ce_tcomp), the VR threshold PWM (ce_vrpwm), the engine
 * sniffer (ce_wchart), the trigger scope (ce_tscope) and the logic analyzer (ce_logan).
 *
 * Translated where rusEFI has a unit test (4185dc5, (C) rusEFI contributors, GPL v3):
 *   unit_tests/tests/test_engine_sniffer.cpp   publishIfFullWhileQueued
 *   unit_tests/tests/trigger/test_quad_cam.cpp testQuadCamInput, through the engine's trigger
 *     (tests/test_tcam.c has it on the cam side alone)
 * For the rest rusEFI has none (the emulator, vr_pwm, the comparator, the scope and the
 * logic analyzer have no unit test; rusEFI's ADC test reads a 1 MB recording: it is
 * tests/trigadc_test.sh, run by ./build.sh test). Those tests check the translated
 * code against numbers worked out by hand from rusEFI's source, noted at each check. */
#include <string.h>
#include "t.h"
#include "ce_temu.h"
#include "ce_math.h"
#include "ce_trig.h"
#include "ce_trigrf.h"
#include "ce_tt.h"
#include "ce_tws_init.h"
#include "ce_tdec.h"
#include "ce_tadc.h"
#include "ce_tcomp.h"
#include "ce_vrpwm.h"
#include "ce_wchart.h"
#include "ce_tscope.h"
#include "ce_bigbuf.h"
#include "ce_logan.h"
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_trigio.h"
#include "ce_engine.h"
#include "ce_trigio.h"
#include "ce_fmath.h"

static ce_trig T;
static ce_temu M;

static void mix_f(float f)
{
    p_u32 u = 0;
    if (sizeof(float) == 4) {
        memcpy(&u, &f, 4);
        t_mix_u32(u);
    }
}

static ce_trigchk_scratch chk_scr;   /* ce_trigrf_check builds in a scratch (the firmware lends the big buffer) */

static void cam_cfg(ce_tcam_cfg *k)
{
    memset(k, 0, sizeof(*k));
    k->pos_2jz = 95;                      /* rusEFI defaults */
    k->prec_2jz = 40;
    k->cranking_rpm = 550.0f;
}

/* ---------------------------------------------------------------- the emulator */

/* run the emulator up to `until`, feeding its changes to the trigger */
static p_u32 play(ce_temu *m, ce_trig *t, p_u32 until)
{
    p_u32 when, last = 0u;
    ce_temu_ev ev[CE_TEMU_MAX_EVENTS];
    int n, i;

    while (ce_temu_next(m, &when) && !ce_time_before(until, when)) {
        last = when;
        n = ce_temu_step(m, when, ev, CE_TEMU_MAX_EVENTS);
        for (i = 0; i < n; i++)
            (void)ce_temu_feed_trig(t, &ev[i]);
    }
    return last;
}

/* the 60-2 waveform at 1500 rpm: one trigger cycle is one crank turn, 40000 us; every
   change falls at its angle's fraction of the cycle (PwmConfig getNextSwitchTimeNt) */
static void temu_timing(void)
{
    ce_tw s;
    ce_tdec d;
    ce_temu_ev ev[CE_TEMU_MAX_EVENTS];
    int i, n, cycle, bad = 0, count = 0, rises = 0;
    p_u32 start = 5000000UL, when;
    const int len = 116;

    ce_tw_reset(&s);
    ce_tws_init(&s, CE_TT_TOOTHED_WHEEL_60_2, CE_OM_CRANK, 0, 0);
    memset(&d, 0, sizeof(d));
    d.ticks_per_s = 100000000UL;
    d.trigger_type = CE_TT_TOOTHED_WHEEL_60_2;
    (void)ce_tdec_find_sync(&d, &s);
    EQ(ce_tw_size(&s), len);

    ce_temu_init(&M, &s, 0, 0);
    EQ(ce_temu_set_rpm(&M, 1500, start), 0);
    EQ(ce_temu_set_rpm(&M, 30001, start), -1);
    EQ(ce_temu_set_rpm(&M, -1, start), -1);
    CHECK(!ce_temu_next(&M, &when));          /* not started */
    ce_temu_start(&M, P_FALSE, start);
    CHECK(ce_temu_next(&M, &when));
    EQ(when, start);
    /* the first call of a cycle fires the last state of the shape (rusEFI's callback
       state index is offset by one), at the cycle start */
    n = ce_temu_step(&M, start, ev, CE_TEMU_MAX_EVENTS);
    EQ(n, 1);
    EQ(ev[0].time, start);
    EQ(ev[0].channel, 0);
    EQ(ev[0].wheel, 0);
    EQ(ev[0].input, 0);
    EQ(ev[0].rise, ce_tw_channel_state(&s, 0, len - 1));
    count = 1;
    /* three cycles: every change, in order, at angle / 360 of the 40000 us */
    for (cycle = 0; cycle < 3; cycle++) {
        for (i = 0; i < len; i++) {
            p_u32 want;
            p_bool lvl;
            CHECK(ce_temu_next(&M, &when));
            n = ce_temu_step(&M, when, ev, CE_TEMU_MAX_EVENTS);
            if (n != 1) {
                bad++;
                continue;
            }
            count++;
            if (ev[0].rise)
                rises++;
            /* the event of state i falls at the shape's switch time of state i */
            want = start + (p_u32)ce_f2u(((float)cycle + s.switch_time[i]) * 40000.0f);
            if (cycle == 0 && i == 0)
                want = start + (p_u32)ce_f2u(s.switch_time[0] * 40000.0f);
            if (ev[0].time != want)
                bad++;
            lvl = ce_tw_channel_state(&s, 0, i) != 0;
            if (ev[0].rise != lvl)
                bad++;
            /* and at the angle's fraction of the turn, within the rounding of the float */
            if (i < len - 1) {
                float ang = ce_tw_angle(&s, i);
                p_u32 near_us = start + (p_u32)ce_f2u((ang / ce_tw_cycle_duration(&s) +
                                                       (float)cycle) * 40000.0f);
                p_u32 diff = ev[0].time > near_us ? ev[0].time - near_us : near_us - ev[0].time;
                if (diff > 2u)
                    bad++;
            }
        }
    }
    EQ(bad, 0);
    EQ(count, 3 * len + 1);
    EQ(rises, 3 * len / 2);                   /* 60-2: as many rises as falls */
    EQ(M.events, (p_u32)count);
    t_mix_u32((p_u32)count);
    t_mix_u32(ev[0].time);
    /* the pin level follows the changes */
    EQ(ce_temu_level(&M, 0, 0), ev[0].rise);
    /* stopped: nothing is due */
    ce_temu_stop(&M);
    CHECK(!ce_temu_next(&M, &when));
}

/* rpm 0 pauses the signal, a new rpm starts it again at a cycle start; the period of a
   running cycle is not cut short by a speed change */
static void temu_rpm(void)
{
    ce_tw s;
    ce_tdec d;
    ce_temu_ev ev[CE_TEMU_MAX_EVENTS];
    p_u32 when, t0 = 1000000UL, last;
    int n, total = 0;

    ce_tw_reset(&s);
    ce_tws_init(&s, CE_TT_TOOTHED_WHEEL_60_2, CE_OM_CRANK, 0, 0);
    memset(&d, 0, sizeof(d));
    d.ticks_per_s = 100000000UL;
    d.trigger_type = CE_TT_TOOTHED_WHEEL_60_2;
    (void)ce_tdec_find_sync(&d, &s);
    ce_temu_init(&M, &s, 0, 0);
    ce_temu_start(&M, P_FALSE, t0);               /* rpm 0: nothing plays yet */
    CHECK(!ce_temu_next(&M, &when));
    EQ(ce_temu_set_rpm(&M, 600, t0), 0);
    CHECK(ce_temu_next(&M, &when));
    /* 600 rpm: 100000 us a turn; run one turn */
    while (ce_temu_next(&M, &when) && ce_time_before(when, t0 + 100000UL)) {
        n = ce_temu_step(&M, when, ev, CE_TEMU_MAX_EVENTS);
        total += n;
    }
    EQ(total, 116 + 1 - 1);                       /* the cycle start's state, then 115 more */
    /* faster: the running cycle keeps its period, the next one runs at the new */
    EQ(ce_temu_set_rpm(&M, 1200, t0 + 100000UL), 0);
    last = 0u;
    total = 0;
    while (ce_temu_next(&M, &when) && ce_time_before(when, t0 + 250000UL)) {
        n = ce_temu_step(&M, when, ev, CE_TEMU_MAX_EVENTS);
        total += n;
        last = when;
    }
    CHECK(total > 116);
    CHECK(last > t0 + 100000UL);
    /* stop the signal: nothing is due; start it: it plays again */
    EQ(ce_temu_set_rpm(&M, 0, last), 0);
    CHECK(!ce_temu_next(&M, &when));
    EQ(ce_temu_set_rpm(&M, 600, last + 5000UL), 0);
    CHECK(ce_temu_next(&M, &when));
    EQ(when, last + 5000UL);
    t_mix_u32((p_u32)total);
    t_mix_u32(last);
}

/* self-stimulation: 60-2 on the crank and a one-tooth cam, both played by the emulator,
   into the engine's own trigger: sync, rpm, the engine phase, the cam position */
static void temu_self(void)
{
    ce_tcam_cfg k;
    p_u32 now, end;
    int i;

    cam_cfg(&k);
    k.mode[0] = CE_VVT_SINGLE_TOOTH;
    k.present[0] = P_TRUE;
    k.offset[0] = 100.0f;
    memset(&T, 0, sizeof(T));
    ce_trig_init(&T, CE_TRIG_RUSEFI, 0L, 0L, 0, 0);
    EQ(ce_trig_rusefi(&T, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0), 0);
    ce_trigrf_cams(&T, &k, 4);
    ce_temu_init_trig(&M, &T);
    CHECK(M.ch[0].active);
    CHECK(M.ch[1].active);                       /* the cam shape of cam position 1 */
    CHECK(!M.ch[2].active);
    EQ(ce_temu_set_rpm(&M, 1500, 1000000UL), 0);
    ce_temu_start(&M, P_TRUE, 1000000UL);
    end = 1000000UL + 3000000UL;
    now = play(&M, &T, end);
    CHECK(now > end - 100000UL);
    NEAR(ce_trig_rpm(&T), 1500, 2);
    EQ(T.sync, CE_SYNC_FULL);
    CHECK(ce_tcam_phase_synced(&T.rf.cam));
    EQ(T.errors, 0);
    CHECK(T.rf.cam.rise[0] > 10u);               /* the cam wheel came in as cam input 1 */
    {
        p_s32 deg10 = 0;
        CHECK(ce_trigrf_vvt(&T, 0, now, &deg10));
        t_mix_u32((p_u32)deg10);
    }
    /* faster: the decoder follows (rpm 3000 after a few cycles), the phase stays */
    EQ(ce_temu_set_rpm(&M, 3000, now), 0);
    for (i = 0; i < 4; i++)
        now = play(&M, &T, now + 500000UL);
    NEAR(ce_trig_rpm(&T), 3000, 3);
    EQ(T.sync, CE_SYNC_FULL);
    t_mix_u32(T.teeth);
    t_mix_u32(T.rf.cam.phase_resyncs);
    /* a crank-only emulator (no cam shape for an inactive mode) plays on its own: half
       sync on a 60-2 crank */
    cam_cfg(&k);
    ce_trigrf_cams(&T, &k, 4);
    ce_temu_init_trig(&M, &T);
    CHECK(!M.ch[1].active);
    EQ(ce_temu_set_rpm(&M, 1500, now), 0);
    ce_temu_start(&M, P_TRUE, now);
    now = play(&M, &T, now + 2000000UL);
    NEAR(ce_trig_rpm(&T), 1500, 2);
    EQ(T.sync, CE_SYNC_HALF);
}

/* ---------------------------------------------------------------- four cam inputs */

/* TEST(trigger, testQuadCamInput) (test_quad_cam.cpp) through the engine's trigger: a half
   moon on the crank, four cam inputs in VVT_SINGLE_TOOTH, the same position first, then
   each 1 ms later than the one before. rusEFI's -80.2 base position is for its
   globalTriggerAngleOffset of -37 at 2400 rpm. */
static void quad_cam_trig(void)
{
    ce_tcam_cfg k;
    p_u32 now = 1000000UL;
    p_s32 d0, d1, d2, d3, base;
    int i, a;
    float one_ms_deg;
    p_s32 got[4];

    cam_cfg(&k);
    k.mode[0] = CE_VVT_SINGLE_TOOTH;
    k.mode[1] = CE_VVT_SINGLE_TOOTH;
    for (i = 0; i < 4; i++)
        k.present[i] = P_TRUE;
    memset(&T, 0, sizeof(T));
    /* trigger_offset is rusEFI's globalTriggerAngleOffset, sign reversed, in cdeg */
    ce_trig_init(&T, CE_TRIG_RUSEFI, 3700L, 0L, 0, 0);
    EQ(ce_trig_rusefi(&T, CE_TT_HALF_MOON, 0, 0, 0), 0);
    ce_trigrf_cams(&T, &k, 4);
    CHECK(ce_trigrf_has_cam(&k));
    EQ(ce_trigrf_check(CE_TT_HALF_MOON, 0, 0, 0, 4, &k, &chk_scr) == 0, 1);
    /* two half moon turns at 12.5 ms: first rpm */
    for (i = 0; i < 2; i++) {
        now += 12500UL;
        (void)ce_trig_edge(&T, 0, 0, now);
        now += 12500UL;
        (void)ce_trig_edge(&T, 0, 1, now);
    }
    /* need to be out of VVT sync to see VVT sync in action */
    for (i = 0; i < 3; i++) {
        now += 12500UL;
        (void)ce_trig_edge(&T, 0, 0, now);
        now += 12500UL;
        (void)ce_trig_edge(&T, 0, 1, now);
    }
    NEAR(ce_trig_rpm(&T), 2400, 2);
    now += 3000UL;                       /* shifting VVT phase a few angles */
    /* cams have no position yet */
    for (a = 0; a < 4; a++)
        EQ(ce_trigrf_vvt(&T, a, now, &got[a]), 0);
    for (a = 0; a < 4; a++)
        ce_trigrf_cam_front(&T, a, 1, now);
    for (a = 0; a < 4; a++)
        (void)ce_trigrf_vvt(&T, a, now, &got[a]);
    base = got[0];
    /* all four cams now have the same position (rusEFI: -80.2; here the engine's rpm
       comes from rev_us) */
    for (a = 1; a < 4; a++)
        EQ(got[a], base);
    EQ(base, -802L);                     /* tenths of a degree: rusEFI's -80.2 */
    /* rusEFI: EXPECT_NEAR_M3 (1e-3) on the float position of each cam */
    for (a = 0; a < 4; a++)
        CHECK(ce_fabs(ce_tcam_vvt(&T.rf.cam, a / CE_TCAM_CAMS, a % CE_TCAM_CAMS) - -80.2f) <= 0.001f);
    d0 = base;
    /* fire the cams again with a millisecond between each */
    for (a = 0; a < 4; a++) {
        now += 1000UL;
        ce_trigrf_cam_front(&T, a, 1, now);
    }
    for (a = 0; a < 4; a++)
        (void)ce_trigrf_vvt(&T, a, now, &got[a]);
    d1 = got[0];
    d2 = got[1];
    d3 = got[2];
    /* each retarded by 1 ms from the last: 1000 us at 2400 rpm is 14.4 deg */
    one_ms_deg = 1000.0f / (1000000.0f * 60.0f / 360.0f / 2400.0f);
    NEAR(d0 - d1, ce_f2i_round(one_ms_deg * 10.0f * 1.0f), 1L);
    NEAR(d0 - d2, ce_f2i_round(one_ms_deg * 10.0f * 2.0f), 1L);
    NEAR(d0 - d3, ce_f2i_round(one_ms_deg * 10.0f * 3.0f), 1L);
    NEAR(d0 - got[3], ce_f2i_round(one_ms_deg * 10.0f * 4.0f), 1L);
    /* rusEFI: EXPECT_NEAR(basePos - oneMsDegrees * n, position, EPS3D = 0.001), with
       oneMsDegrees = 1000 / oneDegreeUs */
    {
        float one_ms = 1000.0f / T.rf.cam.one_deg_us;
        for (a = 0; a < 4; a++) {
            float pos = ce_tcam_vvt(&T.rf.cam, a / CE_TCAM_CAMS, a % CE_TCAM_CAMS);
            float want = -80.2f - one_ms * (float)(a + 1);
            if (!(ce_fabs(pos - want) <= 0.001f))
                printf("  quad cam %d: position %.4f, want %.4f\n", a, (double)pos, (double)want);
            CHECK(ce_fabs(pos - want) <= 0.001f);
        }
        NEAR(ce_f2i_round(one_ms * 1000.0f), 14400, 1);     /* 14.4 deg per ms at 2400 rpm */
    }
    for (a = 0; a < 4; a++)
        t_mix_u32((p_u32)got[a]);
    printf("  quad cam: base %ld, then %ld %ld %ld %ld (tenths of a degree; rusEFI -802.0, -14.4 deg each ms)\n",
           (long)base, (long)(got[0] - base), (long)(got[1] - base), (long)(got[2] - base),
           (long)(got[3] - base));
    /* cam inputs without a pin in the tune do nothing */
    k.present[3] = P_FALSE;
    ce_trigrf_cams(&T, &k, 4);
    T.rf.cam_edges = 0u;
    ce_trigrf_cam_edge(&T, 3, 1, now + 1000UL);
    EQ(T.rf.cam.rise[3], 0);
    EQ(T.rf.cam_edges, 1);
    ce_trigrf_cam_edge(&T, 4, 1, now + 1000UL);      /* no such input */
    EQ(T.rf.cam_edges, 1);
}

/* the tune rules for the cam inputs, in the trigger check */
static void cam_rules(void)
{
    ce_tcam_cfg k;

    cam_cfg(&k);
    k.mode[0] = CE_VVT_SINGLE_TOOTH;
    k.present[0] = P_TRUE;
    CHECK(ce_trigrf_check(CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 4, &k, &chk_scr) == 0);
    /* cam inputs 2-4 have pins of their own now */
    k.mode[1] = CE_VVT_SINGLE_TOOTH;
    k.present[1] = P_TRUE;
    k.present[2] = P_TRUE;
    k.present[3] = P_TRUE;
    CHECK(ce_trigrf_check(CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 4, &k, &chk_scr) == 0);
    /* the engine sync cam may be one of them */
    k.present[0] = P_FALSE;
    k.sync_cam = 2;
    CHECK(ce_trigrf_check(CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 4, &k, &chk_scr) == 0);
    CHECK(ce_trigrf_has_cam(&k));
    /* a shape that uses the cam channel itself leaves no pin for cam input 1 only */
    cam_cfg(&k);
    k.mode[0] = CE_VVT_SINGLE_TOOTH;
    k.present[0] = P_TRUE;
    CHECK(ce_trigrf_check(CE_TT_MAZDA_MIATA_NA, 0, 0, 0, 4, &k, &chk_scr) != 0);
    k.present[0] = P_FALSE;
    k.present[2] = P_TRUE;
    k.sync_cam = 2;
    CHECK(ce_trigrf_check(CE_TT_MAZDA_MIATA_NA, 0, 0, 0, 4, &k, &chk_scr) == 0);
    /* a board with one cam input (ce_tcam_cfg.board_inputs = 1: the cam channel; inputs
       2-4 need PIN_CAM2..4): an engine sync cam on a missing input never sees an edge,
       so the tune is refused (cefi) instead of never getting its phase */
    cam_cfg(&k);
    k.board_inputs = 1;
    k.mode[0] = CE_VVT_SINGLE_TOOTH;
    k.mode[1] = CE_VVT_SINGLE_TOOTH;
    k.present[2] = P_TRUE;
    k.sync_cam = 2;
    CHECK(!ce_trigrf_has_cam(&k));
    CHECK(ce_trigrf_check(CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 4, &k, &chk_scr) != 0);
    CHECK(ce_trigrf_check(CE_TT_36_2_2_2, 0, 0, 0, 4, &k, &chk_scr) != 0);
    /* a symmetrical crank with only that input: refused with the reason */
    k.present[0] = P_FALSE;
    CHECK(ce_trigrf_check(CE_TT_MITSU_4G63_CRANK, 0, 0, 0, 4, &k, &chk_scr) != 0);
    /* the same on cam input 1 is fine, and so is the same tune on a 4-input board */
    k.present[2] = P_FALSE;
    k.present[0] = P_TRUE;
    k.sync_cam = 0;
    CHECK(ce_trigrf_check(CE_TT_MITSU_4G63_CRANK, 0, 0, 0, 4, &k, &chk_scr) == 0);
    k.present[2] = P_TRUE;
    k.sync_cam = 2;
    k.present[0] = P_FALSE;
    k.board_inputs = 4;
    CHECK(ce_trigrf_check(CE_TT_MITSU_4G63_CRANK, 0, 0, 0, 4, &k, &chk_scr) == 0);
    k.board_inputs = 0;                   /* the library's default: all four */
    CHECK(ce_trigrf_check(CE_TT_MITSU_4G63_CRANK, 0, 0, 0, 4, &k, &chk_scr) == 0);
    /* the tune (ce_cfg_check) takes the board's count from the build */
    {
        ce_cfg c;
        ce_cfg_defaults(&c);
        c.trigger_type = CE_TRIG_RUSEFI;
        c.trig_rusefi = (p_u8)CE_TT_TOOTHED_WHEEL_60_2;
        c.cylinders = 4;
        c.vvt_cam_mode1 = CE_VVT_SINGLE_TOOTH;
        c.vvt_cam_in1 = 1;
        c.vvt_cam_in3 = 1;
        c.vvt_cam_sync = 2;
        CHECK((ce_cfg_check(&c) == 0) == (CE_BOARD_CAM_INPUTS >= 3));
    }
    /* a connected input needs a VVT mode */
    cam_cfg(&k);
    k.present[1] = P_TRUE;
    k.sync_cam = 1;
    CHECK(ce_trigrf_check(CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0, 4, &k, &chk_scr) != 0);
}

/* ---------------------------------------------------------------- invert, MAP cam, wrap */

/* The emulator plays the library shape with a trigger invert setting: rusEFI's
   handleEmulatorCallback flips each edge by invertPrimary / invertSecondaryTriggerSignal
   and handleShaftSignal flips it again, so the decoder sees the shape unchanged. Shapes
   that use both edges asymmetrically (they never sync with one level reversed) play at
   1500 rpm with any invert setting. */
static void temu_invert(void)
{
    static const int types[] = {
        CE_TT_DODGE_NEON_1995, 10, 13, 20, CE_TT_BENELLI_TRE, 27, 29, 30
    };
    ce_tcam_cfg k;
    unsigned i;
    int v;

    cam_cfg(&k);
    for (i = 0; i < sizeof(types) / sizeof(types[0]); i++) {
        for (v = 0; v < 4; v++) {
            p_u32 now = 1000000UL;
            memset(&T, 0, sizeof(T));
            ce_trig_init(&T, CE_TRIG_RUSEFI, 0L, 0L, v & 1, (v >> 1) & 1);
            if (ce_trig_rusefi(&T, types[i], 0, 0, 0) != 0) {
                printf("  temu invert: type %d does not build\n", types[i]);
                CHECK(0);
                continue;
            }
            ce_trigrf_cams(&T, &k, 4);
            ce_temu_init_trig(&M, &T);
            EQ(ce_temu_set_rpm(&M, 1500, now), 0);
            ce_temu_start(&M, P_TRUE, now);
            (void)play(&M, &T, now + 3000000UL);
            if (!(ce_trig_rpm(&T) > 1497 && ce_trig_rpm(&T) < 1503))
                printf("  temu invert: type %d invert %d: rpm %d sync %d\n", types[i], v,
                       (int)ce_trig_rpm(&T), T.sync);
            NEAR(ce_trig_rpm(&T), 1500, 3);
            if (!T.rf.wait_phase)
                CHECK(T.sync != CE_SYNC_NONE);
            EQ(T.errors, 0);
        }
    }
    /* a plain both-edge shape, the primary inverted: sync, 1500 rpm (this one also syncs
       without the invert fix; the loop above is what discriminates) */
    {
        p_u32 now = 1000000UL;
        memset(&T, 0, sizeof(T));
        ce_trig_init(&T, CE_TRIG_RUSEFI, 0L, 0L, 1, 0);
        EQ(ce_trig_rusefi(&T, CE_TT_MAZDA_MIATA_NA, 0, 0, 0), 0);
        ce_trigrf_cams(&T, &k, 4);
        ce_temu_init_trig(&M, &T);
        EQ(ce_temu_set_rpm(&M, 1500, now), 0);
        ce_temu_start(&M, P_TRUE, now);
        (void)play(&M, &T, now + 3000000UL);
        NEAR(ce_trig_rpm(&T), 1500, 3);
        CHECK(T.sync != CE_SYNC_NONE);
        EQ(T.errors, 0);
    }
}

/* The shape is rebuilt with fewer phases while the emulator plays and ce_temu_reload is not
   called (rusEFI polls the waveform's version at each cycle start): the phase wraps, it
   does not run past the end of the switch times. */
static void temu_shape_change(void)
{
    ce_tcam_cfg k;
    p_u32 now = 1000000UL;

    cam_cfg(&k);
    memset(&T, 0, sizeof(T));
    ce_trig_init(&T, CE_TRIG_RUSEFI, 0L, 0L, 0, 0);
    EQ(ce_trig_rusefi(&T, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0), 0);
    ce_trigrf_cams(&T, &k, 4);
    ce_temu_init_trig(&M, &T);
    EQ(ce_temu_set_rpm(&M, 1500, now), 0);
    ce_temu_start(&M, P_TRUE, now);
    now = play(&M, &T, now + 500000UL);
    CHECK(M.ch[0].phase > 4);
    M.ch[0].phase = 100;                  /* in the middle of the long shape */
    EQ(ce_trig_rusefi(&T, CE_TT_HALF_MOON, 0, 0, 0), 0);     /* 4 phases now */
    CHECK(M.ch[0].shape->phase_count < 100);
    now = play(&M, &T, now + 500000UL);
    CHECK(M.ch[0].phase < M.ch[0].shape->phase_count);
    CHECK(M.events > 0u);
}

/* The waveform the emulator plays becomes empty while the channel is active: a cam whose
   mode turns inactive (ce_tcam_init resets its shape), and the whole trigger being
   re-initialised (ce_trig_init clears it). Nothing may be played or read out of range (the
   sanitizer build catches it); after the shape is rebuilt and ce_temu_reload is called the
   channel plays again. */
static void temu_shape_empty(void)
{
    ce_tcam_cfg k;
    p_u32 now = 1000000UL, when;
    ce_temu_ev ev[CE_TEMU_MAX_EVENTS];
    int i, n, got;

    cam_cfg(&k);
    k.mode[0] = CE_VVT_SINGLE_TOOTH;
    k.present[0] = P_TRUE;
    memset(&T, 0, sizeof(T));
    ce_trig_init(&T, CE_TRIG_RUSEFI, 0L, 0L, 0, 0);
    EQ(ce_trig_rusefi(&T, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0), 0);
    ce_trigrf_cams(&T, &k, 4);
    ce_temu_init_trig(&M, &T);
    CHECK(M.ch[1].active);
    EQ(ce_temu_set_rpm(&M, 1500, now), 0);
    ce_temu_start(&M, P_TRUE, now);
    for (i = 0; i < 300 && ce_temu_next(&M, &when); i++)
        (void)ce_temu_step(&M, when, ev, CE_TEMU_MAX_EVENTS);
    CHECK(M.ch[1].shape->phase_count > 0);

    /* the cam mode off: its shape is empty, the cam channel stops, the crank plays on */
    k.mode[0] = CE_VVT_INACTIVE;
    k.present[0] = P_FALSE;
    ce_trigrf_cams(&T, &k, 4);
    EQ(ce_tw_size(M.ch[1].shape), 0);
    got = 0;
    for (i = 0; i < 2000 && ce_temu_next(&M, &when); i++) {
        n = ce_temu_step(&M, when, ev, CE_TEMU_MAX_EVENTS);
        while (n-- > 0)
            EQ(ev[n].channel, 0);
        got++;
    }
    CHECK(got > 0);
    /* rebuilt: the channel plays again after the reload */
    k.mode[0] = CE_VVT_SINGLE_TOOTH;
    k.present[0] = P_TRUE;
    ce_trigrf_cams(&T, &k, 4);
    CHECK(ce_tw_size(M.ch[1].shape) > 0);
    ce_temu_reload(&M);
    got = 0;
    for (i = 0; i < 3000 && ce_temu_next(&M, &when); i++) {
        n = ce_temu_step(&M, when, ev, CE_TEMU_MAX_EVENTS);
        while (n-- > 0)
            if (ev[n].channel == 1)
                got++;
    }
    CHECK(got > 0);

    /* ce_trig_init empties both: nothing plays */
    ce_trig_init(&T, CE_TRIG_RUSEFI, 0L, 0L, 0, 0);
    EQ(ce_tw_size(M.ch[0].shape), 0);
    got = 0;
    for (i = 0; i < 100; i++) {
        if (ce_temu_next(&M, &when))
            got++;
        EQ(ce_temu_step(&M, now + 5000000UL, ev, CE_TEMU_MAX_EVENTS), 0);
    }
    EQ(got, 0);
    ce_trig_init(&T, CE_TRIG_RUSEFI, 0L, 0L, 0, 0);
    EQ(ce_trig_rusefi(&T, CE_TT_TOOTHED_WHEEL_60_2, 0, 0, 0), 0);
    ce_temu_reload(&M);
    CHECK(ce_temu_next(&M, &when));
}

/* TEST(trigger, map_cam_by_magic_point) and TEST(trigger, rpmDuringEnginePhaseResync)
   (test_map_cam.cpp) through the decoder the engine runs (ce_trig_edge, ce_trigrf_map):
   a half moon crank, the cam phase from the MAP at a crank angle (VVT_MAP_V_TWIN),
   cranking at 550 rpm. rusEFI's numbers: after 10 rise/fall pairs of 200 ms at MAP 100
   one MAP sync, no phase resync, rpm 150; then MAP 120: 2 syncs, 1 phase resync, 10
   cycles between the two. The scheduler contents are the engine's. cefi's rpm is per
   tooth, so the second phase runs 4 pairs, not rusEFI's 8: it cannot show the cycle-rpm
   doubling the rusEFI test guards against; test_tcam.c holds the faithful translation. */
static void map_cam_trig(void)
{
    ce_tcam_cfg k;
    p_u32 now = 1000000UL;
    int i, rpm_max = 0;

    cam_cfg(&k);
    k.mode[0] = CE_VVT_MAP_V_TWIN;
    k.present[0] = P_TRUE;                /* camInputs[0] = A0 */
    k.map_angle = 90.0f;
    memset(&T, 0, sizeof(T));
    ce_trig_init(&T, CE_TRIG_RUSEFI, 0L, 0L, 0, 0);
    EQ(ce_trig_rusefi(&T, CE_TT_HALF_MOON, 0, 0, 0), 0);
    ce_trigrf_cams(&T, &k, 4);
    CHECK(ce_trigrf_has_cam(&k));
    CHECK(!ce_tcam_phase_synced(&T.rf.cam));
    ce_trigrf_map(&T, 100.0f);
    for (i = 0; i < 10; i++) {
        now += 200000UL;
        (void)ce_trig_edge(&T, 0, 1, now);
        now += 200000UL;
        (void)ce_trig_edge(&T, 0, 0, now);
    }
    NEAR(ce_trig_rpm(&T), 150, 1);
    EQ(T.rf.cam.map_syncs, 1);            /* rusEFI: the sync counter is 1 */
    EQ(T.rf.cam.phase_resyncs, 0);
    CHECK(!ce_tcam_phase_synced(&T.rf.cam));
    /* the MAP pattern disagrees with the assumed phase: the next detection re-syncs
       mid-cycle; the crank speed does not change (rpmDuringEnginePhaseResync) */
    ce_trigrf_map(&T, 120.0f);
    for (i = 0; i < 4; i++) {
        int r;
        now += 200000UL;
        (void)ce_trig_edge(&T, 0, 1, now);
        r = (int)ce_trig_rpm(&T);
        if (r > rpm_max)
            rpm_max = r;
        NEAR(r, 150, 1);
        now += 200000UL;
        (void)ce_trig_edge(&T, 0, 0, now);
        r = (int)ce_trig_rpm(&T);
        if (r > rpm_max)
            rpm_max = r;
        NEAR(r, 150, 1);
    }
    EQ(T.rf.cam.map_syncs, 2);
    EQ(T.rf.cam.phase_resyncs, 1);
    EQ(T.rf.cam.map_cycle_count, 10);     /* MAP_AT_CYCLE_COUNT */
    CHECK(ce_tcam_phase_synced(&T.rf.cam));
    NEAR(rpm_max, 150, 1);
    mix_f(T.rf.cam.map_at_point);
    mix_f(T.rf.cam.map_at_diff);
    /* during self-stimulation rusEFI drops the MAP cam's events (hwHandleVvtCamSignal) */
    ce_trigrf_reset(&T);
    T.rf.cam.map_syncs = 0u;
    T.rf.cam.map_prev_angle = 0.0f;
    T.rf.cam.map_prev_value = 0.0f;
    T.rf.self_stim = P_TRUE;
    ce_trigrf_map(&T, 100.0f);
    for (i = 0; i < 6; i++) {
        now += 200000UL;
        (void)ce_trig_edge(&T, 0, 1, now);
        now += 200000UL;
        (void)ce_trig_edge(&T, 0, 0, now);
    }
    EQ(T.rf.cam.map_syncs, 0);
}

/* ---------------------------------------------------------------- the ADC VR input */

typedef struct adc_ctx {
    ce_tadc d;
    int rise, fall;
    p_u32 last;
    int modes[8];
    int nmodes;
} adc_ctx;
static adc_ctx A;

static void adc_edge(void *c, p_u32 stamp, int primary, int rising)
{
    adc_ctx *a = (adc_ctx *)c;
    (void)primary;
    if (rising)
        a->rise++;
    else
        a->fall++;
    a->last = stamp;
}

static void adc_mode(void *c, int mode)
{
    adc_ctx *a = (adc_ctx *)c;
    if (a->nmodes < 8)
        a->modes[a->nmodes++] = mode;
}

/* a triangle wave of `period` samples around `mid` with amplitude `amp` (ADC counts) */
static unsigned tri(int i, int period, int mid, int amp)
{
    int ph = i % period, h = period / 2, v;
    if (ph < h)
        v = -amp + (2 * amp * ph) / h;
    else
        v = amp - (2 * amp * (ph - h)) / (period - h);
    v += mid;
    if (v < 0)
        v = 0;                           /* the ADC clips at its rails */
    if (v > 4095)
        v = 4095;
    return (unsigned)v;
}

static void adc_vr(void)
{
    ce_tadc_cfg c;
    int i, mid;
    p_u32 t = 1000UL;

    ce_tadc_cfg_default(&c);
    memset(&A, 0, sizeof(A));
    ce_tadc_init(&A.d, &c, adc_edge, adc_mode, &A);
    /* the thresholds of rusEFI's unit-test build (3.3 V, 4095 counts, divider 1.52):
       volts * 4095 / 3.3 / 1.52 truncated */
    EQ(A.d.min_delta_weak, 40);                  /* 0.05 V: 40.8 */
    EQ(A.d.min_delta_strong, 32);                /* 0.04 V: 32.6 */
    EQ(A.d.default_threshold, 2040);             /* 2.5 V: 2040.97 */
    EQ(A.d.max_threshold - A.d.default_threshold, 204);   /* 0.25 V: 204.1 */
    EQ(A.d.switch_low, 816);                       /* 1 V: 816.4 */
    EQ(A.d.switch_high, 3265);                     /* 4 V: 3265.5 */
    EQ(A.d.delta_cnt_low, 312);                  /* 100000 / 10 / 32 */
    EQ(A.d.delta_cnt_high, 2500);                /* 100000 / 10 / 4 */
    EQ(A.d.min_stable_us, 1000UL);               /* 10 samples of 100 us */
    EQ(A.d.stamp_correction_us, 50UL);           /* half a sample */
    CHECK(A.d.weak);
    EQ(ce_tadc_get_mode(&A.d), CE_TADC_NONE);
    /* nothing happens before the mode is set */
    ce_tadc_analog(&A.d, t, 3000u);
    EQ(A.d.switching_cnt, 0);
    ce_tadc_set_mode(&A.d, CE_TADC_ADC);
    EQ(A.nmodes, 1);
    EQ(ce_tadc_get_mode_cnt(&A.d), 1);
    mid = A.d.default_threshold;

    /* a signal under the noise filter (+-20 counts, the filter is 40): no edges */
    for (i = 0; i < 6000; i++, t += 100UL)
        ce_tadc_analog(&A.d, t, tri(i, 100, mid, 20));
    EQ(A.rise + A.fall, 0);
    CHECK(A.d.weak);

    /* a real signal of +-300 counts, 50 samples (5 ms) a tooth: the detector trusts it
       after DELTA_THRESHOLD_CNT_LOW samples of strength, then reports every crossing; it
       does not switch to the interrupt (the signal stays between 1 V and 4 V) */
    A.rise = A.fall = 0;
    for (i = 0; i < 20000; i++, t += 100UL)
        ce_tadc_analog(&A.d, t, tri(i, 50, mid, 300));
    CHECK(!A.d.weak);
    CHECK(A.rise > 300 && A.fall > 300);
    CHECK(A.rise - A.fall <= 1 && A.fall - A.rise <= 1);
    EQ(ce_tadc_get_mode(&A.d), CE_TADC_ADC);
    /* the time of an edge is corrected by half a sample */
    CHECK(((A.last + 50UL) % 100UL) == 0UL);
    t_mix_u32((p_u32)A.rise);
    t_mix_u32((p_u32)A.fall);
    mix_f(ce_tadc_get_threshold(&A.d));

    /* a clipped, rail to rail signal (under 1 V, over 4 V) is reported edge for edge too:
       10 samples a half period, 4000 samples. rusEFI means the pin to go over to its edge
       interrupt after the big teeth (switchingCnt >= analogToDigitalTransitionCnt,
       switchingTeethCnt++ > 3), but its else branch clears switchingTeethCnt on the
       first of the cooldown samples that follow each count, so the count of 4 teeth is
       never reached: rusEFI's own header says "TODO: dead code?". Translated as it is,
       the mode stays ADC; the interrupt mode is entered by ce_tadc_set_mode below. */
    A.rise = A.fall = 0;
    for (i = 0; i < 4000; i++, t += 100UL)
        ce_tadc_analog(&A.d, t, (i % 20) < 10 ? 4095u : 0u);
    CHECK(A.rise >= 195 && A.rise <= 200);
    CHECK(A.rise - A.fall <= 1 && A.fall - A.rise <= 1);
    EQ(ce_tadc_get_mode(&A.d), CE_TADC_ADC);
    EQ(A.nmodes, 1);
    t_mix_u32((p_u32)A.rise);
    /* in EXTI mode samples are ignored and the pin's edges go on to the trigger */
    ce_tadc_set_mode(&A.d, CE_TADC_EXTI);
    EQ(A.nmodes, 2);
    A.rise = A.fall = 0;
    ce_tadc_analog(&A.d, t, 100u);
    EQ(A.rise + A.fall, 0);
    A.d.switching_cnt = A.d.switching_teeth_cnt = 0;      /* start the count of wide teeth fresh */
    t += 1200UL;
    for (i = 0; i < 24; i++, t += 2000UL)        /* wide teeth: 2 ms edges */
        ce_tadc_digital(&A.d, t, P_TRUE, (i & 1) == 0 ? P_TRUE : P_FALSE);
    EQ(A.rise, 10);
    EQ(A.fall, 10);
    EQ(ce_tadc_get_mode(&A.d), CE_TADC_ADC);     /* wide teeth: slow again */
    EQ(A.nmodes, 3);
    EQ(A.d.prev_value, -1);
    /* fast edges (under 1 ms apart) in EXTI mode keep it there */
    ce_tadc_set_mode(&A.d, CE_TADC_EXTI);
    for (i = 0; i < 40; i++, t += 400UL)
        ce_tadc_digital(&A.d, t, P_TRUE, (i & 1) == 0 ? P_TRUE : P_FALSE);
    EQ(ce_tadc_get_mode(&A.d), CE_TADC_EXTI);
    /* the strong signal lost: back to weak, the threshold to its default */
    ce_tadc_set_mode(&A.d, CE_TADC_ADC);
    ce_tadc_set_weak(&A.d, P_FALSE);
    for (i = 0; i < 6000; i++, t += 100UL)
        ce_tadc_analog(&A.d, t, (unsigned)mid);
    CHECK(A.d.weak);
}

/* ---------------------------------------------------------------- the comparator input */

static void comp_vr(void)
{
    ce_tcomp_cfg c;
    ce_tcomp m;
    int dac, i;
    p_u32 t = 0u;

    ce_tcomp_cfg_default(&c);
    CHECK(!c.adaptive);                   /* rusEFI: EFI_TRIGGER_COMP_ADAPTIVE_HYSTERESIS off */
    c.adaptive = P_TRUE;                  /* the adaptive path is what this test runs */
    /* centre 2.5 V of 3.3 V on an 8 bit DAC: 255 * 125 * 0.02 / 3.3 = 193.2; 20 mV: 1.5 -> 2;
       300 mV: 23.2 -> 23; 3000 rpm saturation on 116 events: 172.4 us a tooth */
    dac = ce_tcomp_start(&m, &c, t);
    EQ(dac, 193);
    EQ(m.hyst_min, 2);
    EQ(m.hyst_max, 23);
    EQ(m.hyst_delta, 2);
    EQ(m.period_events, 116);
    mix_f(m.sat_freq);
    NEAR((long)(m.sat_freq * 1000000.0f), 5800L, 1L);   /* teeth per second / 1000 */
    /* the threshold moves down after a rise and up after a fall */
    EQ(ce_tcomp_edge(&m, P_TRUE, t += 1000u), 193 - 2);
    EQ(ce_tcomp_edge(&m, P_FALSE, t += 1000u), 193 + 2);
    /* 1500 rpm on 60-2: an edge every 344.8 us, half of the saturation frequency. At
       the 118th edge (toothCnt++ > 116) the hysteresis is worked out: half way between
       2 and 23: 12.5 */
    memset(&m, 0, sizeof(m));
    (void)ce_tcomp_start(&m, &c, 0u);
    t = 0u;
    for (i = 0; i < 117; i++) {
        t += 345u;
        (void)ce_tcomp_edge(&m, (i & 1) == 0 ? P_TRUE : P_FALSE, t);
    }
    EQ(m.hyst_delta, 2);                          /* not yet: 117 edges counted */
    t += 345u;
    (void)ce_tcomp_edge(&m, P_TRUE, t);
    NEAR(m.hyst_delta, 13L, 1L);
    mix_f(m.cur_freq);
    t_mix_u32((p_u32)m.hyst_delta);
    /* above the saturation rpm: the maximum; stopped (no time passed): not updated */
    for (i = 0; i < 120; i++) {
        t += 40u;
        (void)ce_tcomp_edge(&m, (i & 1) == 0 ? P_FALSE : P_TRUE, t);
    }
    EQ(m.hyst_delta, 23);
    /* not adaptive: the minimum stays */
    c.adaptive = P_FALSE;
    (void)ce_tcomp_start(&m, &c, 0u);
    for (i = 0; i < 300; i++) {
        t += 40u;
        (void)ce_tcomp_edge(&m, (i & 1) == 0 ? P_FALSE : P_TRUE, t);
    }
    EQ(m.hyst_delta, 2);
    /* no saturation rpm: the maximum from the first update */
    c.adaptive = P_TRUE;
    c.sat_rpm_div50 = 0u;
    (void)ce_tcomp_start(&m, &c, 0u);
    t = 0u;
    for (i = 0; i < 118; i++) {
        t += 100u;
        (void)ce_tcomp_edge(&m, (i & 1) == 0 ? P_FALSE : P_TRUE, t);
    }
    EQ(m.hyst_delta, 23);
}

/* ---------------------------------------------------------------- the VR threshold PWM */

static void vr_pwm(void)
{
    static ce_cfg c;
    int i;
    float d;

    ce_cfg_defaults(&c);
    /* setRpmTableBin(rpmBins) and setLinearCurve(values, 0.6, 1.2, 0.1), in the tune's bytes */
    EQ(c.vrThreshold1_rpmBins[0] * 50, 650);
    EQ(c.vrThreshold1_rpmBins[1] * 50, 800);
    EQ(c.vrThreshold1_rpmBins[2] * 50, 2200);
    EQ(c.vrThreshold1_rpmBins[3] * 50, 3600);
    EQ(c.vrThreshold1_rpmBins[4] * 50, 5000);
    EQ(c.vrThreshold1_rpmBins[5] * 50, 7000);
    EQ(c.vrThreshold2_values[0], 60);
    EQ(c.vrThreshold2_values[1], 70);
    EQ(c.vrThreshold2_values[2], 80);
    EQ(c.vrThreshold2_values[3], 100);
    EQ(c.vrThreshold2_values[4], 110);
    EQ(c.vrThreshold2_values[5], 120);
    /* no pin: the PWM is not touched */
    d = ce_vrpwm_duty(&c, 3.3f, 0, 1000.0f);
    CHECK(d < 0.0f);
    ce_test_setf(&c, "vrThreshold1_pin", 5.0f);
    /* 800 rpm: 0.7 V threshold: 3.3 - 0.7 * 3.3 / 2.5 = 2.376 V from the MCU: 72 % of 3.3 V */
    d = ce_vrpwm_duty(&c, 3.3f, 0, 800.0f);
    NEAR(ce_f2i_round(d * 10000.0f), 7200L, 1L);
    /* below the table: its first value, 0.6 V: 76 % */
    d = ce_vrpwm_duty(&c, 3.3f, 0, 0.0f);
    NEAR(ce_f2i_round(d * 10000.0f), 7600L, 1L);
    /* halfway from 800 to 2200: 0.75 V: 70 % */
    d = ce_vrpwm_duty(&c, 3.3f, 0, 1500.0f);
    NEAR(ce_f2i_round(d * 10000.0f), 7000L, 1L);
    /* above: 1.2 V: 1.716 V: 52 % */
    d = ce_vrpwm_duty(&c, 3.3f, 0, 9000.0f);
    NEAR(ce_f2i_round(d * 10000.0f), 5200L, 1L);
    /* a 5 V board (Proteus: VR_SUPPLY_VOLTAGE 5): the same threshold needs 47.52 % duty */
    d = ce_vrpwm_duty(&c, 5.0f, 0, 800.0f);
    NEAR(ce_f2i_round(d * 10000.0f), 4752L, 1L);
    /* a threshold above 2.5 V (tune range) clamps at 0 duty; below 0 at the full supply */
    for (i = 0; i < 6; i++) {
        c.vrThreshold2_rpmBins[i] = (ce_t_U08)(10 + i * 20);     /* 500 rpm steps of 1000 */
        c.vrThreshold2_values[i] = (ce_t_U08)(i == 5 ? 255 : 0); /* 0 V ... 2.55 V */
    }
    ce_test_setf(&c, "vrThreshold2_pin", 6.0f);
    EQ(c.vrThreshold2_rpmBins[1] * 50, 1500);
    d = ce_vrpwm_duty(&c, 3.3f, 1, 500.0f);          /* 0 V threshold: 100 % */
    NEAR(ce_f2i_round(d * 10000.0f), 10000L, 1L);
    d = ce_vrpwm_duty(&c, 3.3f, 1, 6000.0f);         /* 2.55 V: clamped at 2.5 V: 0 % */
    NEAR(ce_f2i_round(d * 10000.0f), 0L, 1L);
    mix_f(d);
    EQ(ce_vrpwm_duty(&c, 3.3f, 2, 1000.0f) < 0.0f, 1);
}

/* ---------------------------------------------------------------- the engine sniffer */

static ce_wchart W;

static size_t trailing_delims(const ce_wchart *w)
{
    size_t n = 0;
    while (n < (size_t)w->used && w->buf[(size_t)w->used - 1u - n] == CE_WC_DELIMITER)
        n++;
    return n;
}

static void sniffer(void)
{
    int len = 0;
    p_u32 used;
    const char *want;

    /* TEST(EngineSniffer, publishIfFullWhileQueued): a published chart stays queued until
       free() is called; status polls in the meantime must not append the closing
       delimiter and queue it again */
    ce_wchart_init(&W, 10u, 2500u);
    ce_wchart_set_rpm(&W, 1000.0f);               /* isEngineSnifferEnabled */
    CHECK(W.enabled);
    {
        int i;
        for (i = 0; i < 10; i++)
            ce_wchart_add(&W, "r", "u", 1000u + (p_u32)i);
    }
    CHECK(ce_wchart_full(&W));
    CHECK(ce_wchart_publish_if_full(&W, 2000u));
    used = (p_u32)W.used;
    EQ(trailing_delims(&W), 1);
    /* status loop keeps polling before the buffer is transferred */
    CHECK(ce_wchart_publish_if_full(&W, 2000u));
    CHECK(ce_wchart_publish_if_full(&W, 2000u));
    EQ(trailing_delims(&W), 1);
    EQ((p_u32)W.used, used);
    /* queued buffer must not be modified either */
    ce_wchart_add(&W, "r", "d", 3000u);
    EQ(W.counter, 10);
    CHECK(ce_wchart_data(&W, &len) != 0);
    EQ(len, (int)used);
    ce_wchart_free(&W);
    CHECK(ce_wchart_data(&W, &len) == 0);
    EQ(W.counter, 0);
    EQ(W.used, (int)strlen(CE_WC_PROTOCOL) + 1);

    /* a chart whose room is not enough for the longest record (16 + 16 characters) is
       published, not left waiting for a record that fits */
    ce_wchart_init(&W, 10000u, 2500u);
    ce_wchart_set_rpm(&W, 1000.0f);
    {
        int i;
        for (i = 0; i < 400 && !W.published; i++)
            ce_wchart_add(&W, "0123456789abcdef", "0123456789abcdef", 1000u + (p_u32)i);
        CHECK(W.published || ce_wchart_publish_if_full(&W, 1000u + 1000000u));
        CHECK(W.used < CE_WC_SIZE);
        EQ(trailing_delims(&W), 1);
        ce_wchart_free(&W);
        EQ(W.counter, 0);
    }

    /* the format: header, name!msg!time! per event (time from the first event, in 10 us),
       closing delimiter */
    ce_wchart_init(&W, 300u, 2500u);
    ce_wchart_set_rpm(&W, 1000.0f);
    ce_wchart_crank(&W, 0, 0, P_TRUE, 1000u);
    ce_wchart_crank(&W, 1, 1, P_FALSE, 1120u);
    ce_wchart_tdc(&W, 1500, 1350u);
    ce_wchart_out(&W, "c1", P_TRUE, 1400u);
    ce_wchart_la(&W, 2, P_FALSE, 1510u);
    ce_wchart_vvt(&W, 3, P_TRUE, 1999u);
    ce_wchart_trigger(&W, 1, 7, P_TRUE, 2000u);   /* primary rise, plus the opposite */
    ce_wchart_publish(&W);
    want = "wave_chart`t1!u_0!0!t2!d_1!12!r!1500!35!c1!u!40!input3!d!51!VVT4!u!99!"
           "t1!u_7!100!t1!d_7!100!`";
    CHECK(strcmp(ce_wchart_data(&W, &len), want) == 0);
    EQ(len, (int)strlen(want));
    t_mix((const unsigned char *)ce_wchart_data(&W, &len), (size_t)len);
    ce_wchart_free(&W);
    /* below the rpm threshold only; the outputs may be left out; too long a chart is cut */
    ce_wchart_set_rpm(&W, 2600.0f);
    ce_wchart_add(&W, "t1", "u", 1u);
    EQ(W.counter, 0);
    ce_wchart_set_rpm(&W, 100.0f);
    W.focus_inputs = P_TRUE;
    ce_wchart_out(&W, "c1", P_TRUE, 1u);
    EQ(W.counter, 0);
    ce_wchart_add(&W, "t1", "u", 1000u);
    CHECK(!ce_wchart_too_long(&W, 1000u + 14000000u));   /* 300 / 20 = 15 s */
    CHECK(ce_wchart_too_long(&W, 1000u + 15000001u));
    CHECK(ce_wchart_publish_if_full(&W, 1000u + 15000001u));
    ce_wchart_free(&W);
    /* the reset command skips three revolutions; setChartSize ignores sizes under 5 */
    ce_wchart_set_cycle(&W, 10u);
    ce_wchart_reset_in_test_mode(&W);
    ce_wchart_add(&W, "t1", "u", 5u);
    EQ(W.counter, 0);
    ce_wchart_set_cycle(&W, 13u);
    ce_wchart_add(&W, "t1", "u", 6u);
    EQ(W.counter, 1);
    EQ(ce_wchart_set_size(&W, 4), 300);
    EQ(ce_wchart_set_size(&W, 5), 5);
    /* a pause (engine.cpp: 300 ms after a reset in test mode) */
    ce_wchart_free(&W);
    ce_wchart_set_cycle(&W, 100u);
    W.skip_until_cycle = 0u;
    ce_wchart_pause(&W, 1000u, 300u);
    ce_wchart_add(&W, "t1", "u", 1000u + 299999u);
    EQ(W.counter, 0);
    ce_wchart_add(&W, "t1", "u", 1000u + 300000u);
    EQ(W.counter, 1);
    ce_wchart_add(&W, "t1", "u", 1000u + 300000u + 2147483648UL + 10u);   /* pause is over for good */
    EQ(W.counter, 2);
    /* the pause ends with the first record after it: a late record (just under 2^31 us on) is
       recorded; the pause does not come back (the old signed compare re-armed it) */
    ce_wchart_free(&W);
    ce_wchart_pause(&W, 1000u, 300u);
    ce_wchart_add(&W, "t1", "u", 1000u + 300000u + 2147483648UL - 10u);
    EQ(W.counter, 1);
    /* the simulator only collects after a TDC mark */
    ce_wchart_init(&W, 300u, 2500u);
    ce_wchart_set_rpm(&W, 100.0f);
    W.simulator = P_TRUE;
    ce_wchart_add(&W, "t1", "u", 1u);
    EQ(W.counter, 0);
    ce_wchart_tdc(&W, 100, 2u);
    EQ(W.counter, 1);
}

/* ---------------------------------------------------------------- the trigger scope */

static ce_tscope Sc;

static void scope(void)
{
    ce_tscope_cfg c;
    const unsigned char *b = 0;
    int len = 0;
    int i;

    c.knock = P_FALSE;
    ce_tscope_init(&Sc, &c);
    /* a read with no buffer: out of range */
    EQ(ce_tscope_command(&Sc, CE_TSCOPE_READ, 0u, &b, &len), CE_TSCOPE_OUT_OF_RANGE);
    EQ(ce_tscope_command(&Sc, 7, 0u, &b, &len), CE_TSCOPE_UNKNOWN);
    EQ(ce_tscope_command(&Sc, CE_TSCOPE_ENABLE, 100u, &b, &len), CE_TSCOPE_OK);
    CHECK(Sc.running && Sc.has_buffer && Sc.sampling);
    EQ(Sc.runs, 1);
    CHECK(!Sc.ready);
    /* the run completes: the ready flag (triggerScopeReady) */
    for (i = 0; i < CE_TSCOPE_RECORDS; i++)
        ce_tscope_put(&Sc, i, (unsigned char)(i & 255), (unsigned char)(255 - (i & 255)));
    ce_tscope_done(&Sc);
    CHECK(Sc.ready);
    EQ(ce_tscope_command(&Sc, CE_TSCOPE_READ, 200u, &b, &len), CE_TSCOPE_DATA);
    EQ(len, CE_TSCOPE_BYTES);
    CHECK(b != 0);
    EQ(b[0], 0);
    EQ(b[1], 255);
    EQ(b[2], 1);
    EQ(b[3], 254);
    EQ(ce_tscope_ch(&Sc, 4095, 0), 255);
    EQ(ce_tscope_ch(&Sc, 4095, 1), 0);
    CHECK(!Sc.ready);
    /* the next run starts 10 ms after the read */
    ce_tscope_poll(&Sc, 205u);
    EQ(Sc.runs, 1);
    ce_tscope_poll(&Sc, 210u);
    EQ(Sc.runs, 2);
    /* TunerStudio's scale: 255 counts is 6.6 V */
    EQ(ce_tscope_mv(255), 6600);
    EQ(ce_tscope_mv(0), 0);
    EQ(ce_tscope_mv(128), 3313);
    t_mix(b, 64);
    /* disable: the buffer goes back; a read answers out of range */
    EQ(ce_tscope_command(&Sc, CE_TSCOPE_DISABLE, 300u, &b, &len), CE_TSCOPE_OK);
    CHECK(!Sc.running && !Sc.has_buffer);
    EQ(ce_tscope_command(&Sc, CE_TSCOPE_READ, 300u, &b, &len), CE_TSCOPE_OUT_OF_RANGE);
    /* an ADC that is busy: the scope switches itself off; knock owns the ADC: no runs;
       a shared buffer that is in use: no buffer */
    Sc.adc_ready = P_FALSE;
    (void)ce_tscope_enable(&Sc);
    CHECK(!Sc.running);
    Sc.adc_ready = P_TRUE;
    c.knock = P_TRUE;
    ce_tscope_init(&Sc, &c);
    (void)ce_tscope_enable(&Sc);
    EQ(Sc.runs, 0);
    c.knock = P_FALSE;
    ce_tscope_init(&Sc, &c);
    CHECK(ce_bigbuf_take(CE_BB_LUA_EDIT) != 0);      /* the script editor has the big buffer */
    EQ(ce_tscope_enable(&Sc), -1);
    EQ(ce_tscope_command(&Sc, CE_TSCOPE_READ, 0u, &b, &len), CE_TSCOPE_OUT_OF_RANGE);
    CHECK(!ce_tscope_command(&Sc, CE_TSCOPE_DISABLE, 0u, &b, &len) && ce_bigbuf_owner() == CE_BB_LUA_EDIT);
    ce_bigbuf_give(CE_BB_LUA_EDIT);
    EQ(ce_tscope_enable(&Sc), 0);                    /* free again: the scope takes it, and gives it back */
    EQ(ce_bigbuf_owner(), CE_BB_SCOPE);
    CHECK(ce_bigbuf_take(CE_BB_TOOTH) == 0);         /* ... and the tooth log cannot have it meanwhile */
    ce_tscope_disable(&Sc);
    EQ(ce_bigbuf_owner(), CE_BB_NONE);
}

/* ---------------------------------------------------------------- the logic analyzer */

static ce_logan La;

static void logic_analyzer(void)
{
    ce_logan_report r;
    p_u32 t = 100000u;
    int len = 0;

    ce_wchart_init(&W, 300u, 2500u);
    ce_wchart_set_rpm(&W, 1000.0f);
    ce_logan_init(&La, &W);
    ce_logan_enable(&La, 0, P_TRUE);
    ce_logan_enable(&La, 1, P_TRUE);
    /* channel 0: 100 Hz, high for 2.5 ms (25 %); channel 1: 50 Hz, high 15 ms (75 %);
       channels 2 and 3 have no pin */
    ce_logan_edge(&La, 0, P_TRUE, t, 5u);
    ce_logan_edge(&La, 1, P_TRUE, t + 100u, 5u);
    ce_logan_edge(&La, 0, P_FALSE, t + 2500u, 5u);
    ce_logan_edge(&La, 0, P_TRUE, t + 10000u, 5u);
    ce_logan_edge(&La, 1, P_FALSE, t + 15100u, 5u);
    ce_logan_edge(&La, 0, P_FALSE, t + 12500u, 5u);
    ce_logan_edge(&La, 1, P_TRUE, t + 20100u, 5u);
    ce_logan_edge(&La, 2, P_TRUE, t + 20100u, 5u);        /* no pin: ignored */
    EQ(La.ch[2].rise_cnt, 0);
    EQ(La.ch[0].rise_cnt, 2);
    EQ(La.ch[0].fall_cnt, 2);
    ce_logan_report_ts(&La, t + 20200u, &r);
    NEAR(ce_f2i_round(r.duty[0] * 100.0f), 2500L, 1L);
    EQ(r.freq[0], 100);
    /* channel 1: fell at 15.1 ms after the rise at 0.1 ms: 15 ms high; the period 20 ms */
    NEAR(ce_f2i_round(r.duty[1] * 100.0f), 7500L, 1L);
    EQ(r.freq[1], 50);
    EQ(r.freq[2], 0);
    EQ(ce_f2i_round(r.duty[3] * 100.0f), 0);
    mix_f(r.duty[0]);
    mix_f(r.duty[1]);
    /* quiet for more than 4 s: no on-time */
    ce_logan_report_ts(&La, t + 4100000u, &r);
    EQ(ce_f2i_round(r.duty[0] * 100.0f), 0);
    EQ(r.freq[0], 100);
    /* the engine cycle: a fall in a new revolution records the previous cycle's on-time
       and the offset from the cycle start */
    ce_logan_trigger(&La, 5u, t + 30000u);               /* not index 0 */
    EQ(La.cycle_us, 0);
    ce_logan_trigger(&La, 0u, t + 30000u);
    ce_logan_trigger(&La, 0u, t + 40000u);
    EQ(La.cycle_us, 10000);
    ce_logan_edge(&La, 0, P_TRUE, t + 41000u, 6u);
    ce_logan_edge(&La, 0, P_FALSE, t + 43000u, 6u);
    EQ(La.ch[0].revolution, 6);
    EQ(La.ch[0].wave_offset_us, 3000);                  /* 43000 - 40000 */
    /* 2.5 + 2.5 ms of the cycle 5, the first fall of cycle 6 closes it: 7.0 ms (2 x 2.5 +
       2.0 of this fall's pulse) */
    EQ(La.ch[0].prev_total_on_us, 4500);
    /* the sniffer got the edges as input1..4 */
    ce_wchart_publish(&W);
    CHECK(strstr(ce_wchart_data(&W, &len), "input1!u!0!") != 0);
    CHECK(strstr(ce_wchart_data(&W, &len), "input2!u!10!") != 0);
    CHECK(strstr(ce_wchart_data(&W, &len), "input3") == 0);
}

/* ---------------------------------------------------------------- the engine around it */

static ce_cfg Cfg;
static ce_engine Eng;

static void defaults_and_engine(void)
{
    ce_tcam_cfg k;
    ce_tcomp_cfg tc;
    ce_wchart w;
    p_u32 when, now = 2000000UL;
    ce_temu_ev ev[CE_TEMU_MAX_EVENTS];
    int n, i, teeth0;

    /* rusEFI's defaults, the tune's */
    ce_cfg_defaults(&Cfg);
    EQ(Cfg.triggerSimulatorRpm, 1200);         /* DEFAULT_SELT_STIM_RPM */
    EQ(Cfg.engineChartSize, 300);
    EQ(Cfg.engineSnifferRpmThreshold, 2500);
    EQ(Cfg.vrThreshold2_rpmBins[5] * 50, 7000);
    EQ(Cfg.debugMode, 0);
    EQ(Cfg.triggerCompCenterVolt, 0);          /* rusEFI: no comparator set-up in a default tune */
    ce_tcomp_cfg_default(&tc);
    EQ(tc.shape_size, 116);
    ce_test_setf(&Cfg, "triggerCompCenterVolt", 2.5f);
    ce_test_setf(&Cfg, "triggerCompHystMin", 0.02f);
    ce_test_setf(&Cfg, "triggerCompHystMax", 0.3f);
    ce_test_setf(&Cfg, "triggerCompSensorSatRpm", 3000.0f);
    ce_tcomp_cfg_tune(&tc, &Cfg);
    EQ(tc.center_volt, 125);
    EQ(tc.hyst_min, 1);
    EQ(tc.hyst_max, 15);
    EQ(tc.sat_rpm_div50, 60);
    EQ(tc.shape_size, 116);                    /* the board's, kept */
    cam_cfg(&k);
    ce_test_setf(&Cfg, "mapCamDetectionAnglePosition", 90.0f);
    ce_test_setf(&Cfg, "mapSyncThreshold", 7.0f);
    ce_tcam_cfg_tune(&k, &Cfg);
    EQ(ce_f2i_round(k.map_angle), 90);
    EQ(ce_f2i_round(k.map_threshold), 7);
    ce_test_setf(&Cfg, "engineSnifferFocusOnInputs", 1.0f);
    ce_trigio_apply(&M, &w, &Cfg);
    EQ(M.rpm, 1200);
    EQ(w.size, 300);
    EQ(w.rpm_threshold, 2500);
    CHECK(w.focus_inputs);

    /* an engine with a 60-2 crank and cam input 3 (bank 2 intake) as the sync cam */
    memset(&Eng, 0, sizeof(Eng));
    ce_cfg_defaults(&Cfg);
    Cfg.trigger_type = CE_TRIG_RUSEFI;
    Cfg.trig_rusefi = (p_u8)CE_TT_TOOTHED_WHEEL_60_2;
    Cfg.cylinders = 4;
    Cfg.vvt_cam_mode1 = CE_VVT_SINGLE_TOOTH;
    Cfg.vvt_cam_in1 = 1;
    Cfg.vvt_cam_in3 = 1;
    Cfg.vvt_cam_sync = 2;                      /* engineSyncCam: bank 2 intake */
    Cfg.vvt_cam_off1 = 100;
    Cfg.vvt_cam_off3 = 100;
    CHECK(ce_cfg_check(&Cfg) == 0);
    ce_engine_init(&Eng, &Cfg);
    CHECK(Eng.tune_ok);
    ce_temu_init_trig(&M, &Eng.trig);
    CHECK(M.ch[1].active);
    EQ(ce_temu_set_rpm(&M, 1500, now), 0);
    ce_temu_stimulator(&M, &Eng, CE_TEMU_SELF, now);
    CHECK(M.direct);
    CHECK(Eng.trig.rf.self_stim);
    /* the sensors are ignored while the emulator plays */
    teeth0 = (int)Eng.trig.teeth;
    EQ(ce_engine_edge(&Eng, 0, 1, now + 10UL), CE_TRIG_NOTHING);
    ce_engine_cam_edge(&Eng, 2, 1, now + 10UL);
    EQ((int)Eng.trig.teeth, teeth0);
    EQ(Eng.trig.rf.cam.rise[2], 0);
    /* play 3 seconds into the engine: crank and the cam wheel, which comes in as cam input
       1 (cam position 1 of bank 1); the engine syncs on cam input 3 only, which the
       emulator does not play (rusEFI's helper plays INDEX_BY_BANK_CAM(channel - 1, wheel):
       the cam waveform of cam position 1 reaches inputs 0 and 1) */
    while (ce_temu_next(&M, &when) && !ce_time_before(now + 3000000UL, when)) {
        n = ce_temu_step(&M, when, ev, CE_TEMU_MAX_EVENTS);
        for (i = 0; i < n; i++)
            (void)ce_temu_feed(&Eng, &ev[i]);
    }
    CHECK(Eng.trig.teeth > 1000u);
    NEAR(ce_trig_rpm(&Eng.trig), 1500, 2);
    EQ(Eng.trig.sync, CE_SYNC_HALF);           /* sync cam 3 gets no signal: half sync */
    CHECK(Eng.trig.rf.cam.rise[0] > 10u);      /* the cam wheel came in as input 1 */
    EQ(Eng.trig.rf.cam.rise[2], 0);
    /* a tune burn during self-stimulation: the sensors stay ignored */
    ce_engine_reload(&Eng, &Cfg);
    CHECK(Eng.trig.rf.self_stim);
    EQ(ce_engine_edge(&Eng, 0, 1, now + 3000010UL), CE_TRIG_NOTHING);
    ce_temu_init_trig(&M, &Eng.trig);
    ce_temu_stimulator(&M, &Eng, CE_TEMU_SELF, now + 3000020UL);
    /* off again: the sensors count */
    ce_temu_stimulator(&M, &Eng, CE_TEMU_OFF, now + 3000000UL);
    CHECK(!M.direct);
    CHECK(!Eng.trig.rf.self_stim);
    EQ(ce_temu_lua_rpm(&M, &Eng, 800, now + 3000000UL), 0);   /* selfStimulateRPM */
    CHECK(M.direct);
    EQ(M.rpm, 800);
    EQ(ce_temu_lua_rpm(&M, &Eng, 0, now + 3000000UL), 0);
    CHECK(!M.direct);
    t_mix_u32(Eng.trig.teeth);
}

void test_trigio(void)
{
    temu_timing();
    temu_rpm();
    temu_self();
    temu_invert();
    temu_shape_change();
    temu_shape_empty();
    map_cam_trig();
    quad_cam_trig();
    cam_rules();
    adc_vr();
    comp_vr();
    vr_pwm();
    sniffer();
    scope();
    logic_analyzer();
    defaults_and_engine();
}
