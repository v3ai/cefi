/* test_tcam.c - the cam inputs (ce_tcam): engine phase sync from a cam, VVT position.
 * Translated from rusEFI unit_tests/tests/trigger/test_cam_vvt_input.cpp,
 * test_quad_cam.cpp, test_2jz_vvt.cpp, test_nissan_vq_vvt.cpp, test_toyota_3_tooth_cam.cpp,
 * test_nissan_vk56.cpp, test_suzuki_36_2_2.cpp (the no-cam-phase cases),
 * test_miata_na_tdc.cpp and test_trigger_decoder_2.cpp (PrimaryDecoder*Disambiguation)
 * at 4185dc5, (C) rusEFI contributors, GPL v3. The expected values are rusEFI's.
 *
 * rusEFI runs these through its whole engine (EngineTestHelper). Here a small stand-in
 * engine ("eng" below) does the parts of it the assertions depend on, translated from
 * the same commit: handleShaftSignal's order of work (useful edge, stall reset, decode,
 * onTriggerError, OnTriggerStateProperState), RpmCalculator (rpmShaftPositionCallback,
 * setRpmValue, assignRpmValue, setSpinningUp, setStopSpinning), InstantRpmCalculator
 * (calculateInstantRpm, movePreSynchTimestamps, offsetIndices) and tdcMarkCallback's
 * moment. Not modelled: isToothExpectedNow (no test here has a doubled or mistimed
 * tooth), the engine sniffer, ignition and injection scheduling.
 *
 * Time is in rusEFI's unit-test ticks: 100 per microsecond. */
#include <string.h>
#include "t.h"
#include "ce_tcam.h"
#include "ce_tws_init.h"
#include "ce_tws_nissan.h"
#include "ce_tt.h"
#include "ce_fmath.h"
#include "ce_cfg.h"

#define TPS 100000000UL                   /* US_TO_NT_MULTIPLIER 100 */
#define LEN_MAX (2 * CE_TW_MAX_PHASE)
#define ST_STOPPED  0
#define ST_SPINUP   1
#define ST_CRANKING 2
#define ST_RUNNING  3

typedef struct eng {
    ce_tw tw;
    ce_tdec dec;
    ce_tw_angles ang;
    ce_tcam cam;
    p_u32 now;
    /* settings */
    p_bool faster;            /* isFasterEngineSpinUpEnabled */
    p_bool always_inst;       /* alwaysInstantRpm */
    float cranking_rpm;
    float instant_map;        /* outputChannels.instantMAPValue, kPa */
    /* RpmCalculator */
    float rpm, prev_rpm;
    int state;
    p_bool spinning;
    p_u32 revs;               /* revolutionCounterSinceBoot */
    p_bool tdc_set;           /* lastTdcTimer: reset at least once */
    p_u32 tdc_time;
    /* InstantRpmCalculator */
    p_u32 tole[LEN_MAX];      /* timeOfLastEvent */
    float ival[LEN_MAX];      /* instantRpmValue */
    float prev_inst, inst;
    p_u32 spin[120];          /* spinningEvents */
    int spin_idx;
    /* tdcScheduler[2] moments, us */
    p_u32 tdc_moment_us[2];
    p_bool tdc_queue;         /* put the TDC marks in the VQ test's event queue */
} eng;

static eng E;

/* ---------------------------------------------------------------- float checks */

static void mix_f(float f)
{
    p_u32 u = 0;
    if (sizeof(float) == 4) {
        memcpy(&u, &f, 4);
        t_mix_u32(u);
    }
}

/* EXPECT_NEAR(want, got, eps), the value going into the digest */
static void fnear(float got, float want, float eps, const char *what, int line)
{
    float d = got - want;
    mix_f(got);
    if (d < 0.0f)
        d = -d;
    if (d <= eps) {
        t_pass++;
    } else {
        long g = (long)ce_f2i_round(got * 10000.0f), w = (long)ce_f2i_round(want * 10000.0f);
        t_fail++;
        printf("FAIL %s:%d: %s = %ld/10000, want %ld/10000\n", __FILE__, line, what, g, w);
    }
}
#define FNEAR(got, want, eps) fnear((got), (want), (eps), #got, __LINE__)

static long rnd(float v)
{
    return (long)ce_f2i_round(v);
}

/* ---------------------------------------------------------------- RpmCalculator */

static void assign_rpm(eng *e, float v)
{
    e->prev_rpm = e->rpm;
    e->rpm = v;
    ce_tcam_set_rpm(&e->cam, v);
}

static p_bool is_zero(float v)
{
    return !(v < 0.0f) && !(v > 0.0f);
}

static void set_rpm(eng *e, float v)
{
    if (v > 30000.0f)                     /* MAX_ALLOWED_RPM */
        v = 0.0f;
    assign_rpm(e, v);
    if (is_zero(e->rpm))
        e->state = ST_STOPPED;
    else if (e->rpm >= e->cranking_rpm)
        e->state = ST_RUNNING;
    else if (e->state == ST_STOPPED || e->state == ST_SPINUP)
        e->state = ST_CRANKING;
}

static void inst_reset(eng *e)
{
    memset(e->tole, 0, sizeof(e->tole));
    memset(e->spin, 0, sizeof(e->spin));
    e->spin_idx = 0;
    e->prev_inst = 0.0f;
    e->inst = 0.0f;
}

/* setStopSpinning */
static void stop_spinning(eng *e)
{
    e->spinning = P_FALSE;
    (void)ce_tcam_take_disturbed(&e->cam);
    if (!is_zero(e->rpm))
        assign_rpm(e, 0.0f);
    e->state = ST_STOPPED;
}

/* setSpinningUp, from Engine::OnTriggerStateProperState */
static void spinning_up(eng *e)
{
    if (!e->faster)
        return;
    if (e->state == ST_STOPPED && !e->spinning) {
        e->state = ST_SPINUP;
        e->spin_idx = 0;
        e->spinning = P_TRUE;
    }
    if (e->state == ST_SPINUP && !e->dec.synced) {
        /* setLastEventTimeForInstantRpm */
        if (e->spin_idx >= (int)P_ARRAY_LEN(e->spin))
            return;
        e->spin[e->spin_idx] = e->now;
        e->spin_idx += e->tw.only_rising ? 2 : 1;
    }
}

static void move_presync(eng *e)
{
    int size = ce_tw_length(&e->tw), n, src, dst;
    n = e->spin_idx < size ? e->spin_idx : size;
    if (n >= size) {
        src = e->spin_idx - size;
        dst = 0;
    } else {
        src = 0;
        dst = size - e->spin_idx;
    }
    if (n > 0)
        memcpy(e->tole + dst, e->spin + src, (size_t)n * sizeof(e->tole[0]));
}

/* rotateArray: element i moves to (i + offset) % size */
static void rotate_u32(p_u32 *a, int size, int off)
{
    static p_u32 tmp[LEN_MAX];
    int i;
    if (size <= 0 || size > LEN_MAX)
        return;
    off %= size;
    if (off < 0)
        off += size;
    for (i = 0; i < size; i++)
        tmp[(i + off) % size] = a[i];
    for (i = 0; i < size; i++)
        a[i] = tmp[i];
}

static void rotate_f(float *a, int size, int off)
{
    static float tmp[LEN_MAX];
    int i;
    if (size <= 0 || size > LEN_MAX)
        return;
    off %= size;
    if (off < 0)
        off += size;
    for (i = 0; i < size; i++)
        tmp[(i + off) % size] = a[i];
    for (i = 0; i < size; i++)
        a[i] = tmp[i];
}

/* the engine's part of syncEnginePhaseAndReport: instantRpm.offsetIndices */
static void take_offset(eng *e)
{
    if (e->cam.index_offset != 0) {
        int total = ce_tw_size(&e->tw) * ce_tcam_crank_divider(e->tw.mode);
        rotate_u32(e->tole, total, e->cam.index_offset);
        rotate_f(e->ival, total, e->cam.index_offset);
        e->cam.index_offset = 0;
    }
}

static float calc_inst(eng *e, int idx)
{
    p_u32 prev_time = e->tole[idx], t90, dt;
    float cur, prev, diff, r;
    int pi;

    e->tole[idx] = e->now;
    cur = e->ang.a[idx];
    prev = ce_tw_wrap(cur - 90.0f, e->cam.cycle);
    pi = ce_tw_find_angle_index(&e->tw, &e->ang, prev);
    t90 = e->tole[pi];
    diff = ce_tw_wrap(cur - e->ang.a[pi], e->cam.cycle);
    if (pi == idx) {                      /* single-tooth trigger */
        t90 = prev_time;
        diff = e->cam.cycle;
    }
    if (t90 == 0u)
        return e->prev_inst;
    dt = e->now - t90;
    if (dt == 0u)
        return e->prev_inst;
    r = (60000000.0f / 360.0f * 100.0f) * diff / (float)dt;
    e->ival[idx] = r;
    if (r < 25.0f)                        /* RPM_LOW_THRESHOLD */
        return e->prev_inst;
    e->prev_inst = r;
    return r;
}

/* Timer::getElapsedSeconds */
static float elapsed_s(p_u32 since, p_u32 now)
{
    return (1.0f / 1000000.0f) * ((float)(p_u32)(now - since) / 100.0f);
}

/* rpmShaftPositionCallback (validateCamVvtCounters is ce_tcam_crank's) */
static void rpm_callback(eng *e, p_u32 idx)
{
    if (idx == 0u) {
        /* checkIfSpinning: lastTdcTimer within 2 s; the engine moved at this edge */
        p_bool had = e->tdc_set && !(elapsed_s(e->tdc_time, e->now) > 2.0f);
        float period = e->tdc_set ? elapsed_s(e->tdc_time, e->now) : 42.9f;
        p_bool disturbed = ce_tcam_take_disturbed(&e->cam);
        e->tdc_set = P_TRUE;
        e->tdc_time = e->now;
        if (had) {
            if (!e->always_inst && !disturbed) {
                if (is_zero(period)) {
                    set_rpm(e, 0.0f);
                } else {
                    int mult = (int)ce_tw_engine_cycle(e->tw.mode) / 360;
                    set_rpm(e, (float)(60 * mult) / period);
                }
            }
        } else {
            move_presync(e);
        }
        e->revs++;
    }
    e->inst = calc_inst(e, (int)idx);
    if (e->always_inst)
        set_rpm(e, e->inst);
    else if (e->state == ST_SPINUP)
        assign_rpm(e, e->inst);
}

static void vq_insert(p_u32 t, int vvt, int bank, int rise);

/* tdcMarkCallback: the moment of the TDC mark (the engine sniffer is on below
   engineSnifferRpmThreshold, 2500 rpm), us; queued as an event for the VQ test */
static void tdc_mark(eng *e, p_u32 idx)
{
    if (idx == 0u && !is_zero(e->rpm)) {
        int rev2 = (int)(e->revs % 2u);
        float tdc = ce_tw_wrap(e->cam.tdc, e->cam.cycle);
        float delay_us = e->cam.one_deg_us * tdc;
        p_u32 moment = e->now + (p_u32)ce_f2i(delay_us * 100.0f);   /* sumTickAndFloat */
        e->tdc_moment_us[rev2] = moment / 100u;
        if (e->tdc_queue)
            vq_insert(moment, 2, 0, 0);
    }
}

/* ---------------------------------------------------------------- the stand-in engine */

static void eng_init(eng *e, int type, int mode, int total, int skipped, float global_offset,
    const ce_tcam_cfg *k, p_bool faster, p_bool always_inst, float cranking_rpm)
{
    memset(e, 0, sizeof(*e));
    ce_tw_reset(&e->tw);
    ce_tws_init(&e->tw, type, mode, total, skipped);
    e->dec.ticks_per_s = TPS;
    e->dec.trigger_type = type;
    (void)ce_tdec_find_sync(&e->dec, &e->tw);
    ce_tdec_reset(&e->dec);
    ce_tw_prepare_angles(&e->tw, &e->ang);
    ce_tcam_init(&e->cam, k, &e->tw, &e->dec, &e->ang, e->tw.tdc_position + global_offset);
    e->faster = faster;
    e->always_inst = always_inst;
    e->cranking_rpm = cranking_rpm;
}

static void cfg_init(ce_tcam_cfg *k)
{
    memset(k, 0, sizeof(*k));
    k->sync_cam = 0;
    k->pos_2jz = 95;                      /* rusEFI defaults */
    k->prec_2jz = 40;
}

/* handleShaftSignal(signalIndex, isRising, now) */
static void shaft(eng *e, int channel, p_bool rise)
{
    int sig;
    p_bool was;
    p_u32 idx = 0u, errs;
    int r;

    if (channel == 1 && !e->tw.need_second)
        return;
    sig = (channel ? 2 : 0) + (rise ? 1 : 0);
    if (e->tw.only_rising && !rise)
        return;                           /* isUsefulSignal */
    /* decodeTriggerEvent's stall check: OnTriggerSynchronizationLost stops the rpm and
       resets the instant rpm; ce_tcam_crank resets the decoders */
    if (!e->dec.timer_started || e->now - e->dec.last_event_time > TPS) {
        stop_spinning(e);
        inst_reset(e);
    }
    e->dec.rpm = e->rpm;
    was = e->dec.synced;
    errs = e->cam.trigger_errors;
    r = ce_tcam_crank(&e->cam, sig, e->now, &idx);
    if (e->cam.trigger_errors != errs) {
        inst_reset(e);                    /* onTriggerError */
        e->tdc_set = P_FALSE;
    }
    if (!(was && !e->dec.synced && e->dec.index >= (p_u32)ce_tw_size(&e->tw)))
        spinning_up(e);                   /* OnTriggerStateProperState */
    if (r) {
        rpm_callback(e, idx);
        tdc_mark(e, idx);
        /* decodeMapCam, after the main trigger callback */
        if (ce_tcam_map(&e->cam, e->instant_map, e->rpm, e->now))
            take_offset(e);
    }
}

static void move_us(eng *e, int us)
{
    e->now += (p_u32)us * 100u;
}

static void fire_rise(eng *e, float ms)
{
    move_us(e, (int)ce_f2i(ms * 1000.0f));
    shaft(e, 0, P_TRUE);
}

static void fire_fall(eng *e, float ms)
{
    move_us(e, (int)ce_f2i(ms * 1000.0f));
    shaft(e, 0, P_FALSE);
}

/* hwHandleVvtCamSignal(TriggerValue) / handleVvtCamSignal */
static void cam_front(eng *e, int input, int front)
{
    ce_tcam_cam(&e->cam, input, front, e->now);
    take_offset(e);
}

/* hwHandleVvtCamSignal(bool): with the input's inversion */
static void cam_bool(eng *e, int input, p_bool rise)
{
    ce_tcam_cam_edge(&e->cam, input, rise, e->now);
    take_offset(e);
}

static p_u32 cam_warnings(const eng *e)
{
    return e->cam.w_no_cam + e->cam.w_sync_close + e->cam.w_no_mode + e->cam.w_honda_k;
}

static void clear_warnings(eng *e)
{
    e->cam.w_no_cam = e->cam.w_sync_close = e->cam.w_no_mode = e->cam.w_honda_k = 0u;
}

/* ---------------------------------------------------------------- the tests */

/* TEST(trigger, testCamInput): one tooth on the crank, one on the cam */
static void cam_input(void)
{
    ce_tcam_cfg k;
    int i;
    p_bool rpm_ok = P_TRUE;
    p_u32 errs;

    cfg_init(&k);
    k.mode[0] = CE_VVT_SINGLE_TOOTH;
    k.offset[0] = 360.0f;
    k.present[0] = P_TRUE;                /* camInputs[0] = A10 */
    /* TEST_ENGINE, globalTriggerAngleOffset -37, setCrankOperationMode, TT_HALF_MOON */
    eng_init(&E, CE_TT_HALF_MOON, CE_OM_CRANK, 0, 0, -37.0f, &k, P_TRUE, P_FALSE, 550.0f);
    EQ(rnd(E.rpm), 0);
    for (i = 0; i < 5; i++) {
        fire_rise(&E, 25.0f);
        fire_fall(&E, 25.0f);
    }
    EQ(rnd(E.rpm), 1200);
    EQ(cam_warnings(&E), 0);
    errs = E.dec.total_errors;
    for (i = 0; i < 600; i++) {
        fire_rise(&E, 25.0f);
        fire_fall(&E, 25.0f);
    }
    /* asserting that lack of camshaft signal would be detected: one warning code */
    CHECK(E.cam.w_no_cam > 0u);
    EQ(cam_warnings(&E) - E.cam.w_no_cam, 0);
    EQ(E.dec.total_errors - errs, 0);
    clear_warnings(&E);
    for (i = 0; i < 600; i++) {
        move_us(&E, 10000);
        /* cam comes every other crank rev */
        if (i % 2 == 0)
            cam_front(&E, 0, CE_TV_RISE);
        move_us(&E, 15000);
        shaft(&E, 0, P_TRUE);
        if (rnd(E.rpm) != 1200)
            rpm_ok = P_FALSE;
        move_us(&E, 25000);
        shaft(&E, 0, P_FALSE);
    }
    CHECK(rpm_ok);
    /* asserting that error code has cleared */
    EQ(cam_warnings(&E), 0);
    EQ(E.dec.total_errors - errs, 0);
    FNEAR(ce_tcam_vvt(&E.cam, 0, 0), 71.0f, 1.0e-3f);
    CHECK(ce_tcam_phase_synced(&E.cam));
}

/* TEST(trigger, testNB2CamInput): Miata NB2 crank (TT_MIATA_VVT) and its 3-tooth cam */
static void nb2_cam_input(void)
{
    ce_tcam_cfg k;
    int i, before = 5;

    cfg_init(&k);
    k.mode[0] = CE_VVT_MIATA_NB;
    k.offset[0] = 98.0f;
    /* MAZDA_MIATA_NB2, isFasterEngineSpinUpEnabled = false, cranking.rpm 400 */
    eng_init(&E, CE_TT_MIATA_VVT, CE_OM_CRANK, 0, 0, 0.0f, &k, P_FALSE, P_FALSE, 400.0f);
    EQ(rnd(E.rpm), 0);
    for (i = 0; i < 6; i++) {
        fire_rise(&E, 9.0f);              /* 25 * 70 / 180, in int */
        fire_rise(&E, 15.0f);             /* 25 * 110 / 180 */
        EQ(rnd(E.rpm), 0);
    }
    fire_rise(&E, 9.0f);
    fire_rise(&E, 15.0f);
    /* first time we have RPM */
    EQ(rnd(E.rpm), 1250);
    /* need to be out of VVT sync to see VVT sync in action */
    fire_rise(&E, 9.0f);
    fire_rise(&E, 15.0f);
    EQ(E.dec.sync_counter, before);
    CHECK(before % 4 != 0);               /* SYMMETRICAL_CRANK_SENSOR_DIVIDER */

    move_us(&E, 3000);                    /* shifting VVT phase a few angles */
    cam_bool(&E, 0, P_TRUE);
    /* first gap - long */
    move_us(&E, 130000);
    cam_bool(&E, 0, P_FALSE);
    move_us(&E, 30000);
    cam_bool(&E, 0, P_TRUE);
    /* second gap - short */
    move_us(&E, 10000);
    cam_bool(&E, 0, P_FALSE);
    move_us(&E, 10000);
    cam_bool(&E, 0, P_TRUE);
    FNEAR(ce_tcam_vvt(&E.cam, 0, 0), 0.0f, 0.0f);
    EQ(E.dec.sync_counter, before);
    /* third gap - long */
    move_us(&E, 130000);
    cam_bool(&E, 0, P_FALSE);
    move_us(&E, 30000);
    cam_bool(&E, 0, P_TRUE);
    FNEAR(ce_tcam_vvt(&E.cam, 0, 0), 290.5f, 0.01f);     /* EPS2D */
    /* actually position based on VVT! */
    EQ(E.dec.sync_counter, before + 3);
    CHECK(ce_tcam_phase_synced(&E.cam));
    EQ(E.cam.phase_resyncs, 1);
    /* rusEFI also asserts waveChart.getSize() == 40: the engine sniffer is not ported */
}

/* TEST(sensors, test2jz) */
static void toyota_2jz(void)
{
    ce_tcam_cfg k;
    int i;

    cfg_init(&k);
    k.mode[0] = CE_VVT_TOYOTA_3_TOOTH;
    /* TOYOTA_2JZ_GTE_VVTi: setCrankOperationMode, globalTriggerAngleOffset 155;
       isFasterEngineSpinUpEnabled = false; trigger TT_HALF_MOON */
    eng_init(&E, CE_TT_HALF_MOON, CE_OM_CRANK, 0, 0, 155.0f, &k, P_FALSE, P_FALSE, 550.0f);
    EQ(rnd(E.rpm), 0);
    for (i = 0; i < 2; i++) {
        fire_rise(&E, 12.5f);
        fire_fall(&E, 12.5f);
        EQ(rnd(E.rpm), 0);
    }
    fire_rise(&E, 12.5f);
    fire_fall(&E, 12.5f);
    /* first time we have RPM */
    FNEAR(E.rpm, 2400.0f, 0.0f);
    move_us(&E, 3000);                    /* shifting VVT phase a few angles */
    cam_front(&E, 0, CE_TV_FALL);
    cam_front(&E, 0, CE_TV_RISE);
    /* 12.5 ms + 3 ms of a 25 ms revolution = 223.2 degrees from the sync point, minus the
       155 degree trigger offset = 68.2 */
    FNEAR(E.cam.vvt_event_pos[0][0], 68.2f, 1.0e-3f);    /* EPS3D */
}

/* TEST(trigger, testQuadCamInput): two banks, two cams each */
static void quad_cam(void)
{
    ce_tcam_cfg k;
    float base = -80.2f, one_ms;
    int i;

    cfg_init(&k);
    k.mode[0] = CE_VVT_SINGLE_TOOTH;
    k.mode[1] = CE_VVT_SINGLE_TOOTH;
    k.present[0] = P_TRUE;
    /* TEST_ENGINE, offset -37, isFasterEngineSpinUpEnabled = false, alwaysInstantRpm */
    eng_init(&E, CE_TT_HALF_MOON, CE_OM_CRANK, 0, 0, -37.0f, &k, P_FALSE, P_TRUE, 550.0f);
    EQ(rnd(E.rpm), 0);
    fire_fall(&E, 12.5f);
    fire_rise(&E, 12.5f);
    EQ(rnd(E.rpm), 0);
    fire_fall(&E, 12.5f);
    fire_rise(&E, 12.5f);
    /* first time we have RPM */
    FNEAR(E.rpm, 2400.0f, 0.0f);
    /* need to be out of VVT sync to see VVT sync in action */
    for (i = 0; i < 3; i++) {
        fire_fall(&E, 12.5f);
        fire_rise(&E, 12.5f);
    }
    move_us(&E, 3000);                    /* shifting VVT phase a few angles */
    /* Cams should have no position yet */
    for (i = 0; i < CE_TCAM_INPUTS; i++)
        FNEAR(ce_tcam_vvt(&E.cam, i / 2, i % 2), 0.0f, 0.0f);
    for (i = 0; i < CE_TCAM_INPUTS; i++)
        cam_front(&E, i, CE_TV_RISE);
    /* All four cams should now have the same position */
    for (i = 0; i < CE_TCAM_INPUTS; i++)
        FNEAR(ce_tcam_vvt(&E.cam, i / 2, i % 2), base, 1.0e-3f);
    /* Now fire cam events again, but with time gaps between each */
    for (i = 0; i < CE_TCAM_INPUTS; i++) {
        move_us(&E, 1000);
        cam_front(&E, i, CE_TV_RISE);
    }
    /* All four cams should have different positions, each retarded by 1ms from the last */
    one_ms = 1000.0f / E.cam.one_deg_us;
    for (i = 0; i < CE_TCAM_INPUTS; i++)
        FNEAR(ce_tcam_vvt(&E.cam, i / 2, i % 2), base - one_ms * (float)(i + 1), 1.0e-3f);
}

/* TEST(trigger, camDecoderFedWhileCrankNotSynchronized) */
static void cam_fed_unsynced(void)
{
    ce_tcam_cfg k;
    int i;
    p_u32 counter;

    cfg_init(&k);
    k.mode[0] = CE_VVT_BOSCH_QUICK_START;
    /* TEST_ENGINE (cam operation mode), TT_TOOTHED_WHEEL_60_2 */
    eng_init(&E, CE_TT_TOOTHED_WHEEL_60_2, CE_OM_CAM, 0, 0, 0.0f, &k, P_TRUE, P_FALSE, 550.0f);
    CHECK(!E.dec.synced);
    counter = E.cam.cam_counter;
    for (i = 0; i < 12; i++) {
        move_us(&E, 10000);
        ce_tcam_cam(&E.cam, 0, i % 2 == 0 ? CE_TV_RISE : CE_TV_FALL, E.now);
    }
    EQ(E.cam.rise[0], 6);
    EQ(E.cam.fall[0], 6);
    /* the cam decoder has seen the edges: it uses the rising ones, 20 ms apart */
    EQ(E.cam.vvt_tooth_us[0][0], 20000);
    /* nothing which compares the cam against crank position has run */
    EQ(E.cam.cam_counter, counter);
    CHECK(!(ce_tcam_phase_synced(&E.cam) && E.dec.synced));
}

/* test_toyota_3_tooth_cam.cpp test3tooth: a 2JZ cam tooth outside the window is ignored */
static void three_tooth(int revs_before, int teeth_before, p_bool expect_sync, int expect_resync)
{
    ce_tcam_cfg k;
    int i, j;
    float expected;

    cfg_init(&k);
    k.mode[0] = CE_VVT_TOYOTA_3_TOOTH;
    k.offset[0] = 35.0f;
    /* TEST_ENGINE, skippedWheelOnCam = false: 12-1 on the crank */
    eng_init(&E, CE_TT_TOOTHED_WHEEL, CE_OM_CRANK, 12, 1, 0.0f, &k, P_TRUE, P_FALSE, 550.0f);
    EQ(rnd(E.rpm), 0);
    /* Get the crank sync'd */
    for (i = 0; i < 4; i++) {
        fire_fall(&E, 1.0f);
        fire_rise(&E, 9.0f);
    }
    EQ(rnd(E.rpm), 0);
    /* skipped tooth - should sync here */
    fire_fall(&E, 1.0f);
    fire_rise(&E, 19.0f);
    EQ(rnd(E.rpm), 500);
    /* We should be at TDC */
    FNEAR(E.cam.decoded_phase, 0.0f, 0.0f);
    for (i = 0; i < revs_before; i++) {
        for (j = 0; j < 10; j++) {
            fire_fall(&E, 1.0f);
            fire_rise(&E, 9.0f);
        }
        fire_fall(&E, 1.0f);
        fire_rise(&E, 19.0f);
    }
    for (i = 0; i < teeth_before; i++) {
        fire_fall(&E, 1.0f);
        fire_rise(&E, 9.0f);
    }
    expected = (float)(360 * revs_before + 30 * teeth_before);
    FNEAR(E.cam.decoded_phase, expected, 0.0f);
    /* No full sync yet, no VVT has arrived */
    CHECK(!ce_tcam_phase_synced(&E.cam));
    /* Now fire a cam tooth - this shouldn't change engine phase, should set VVT position */
    cam_bool(&E, 0, P_TRUE);
    EQ(E.cam.phase_resyncs, expect_resync);
    EQ(ce_tcam_phase_synced(&E.cam), expect_sync);
    if (expect_sync) {
        FNEAR(ce_tcam_vvt(&E.cam, 0, 0), 5.0f, 0.0f);
        fire_fall(&E, 1.0f);
        fire_rise(&E, 9.0f);
        FNEAR(E.cam.decoded_phase, 60.0f, 0.0f);
    } else {
        FNEAR(ce_tcam_vvt(&E.cam, 0, 0), 0.0f, 0.0f);
    }
}

static void toyota_3_tooth(void)
{
    three_tooth(0, 5, P_FALSE, 0);        /* TestSecondToothInPhase */
    three_tooth(1, 5, P_FALSE, 0);        /* TestSecondToothOutOfPhase */
    three_tooth(0, 9, P_FALSE, 0);        /* TestThirdToothInPhase */
    three_tooth(1, 9, P_FALSE, 0);        /* TestThirdToothOutOfPhase */
}

/* TEST(TriggerDecoder, PrimaryDecoderNoDisambiguation / PrimaryDecoderNeedsDisambiguation):
   a 4-1 wheel, the decoder alone (no engine listener) */
static void disambiguation(int mode)
{
    static ce_tw s;
    static ce_tdec d;
    static ce_tw_angles a;
    static ce_tcam c;
    ce_tcam_cfg k;
    p_u32 t = 0u, idx;
    static const int gap[4] = { 1, 1, 1, 2 };
    int i;

    cfg_init(&k);
    ce_tw_reset(&s);
    ce_tws_init(&s, CE_TT_TOOTHED_WHEEL, mode, 4, 1);
    memset(&d, 0, sizeof(d));
    d.ticks_per_s = TPS;
    (void)ce_tdec_find_sync(&d, &s);
    ce_tdec_reset(&d);
    ce_tw_prepare_angles(&s, &a);
    ce_tcam_init(&c, &k, &s, &d, &a, s.tdc_position);
    for (i = 0; i < 4; i++) {
        /* three boring evenly spaced teeth, then the missing tooth, 2x normal length */
        t += (p_u32)gap[i] * 100000u;     /* MS2NT */
        (void)ce_tcam_crank(&c, CE_EV_PRIMARY_RISE, t, &idx);
    }
    CHECK(d.synced);
    if (mode == CE_OM_CAM) {
        /* Has "full" sync, doesn't need cam information to sync */
        CHECK(ce_tcam_phase_synced(&c));
    } else {
        /* Does not have full sync, this trigger is ambiguous */
        CHECK(!ce_tcam_phase_synced(&c));
        /* Provide cam assist information to the primary trigger */
        (void)ce_tcam_sync_phase(&c, 2, 0);
        CHECK(ce_tcam_phase_synced(&c));
        /* If there's a trigger error, we lose full sync */
        ce_tcam_reset_phase(&c);          /* onTriggerError's phase part */
        CHECK(!ce_tcam_phase_synced(&c));
        /* and ce_tcam_crank calls it on a real error: a missing tooth comes early */
        (void)ce_tcam_sync_phase(&c, 2, 0);
        CHECK(ce_tcam_phase_synced(&c));
        t += 100000u;
        (void)ce_tcam_crank(&c, CE_EV_PRIMARY_RISE, t, &idx);
        t += 200000u;
        (void)ce_tcam_crank(&c, CE_EV_PRIMARY_RISE, t, &idx);
        CHECK(!d.synced);
        EQ(c.trigger_errors, 1);
        CHECK(!ce_tcam_phase_synced(&c));
    }
}

/* TEST(NissanVK56, ReportsCrankRpmWithoutClaimingCamPhase): a crank-only symmetrical
   wheel syncs the crank, but not the engine phase */
static void vk56_no_phase(void)
{
    ce_tcam_cfg k;
    int n;

    cfg_init(&k);
    /* TEST_ENGINE (cam operation mode: the shape picks its own), TT_NISSAN_VK56DE */
    eng_init(&E, CE_TT_NISSAN_VK56DE, CE_OM_CAM, 0, 0, 0.0f, &k, P_TRUE, P_FALSE, 550.0f);
    for (n = 0; n < 8 * 17; n++) {
        int gap = n % 17 == 0 ? 20 : 10;  /* slots 0 and 18 of 36 missing */
        move_us(&E, gap * 100 - 500);
        shaft(&E, 0, P_TRUE);
        move_us(&E, 500);
        shaft(&E, 0, P_FALSE);
    }
    FNEAR(E.rpm, 1666.67f, 1.0f);
    CHECK(E.dec.synced);
    CHECK(!ce_tcam_phase_synced(&E.cam));
    CHECK(!ce_tcam_expect_phase(&E.cam));
}

/* TEST(Suzuki36_2_2, PrimaryInputFromEveryEdgeReportsCrankRpmWithoutCamPhase) */
static void suzuki_no_phase(void)
{
    static const int rises[32] = { 25, 35, 45, 55, 65, 75, 85, 95, 105, 115,
        145, 155, 165, 175, 185, 195, 205, 215, 225, 235, 245, 255,
        265, 275, 285, 295, 305, 315, 325, 335, 345, 355 };
    ce_tcam_cfg k;
    int start, n, bad = 0;

    cfg_init(&k);
    for (start = 0; start < 2 * 32; start++) {
        eng_init(&E, CE_TT_SUZUKI_36_2_2, CE_OM_CAM, 0, 0, 0.0f, &k, P_TRUE, P_FALSE, 550.0f);
        for (n = 0; n < 6 * 2 * 32; n++) {
            int edge = (start + n) % (2 * 32), tooth = edge / 2;
            int gap = tooth == 0 ? 30 : rises[tooth] - rises[tooth - 1];
            /* Each high pulse is 5 degrees. At 100 us/degree RPM is 1666.67. */
            move_us(&E, (edge % 2 == 0 ? gap - 5 : 5) * 100);
            shaft(&E, 0, edge % 2 == 0);
        }
        mix_f(E.rpm);
        if (!(ce_fabs(E.rpm - 1666.67f) <= 1.0f) || !E.dec.synced ||
            ce_tcam_phase_synced(&E.cam) || E.dec.total_errors != 0u)
            bad++;
    }
    EQ(bad, 0);
}

/* ---------------------------------------------------------------- nissan VQ */

#define VQ_EVENTS 1600

typedef struct ev {
    p_u32 t;                  /* ticks */
    p_u8 vvt;                 /* 0 crank, 1 cam, 2 TDC mark (nothing to do here) */
    p_u8 bank;
    p_u8 rise;
} ev;

static ev vq_ev[VQ_EVENTS];
static int vq_n;
static int vq_next;           /* the queue's head: events before it have run */

/* EventQueue::insertTask: before the first later event, but after the head when the head
   has the same time */
static void vq_insert(p_u32 t, int vvt, int bank, int rise)
{
    int pos;
    if (vq_n >= VQ_EVENTS)
        return;
    if (vq_next >= vq_n || t < vq_ev[vq_next].t) {
        pos = vq_next;
    } else {
        pos = vq_next;
        while (pos + 1 < vq_n && vq_ev[pos + 1].t < t)
            pos++;
        pos++;
    }
    memmove(&vq_ev[pos + 1], &vq_ev[pos], (size_t)(vq_n - pos) * sizeof(vq_ev[0]));
    vq_ev[pos].t = t;
    vq_ev[pos].vvt = (p_u8)vvt;
    vq_ev[pos].bank = (p_u8)bank;
    vq_ev[pos].rise = (p_u8)rise;
    vq_n++;
}

/* scheduleTriggerEvents */
static void vq_schedule(const ce_tw *s, int count, int vvt, int bank, int offset)
{
    int r, i, total = 0;
    for (r = 0; r < count; r++) {
        for (i = 0; i < ce_tw_size(s); i++) {
            float angle = (float)offset + ce_tw_angle(s, total);
            int st = ce_tw_channel_state(s, 0, total % ce_tw_size(s));
            p_u32 t = (p_u32)ce_f2i(1.0f * 1000.0f * angle) * 100u;
            vq_insert(t, vvt, bank, st == CE_TV_RISE);
            total++;
        }
    }
}

/* EngineTestHelper::setTimeAndInvokeEventsUs(us): every event due by then, in queue
   order (an event queued while they run is run too if it is due) */
static void vq_until(eng *e, p_u32 us)
{
    while (vq_next < vq_n && vq_ev[vq_next].t <= us * 100u) {
        ev v = vq_ev[vq_next++];
        e->now = v.t;
        if (v.vvt == 1)
            cam_front(e, v.bank * CE_TCAM_CAMS, v.rise ? CE_TV_RISE : CE_TV_FALL);
        else if (v.vvt == 0)
            shaft(e, 0, v.rise);
    }
}

/* TEST(nissan, vq_vvt) */
static void nissan_vq(void)
{
    static ce_tw crank, vvt;
    ce_tcam_cfg k;
    int cycles = 48, queue = 0;
    p_bool synced_ok = P_TRUE, pos_ok = P_TRUE;
    float worst = 0.0f;

    cfg_init(&k);
    k.mode[0] = CE_VVT_NISSAN_VQ;
    k.offset[0] = 157.0f;                 /* NISSAN_VQ_VVT_OFFSET */
    k.offset[2] = 157.0f - 360.0f;        /* + NISSAN_VQ_CAM_OFFSET */
    k.invert[0] = P_TRUE;                 /* invertCamVVTSignal: not used by this feed */
    /* HELLEN_121_NISSAN_6_CYL: TT_NISSAN_VQ35; isFasterEngineSpinUpEnabled = false */
    eng_init(&E, CE_TT_NISSAN_VQ35, CE_OM_CRANK, 0, 0, 0.0f, &k, P_FALSE, P_FALSE, 550.0f);
    E.tdc_queue = P_TRUE;

    vq_n = 0;
    vq_next = 0;
    ce_tw_reset(&crank);
    ce_tws_initializeNissanVQ35crank(&crank);
    vq_schedule(&crank, cycles, 0, 0, 0);
    ce_tw_reset(&vvt);
    ce_tws_initializeNissanVQvvt(&vvt);
    vq_schedule(&vvt, cycles / 6, 1, 0, 13);
    vq_schedule(&vvt, cycles / 6, 1, 1, (int)(720.0f + 13.0f + -360.0f));

    vq_until(&E, 1473000u);
    EQ(rnd(E.rpm), 167);
    vq_until(&E, 1475000u);
    EQ(rnd(E.rpm), 167);
    vq_until(&E, 3593000u);
    CHECK(E.cam.vvt[0][0].synced);
    /* while (head = scheduler.getHead()): run to the head's time, then the checks */
    CHECK(vq_n < VQ_EVENTS);
    while (vq_next < vq_n) {
        float d;
        int was = vq_next;
        vq_until(&E, vq_ev[vq_next].t / 100u);
        if (vq_next == was) {
            CHECK(0);                     /* a moment between two microseconds: stuck */
            break;
        }
        if (!E.cam.vvt[0][0].synced)
            synced_ok = P_FALSE;
        /* let's celebrate that vvtPosition stays the same */
        d = ce_fabs(E.cam.vvt_pos[0][0] - 34.0f);
        if (d > worst)
            worst = d;
        if (!(d <= 0.01f))
            pos_ok = P_FALSE;
        queue++;
    }
    CHECK(synced_ok);
    CHECK(pos_ok);
    mix_f(worst);
    /* the queue also holds the engine sniffer's TDC marks: all but the last fall on a
       trigger event's time */
    EQ(queue, 432);
    CHECK(E.cam.vvt[1][0].synced);
    FNEAR(E.cam.vvt_pos[0][0], 34.0f, 0.01f);
    FNEAR(E.cam.vvt_pos[1][0], 34.0f, 0.01f);
    EQ(cam_warnings(&E), 0);
    EQ(E.dec.total_errors, 0);
}

/* TEST(miata, miata_na_tdc): the NA trigger fed by the emulator; TDC mark moments */
static void miata_na_tdc(void)
{
    ce_tcam_cfg k;
    int i, n;

    cfg_init(&k);
    /* FRANKENSO_MIATA_NA6_MAP: TT_MAZDA_MIATA_NA, cranking.rpm 400; alwaysInstantRpm */
    eng_init(&E, CE_TT_MAZDA_MIATA_NA, CE_OM_CAM, 0, 0, 0.0f, &k, P_TRUE, P_TRUE, 400.0f);
    n = ce_tw_size(&E.tw);
    for (i = 0; i <= 6 * n; i++) {
        int st = i % n, pv = (st + n - 1) % n, w;
        E.now = (p_u32)ce_f2i((float)CE_TDEC_SIM_PERIOD * ((float)(i / n) + E.tw.switch_time[st])) * 100u;
        for (w = 0; w < CE_TW_WHEELS; w++) {
            int cur = ce_tw_channel_state(&E.tw, w, st);
            if (ce_tw_channel_state(&E.tw, w, pv) == cur)
                continue;                 /* needEvent */
            shaft(&E, w, cur == CE_TV_RISE);
        }
    }
    EQ(rnd(E.rpm), 167);
    /* let's assert TDC position and sync point */
    EQ(E.tdc_moment_us[0] % (p_u32)CE_TDEC_SIM_PERIOD, 293999);
    EQ(E.tdc_moment_us[1] % (p_u32)CE_TDEC_SIM_PERIOD, 293999);
}

/* the tune: field conversion and the checks */
static void tune(void)
{
    static ce_cfg c;
    ce_tcam_cfg k;

    ce_cfg_defaults(&c);
    CHECK(ce_tcam_check(&c) == 0);
    ce_tcam_cfg_tune(&k, &c);
    EQ(k.mode[0], CE_VVT_INACTIVE);
    EQ(k.pos_2jz, 95);
    EQ(k.prec_2jz, 40);
    c.vvt_cam_mode1 = CE_VVT_MIATA_NB;
    c.vvt_cam_off1 = 980;
    c.vvt_cam_in1 = 1;
    c.vvt_cam_inv = 1;
    CHECK(ce_cfg_check(&c) == 0);
    ce_tcam_cfg_tune(&k, &c);
    EQ(k.mode[0], CE_VVT_MIATA_NB);
    FNEAR(k.offset[0], 98.0f, 1.0e-4f);
    CHECK(k.present[0] && !k.present[1]);
    CHECK(k.invert[0] && !k.invert[1]);
    c.vvt_cam_mode2 = CE_VVT_MAP_V_TWIN;                /* the MAP cam is cam position 1's: not the exhaust cam's */
    CHECK(ce_cfg_check(&c) != 0);
    c.vvt_cam_mode2 = CE_VVT_COUNT;
    CHECK(ce_cfg_check(&c) != 0);
    c.vvt_cam_mode2 = CE_VVT_INACTIVE;
    c.vvt_cam_sync = 1;                   /* bank 1 exhaust: no input */
    CHECK(ce_cfg_check(&c) != 0);
    c.vvt_cam_sync = 0;
    c.vvt_cam_mode1 = CE_VVT_HONDA_K_INTAKE;
    CHECK(ce_cfg_check(&c) != 0);
    c.vvt_cam_mode1 = CE_VVT_MIATA_NB;
    c.vvt_cam_in3 = 1;
    c.vvt_cam_in1 = 0;
    c.vvt_cam_sync = 2;
    CHECK(ce_cfg_check(&c) != 0);         /* bank 2 without bank 1 */
    c.vvt_cam_in1 = 1;
    CHECK(ce_cfg_check(&c) == 0);
    c.vvt_cam_gap_on = 1;
    CHECK(ce_cfg_check(&c) != 0);         /* no gaps */
    c.vvt_cam_gap_n = 1;
    c.vvt_cam_gfrom1 = 1500;
    c.vvt_cam_gto1 = 1000;
    CHECK(ce_cfg_check(&c) != 0);
    c.vvt_cam_gto1 = 2500;
    CHECK(ce_cfg_check(&c) == 0);
    c.vvt_cam_gap_n = 5;
    CHECK(ce_cfg_check(&c) != 0);         /* range */
}

/* every vvt mode builds a cam shape that syncs, as rusEFI's would */
static void all_modes(void)
{
    ce_tcam_cfg k;
    int m, bad = 0;
    for (m = 1; m < CE_VVT_COUNT; m++) {
        if (ce_tcam_vvt_type(m) < 0)
            continue;
        cfg_init(&k);
        k.mode[0] = m;
        k.mode[1] = m;
        eng_init(&E, CE_TT_TOOTHED_WHEEL_60_2, CE_OM_CRANK, 0, 0, 0.0f, &k, P_FALSE, P_FALSE,
                 550.0f);
        if (E.cam.shape_error)
            bad++;
        t_mix_u32((p_u32)m);
        t_mix_u32((p_u32)E.cam.vvt_shape[0].sync_index);
        t_mix_u32((p_u32)ce_tw_size(&E.cam.vvt_shape[0]));
    }
    EQ(bad, 0);
    EQ(ce_tcam_vvt_type(CE_VVT_CUSTOM_25), -1);
    EQ(ce_tcam_vvt_type(CE_VVT_MIATA_NB), CE_TT_VVT_MIATA_NB);
}

/* smartFireTriggerEvents2(count, delayMs): count rise/fall pairs; the scheduler part of
   smartFire* (executing the queue) is not modelled */
static void fire_pairs(eng *e, int count, float ms)
{
    int i;
    for (i = 0; i < count; i++) {
        fire_rise(e, ms);
        fire_fall(e, ms);
    }
}

/* TEST(trigger, map_cam_by_magic_point) (test_map_cam.cpp): TEST_CRANK_ENGINE (half moon
   on the crank), a cam "input" in VVT_MAP_V_TWIN mode, the phase from the instant MAP.
   Not translated: the limp manager's allowIgnition / allowInjection and the scheduler
   contents (spark events at 193333 / 187333 us), which are the engine's. */
static void map_cam_magic_point(void)
{
    ce_tcam_cfg k;

    cfg_init(&k);
    k.mode[0] = CE_VVT_MAP_V_TWIN;
    k.present[0] = P_TRUE;                /* camInputs[0] = A0 */
    k.map_angle = 90.0f;                  /* mapCamDetectionAnglePosition */
    k.cranking_rpm = 550.0f;
    eng_init(&E, CE_TT_HALF_MOON, CE_OM_CRANK, 0, 0, 0.0f, &k, P_FALSE, P_FALSE, 550.0f);
    CHECK(!ce_tcam_phase_synced(&E.cam));     /* EnginePhase: ignition and injection clear */
    E.instant_map = 100.0f;
    fire_pairs(&E, 10, 200.0f);
    EQ(rnd(E.rpm), 150);
    EQ(E.cam.map_syncs, 1);
    EQ(E.cam.phase_resyncs, 0);
    E.instant_map = 120.0f;
    fire_pairs(&E, 4, 200.0f);
    EQ(E.cam.map_syncs, 2);
    EQ(E.cam.phase_resyncs, 1);
    EQ(E.cam.map_cycle_count, 10);
    CHECK(ce_tcam_phase_synced(&E.cam));      /* ClearReason::None */
    mix_f(E.cam.map_at_point);
    mix_f(E.cam.map_at_diff);
}

/* TEST(trigger, rpmDuringEnginePhaseResync): the rpm stays 150 through the MAP re-sync */
static void map_cam_rpm_resync(void)
{
    ce_tcam_cfg k;
    int i;
    float max_rpm = 0.0f;

    cfg_init(&k);
    k.mode[0] = CE_VVT_MAP_V_TWIN;
    k.present[0] = P_TRUE;
    k.map_angle = 90.0f;
    k.cranking_rpm = 550.0f;
    eng_init(&E, CE_TT_HALF_MOON, CE_OM_CRANK, 0, 0, 0.0f, &k, P_FALSE, P_FALSE, 550.0f);
    E.instant_map = 100.0f;
    fire_pairs(&E, 10, 200.0f);
    EQ(rnd(E.rpm), 150);
    EQ(E.cam.phase_resyncs, 0);
    /* the MAP pattern now disagrees with the assumed phase: the next detection re-syncs
       mid-cycle; the crank speed does not change, so rpm must stay at 150 */
    E.instant_map = 120.0f;
    for (i = 0; i < 8; i++) {
        fire_pairs(&E, 1, 200.0f);
        if (E.rpm > max_rpm)
            max_rpm = E.rpm;
        NEAR(rnd(E.rpm), 150, 1);
    }
    EQ(E.cam.phase_resyncs, 1);
    EQ(rnd(max_rpm), 150);
    EQ(rnd(E.rpm), 150);
}

void test_tcam(void)
{
    map_cam_magic_point();
    map_cam_rpm_resync();
    cam_input();
    nb2_cam_input();
    toyota_2jz();
    quad_cam();
    cam_fed_unsynced();
    toyota_3_tooth();
    disambiguation(CE_OM_CAM);
    disambiguation(CE_OM_CRANK);
    vk56_no_phase();
    suzuki_no_phase();
    nissan_vq();
    miata_na_tdc();
    tune();
    all_modes();
}
