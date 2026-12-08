/* test_dtc.c - diagnostic trouble codes (ce_dtc.c).
 *
 * Translated from rusEFI at 4185dc5 (run with rusefi_test --gtest_filter='PastCodes.*:
 * checkEngineLight.*:CheckEngineLightTest.*': all pass):
 *   unit_tests/tests/test_past_codes.cpp          the PastCodes tests (all nine)
 *   unit_tests/tests/test_check_engine_light.cpp  the MIL blink tests (milControllerBlinks
 *       DiagnosticCode, milRestartsAfterBenchTest, filteredMilPublishesLogicalPulses...,
 *       milSeparatesCodesWithPause..., filteredMilFinishesSequence...) and
 *       filteredSnapshotsPreserveStorageAndOrder
 * with rusEFI's numbers and times (the test clock is a number of microseconds here, where
 * rusEFI's advanceTimeUs moves its mock clock). The warning store, the lamp and the
 * freeze-frame state machine's own cases (not in rusEFI's unit tests) follow. The
 * range-checking CheckEngineLight module of the same test file (voltage faults of the
 * battery, MAP, IAT and TPS) is not part of this port. */
#include <string.h>
#include "t.h"
#include "ce_dtc.h"

static ce_dtc D;
static ce_mil M;
static p_u64 NOW;

static void adv_us(p_u64 us)
{
    NOW += us;
}

static void adv_ms(p_u64 ms)
{
    NOW += ms * 1000u;
}

static void mix_s(const char *s)
{
    t_mix((const unsigned char *)s, strlen(s));
}

/* ------------------------------------------------------------ past codes */

static void past_unique_and_eviction(void)
{
    ce_dtc_past h, snap;
    unsigned i;

    ce_dtc_past_init(&h);
    CHECK(!ce_dtc_past_dirty(&h, &snap));
    CHECK(!ce_dtc_past_add(&h, CE_OBD_None, 100u));
    for (i = 1; i <= 8; i++)
        CHECK(ce_dtc_past_add(&h, (p_u16)i, 100u + i));
    CHECK(ce_dtc_past_dirty(&h, &snap));
    ce_dtc_past_mark_saved(&h, &snap);
    CHECK(!ce_dtc_past_add(&h, 1, 999u));
    CHECK(!ce_dtc_past_dirty(&h, &snap));
    EQ(h.entries[0].timestamp, 101);
    CHECK(ce_dtc_past_add(&h, 9, 109u));
    CHECK(ce_dtc_past_dirty(&h, &snap));
    EQ(snap.count, 8);
    for (i = 0; i < 8; i++) {
        EQ(snap.entries[i].code, i + 2);
        EQ(snap.entries[i].timestamp, 102 + i);
    }
}

static void past_csv_round_trip(void)
{
    ce_dtc_past h, r, snap;
    char csv[CE_DTC_CSV_SIZE];
    size_t size;

    ce_dtc_past_init(&h);
    (void)ce_dtc_past_add(&h, 123, 1791900000UL);
    (void)ce_dtc_past_add(&h, 456, 0u);
    /* ordered by occurrence, even when the RTC is corrected backwards */
    (void)ce_dtc_past_add(&h, 65535u, 1600000000UL);
    size = ce_dtc_past_format(&h, csv);
    CHECK(strcmp(csv, "123,1791900000\n456,\n65535,1600000000\n") == 0);
    mix_s(csv);
    ce_dtc_past_init(&r);
    CHECK(ce_dtc_past_load(&r, csv, size));
    CHECK(!ce_dtc_past_dirty(&r, &snap));
    CHECK(!ce_dtc_past_add(&r, 456, 1791900010UL));
    EQ(r.count, 3);
    EQ(r.entries[1].code, 456);
    EQ(r.entries[1].timestamp, 0);
    EQ(r.entries[2].code, 65535L);
}

static void past_startup_merge(void)
{
    ce_dtc_past h, snap;
    const char csv[] = "1,100\r\n2,101\r\n";

    ce_dtc_past_init(&h);
    (void)ce_dtc_past_add(&h, 2, 200u);
    (void)ce_dtc_past_add(&h, 3, 201u);
    CHECK(ce_dtc_past_load(&h, csv, strlen(csv)));
    CHECK(ce_dtc_past_dirty(&h, &snap));
    EQ(snap.count, 3);
    EQ(snap.entries[0].code, 1);
    EQ(snap.entries[1].code, 2);
    EQ(snap.entries[1].timestamp, 101);
    EQ(snap.entries[2].code, 3);
    EQ(snap.entries[2].timestamp, 201);
}

static void past_startup_duplicates(void)
{
    const char csv[] = "1,1\n2,2\n3,3\n4,4\n5,5\n6,6\n7,7\n8,8\n";
    ce_dtc_past h, startup, snap;

    ce_dtc_past_init(&h);
    (void)ce_dtc_past_add(&h, 8, 100u);
    CHECK(ce_dtc_past_load(&h, csv, strlen(csv)));
    CHECK(!ce_dtc_past_dirty(&h, &snap));

    ce_dtc_past_init(&startup);
    (void)ce_dtc_past_add(&startup, 9, 101u);
    (void)ce_dtc_past_add(&startup, 1, 102u);
    CHECK(ce_dtc_past_load(&startup, csv, strlen(csv)));
    EQ(startup.count, 8);
    EQ(startup.entries[0].code, 2);
    EQ(startup.entries[7].code, 9);
}

static void past_acknowledge_snapshot(void)
{
    ce_dtc_past h, first, second;

    ce_dtc_past_init(&h);
    (void)ce_dtc_past_add(&h, 1, 100u);
    CHECK(ce_dtc_past_dirty(&h, &first));
    /* a write that failed is not acknowledged and stays pending */
    CHECK(ce_dtc_past_dirty(&h, &second));
    EQ(first.revision, second.revision);
    (void)ce_dtc_past_add(&h, 2, 101u);
    ce_dtc_past_mark_saved(&h, &first);
    CHECK(ce_dtc_past_dirty(&h, &second));
    EQ(second.count, 2);
    ce_dtc_past_mark_saved(&h, &second);
    CHECK(!ce_dtc_past_dirty(&h, &first));
}

static void past_empty_file(void)
{
    ce_dtc_past h, snap;

    ce_dtc_past_init(&h);
    CHECK(ce_dtc_past_load(&h, "", 0u));
    CHECK(!ce_dtc_past_dirty(&h, &snap));
    (void)ce_dtc_past_add(&h, 1, 0u);
    CHECK(ce_dtc_past_load(&h, "", 0u));
    CHECK(ce_dtc_past_dirty(&h, &snap));
    EQ(snap.count, 1);
}

static void past_invalid_csv(void)
{
    static const char *const invalid[] = {
        "0,123\n", "65536,123\n", "1,4294967296\n", "1,-1\n",
        "1,123,4\n", "x,123\n", "1,123\n1,456\n", "1,123\n\n",
        "1,1\n2,2\n3,3\n4,4\n5,5\n6,6\n7,7\n8,8\n9,9\n",
        "1,999999999999999999999999\n"
    };
    ce_dtc_past h;
    unsigned i;

    ce_dtc_past_init(&h);
    (void)ce_dtc_past_add(&h, 42, 123u);
    for (i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
        CHECK(!ce_dtc_past_load(&h, invalid[i], strlen(invalid[i])));
        EQ(h.count, 1);
        EQ(h.entries[0].code, 42);
        EQ(h.entries[0].timestamp, 123);
    }
}

static void past_maximum_values(void)
{
    ce_dtc_past h, rebooted;
    const char csv[] = "65535,4294967295\r\n123";
    char out[CE_DTC_CSV_SIZE];
    size_t size;
    unsigned i;

    ce_dtc_past_init(&h);
    CHECK(ce_dtc_past_load(&h, csv, strlen(csv)));
    EQ(h.count, 2);
    CHECK(h.entries[0].timestamp == 4294967295UL);
    EQ(h.entries[1].timestamp, 0);
    for (i = 1; i <= 8; i++)
        (void)ce_dtc_past_add(&h, (p_u16)(65535u - i), 4294967295UL);
    size = ce_dtc_past_format(&h, out);
    EQ(size, 8 * 17);
    ce_dtc_past_init(&rebooted);
    CHECK(ce_dtc_past_load(&rebooted, out, size));
}

static void past_clear_keeps_history(void)
{
    ce_dtc_past before;
    unsigned i;

    ce_dtc_init(&D, 0);
    for (i = 1; i <= CE_DTC_MAX_CODES + 1u; i++)
        ce_dtc_add(&D, (p_u16)i, 0, 1000u, 0u);
    before = D.past;
    EQ(before.count, 8);
    EQ(before.entries[7].code, CE_DTC_MAX_CODES + 1);
    ce_dtc_remove(&D, CE_DTC_MAX_CODES);
    ce_dtc_clear(&D);
    EQ(D.past.count, before.count);
    EQ(D.past.revision, before.revision);
}

/* ------------------------------------------------------------ the lamp */

static p_bool f_map(p_u16 c)       { return c == CE_OBD_OBD_Map_Low; }
static p_bool f_map_iat(p_u16 c)   { return c == CE_OBD_OBD_Map_Low || c == CE_OBD_OBD_Iat_High; }
static p_bool f_not_iat(p_u16 c)   { return c != CE_OBD_OBD_Iat_High; }
static p_bool f_none(p_u16 c)      { (void)c; return P_FALSE; }

static void start(ce_dtc_filter f)
{
    ce_mil_cfg c;

    c.filter = f;
    c.translate = 0;
    NOW = 1000000u;
    ce_dtc_init(&D, 0);
    ce_mil_init(&M, &c);
}

static void mil_slow(p_bool stopped)
{
    ce_mil_slow(&M, &D, NOW, stopped, -1);
}

/* TEST(checkEngineLight, milControllerBlinksDiagnosticCode): 107 is two short pulses,
   one long pulse, eight short pulses */
static void expect_pulse(int ms)
{
    CHECK(ce_mil_lamp_on(&M));
    adv_ms((p_u64)(ms - 1));
    mil_slow(P_TRUE);
    CHECK(ce_mil_lamp_on(&M));
    adv_ms(2u);
    mil_slow(P_TRUE);
    CHECK(!ce_mil_lamp_on(&M));
    adv_us(401000u);
    mil_slow(P_TRUE);
}

static void mil_blinks_code(void)
{
    int i;

    start(0);
    ce_dtc_add(&D, CE_OBD_OBD_Map_Low, 0, NOW, 0u);
    mil_slow(P_TRUE);
    CHECK(!ce_mil_lamp_on(&M));           /* ignition off */
    ce_mil_ignition(&M, P_TRUE);
    mil_slow(P_TRUE);
    /* the lamp is steady on for five seconds, then pauses before the first digit */
    CHECK(ce_mil_lamp_on(&M));
    adv_ms(4999u);
    mil_slow(P_TRUE);
    CHECK(ce_mil_lamp_on(&M));
    adv_ms(2u);
    mil_slow(P_TRUE);
    CHECK(!ce_mil_lamp_on(&M));
    adv_ms(2001u);
    mil_slow(P_TRUE);
    expect_pulse(400);
    expect_pulse(400);
    expect_pulse(1500);
    for (i = 0; i < 8; i++)
        expect_pulse(400);
    /* the sequence is over: the lamp stays off for the pause after the last code */
    CHECK(!ce_mil_lamp_on(&M));
    ce_dtc_clear(&D);
    adv_ms(2001u);
    mil_slow(P_TRUE);
    CHECK(!ce_mil_lamp_on(&M));
    mil_slow(P_TRUE);
    CHECK(ce_mil_lamp_on(&M));            /* engine stopped: the lamp check */
    mil_slow(P_FALSE);                    /* setRpmValue(100) */
    CHECK(!ce_mil_lamp_on(&M));
    mil_slow(P_TRUE);                     /* setStopSpinning */
    CHECK(ce_mil_lamp_on(&M));
}

/* TEST(checkEngineLight, milRestartsAfterBenchTest) */
static void mil_after_bench(void)
{
    start(0);
    ce_mil_ignition(&M, P_TRUE);
    ce_dtc_add(&D, CE_OBD_OBD_Map_Low, 0, NOW, 0u);
    mil_slow(P_TRUE);
    CHECK(ce_mil_lamp_on(&M));
    adv_us(2000000u);
    ce_mil_slow(&M, &D, NOW, P_TRUE, 0);  /* the bench test drives the pin low */
    CHECK(!ce_mil_lamp_on(&M));
    CHECK(!ce_mil_diag_on(&M));
    mil_slow(P_TRUE);                     /* the bench test is over */
    CHECK(ce_mil_lamp_on(&M));
    CHECK(ce_mil_diag_on(&M));
}

/* TEST(checkEngineLight, filteredMilPublishesLogicalPulsesAndSkipsRejectedCodes) */
static void expect_prelude(void)
{
    CHECK(ce_mil_diag_on(&M));
    adv_ms(4999u);
    mil_slow(P_FALSE);
    CHECK(ce_mil_diag_on(&M));
    adv_ms(2u);
    mil_slow(P_FALSE);
    CHECK(!ce_mil_lamp_on(&M));
    adv_ms(2001u);
    mil_slow(P_FALSE);
}

static void expect_pulse_f(int ms)
{
    CHECK(ce_mil_lamp_on(&M));
    CHECK(ce_mil_diag_on(&M));
    CHECK(ce_mil_blinking(&M));
    adv_ms((p_u64)(ms - 1));
    mil_slow(P_FALSE);
    CHECK(ce_mil_diag_on(&M));
    adv_us(2000u);
    mil_slow(P_FALSE);
    CHECK(!ce_mil_lamp_on(&M));
    CHECK(!ce_mil_diag_on(&M));
    CHECK(ce_mil_blinking(&M));           /* the off gap still belongs to the sequence */
    adv_us(401000u);
    mil_slow(P_FALSE);
}

static void mil_filtered(void)
{
    int repeat, i;
    ce_dtc_set codes;

    start(f_map);
    ce_dtc_add(&D, CE_OBD_OBD_Iat_High, 0, NOW, 0u);          /* rejected code first */
    ce_dtc_add(&D, CE_OBD_OBD_Map_Low, 0, NOW, 0u);
    ce_dtc_add(&D, CE_OBD_OBD_TPS1_Primary_High, 0, NOW, 0u);
    mil_slow(P_FALSE);
    CHECK(!ce_mil_lamp_on(&M));           /* ignition off */
    CHECK(!ce_mil_diag_on(&M));
    ce_mil_ignition(&M, P_TRUE);
    mil_slow(P_FALSE);
    /* two whole repetitions of 107: the rejected neighbours are skipped */
    for (repeat = 0; repeat < 2; repeat++) {
        if (repeat > 0) {
            /* the last code is followed by a pause, then idle, then the round starts over */
            CHECK(!ce_mil_lamp_on(&M));
            adv_ms(2001u);
            mil_slow(P_FALSE);
            CHECK(!ce_mil_lamp_on(&M));
            mil_slow(P_FALSE);
        }
        expect_prelude();
        expect_pulse_f(400);
        expect_pulse_f(400);
        expect_pulse_f(1500);
        for (i = 0; i < 8; i++)
            expect_pulse_f(400);
    }
    adv_ms(2001u);                        /* the pause after the last code */
    mil_slow(P_FALSE);
    /* changing the policy while idle: nothing blinks */
    M.cfg.filter = f_none;
    mil_slow(P_FALSE);
    CHECK(!ce_mil_lamp_on(&M));
    CHECK(!ce_mil_diag_on(&M));
    CHECK(!ce_mil_blinking(&M));
    ce_dtc_get(&D, &codes, 0);
    EQ(codes.count, 3);                   /* display filtering never mutates diagnostics */
    /* the stopped-engine lamp check is separate from diagnostic pulses */
    mil_slow(P_TRUE);
    CHECK(ce_mil_lamp_on(&M));
    CHECK(!ce_mil_diag_on(&M));
    ce_mil_ignition(&M, P_FALSE);
    mil_slow(P_TRUE);
    CHECK(!ce_mil_lamp_on(&M));
}

/* measures how long the lamp keeps its state, in ms (rusEFI's measureState) */
static int measure_state(p_bool expected)
{
    int ms = 0;

    CHECK((ce_mil_lamp_on(&M) ? 1 : 0) == (expected ? 1 : 0));
    while ((ce_mil_lamp_on(&M) ? 1 : 0) == (expected ? 1 : 0) && ms < 10000) {
        adv_ms(1u);
        mil_slow(P_FALSE);
        ms++;
    }
    return ms;
}

/* TEST(checkEngineLight, milSeparatesCodesWithPauseAndRestartsWithSteadyLamp) */
static void mil_two_codes(void)
{
    int off_ms, on_ms;

    start(f_map_iat);
    ce_dtc_add(&D, CE_OBD_OBD_Map_Low, 0, NOW, 0u);
    ce_dtc_add(&D, CE_OBD_OBD_Iat_High, 0, NOW, 0u);
    ce_mil_ignition(&M, P_TRUE);
    mil_slow(P_FALSE);
    /* the round opens with five seconds of steady light and a two second pause */
    NEAR(measure_state(P_TRUE), 5000, 2);
    NEAR(measure_state(P_FALSE), 2000, 2);
    /* the first code: its digits are separated by short gaps only */
    do {
        (void)measure_state(P_TRUE);
        off_ms = measure_state(P_FALSE);
    } while (off_ms < 1000);
    NEAR(off_ms, 2000, 2);                /* the codes are separated by a two second pause */
    /* the second code, then the steady lamp again instead of a plain pause */
    do {
        on_ms = measure_state(P_TRUE);
        if (on_ms < 2000)
            (void)measure_state(P_FALSE);
    } while (on_ms < 2000);
    NEAR(on_ms, 5000, 2);
    NEAR(measure_state(P_FALSE), 2000, 2);
    mix_s("two codes");
    t_mix_u32((p_u32)(NOW / 1000u));
}

/* TEST(checkEngineLight, filteredMilFinishesSequenceWhenActiveCodeIsRemoved) */
static void mil_active_removed(void)
{
    int i;

    start(f_map);
    ce_mil_ignition(&M, P_TRUE);
    ce_dtc_add(&D, CE_OBD_OBD_Iat_High, 0, NOW, 0u);
    mil_slow(P_FALSE);
    CHECK(!ce_mil_diag_on(&M));
    ce_dtc_add(&D, CE_OBD_OBD_Map_Low, 0, NOW, 0u);
    mil_slow(P_FALSE);
    CHECK(ce_mil_diag_on(&M));
    ce_dtc_remove(&D, CE_OBD_OBD_Map_Low);
    /* the sequence is not aborted in the middle, that would confuse the user */
    mil_slow(P_FALSE);
    CHECK(ce_mil_diag_on(&M));
    CHECK(ce_dtc_has(&D, 0));             /* the rejected IAT code remains */
    for (i = 0; i < 200 && ce_mil_blinking(&M); i++) {
        adv_ms(100u);
        mil_slow(P_FALSE);
    }
    CHECK(!ce_mil_blinking(&M));
    CHECK(!ce_mil_lamp_on(&M));           /* running, and no code is accepted any more */
    ce_dtc_add(&D, CE_OBD_OBD_Map_Low, 0, NOW, 0u);
    mil_slow(P_FALSE);
    CHECK(ce_mil_diag_on(&M));
}

/* TEST(checkEngineLight, filteredSnapshotsPreserveStorageAndOrder) */
static void filtered_snapshots(void)
{
    ce_dtc_set codes;

    start(0);
    ce_dtc_add(&D, CE_OBD_OBD_Iat_High, 0, NOW, 0u);
    ce_dtc_add(&D, CE_OBD_OBD_Map_Low, 0, NOW, 0u);
    ce_dtc_add(&D, CE_OBD_OBD_TPS1_Primary_High, 0, NOW, 0u);
    ce_dtc_get(&D, &codes, f_not_iat);
    EQ(codes.count, 2);
    EQ(codes.codes[0], CE_OBD_OBD_Map_Low);
    EQ(codes.codes[1], CE_OBD_OBD_TPS1_Primary_High);
    CHECK(ce_dtc_has(&D, f_not_iat));
    CHECK(!ce_dtc_has(&D, f_none));
}

/* cefi: a board's translated code (no zero digits, blinked as the digit itself) */
static p_u32 tr_short(p_u16 c)
{
    return c == CE_OBD_OBD_Map_Low ? 21u : 1u;
}

static void mil_translated(void)
{
    ce_mil_cfg c;
    int i, pulses = 0, on_ms;

    c.filter = 0;
    c.translate = tr_short;
    NOW = 1000000u;
    ce_dtc_init(&D, 0);
    ce_mil_init(&M, &c);
    ce_dtc_add(&D, CE_OBD_OBD_Map_Low, 0, NOW, 0u);
    ce_mil_ignition(&M, P_TRUE);
    mil_slow(P_FALSE);
    EQ(measure_state(P_TRUE), 5001);
    (void)measure_state(P_FALSE);
    /* 21: two pulses of the tens place (long, 1500 ms), then one of the units (400 ms) */
    for (i = 0; i < 3; i++) {
        on_ms = measure_state(P_TRUE);
        if (i < 2)
            NEAR(on_ms, 1500, 2);
        else
            NEAR(on_ms, 400, 2);
        pulses++;
        (void)measure_state(P_FALSE);
    }
    EQ(pulses, 3);
}

/* ------------------------------------------------------------ the store */

static int events;
static p_u16 last_event_code;
static char last_event_text[CE_DTC_MSG_SIZE];

static void on_event(void *ctx, const char *reason, p_u16 code, p_u64 now)
{
    (void)ctx;
    (void)now;
    events++;
    last_event_code = code;
    strcpy(last_event_text, reason);
}

static void store(void)
{
    ce_dtc_set s;
    p_u16 rec[4], last;
    int n;
    p_bool known;

    start(0);
    D.on_event = on_event;
    /* a warning gives "Pnnnn: text", a freeze frame event, and shows for the period */
    known = ce_dtc_warning(&D, CE_OBD_OBD_Random_Misfire, "Misfire detected", P_TRUE, NOW, 1234u);
    CHECK(!known);
    EQ(events, 1);
    EQ(last_event_code, 300);
    CHECK(strcmp(last_event_text, "P0300: Misfire detected") == 0);
    CHECK(ce_dtc_has_message(&D));
    CHECK(strcmp(ce_dtc_message(&D), "P0300: Misfire detected") == 0);
    CHECK(ce_dtc_past_contains(&D.past, 300));
    EQ(D.past.entries[0].timestamp, 1234);
    CHECK(ce_dtc_warning_now(&D, NOW));
    /* the same code again: only the timer, no new event */
    adv_ms(2000u);
    known = ce_dtc_warning(&D, CE_OBD_OBD_Random_Misfire, "again", P_TRUE, NOW, 0u);
    CHECK(known);
    EQ(events, 1);
    /* a custom code is C */
    (void)ce_dtc_warning(&D, CE_OBD_CUSTOM_NAN_ENGINE_LOAD, 0, P_FALSE, NOW, 0u);
    CHECK(strcmp(last_event_text, "C6000: ") == 0);
    EQ(events, 2);
    ce_dtc_get(&D, &s, 0);
    EQ(s.count, 2);
    n = ce_dtc_channels(&D, NOW, rec, 4, &last);
    EQ(n, 2);
    EQ(rec[0], 300);
    EQ(rec[2], 0);
    EQ(last, 6000);
    /* after the warning period (10 s) the codes go */
    adv_ms(9000u);
    CHECK(ce_dtc_code_now(&D, 6000, NOW));
    adv_ms(2000u);
    CHECK(!ce_dtc_code_now(&D, 300, NOW));
    n = ce_dtc_channels(&D, NOW, rec, 4, &last);
    EQ(n, 0);
    EQ(D.warning_counter, 0);
    CHECK(!ce_dtc_has_message(&D));
    CHECK(!ce_dtc_warning_now(&D, NOW));
    /* the slot is reused, and 32 is the most stored */
    {
        int i;

        for (i = 0; i < 40; i++)
            ce_dtc_add(&D, (p_u16)(100 + i), 0, NOW, 0u);
        EQ(D.nrecent, CE_DTC_MAX_STORED);
        EQ(D.warning_counter, CE_DTC_MAX_STORED);
        ce_dtc_get(&D, &s, 0);
        EQ(s.count, CE_DTC_MAX_CODES);
        ce_dtc_remove(&D, 105);
        ce_dtc_add(&D, 150, 0, NOW, 0u);
        EQ(D.recent[5].code, 150);
    }
    /* the critical error flag silences warnings */
    D.critical = P_TRUE;
    CHECK(ce_dtc_warning(&D, 999, 0, P_FALSE, NOW, 0u));
    t_mix_u32((p_u32)events);
}

/* ------------------------------------------------------------ freeze frame */

static void freeze_frame(void)
{
    ce_dtcm m;
    char buf[CE_DTCM_PATH_SIZE], line[160];
    p_u64 t = 12300000u;

    ce_dtcm_init(&m, 1u);
    EQ(ce_dtcm_event(&m, "x", 300, t, 1000u), -1);        /* not started */
    CHECK(ce_dtcm_start(&m));
    EQ(ce_dtcm_event(&m, "P0300: Misfire detected, and a very long reason for the buffer", 300, t, 1000u), 0);
    EQ(ce_dtcm_event(&m, "y", 301, t, 1000u), -2);        /* pending */
    EQ(m.tooth_limit, 500);
    EQ(strlen(m.reason), CE_DTCM_REASON_SIZE - 1);
    EQ(ce_dtcm_step(&m, t), CE_DTCM_WRITE_MLG);
    EQ(ce_dtcm_step(&m, t), CE_DTCM_IDLE);                /* writing */
    EQ(ce_dtcm_buffer_filled(&m, t), 0);                  /* filled during the write: kept */
    EQ(ce_dtcm_dir(&m, buf, sizeof(buf)), 22);
    CHECK(strcmp(buf, "/DTC/0001/00012_P0300/") == 0);
    EQ(ce_dtcm_file(&m, 0, buf, sizeof(buf)), 32);
    CHECK(strcmp(buf, "/DTC/0001/00012_P0300/freeze.mlg") == 0);
    EQ(ce_dtcm_file(&m, 1, buf, sizeof(buf)), 33);
    CHECK(strcmp(buf, "/DTC/0001/00012_P0300/trigger.csv") == 0);
    mix_s(buf);
    EQ(ce_dtcm_file(&m, 1, buf, 20u), 0);                 /* does not fit */
    CHECK(ce_dtcm_csv_comment(&m, line, sizeof(line)) > 40u);
    CHECK(strstr(line, "reason P0300: Misfire detected, and a ") != 0);
    CHECK(strstr(line, "event happened at 12.300000 S uptime\r\n") != 0);
    mix_s(line);
    ce_dtcm_mlg_done(&m, t + 500000u);
    EQ(ce_dtcm_step(&m, t + 500000u), CE_DTCM_WRITE_CSV);
    EQ(ce_dtcm_event(&m, "z", 302, t, 1000u), -2);        /* still pending while the CSV is written */
    ce_dtcm_csv_done(&m);
    CHECK(!m.pending);
    /* the next event: the ring does not fill, 3 s timeout */
    EQ(ce_dtcm_event(&m, 0, 6001, t + 5000000u, 1000u), 0);
    CHECK(strcmp(m.reason, "UNKNOWN") == 0);
    EQ(ce_dtcm_step(&m, t + 5000000u), CE_DTCM_WRITE_MLG);
    ce_dtcm_mlg_done(&m, t + 5100000u);
    EQ(ce_dtcm_step(&m, t + 8099999u), CE_DTCM_IDLE);
    EQ(ce_dtcm_step(&m, t + 8100000u), CE_DTCM_TIMEOUT);
    CHECK(!m.pending);
    EQ(ce_dtcm_buffer_filled(&m, t), -1);                 /* nothing pending */
    EQ(ce_dtcm_dir(&m, buf, sizeof(buf)), 22);
    CHECK(strcmp(buf, "/DTC/0001/00017_C6001/") == 0);    /* custom codes are C */
    /* stop forgets everything */
    EQ(ce_dtcm_event(&m, "q", 300, t, 10u), 0);
    ce_dtcm_stop(&m);
    EQ(ce_dtcm_step(&m, t), CE_DTCM_IDLE);
    EQ(ce_dtcm_event(&m, "q", 300, t, 10u), -1);
}

void test_dtc(void)
{
    past_unique_and_eviction();
    past_csv_round_trip();
    past_startup_merge();
    past_startup_duplicates();
    past_acknowledge_snapshot();
    past_empty_file();
    past_invalid_csv();
    past_maximum_values();
    past_clear_keeps_history();
    mil_blinks_code();
    mil_after_bench();
    mil_filtered();
    mil_two_codes();
    mil_active_removed();
    filtered_snapshots();
    mil_translated();
    store();
    freeze_frame();
}
