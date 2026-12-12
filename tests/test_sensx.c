/* test_sensx.c - the sensors fed from SENT and CAN (ce_sensp SENT part, ce_rcan).
 * Translated from rusEFI's unit tests at 4185dc5: tests/controllers/can/test_can_wideband.cpp
 * (AcceptFrameId0/1, DecodeAemXSeries*, DecodeValidAemFormat, DecodeRusefiStandard,
 * DecodeRusefiStandardWrongVersion), the CanListener tests of test_can_rx.cpp; the SENT
 * throttle and fuel pressure conversions (tps.cpp decodeTpsSentValue, init_fluid_pressure.cpp)
 * and the CAN sensors with no rusEFI unit test (OBD consumers, AEM EGT, CanSensor) are
 * checked against numbers from a float reference of rusEFI's formulas (an exhaustive
 * comparison of the OBD float arithmetic with rusEFI's double arithmetic over every byte
 * pair was run once). Results go into the digest. */
#include <string.h>
#include "t.h"
#include "ce_fmath.h"
#include "ce_rcan.h"

#define XEQ(got, want) t_check(!((got) < (want)) && !((got) > (want)), #got, __FILE__, __LINE__)

static int tnear(float got, float want, float tol)
{
    return ce_fabs(got - want) <= tol;
}

#define NF(got, want, tol) t_check(tnear((got), (want), (tol)), #got, __FILE__, __LINE__)
#define FEQ(got, want) t_check(tnear((got), (want), 1e-6f * ce_fabs(want) + 1e-30f), #got, __FILE__, __LINE__)

static void mix_f(float f)
{
    p_u32 u = 0;

    if (sizeof(float) == 4 && sizeof(p_u32) == 4) {
        memcpy(&u, &f, 4);
        t_mix_u32(u);
    }
}

static float from_bits(p_u32 u)
{
    float f = 0.0f;

    if (sizeof(float) == 4 && sizeof(p_u32) == 4)
        memcpy(&f, &u, 4);
    return f;
}

#define T0 1000000u

static ce_sensors S;
static ce_scfg C;
static ce_rcan H;
static ce_rcan_cfg RC;
static p_u32 now;

static void fresh(void)
{
    memset(&S, 0, sizeof S);
    memset(&H, 0, sizeof H);
    ce_sensors_init(&S);
    ce_scfg_defaults(&C);
    ce_rcan_defaults(&RC);
    ce_rcan_init(&H, &S.reg, &S);
    now = T0;
    ce_sensors_time(&S, now);
}

static void advance(p_u32 us)
{
    now += us;
    ce_sensors_time(&S, now);
    ce_rcan_time(&H, now);
}

static ce_sres get(int type)
{
    return ce_sensor_get(&S.reg, type);
}

static float val(int type, float dflt)
{
    return ce_sres_or(get(type), dflt);
}

static void frame(ce_can_frame *f, p_u32 id, int ext, int len, const unsigned char *d)
{
    int i;

    f->id = id;
    f->ext = ext;
    f->len = len;
    for (i = 0; i < 8; i++)
        f->d[i] = d ? d[i] : 0;
}

/* the test changes its data bytes between frames: copy them in, then deliver on bus 0 */
static void rxd(ce_can_frame *f, const unsigned char *d)
{
    int i;

    for (i = 0; i < 8; i++)
        f->d[i] = d[i];
    ce_rcan_rx(&H, 0, f, now);
}

/* ------------------------------------------------------------------ SENT conversions */
static void t_sent_decode(void)
{
    ce_scfg c;

    ce_scfg_defaults(&c);
    /* defaults: no SENT anything */
    EQ(c.sent_etb_type, CE_SENT_ETB_NONE);
    EQ(c.sent_fp_type, CE_SENT_FP_NONE);
    EQ(c.consume_obd, 0);

    /* GM type 1: 0xE48 closed, 0x1A0 open, not clamped (decodeTpsSentValue) */
    c.sent_etb_type = CE_SENT_ETB_GM1;
    XEQ(ce_sent_tps_decode(&c, 3656.0f), 0.0f);
    XEQ(ce_sent_tps_decode(&c, 416.0f), 100.0f);
    XEQ(ce_sent_tps_decode(&c, 2000.0f), from_bits(0x424c71c7UL));
    XEQ(ce_sent_tps_decode(&c, 0.0f), from_bits(0x42e1add4UL));
    XEQ(ce_sent_tps_decode(&c, 1000.0f), from_bits(0x42a3f35cUL));
    XEQ(ce_sent_tps_decode(&c, 3000.0f), from_bits(0x41a1f9b0UL));
    mix_f(ce_sent_tps_decode(&c, 2000.0f));
    /* Ford type 1: 250 .. 3560 */
    c.sent_etb_type = CE_SENT_ETB_FORD1;
    XEQ(ce_sent_tps_decode(&c, 250.0f), 0.0f);
    XEQ(ce_sent_tps_decode(&c, 3560.0f), 100.0f);
    XEQ(ce_sent_tps_decode(&c, 1000.0f), from_bits(0x41b544d6UL));
    XEQ(ce_sent_tps_decode(&c, 0.0f), from_bits(0xc0f1b11dUL));
    XEQ(ce_sent_tps_decode(&c, 4000.0f), from_bits(0x42e2960bUL));
    mix_f(ce_sent_tps_decode(&c, 1000.0f));
    /* custom: the tune's limits */
    c.sent_etb_type = CE_SENT_ETB_CUSTOM;
    c.sent_tps_min = 100;
    c.sent_tps_max = 900;
    XEQ(ce_sent_tps_decode(&c, 500.0f), 50.0f);
    XEQ(ce_sent_tps_decode(&c, 100.0f), 0.0f);
    XEQ(ce_sent_tps_decode(&c, 900.0f), 100.0f);
    /* cefi: equal limits (the default 0/0) give 0 in the pure conversion where rusEFI's
       interpolateMsg gives NaN; the frame handler never posts it (t_review) */
    c.sent_tps_min = 0;
    c.sent_tps_max = 0;
    XEQ(ce_sent_tps_decode(&c, 500.0f), 0.0f);
}

static void sent_cfg_tps(int type, int input)
{
    fresh();
    C.sent_etb_type = (p_u8)type;
    C.sent_etb_input = (p_u8)input;
    C.tps1p.ch = 1;                /* an analog pair that must stay unused */
    C.tps1s.ch = 2;
    C.tps1p.closed = 100.0f;
    C.tps1p.open = 900.0f;
    C.tps1s.closed = 900.0f;
    C.tps1s.open = 100.0f;
    ce_sensors_start(&S, &C);
}

static void t_sent_tps(void)
{
    ce_sres r;

    /* SentEtbType NONE: the analog TPS1 pair as always */
    fresh();
    C.tps1p.ch = 1;
    C.tps1p.closed = 100.0f;
    C.tps1p.open = 900.0f;
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_has(&S.reg, CE_ST_Tps1Primary));
    CHECK(!ce_sensor_redundant(&S.reg, CE_ST_Tps1Unfiltered));
    ce_sensors_sent_frame(&S, 0, 2000, 2000, now);          /* not for us */
    CHECK(!ce_sensor_has(&S.reg, CE_ST_FuelPressureHigh) || !get(CE_ST_FuelPressureHigh).ok);

    /* GM type on SENT input 2 */
    sent_cfg_tps(CE_SENT_ETB_GM1, 2);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Tps1Primary));       /* isDigitalTps1(): no analog pair */
    CHECK(ce_sensor_has(&S.reg, CE_ST_Tps1Unfiltered));
    CHECK(ce_sensor_has(&S.reg, CE_ST_Tps1));
    CHECK(ce_sensor_redundant(&S.reg, CE_ST_Tps1Unfiltered));
    r = get(CE_ST_Tps1Unfiltered);
    CHECK(!r.ok);                                           /* invalidate() at start */
    /* a frame of channel 0 is not the throttle's */
    ce_sensors_sent_frame(&S, 0, 2000, 0, now);
    CHECK(!get(CE_ST_Tps1Unfiltered).ok);
    /* a frame of channel 1 (input 2): sig0 is the position */
    ce_sensors_sent_frame(&S, 1, 2000, 2095, now);
    r = get(CE_ST_Tps1Unfiltered);
    CHECK(r.ok);
    XEQ(r.v, from_bits(0x424c71c7UL));
    mix_f(r.v);
    r = get(CE_ST_Tps1);                                    /* the smoothing proxy passes the first value */
    CHECK(r.ok);
    XEQ(r.v, from_bits(0x424c71c7UL));
    /* closed throttle */
    ce_sensors_sent_frame(&S, 1, 3656, 440, now);
    NF(val(CE_ST_Tps1Unfiltered, -1.0f), 0.0f, 0.0001f);
    /* SentTps times out after 200 ms (MS2NT(200)) */
    advance(199000u);
    CHECK(get(CE_ST_Tps1Unfiltered).ok);
    advance(2000u);
    r = get(CE_ST_Tps1Unfiltered);
    CHECK(!r.ok);
    EQ(r.code, CE_SC_TIMEOUT);

    /* stop(): unregistered and invalid; start() with the analog TPS brings the pair back */
    ce_sensors_stop(&S);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Tps1Unfiltered));
    C.sent_etb_type = CE_SENT_ETB_NONE;
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_has(&S.reg, CE_ST_Tps1Primary));
    ce_sensors_sent_frame(&S, 1, 2000, 0, now);             /* ignored: no SENT throttle now */
    CHECK(!get(CE_ST_Tps1Unfiltered).ok);                   /* nothing posted into the analog pair */

    /* the second throttle stays analog with a SENT TPS1 */
    sent_cfg_tps(CE_SENT_ETB_FORD1, 1);
    C.tps2p.ch = 3;
    C.tps2p.closed = 100.0f;
    C.tps2p.open = 900.0f;
    ce_sensors_stop(&S);
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_has(&S.reg, CE_ST_Tps2Primary));
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Tps1Primary));
    ce_sensors_sent_frame(&S, 0, 1000, 0, now);
    XEQ(val(CE_ST_Tps1Unfiltered, -1.0f), from_bits(0x41b544d6UL));
}

static void t_sent_pressure(void)
{
    ce_sres r;

    /* analog high pressure sensor when no SENT type is chosen */
    fresh();
    C.fuel_high.ch = 4;
    C.fuel_high.v1 = 0.5f;
    C.fuel_high.val1 = 0.0f;
    C.fuel_high.v2 = 4.5f;
    C.fuel_high.val2 = 10000.0f;
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_has(&S.reg, CE_ST_FuelPressureHigh));

    /* GM type on input 1: no ADC input at all */
    C.sent_fp_type = CE_SENT_FP_GM;
    C.sent_fp_input = 1;
    ce_sensors_stop(&S);
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_has(&S.reg, CE_ST_FuelPressureHigh));
    CHECK(!get(CE_ST_FuelPressureHigh).ok);
    ce_sensors_sent_frame(&S, 1, 200, 200, now);            /* input 2: not ours */
    CHECK(!get(CE_ST_FuelPressureHigh).ok);
    /* about 1 atm (the comment of init_fluid_pressure.cpp: sig0 197..198, sig1 202..203) */
    ce_sensors_sent_frame(&S, 0, 198, 202, now);
    r = get(CE_ST_FuelPressureHigh);
    CHECK(r.ok);
    NF(r.v, 100.0f, 0.001f);                                /* average 200: BAR2KPA(1) */
    mix_f(r.v);
    /* 10 bar: 283 */
    ce_sensors_sent_frame(&S, 0, 283, 283, now);
    NF(val(CE_ST_FuelPressureHigh, -1.0f), 1000.0f, 0.01f);
    mix_f(val(CE_ST_FuelPressureHigh, -1.0f));
    /* the average of two different signals */
    ce_sensors_sent_frame(&S, 0, 241, 242, now);
    NF(val(CE_ST_FuelPressureHigh, -1.0f), 100.0f + (241.5f - 200.0f) * 900.0f / 83.0f, 0.01f);
    /* LinearFunc limits 0 .. 100000 kPa: far below the low point is not valid */
    ce_sensors_sent_frame(&S, 0, 100, 100, now);
    CHECK(!get(CE_ST_FuelPressureHigh).ok);
    /* functional sensor timeout, 50 ms */
    ce_sensors_sent_frame(&S, 0, 283, 283, now);
    advance(49000u);
    CHECK(get(CE_ST_FuelPressureHigh).ok);
    advance(2000u);
    r = get(CE_ST_FuelPressureHigh);
    CHECK(!r.ok);
    EQ(r.code, CE_SC_TIMEOUT);
    /* the injector pressure proxy follows the high pressure sensor when so configured */
    C.injector_pressure_high = 1;
    ce_sensors_stop(&S);
    ce_sensors_start(&S, &C);
    ce_sensors_sent_frame(&S, 0, 283, 283, now);
    NF(val(CE_ST_FuelPressureInjector, -1.0f), 1000.0f, 0.01f);

    /* a type other than GM with an input registers nothing (rusEFI's if-chain) */
    C.sent_fp_type = 2;
    ce_sensors_stop(&S);
    ce_sensors_start(&S, &C);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_FuelPressureHigh));
    ce_sensors_sent_frame(&S, 0, 283, 283, now);
    CHECK(!get(CE_ST_FuelPressureHigh).ok);
    /* a type without an input falls back to the analog sensor */
    C.sent_fp_type = CE_SENT_FP_GM;
    C.sent_fp_input = 0;
    C.fuel_high.ch = 4;
    ce_sensors_stop(&S);
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_has(&S.reg, CE_ST_FuelPressureHigh));
}

/* ------------------------------------------------------------------ CanListener */
static void t_listener(void)
{
    ce_rcan_sens c;
    ce_can_frame f;
    ce_sres r;
    unsigned char d[8];

    fresh();
    /* FrameAcceptedChecksId / FrameNotAcceptedChecksId: the id decides, standard or extended */
    ce_rcan_sens_init(&c, 0x123, 0, CE_RC_U8, 1, CE_ST_LuaGauge1, 0);
    CHECK(ce_rcan_register(&H, &c.l, &c.s));
    memset(d, 0, sizeof d);
    d[0] = 77;
    frame(&f, 0x456, 0, 8, d);
    ce_rcan_rx(&H, 0, &f, now);
    CHECK(!ce_sensor_get(&S.reg, CE_ST_LuaGauge1).ok);
    frame(&f, 0x123, 0, 8, d);
    ce_rcan_rx(&H, 1, &f, now);                              /* accepted from all buses */
    r = ce_sensor_get(&S.reg, CE_ST_LuaGauge1);
    CHECK(r.ok);
    XEQ(r.v, 77.0f);
    d[0] = 78;
    frame(&f, 0x123, 1, 8, d);                               /* CAN_ID() ignores the frame type */
    ce_rcan_rx(&H, 0, &f, now);
    XEQ(ce_sensor_or(&S.reg, CE_ST_LuaGauge1, -1.0f), 78.0f);
    /* registering the same listener twice keeps one */
    CHECK(ce_rcan_register(&H, &c.l, &c.s));
    EQ(H.n, 1);
    /* the list is bounded */
    {
        ce_rcan_sens many[CE_RCAN_MAX + 1];
        int i, ok = 1;

        ce_rcan_stop(&H);
        EQ(H.n, 1);                                          /* a foreign listener stays */
        for (i = 0; i < CE_RCAN_MAX + 1; i++) {
            ce_rcan_sens_init(&many[i], 0x200u + (p_u32)i, 0, CE_RC_U8, 1, CE_ST_LuaGauge2, 0);
            if (!ce_rcan_add(&H, &many[i].l))
                ok = 0;
        }
        CHECK(!ok);
        EQ(H.n, CE_RCAN_MAX);
    }
}

/* CanSensor<TStorage, TScale>: little endian at an offset, divided by the scale */
static void t_cansensor(void)
{
    ce_rcan_sens a, b, c, e;
    ce_can_frame f;
    unsigned char d[8];

    fresh();
    ce_rcan_sens_init(&a, 0x300, 2, CE_RC_S16, 10, CE_ST_LuaGauge1, 100000u);   /* 0.1 s */
    ce_rcan_sens_init(&b, 0x300, 0, CE_RC_U16, 100, CE_ST_LuaGauge2, 0);
    ce_rcan_sens_init(&c, 0x300, 4, CE_RC_S8, 1, CE_ST_LuaGauge3, 0);
    ce_rcan_sens_init(&e, 0x300, 7, CE_RC_U16, 1, CE_ST_LuaGauge4, 0);
    (void)ce_rcan_register(&H, &a.l, &a.s);
    (void)ce_rcan_register(&H, &b.l, &b.s);
    (void)ce_rcan_register(&H, &c.l, &c.s);
    (void)ce_rcan_register(&H, &e.l, &e.s);
    d[0] = 0x10; d[1] = 0x27; d[2] = 0xF6; d[3] = 0xFF; d[4] = 0xFE; d[5] = 0; d[6] = 0; d[7] = 0x05;
    frame(&f, 0x300, 0, 8, d);
    ce_rcan_rx(&H, 0, &f, now);
    XEQ(val(CE_ST_LuaGauge1, 99.0f), -10.0f * (1.0f / 10.0f));       /* 0xFFF6 = -10, scale 10 */
    XEQ(val(CE_ST_LuaGauge2, 99.0f), 10000.0f * (1.0f / 100.0f));    /* 0x2710 = 10000, scale 100 */
    XEQ(val(CE_ST_LuaGauge3, 99.0f), -2.0f);                          /* 0xFE as a signed byte */
    XEQ(val(CE_ST_LuaGauge4, 99.0f), 5.0f);                           /* the 2nd byte is beyond the frame: 0 */
    mix_f(val(CE_ST_LuaGauge1, 99.0f));
    mix_f(val(CE_ST_LuaGauge2, 99.0f));
    /* the 0.1 s timeout of the first */
    advance(99000u);
    CHECK(get(CE_ST_LuaGauge1).ok);
    advance(2000u);
    CHECK(!get(CE_ST_LuaGauge1).ok);
    EQ(get(CE_ST_LuaGauge1).code, CE_SC_TIMEOUT);
    CHECK(get(CE_ST_LuaGauge2).ok);                                   /* timeout 0: never */
}

/* ------------------------------------------------------------------ OBD consumers */
static void t_obd(void)
{
    ce_can_frame f, req;
    unsigned char d[8];
    int i;
    static const int pids[4] = {0x0F, 0x0F, 0x05, 0x0C};   /* newest first: tps, iat, clt, rpm */

    fresh();
    C.consume_obd = 1;
    C.clt.ch = 5;                  /* ignored: the ECU gets CLT, IAT, TPS from CAN */
    C.iat.ch = 6;
    C.tps1p.ch = 1;
    C.tps1p.closed = 100.0f;
    C.tps1p.open = 900.0f;
    ce_sensors_start(&S, &C);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Clt));
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Iat));
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Tps1Primary));
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Tps1));
    CHECK(!ce_sensor_has(&S.reg, CE_ST_AcceleratorPedalUnfiltered));
    CHECK(!ce_sensor_has(&S.reg, CE_ST_AcceleratorPedal));
    CHECK(ce_sensor_of_type(&S.reg, CE_ST_DriverThrottleIntent) != 0);   /* still routed (proxy of Tps1) */
    CHECK(!ce_sensor_has(&S.reg, CE_ST_DriverThrottleIntent));   /* ...but nobody provides Tps1 yet */
    CHECK(ce_sensor_has(&S.reg, CE_ST_SmoothedLambda1));

    RC.consume_obd = 1;
    RC.can_write = 1;                  /* requests need CAN write (CanWrite::PeriodicTask) */
    EQ(ce_rcan_start(&H, &RC), 0);
    CHECK(ce_sensor_has(&S.reg, CE_ST_Rpm));
    CHECK(ce_sensor_has(&S.reg, CE_ST_Clt));
    CHECK(ce_sensor_has(&S.reg, CE_ST_Iat));
    CHECK(ce_sensor_has(&S.reg, CE_ST_Tps1));
    CHECK(ce_sensor_has(&S.reg, CE_ST_DriverThrottleIntent));     /* routed to the CAN Tps1 */
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Lambda1));                 /* no CAN wideband asked */
    CHECK(!ce_sensor_has(&S.reg, CE_ST_EGT1));
    CHECK(!get(CE_ST_Clt).ok);

    /* the request round robin: one PID per 300 ms, newest registration first, every cycle again */
    for (i = 0; i < 9; i++) {
        p_u32 t = (p_u32)i * 300u;

        /* after the last listener the walk spends one call on the end of the list (rusEFI's
           tail sentinel), then starts again at once */
        if (i > 0 && i % 4 == 0)
            EQ(ce_rcan_request(&H, t, &req), 0);
        EQ(ce_rcan_request(&H, t, &req), 1);
        EQ(req.id, 0x7DF);
        EQ(req.ext, 0);
        EQ(req.len, 8);
        EQ(req.d[0], 2);
        EQ(req.d[1], 1);
        EQ(req.d[2], pids[i % 4]);
        EQ(req.d[3] | req.d[4] | req.d[5] | req.d[6] | req.d[7], 0);
        /* inside the response window: nothing */
        EQ(ce_rcan_request(&H, t + 299u, &req), 0);
        EQ(ce_rcan_request(&H, t + 150u, &req), 0);
    }

    /* responses on 0x7E8: byte 2 is the PID */
    memset(d, 0, sizeof d);
    d[0] = 4; d[1] = 0x41; d[2] = 0x0C; d[3] = 0x1F; d[4] = 0x40;       /* 0x1F40 = 8000: 2000 rpm */
    frame(&f, 0x7E8, 0, 8, d);
    rxd(&f, d);
    XEQ(val(CE_ST_Rpm, -1.0f), 2000.0f);
    d[2] = 0x05; d[3] = 130;                                            /* coolant 90 C */
    rxd(&f, d);
    XEQ(val(CE_ST_Clt, -1.0f), 90.0f);
    d[2] = 0x0F; d[3] = 65;                                             /* intake 25 C; and rusEFI's TPS on the same PID */
    rxd(&f, d);
    XEQ(val(CE_ST_Iat, -1.0f), 25.0f);
    XEQ(val(CE_ST_Tps1, -1.0f), 65.0f / 2.55f);
    NF(val(CE_ST_Tps1, -1.0f), 25.490196f, 0.0001f);
    mix_f(val(CE_ST_Tps1, -1.0f));
    mix_f(val(CE_ST_Clt, -1.0f));
    mix_f(val(CE_ST_Rpm, -1.0f));
    /* another PID changes nothing; a negative temperature */
    d[2] = 0x11; d[3] = 200;
    rxd(&f, d);
    XEQ(val(CE_ST_Iat, -1.0f), 25.0f);
    d[2] = 0x05; d[3] = 0;
    rxd(&f, d);
    XEQ(val(CE_ST_Clt, -1.0f), -40.0f);
    /* the frame of another id */
    d[2] = 0x0C; d[3] = 0x10; d[4] = 0;
    frame(&f, 0x7E9, 0, 8, d);
    rxd(&f, d);
    XEQ(val(CE_ST_Rpm, -1.0f), 2000.0f);
    /* never expires */
    advance(60000000u);
    CHECK(get(CE_ST_Rpm).ok);
    CHECK(get(CE_ST_Clt).ok);

    /* stop(): the sensors and listeners go */
    ce_rcan_stop(&H);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Rpm));
    EQ(H.n, 0);
    EQ(ce_rcan_request(&H, 100000u, &req), 0);
}

/* ------------------------------------------------------------------ AEM EGT */
static void t_egt(void)
{
    ce_can_frame f;
    unsigned char d[8];
    int i;

    fresh();
    ce_sensors_start(&S, &C);
    /* initEgt: CAN read is required */
    RC.enable_aem_egt = 1;
    EQ(ce_rcan_start(&H, &RC), -1);
    EQ(H.errors, 1);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_EGT1));
    RC.can_read = 1;
    EQ(ce_rcan_start(&H, &RC), 0);
    for (i = 0; i < 6; i++)
        CHECK(ce_sensor_has(&S.reg, CE_ST_EGT1 + i));
    CHECK(!ce_sensor_has(&S.reg, CE_ST_EGT7));
    memset(d, 0, sizeof d);
    d[0] = 0x01; d[1] = 0x2C;                                           /* 300 */
    frame(&f, 0x000A0305UL + 2u, 1, 8, d);
    ce_rcan_rx(&H, 0, &f, now);
    XEQ(val(CE_ST_EGT3, -1.0f), 300.0f);
    CHECK(!get(CE_ST_EGT1).ok);
    d[0] = 0x03; d[1] = 0xE8;
    frame(&f, 0x000A0305UL + 5u, 1, 8, d);
    ce_rcan_rx(&H, 0, &f, now);
    XEQ(val(CE_ST_EGT6, -1.0f), 1000.0f);
    mix_f(val(CE_ST_EGT6, -1.0f));
    /* 3 * 100 ms timeout */
    advance(299000u);
    CHECK(get(CE_ST_EGT3).ok);
    advance(2000u);
    EQ(get(CE_ST_EGT3).code, CE_SC_TIMEOUT);
}

/* ------------------------------------------------------------------ wideband */
static void wb_aem_cfg(void)
{
    fresh();
    C.can_wideband = 1;
    C.afr_alpha = 0.5f;
    ce_sensors_start(&S, &C);
    RC.can_read = 1;
    RC.can_write = 1;
    RC.enable_aem_x = 1;
    RC.wbo[0].type = CE_WBO_AEM;
    RC.wbo[1].type = CE_WBO_AEM;
    EQ(ce_rcan_start(&H, &RC), 0);
}

static void t_wbo_start(void)
{
    fresh();
    C.can_wideband = 1;
    ce_sensors_start(&S, &C);
    /* CAN read and write are required to use the CAN wideband */
    RC.enable_aem_x = 1;
    RC.can_read = 1;
    EQ(ce_rcan_start(&H, &RC), -1);
    EQ(H.errors, 1);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Lambda1));
    RC.can_write = 1;
    EQ(ce_rcan_start(&H, &RC), 0);
    CHECK(ce_sensor_has(&S.reg, CE_ST_Lambda1));
    CHECK(ce_sensor_has(&S.reg, CE_ST_Lambda2));
    CHECK(ce_sensor_has(&S.reg, CE_ST_SmoothedLambda1));
    /* the ADC wideband is not registered next to it */
    EQ(S.reg.errors, 0);
    /* state before anyone spoke: CAN silent, firmware unsupported (until the first frame) */
    {
        const ce_wbo_state *st = ce_rcan_wbo_state(&H, 0, now);

        CHECK(st != 0);
        EQ(st->state_code, CE_WBS_CAN_SILENT);
        EQ(st->can_silent, 1);
        EQ(st->fw_unsupported, 1);
        EQ(st->fw_outdated, 0);
        CHECK(ce_rcan_wbo_state(&H, 2, now) == 0);
    }
}

/* AcceptFrameId0 */
static void t_wbo_accept0(void)
{
    ce_can_frame f;
    ce_rcan_l *l;

    wb_aem_cfg();
    l = &H.wbo[0].l;
    frame(&f, 0x180, 1, 8, 0);
    /* AEM uses extended CAN ID! */
    RC.wbo[0].type = CE_WBO_AEM;
    CHECK(l->accept(l, &H, 0, &f));
    /* the AEM frame with a standard CAN id is not accepted */
    frame(&f, 0x180, 0, 8, 0);
    CHECK(!l->accept(l, &H, 0, &f));
    /* now rusEFI */
    RC.wbo[0].type = CE_WBO_RUSEFI;
    frame(&f, 0x190, 0, 8, 0);
    CHECK(l->accept(l, &H, 0, &f));
    frame(&f, 0x191, 0, 8, 0);
    CHECK(l->accept(l, &H, 0, &f));
    /* the rusEFI frames with an extended CAN id are not accepted */
    frame(&f, 0x190, 1, 8, 0);
    CHECK(!l->accept(l, &H, 0, &f));
    frame(&f, 0x191, 1, 8, 0);
    CHECK(!l->accept(l, &H, 0, &f));
    /* other ids, short frames, other bus, disabled */
    frame(&f, 0x192, 0, 8, 0);
    CHECK(!l->accept(l, &H, 0, &f));
    frame(&f, 0x190, 0, 7, 0);
    CHECK(!l->accept(l, &H, 0, &f));
    frame(&f, 0x190, 0, 8, 0);
    CHECK(!l->accept(l, &H, 1, &f));
    RC.wbo_second_bus = 1;
    CHECK(l->accept(l, &H, 1, &f));
    CHECK(!l->accept(l, &H, 0, &f));
    RC.wbo_second_bus = 0;
    RC.wbo[0].type = CE_WBO_DISABLED;
    CHECK(!l->accept(l, &H, 0, &f));
}

/* AcceptFrameId1 */
static void t_wbo_accept1(void)
{
    ce_can_frame f;
    ce_rcan_l *l;

    wb_aem_cfg();
    l = &H.wbo[1].l;
    RC.wbo[1].type = CE_WBO_AEM;
    RC.wbo[1].aem_id = 1;
    frame(&f, 0x181, 1, 8, 0);
    CHECK(l->accept(l, &H, 0, &f));
    RC.wbo[1].type = CE_WBO_RUSEFI;
    RC.wbo[1].re_id = 1;
    frame(&f, 0x192, 0, 8, 0);
    CHECK(l->accept(l, &H, 0, &f));
    frame(&f, 0x193, 0, 8, 0);
    CHECK(l->accept(l, &H, 0, &f));
    /* other ids of the table: reId 5 is 0x19A */
    RC.wbo[1].re_id = 5;
    frame(&f, 0x19A, 0, 8, 0);
    CHECK(l->accept(l, &H, 0, &f));
    frame(&f, 0x192, 0, 8, 0);
    CHECK(!l->accept(l, &H, 0, &f));
}

/* DecodeAemXSeriesInvalidLambda, DecodeAemXSeriesSensorFault, DecodeAemXSeriesValidLambda,
   DecodeValidAemFormat */
static void t_wbo_aem(void)
{
    ce_can_frame f;
    unsigned char d[8];
    ce_sres r;
    const ce_wbo_state *st;

    wb_aem_cfg();
    RC.wbo[1].type = CE_WBO_DISABLED;
    /* check not set */
    XEQ(val(CE_ST_Lambda1, -1.0f), -1.0f);

    /* DecodeAemXSeriesValidLambda as rusEFI has it: a fresh smoother, the first sample only */
    d[0] = 0x2F; d[1] = 0x00; d[2] = 0; d[3] = 0; d[4] = 0; d[5] = 0;
    d[6] = (unsigned char)(1 << 1 | 1 << 7);
    d[7] = 0;
    frame(&f, 0x180, 1, 8, d);
    rxd(&f, d);
    FEQ(val(CE_ST_Lambda1, -1.0f), 1.2032f);
    FEQ(val(CE_ST_SmoothedLambda1, -1.0f), 1.2032f);
    wb_aem_cfg();
    RC.wbo[1].type = CE_WBO_DISABLED;

    /* 0.8: data valid, LSU 4.9 detected */
    d[0] = 0x1F; d[1] = 0x40; d[2] = 0; d[3] = 0; d[4] = 0; d[5] = 0;
    d[6] = (unsigned char)(1 << 1 | 1 << 7);
    d[7] = 0;
    frame(&f, 0x180, 1, 8, d);
    rxd(&f, d);
    FEQ(val(CE_ST_Lambda1, -1.0f), 0.8f);
    XEQ(val(CE_ST_Lambda1, -1.0f), 0.0001f * 8000.0f);
    FEQ(val(CE_ST_SmoothedLambda1, -1.0f), 0.8f);
    mix_f(val(CE_ST_Lambda1, -1.0f));
    st = ce_rcan_wbo_state(&H, 0, now);
    EQ(st->is_valid, 1);
    EQ(st->can_silent, 0);
    EQ(st->allowed, 1);                       /* AEM: always */
    EQ(st->fae_detected, 1);
    EQ(st->fw_unsupported, 0);
    EQ(st->state_code, CE_WBS_RUNNING);
    EQ(st->heater_duty, 0);

    /* now invalid data */
    d[6] = (unsigned char)(1 << 1);
    rxd(&f, d);
    XEQ(val(CE_ST_Lambda1, -1.0f), -1.0f);
    r = get(CE_ST_Lambda1);
    EQ(r.code, CE_SC_UNKNOWN);
    st = ce_rcan_wbo_state(&H, 0, now);
    EQ(st->is_valid, 0);
    EQ(st->state_code, CE_WBS_WARMUP);        /* heard from, but not valid yet */

    /* a sensor fault */
    d[6] = (unsigned char)(1 << 1 | 1 << 7);
    d[7] = 1 << 6;
    rxd(&f, d);
    XEQ(val(CE_ST_Lambda1, -1.0f), -1.0f);
    /* DecodeAemXSeriesInvalidLambda / SensorFault frames: (0x1F40; d6 = 0b01000000, d7 = 0) is
       not valid (bit 7 clear), (d6 = 0, d7 = 2) neither */
    d[6] = 0x40; d[7] = 0;
    rxd(&f, d);
    XEQ(val(CE_ST_Lambda1, -1.0f), -1.0f);
    d[6] = 0; d[7] = 2;
    rxd(&f, d);
    XEQ(val(CE_ST_Lambda1, -1.0f), -1.0f);
    st = ce_rcan_wbo_state(&H, 0, now);
    EQ(st->is_valid, 0);

    /* 0x2F00 = 12032: lambda 1.2032; the smoothed one (alpha 0.5, seeded with 0.8 by the first frame) averages */
    d[0] = 0x2F; d[1] = 0x00; d[6] = (unsigned char)(1 << 1 | 1 << 7); d[7] = 0;
    rxd(&f, d);
    FEQ(val(CE_ST_Lambda1, -1.0f), 1.2032f);
    FEQ(val(CE_ST_SmoothedLambda1, -1.0f), 1.0016f);
    mix_f(val(CE_ST_SmoothedLambda1, -1.0f));
    /* a second sample is averaged with afrExpAverageAlpha for the smoothed one only */
    d[0] = 0x1F; d[1] = 0x40;
    rxd(&f, d);
    FEQ(val(CE_ST_Lambda1, -1.0f), 0.8f);
    CHECK(val(CE_ST_SmoothedLambda1, -1.0f) < 1.2032f);
    CHECK(val(CE_ST_SmoothedLambda1, -1.0f) > 0.8f);

    /* silence: the lambda times out after 3 * 10 ms and the state says so */
    advance(29000u);
    CHECK(get(CE_ST_Lambda1).ok);
    EQ(ce_rcan_wbo_state(&H, 0, now)->can_silent, 0);
    advance(2000u);
    EQ(get(CE_ST_Lambda1).code, CE_SC_TIMEOUT);
    st = ce_rcan_wbo_state(&H, 0, now);
    EQ(st->can_silent, 1);
    EQ(st->is_valid, 0);
    EQ(st->state_code, CE_WBS_CAN_SILENT);
}

/* DecodeRusefiStandard */
static void t_wbo_rusefi(void)
{
    ce_can_frame frm, diag;
    unsigned char d[8], g[8];
    const ce_wbo_state *st;

    wb_aem_cfg();
    RC.wbo[0].type = CE_WBO_RUSEFI;
    RC.wbo[1].type = CE_WBO_DISABLED;

    memset(d, 0, sizeof d);
    d[0] = CE_WBO_VERSION;
    d[1] = 1;                                   /* valid */
    d[2] = 7000 & 0xFF; d[3] = 7000 >> 8;       /* 0.7 lambda */
    d[4] = 1234 & 0xFF; d[5] = 1234 >> 8;       /* 1234 C */
    frame(&frm, 0x190, 0, 8, d);
    memset(g, 0, sizeof g);
    g[0] = 720 & 0xFF; g[1] = 720 >> 8;         /* ESR */
    g[2] = 450 & 0xFF; g[3] = 450 >> 8;         /* nernst DC */
    g[4] = 127;                                 /* pump duty */
    g[5] = 0;                                   /* status */
    g[6] = 127;                                 /* heater duty */
    frame(&diag, 0x191, 0, 8, g);

    /* check not set */
    XEQ(val(CE_ST_Lambda1, -1.0f), -1.0f);
    /* check that lambda updates */
    rxd(&frm, d);
    rxd(&diag, g);
    FEQ(val(CE_ST_Lambda1, -1.0f), 0.7f);
    FEQ(val(CE_ST_SmoothedLambda1, -1.0f), 0.7f);
    mix_f(val(CE_ST_Lambda1, -1.0f));
    st = ce_rcan_wbo_state(&H, 0, now);
    EQ(st->temp_c, 1234);
    EQ(st->esr, 720);
    EQ(st->nernst_mv, 450);
    EQ(st->heater_duty, 49);                    /* (uint8_t)(127 / 2.55f) */
    EQ(st->pump_duty, 49);
    EQ(st->fw_unsupported, 0);
    EQ(st->fw_outdated, 0);
    EQ(st->is_valid, 1);
    EQ(H.wbo[0].seen_rx, 1);

    /* the valid bit is respected (invalid now) */
    d[1] = 0;
    rxd(&frm, d);
    rxd(&diag, g);
    XEQ(val(CE_ST_Lambda1, -1.0f), -1.0f);
    /* ...but no error until the engine is running */
    st = ce_rcan_wbo_state(&H, 0, now);
    EQ(st->state_code, CE_WBS_PREHEAT);
    EQ(st->allowed, 0);
    EQ(H.warnings, 0);

    /* now the driver should handle the valid bit and the error states from the WBO */
    H.heater_control = 1;
    rxd(&frm, d);
    rxd(&diag, g);
    XEQ(val(CE_ST_Lambda1, -1.0f), -1.0f);
    EQ(ce_rcan_wbo_state(&H, 0, now)->allowed, 1);

    /* make valid again, but report a WBO error in the diagnostic frame */
    d[1] = 1;
    g[5] = CE_WBS_UNDERHEAT;
    rxd(&frm, d);
    rxd(&diag, g);
    st = ce_rcan_wbo_state(&H, 0, now);
    EQ(st->state_code, CE_WBS_UNDERHEAT);
    FEQ(val(CE_ST_Lambda1, -1.0f), 0.7f);
    EQ(H.warnings, 1);                          /* wbo::describeStatus warning(Wideband_1_Fault) */
    EQ(H.last_warning, 2900);

    /* running closed loop, then invalid: rich below 0.45 V Nernst, lean from 0.45 V */
    g[5] = CE_WBS_RUNNING;
    g[2] = 449 & 0xFF; g[3] = 449 >> 8;
    rxd(&diag, g);
    d[1] = 0;
    rxd(&frm, d);
    EQ(get(CE_ST_Lambda1).ok, 0);
    EQ(get(CE_ST_Lambda1).code, CE_SC_HIGH);
    g[2] = 450 & 0xFF; g[3] = 450 >> 8;
    rxd(&diag, g);
    rxd(&frm, d);
    EQ(get(CE_ST_Lambda1).code, CE_SC_LOW);

    /* an older but supported version: flagged outdated is impossible (min == current), the
       newer one is refused */
    d[1] = 1;
    d[0] = CE_WBO_VERSION + 1;
    rxd(&frm, d);
    EQ(H.errors, 1);
    EQ(ce_rcan_wbo_state(&H, 0, now)->fw_unsupported, 1);
}

/* DecodeRusefiStandardWrongVersion */
static void t_wbo_version(void)
{
    ce_can_frame f;
    unsigned char d[8];

    wb_aem_cfg();
    RC.wbo[0].type = CE_WBO_RUSEFI;
    memset(d, 0, sizeof d);
    d[0] = CE_WBO_VERSION_MIN - 1;
    frame(&f, 0x190, 0, 8, d);
    EQ(H.errors, 0);
    ce_rcan_rx(&H, 0, &f, now);
    EQ(H.errors, 1);                            /* EXPECT_FATAL_ERROR */
    EQ(ce_rcan_wbo_state(&H, 0, now)->fw_unsupported, 1);
    XEQ(val(CE_ST_Lambda1, -1.0f), -1.0f);
    /* the diag frame of a refused version is dropped */
    d[2] = 0xC2; d[3] = 0x01;
    frame(&f, 0x191, 0, 8, d);
    ce_rcan_rx(&H, 0, &f, now);
    EQ(ce_rcan_wbo_state(&H, 0, now)->nernst_mv, 0);
    /* the two codes coincide in rusEFI (documented defect, not copied: 2133 is the PPS
       secondary fault there too) */
}

/* ------------------------------------------------------------------ review fixes */
static int req_a(ce_rcan_l *l, ce_can_frame *out)
{
    (void)l;
    out->id = 0x100; out->ext = 0; out->len = 0;
    return 1;
}

static int req_b(ce_rcan_l *l, ce_can_frame *out)
{
    (void)l;
    out->id = 0x101; out->ext = 0; out->len = 0;
    return 1;
}

static void t_review(void)
{
    ce_can_frame f, req;
    unsigned char d[8];
    ce_rcan_l la, lb;
    ce_rcan_sens cs;
    ce_rcan_obd ob;
    ce_sres r;
    const ce_wbo_state *st;
    int i;

    /* CUSTOM SENT TPS with equal limits (default 0/0): invalid (CONFIG), never a valid 0 % */
    sent_cfg_tps(CE_SENT_ETB_CUSTOM, 1);
    CHECK(ce_sensor_has(&S.reg, CE_ST_Tps1Unfiltered));
    ce_sensors_sent_frame(&S, 0, 500, 500, now);
    r = get(CE_ST_Tps1Unfiltered);
    CHECK(!r.ok);
    EQ(r.code, CE_SC_CONFIG);
    C.sent_tps_min = 100;
    C.sent_tps_max = 900;
    ce_sensors_sent_frame(&S, 0, 500, 500, now);
    XEQ(val(CE_ST_Tps1Unfiltered, -1.0f), 50.0f);
    C.sent_tps_max = 100;                    /* equal again: back to invalid */
    ce_sensors_sent_frame(&S, 0, 500, 500, now);
    CHECK(!get(CE_ST_Tps1Unfiltered).ok);

    /* an out-of-range type byte takes the custom decode too: equal limits are invalid */
    sent_cfg_tps(4, 1);
    ce_sensors_sent_frame(&S, 0, 500, 500, now);
    CHECK(!get(CE_ST_Tps1Unfiltered).ok);
    EQ(get(CE_ST_Tps1Unfiltered).code, CE_SC_CONFIG);

    /* the silent state latches: more than 2^31 us without a frame in steps, still silent */
    wb_aem_cfg();
    RC.wbo[1].type = CE_WBO_DISABLED;
    memset(d, 0, sizeof d);
    d[0] = 0x1F; d[1] = 0x40; d[6] = (unsigned char)(1 << 1 | 1 << 7);
    frame(&f, 0x180, 1, 8, d);
    rxd(&f, d);
    EQ(ce_rcan_wbo_state(&H, 0, now)->can_silent, 0);
    advance(100000u);
    EQ(ce_rcan_wbo_state(&H, 0, now)->can_silent, 1);
    for (i = 0; i < 70; i++) {
        advance(0x3FFFFFFFu);                /* 70 steps of about 1073 s: past 2^32 in total */
        st = ce_rcan_wbo_state(&H, 0, now);
        EQ(st->can_silent, 1);
        EQ(st->is_valid, 0);
    }
    /* a frame stamped after the caller's clock sample is fresh, not silent */
    rxd(&f, d);
    st = ce_rcan_wbo_state(&H, 0, now - 10u);
    EQ(st->can_silent, 0);

    /* the two enable flags must agree */
    fresh();
    C.can_wideband = 1;
    ce_sensors_start(&S, &C);
    RC.can_read = 1;
    RC.can_write = 1;
    RC.enable_aem_x = 0;
    EQ(ce_rcan_start(&H, &RC), -1);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Lambda1));
    fresh();
    ce_sensors_start(&S, &C);                /* can_wideband 0: the analog provider */
    RC.can_read = 1;
    RC.can_write = 1;
    RC.enable_aem_x = 1;
    EQ(ce_rcan_start(&H, &RC), -1);
    EQ(H.n, 0);

    /* a refused registration leaves no listener behind */
    fresh();
    ce_rcan_sens_init(&cs, 0x300, 0, CE_RC_U8, 1u, CE_ST_Rpm, 0);
    cs.s.type = CE_ST_COUNT;
    EQ(ce_rcan_register(&H, &cs.l, &cs.s), 0);
    EQ(H.n, 0);

    /* scale 0: no value, an error, no division */
    fresh();
    ce_rcan_sens_init(&cs, 0x300, 0, CE_RC_U8, 0u, CE_ST_Rpm, 0);
    EQ(ce_rcan_register(&H, &cs.l, &cs.s), 1);
    memset(d, 0, sizeof d);
    d[0] = 5;
    frame(&f, 0x300, 0, 8, d);
    rxd(&f, d);
    CHECK(!get(CE_ST_Rpm).ok);
    EQ(H.errors, 1);
    fresh();
    ce_rcan_obd_init(&ob, CE_OBD_PID_RPM, 1, 0, 0.0f, CE_ST_Rpm);
    EQ(ce_rcan_register(&H, &ob.l, &ob.s), 1);
    d[2] = CE_OBD_PID_RPM; d[3] = 7;
    frame(&f, 0x7E8, 0, 8, d);
    rxd(&f, d);
    CHECK(!get(CE_ST_Rpm).ok);
    EQ(H.errors, 1);

    /* two-byte RPM with the high byte >= 0x80 (int may be 16 bits): 65535 / 4 */
    fresh();
    ce_rcan_obd_init(&ob, CE_OBD_PID_RPM, 2, 0, 4.0f, CE_ST_Rpm);
    EQ(ce_rcan_register(&H, &ob.l, &ob.s), 1);
    memset(d, 0, sizeof d);
    d[2] = CE_OBD_PID_RPM; d[3] = 0xFF; d[4] = 0xFF;
    frame(&f, 0x7E8, 0, 8, d);
    rxd(&f, d);
    XEQ(val(CE_ST_Rpm, -1.0f), 16383.75f);
    d[3] = 0x80; d[4] = 0;
    rxd(&f, d);
    XEQ(val(CE_ST_Rpm, -1.0f), 8192.0f);

    /* listeners that request without a delay each get their own frame (no overwrite) */
    fresh();
    la.id = 1; la.accept = 0; la.decode = 0; la.request = req_a; la.delay_ms = 0;
    lb.id = 2; lb.accept = 0; lb.decode = 0; lb.request = req_b; lb.delay_ms = 0;
    EQ(ce_rcan_add(&H, &la), 1);
    EQ(ce_rcan_add(&H, &lb), 1);
    EQ(ce_rcan_request(&H, 10u, &req), 1);
    EQ(req.id, 0x101);                       /* newest first */
    EQ(ce_rcan_request(&H, 10u, &req), 1);
    EQ(req.id, 0x100);

    /* requests only while CAN write is enabled */
    fresh();
    C.consume_obd = 1;
    ce_sensors_start(&S, &C);
    RC.consume_obd = 0;                      /* differs from the sensor config: refused */
    EQ(ce_rcan_start(&H, &RC), -1);
    CHECK(H.errors > 0);
    fresh();
    ce_sensors_start(&S, &C);                /* C.consume_obd = 0, RC says 1: refused */
    RC.consume_obd = 1;
    EQ(ce_rcan_start(&H, &RC), -1);
    fresh();
    C.consume_obd = 1;
    ce_sensors_start(&S, &C);
    RC.consume_obd = 1;
    RC.can_write = 0;
    EQ(ce_rcan_start(&H, &RC), 0);
    EQ(ce_rcan_request(&H, 1000u, &req), 0);
    RC.can_write = 1;
    EQ(ce_rcan_request(&H, 1000u, &req), 1);
}

void test_sensx(void)
{
    t_sent_decode();
    t_sent_tps();
    t_sent_pressure();
    t_listener();
    t_cansensor();
    t_obd();
    t_egt();
    t_wbo_start();
    t_wbo_accept0();
    t_wbo_accept1();
    t_wbo_aem();
    t_wbo_rusefi();
    t_wbo_version();
    t_review();
}
