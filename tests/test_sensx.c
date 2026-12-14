/* test_sensx.c - the sensors that arrive in SENT and CAN frames, in the sensor registry: the SENT throttle and fuel pressure hooks of
 * the sensor library (ce_sensp), the CAN widebands and the AEM EGT kit (ce_rcan), the OBD-II consumers with consumeObdSensors
 * (ce_cansens) and all of them on the running stack (ce_canio, ce_p2_sens).
 * Translated from rusEFI's unit tests at 4185dc5: tests/controllers/can/test_can_wideband.cpp (AcceptFrameId0/1,
 * DecodeAemXSeries*, DecodeValidAemFormat, DecodeRusefiStandard, DecodeRusefiStandardWrongVersion) and
 * tests/sensor/test_tps_smoothing.cpp (SentHasOneResolvedProvider, ObdProviderIsNotReplaced); the sensors with no rusEFI unit test
 * (OBD consumers, AEM EGT) are checked against numbers from a float reference of rusEFI's formulas. Results go into the digest. */
#include <string.h>
#include "t.h"
#include "ce_fmath.h"
#include "ce_cfg.h"
#include "ce_canio.h"
#include "ce_sensp.h"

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
static ce_aem_egt G;
static ce_cfg tc;                  /* the tune the receivers read in place */
static p_u32 now;

static void fresh(void)
{
    memset(&S, 0, sizeof S);
    ce_sensors_init(&S);
    ce_scfg_defaults(&C);
    ce_cfg_defaults(&tc);
    ce_rcan_init(&H);
    ce_aem_egt_init(&G);
    now = T0;
    ce_sensors_time(&S, now);
}

static void advance(p_u32 us)
{
    now += us;
    ce_sensors_time(&S, now);
    ce_rcan_time(&H, &tc, now);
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
    (void)ce_rcan_rx(&H, &tc, 0, f, now);
}

/* ------------------------------------------------------------------ SENT */
static void sent_cfg_tps(void)
{
    fresh();
    C.sent_tps = 1;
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

    /* no SENT throttle: the analog TPS1 pair as always, and what the decoder posts is not for us */
    fresh();
    C.tps1p.ch = 1;
    C.tps1p.closed = 100.0f;
    C.tps1p.open = 900.0f;
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_has(&S.reg, CE_ST_Tps1Primary));
    CHECK(!ce_sensor_redundant(&S.reg, CE_ST_Tps1Unfiltered));
    ce_sensors_sent_tps(&S, 50.0f, now);
    CHECK(!get(CE_ST_Tps1Unfiltered).ok);

    sent_cfg_tps();
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Tps1Primary));       /* isDigitalTps1(): no analog pair */
    CHECK(ce_sensor_has(&S.reg, CE_ST_Tps1Unfiltered));
    CHECK(ce_sensor_has(&S.reg, CE_ST_Tps1));
    CHECK(ce_sensor_redundant(&S.reg, CE_ST_Tps1Unfiltered));
    CHECK(!get(CE_ST_Tps1Unfiltered).ok);                   /* invalidate() at start */
    ce_sensors_sent_tps(&S, from_bits(0x424c71c7UL), now);  /* GM, 2000 */
    XEQ(val(CE_ST_Tps1Unfiltered, -1.0f), from_bits(0x424c71c7UL));
    r = get(CE_ST_Tps1);                                    /* the smoothing proxy passes the first value */
    CHECK(r.ok);
    XEQ(r.v, from_bits(0x424c71c7UL));
    mix_f(r.v);
    /* SentTps times out after 200 ms (MS2NT(200)) */
    advance(199000u);
    CHECK(get(CE_ST_Tps1Unfiltered).ok);
    advance(2000u);
    r = get(CE_ST_Tps1Unfiltered);
    CHECK(!r.ok);
    EQ(r.code, CE_SC_TIMEOUT);

    /* stop(): unregistered; start() with the analog TPS brings the pair back */
    ce_sensors_stop(&S);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Tps1Unfiltered));
    C.sent_tps = 0;
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_has(&S.reg, CE_ST_Tps1Primary));

    /* the second throttle stays analog with a SENT TPS1 */
    sent_cfg_tps();
    C.tps2p.ch = 3;
    C.tps2p.closed = 100.0f;
    C.tps2p.open = 900.0f;
    ce_sensors_stop(&S);
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_has(&S.reg, CE_ST_Tps2Primary));
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Tps1Primary));

    /* TpsSmoothing.SentHasOneResolvedProvider */
    sent_cfg_tps();
    C.tps_alpha = 0.5f;
    ce_sensors_stop(&S);
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_of_type(&S.reg, CE_ST_Tps1Unfiltered) == &S.sent_tps);
    CHECK(ce_sensor_redundant(&S.reg, CE_ST_Tps1));
    ce_sensors_sent_tps(&S, 20.0f, now);
    FEQ(val(CE_ST_Tps1, 0.0f), 20.0f);
    ce_sensors_sent_tps(&S, 40.0f, now);
    FEQ(val(CE_ST_Tps1, 0.0f), 30.0f);
    advance(201000u);
    EQ(get(CE_ST_Tps1).code, CE_SC_TIMEOUT);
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
    ce_sensors_sent_fuel(&S, 200.0f, now);                  /* not for us */
    CHECK(!get(CE_ST_FuelPressureHigh).ok);

    /* the GM type: no ADC input at all */
    C.sent_fuel_high = 1;
    ce_sensors_stop(&S);
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_has(&S.reg, CE_ST_FuelPressureHigh));
    CHECK(!get(CE_ST_FuelPressureHigh).ok);
    /* about 1 atm (the comment of init_fluid_pressure.cpp: sig0 197..198, sig1 202..203) */
    ce_sensors_sent_fuel(&S, 200.0f, now);
    r = get(CE_ST_FuelPressureHigh);
    CHECK(r.ok);
    NF(r.v, 100.0f, 0.001f);                                /* average 200: BAR2KPA(1) */
    mix_f(r.v);
    ce_sensors_sent_fuel(&S, 283.0f, now);                  /* 10 bar */
    NF(val(CE_ST_FuelPressureHigh, -1.0f), 1000.0f, 0.01f);
    mix_f(val(CE_ST_FuelPressureHigh, -1.0f));
    ce_sensors_sent_fuel(&S, 241.5f, now);
    NF(val(CE_ST_FuelPressureHigh, -1.0f), 100.0f + (241.5f - 200.0f) * 900.0f / 83.0f, 0.01f);
    /* LinearFunc limits 0 .. 100000 kPa: far below the low point is not valid */
    ce_sensors_sent_fuel(&S, 100.0f, now);
    CHECK(!get(CE_ST_FuelPressureHigh).ok);
    /* functional sensor timeout, 50 ms */
    ce_sensors_sent_fuel(&S, 283.0f, now);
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
    ce_sensors_sent_fuel(&S, 283.0f, now);
    NF(val(CE_ST_FuelPressureInjector, -1.0f), 1000.0f, 0.01f);

    /* a type other than GM registers nothing (rusEFI's if-chain) */
    C.sent_fuel_high = 2;
    ce_sensors_stop(&S);
    ce_sensors_start(&S, &C);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_FuelPressureHigh));
    ce_sensors_sent_fuel(&S, 283.0f, now);
    CHECK(!get(CE_ST_FuelPressureHigh).ok);
    /* the analog sensor again: its own calibration */
    C.sent_fuel_high = 0;
    ce_sensors_stop(&S);
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_has(&S.reg, CE_ST_FuelPressureHigh));
}

/* ------------------------------------------------------------------ consumeObdSensors: the library's side */
static void t_obd_lib(void)
{
    ce_sens obd;

    fresh();
    C.consume_obd = 1;
    C.clt.ch = 5;                  /* ignored: the ECU gets CLT, IAT, TPS from CAN */
    C.iat.ch = 6;
    C.tps1p.ch = 1;
    C.tps1p.closed = 100.0f;
    C.tps1p.open = 900.0f;
    C.wastegate.ch = 7;
    ce_sensors_start(&S, &C);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Clt));
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Iat));
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Tps1Primary));
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Tps1));
    CHECK(!ce_sensor_has(&S.reg, CE_ST_WastegatePosition));
    CHECK(!ce_sensor_has(&S.reg, CE_ST_AcceleratorPedalUnfiltered));
    CHECK(!ce_sensor_has(&S.reg, CE_ST_AcceleratorPedal));
    CHECK(ce_sensor_of_type(&S.reg, CE_ST_DriverThrottleIntent) != 0);   /* still routed (proxy of Tps1) */
    CHECK(!ce_sensor_has(&S.reg, CE_ST_DriverThrottleIntent));   /* ...but nobody provides Tps1 yet */
    CHECK(ce_sensor_has(&S.reg, CE_ST_SmoothedLambda1));

    /* TpsSmoothing.ObdProviderIsNotReplaced */
    fresh();
    C.consume_obd = 1;
    ce_sens_init_stored(&obd, CE_ST_Tps1, 300000u);
    EQ(ce_sens_register(&S.reg, &obd), 1);
    ce_sens_set_valid(&obd, 33.0f, now);
    ce_sensors_start(&S, &C);
    CHECK(ce_sensor_of_type(&S.reg, CE_ST_Tps1) == &obd);
    FEQ(val(CE_ST_Tps1, 0.0f), 33.0f);
    FEQ(val(CE_ST_DriverThrottleIntent, 0.0f), 33.0f);
    ce_sensors_stop(&S);
    CHECK(ce_sensor_of_type(&S.reg, CE_ST_Tps1) == &obd);
    EQ(S.reg.errors, 0);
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
    CE_SETB(&tc, enableAemXSeriesEgt, 1);
    CE_SETB(&tc, canReadEnabled, 0);
    EQ(ce_aem_egt_configure(&G, &tc, &S.reg), -1);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_EGT1));
    CE_SETB(&tc, canReadEnabled, 1);
    EQ(ce_aem_egt_configure(&G, &tc, &S.reg), 0);
    for (i = 0; i < 6; i++)
        CHECK(ce_sensor_has(&S.reg, CE_ST_EGT1 + i));
    CHECK(!ce_sensor_has(&S.reg, CE_ST_EGT7));
    memset(d, 0, sizeof d);
    d[0] = 0x01; d[1] = 0x2C;                                           /* 300 */
    frame(&f, 0x000A0305UL + 2u, 1, 8, d);
    EQ(ce_aem_egt_rx(&G, &f, now / 1000u), 1);
    XEQ(val(CE_ST_EGT3, -1.0f), 300.0f);
    CHECK(!get(CE_ST_EGT1).ok);
    d[0] = 0x03; d[1] = 0xE8;
    frame(&f, 0x000A0305UL + 5u, 1, 8, d);
    EQ(ce_aem_egt_rx(&G, &f, now / 1000u), 1);
    XEQ(val(CE_ST_EGT6, -1.0f), 1000.0f);
    mix_f(val(CE_ST_EGT6, -1.0f));
    /* 3 * 100 ms timeout */
    advance(299000u);
    CHECK(get(CE_ST_EGT3).ok);
    advance(2000u);
    EQ(get(CE_ST_EGT3).code, CE_SC_TIMEOUT);
    ce_aem_egt_release(&G);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_EGT3));
}

/* ------------------------------------------------------------------ wideband */
static void wb_aem_cfg(void)
{
    fresh();
    C.can_wideband = 1;
    C.afr_alpha = 0.5f;
    ce_sensors_start(&S, &C);
    CE_SETB(&tc, enableAemXSeries, 1);
    tc.afrExpAverageAlpha = 0.5f;
    tc.canWbo1_type = CE_WBO_AEM;
    tc.canWbo2_type = CE_WBO_AEM;
    EQ(ce_rcan_configure(&H, &tc, &S.reg), 0);
}

static void t_wbo_start(void)
{
    fresh();
    C.can_wideband = 1;
    ce_sensors_start(&S, &C);
    /* CAN read and write are required to use the CAN wideband */
    CE_SETB(&tc, enableAemXSeries, 1);
    CE_SETB(&tc, canWriteEnabled, 0);
    EQ(ce_rcan_configure(&H, &tc, &S.reg), -1);
    EQ(H.errors, 1);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Lambda1));
    CE_SETB(&tc, canWriteEnabled, 1);
    EQ(ce_rcan_configure(&H, &tc, &S.reg), 0);
    CHECK(ce_sensor_has(&S.reg, CE_ST_Lambda1));
    CHECK(ce_sensor_has(&S.reg, CE_ST_Lambda2));
    CHECK(ce_sensor_has(&S.reg, CE_ST_SmoothedLambda1));
    /* the ADC wideband is not registered next to it */
    EQ(S.reg.errors, 0);
    /* state before anyone spoke: CAN silent, firmware unsupported (until the first frame) */
    {
        const ce_wbo_state *st = ce_rcan_wbo_state(&H, &tc, 0, now);

        CHECK(st != 0);
        EQ(st->state_code, CE_WBS_CAN_SILENT);
        EQ(st->can_silent, 1);
        EQ(st->fw_unsupported, 1);
        EQ(st->fw_outdated, 0);
        CHECK(ce_rcan_wbo_state(&H, &tc, 2, now) == 0);
    }
}

/* AcceptFrameId0 */
static void t_wbo_accept0(void)
{
    ce_can_frame f;

    wb_aem_cfg();
    frame(&f, 0x180, 1, 8, 0);
    /* AEM uses extended CAN ID! */
    tc.canWbo1_type = CE_WBO_AEM;
    CHECK(ce_rcan_accept(&tc, 0, 0, &f));
    /* the AEM frame with a standard CAN id is not accepted */
    frame(&f, 0x180, 0, 8, 0);
    CHECK(!ce_rcan_accept(&tc, 0, 0, &f));
    /* now rusEFI */
    tc.canWbo1_type = CE_WBO_RUSEFI;
    frame(&f, 0x190, 0, 8, 0);
    CHECK(ce_rcan_accept(&tc, 0, 0, &f));
    frame(&f, 0x191, 0, 8, 0);
    CHECK(ce_rcan_accept(&tc, 0, 0, &f));
    /* the rusEFI frames with an extended CAN id are not accepted */
    frame(&f, 0x190, 1, 8, 0);
    CHECK(!ce_rcan_accept(&tc, 0, 0, &f));
    frame(&f, 0x191, 1, 8, 0);
    CHECK(!ce_rcan_accept(&tc, 0, 0, &f));
    /* other ids, short frames, other bus, disabled */
    frame(&f, 0x192, 0, 8, 0);
    CHECK(!ce_rcan_accept(&tc, 0, 0, &f));
    frame(&f, 0x190, 0, 7, 0);
    CHECK(!ce_rcan_accept(&tc, 0, 0, &f));
    frame(&f, 0x190, 0, 8, 0);
    CHECK(!ce_rcan_accept(&tc, 0, 1, &f));
    CE_SETB(&tc, widebandOnSecondBus, 1);
    CHECK(ce_rcan_accept(&tc, 0, 1, &f));
    CHECK(!ce_rcan_accept(&tc, 0, 0, &f));
    CE_SETB(&tc, widebandOnSecondBus, 0);
    tc.canWbo1_type = CE_WBO_DISABLED;
    CHECK(!ce_rcan_accept(&tc, 0, 0, &f));
}

/* AcceptFrameId1 */
static void t_wbo_accept1(void)
{
    ce_can_frame f;

    wb_aem_cfg();
    tc.canWbo2_type = CE_WBO_AEM;
    tc.canWbo2_aemId = 1;
    frame(&f, 0x181, 1, 8, 0);
    CHECK(ce_rcan_accept(&tc, 1, 0, &f));
    tc.canWbo2_type = CE_WBO_RUSEFI;
    tc.canWbo2_reId = 1;
    frame(&f, 0x192, 0, 8, 0);
    CHECK(ce_rcan_accept(&tc, 1, 0, &f));
    frame(&f, 0x193, 0, 8, 0);
    CHECK(ce_rcan_accept(&tc, 1, 0, &f));
    /* other ids of the table: reId 5 is 0x19A */
    tc.canWbo2_reId = 5;
    frame(&f, 0x19A, 0, 8, 0);
    CHECK(ce_rcan_accept(&tc, 1, 0, &f));
    frame(&f, 0x192, 0, 8, 0);
    CHECK(!ce_rcan_accept(&tc, 1, 0, &f));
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
    tc.canWbo2_type = CE_WBO_DISABLED;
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
    tc.canWbo2_type = CE_WBO_DISABLED;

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
    st = ce_rcan_wbo_state(&H, &tc, 0, now);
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
    st = ce_rcan_wbo_state(&H, &tc, 0, now);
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
    st = ce_rcan_wbo_state(&H, &tc, 0, now);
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
    EQ(ce_rcan_wbo_state(&H, &tc, 0, now)->can_silent, 0);
    advance(2000u);
    EQ(get(CE_ST_Lambda1).code, CE_SC_TIMEOUT);
    st = ce_rcan_wbo_state(&H, &tc, 0, now);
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
    tc.canWbo1_type = CE_WBO_RUSEFI;
    tc.canWbo2_type = CE_WBO_DISABLED;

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
    st = ce_rcan_wbo_state(&H, &tc, 0, now);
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
    st = ce_rcan_wbo_state(&H, &tc, 0, now);
    EQ(st->state_code, CE_WBS_PREHEAT);
    EQ(st->allowed, 0);
    EQ(H.warnings, 0);

    /* now the driver should handle the valid bit and the error states from the WBO */
    H.heater_control = 1;
    rxd(&frm, d);
    rxd(&diag, g);
    XEQ(val(CE_ST_Lambda1, -1.0f), -1.0f);
    EQ(ce_rcan_wbo_state(&H, &tc, 0, now)->allowed, 1);

    /* make valid again, but report a WBO error in the diagnostic frame */
    d[1] = 1;
    g[5] = CE_WBS_UNDERHEAT;
    rxd(&frm, d);
    rxd(&diag, g);
    st = ce_rcan_wbo_state(&H, &tc, 0, now);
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
    EQ(ce_rcan_wbo_state(&H, &tc, 0, now)->fw_unsupported, 1);
}

/* DecodeRusefiStandardWrongVersion */
static void t_wbo_version(void)
{
    ce_can_frame f;
    unsigned char d[8];

    wb_aem_cfg();
    tc.canWbo1_type = CE_WBO_RUSEFI;
    memset(d, 0, sizeof d);
    d[0] = CE_WBO_VERSION_MIN - 1;
    frame(&f, 0x190, 0, 8, d);
    EQ(H.errors, 0);
    (void)ce_rcan_rx(&H, &tc, 0, &f, now);
    EQ(H.errors, 1);                            /* EXPECT_FATAL_ERROR */
    EQ(ce_rcan_wbo_state(&H, &tc, 0, now)->fw_unsupported, 1);
    XEQ(val(CE_ST_Lambda1, -1.0f), -1.0f);
    /* the diag frame of a refused version is dropped */
    d[2] = 0xC2; d[3] = 0x01;
    frame(&f, 0x191, 0, 8, d);
    (void)ce_rcan_rx(&H, &tc, 0, &f, now);
    EQ(ce_rcan_wbo_state(&H, &tc, 0, now)->nernst_mv, 0);
    /* the two codes coincide in rusEFI (documented defect, not copied: 2133 is the PPS
       secondary fault there too) */
}

/* ------------------------------------------------------------------ silence, and the running stack */
static void t_silent(void)
{
    ce_can_frame f;
    unsigned char d[8];
    const ce_wbo_state *st;
    int i;

    /* the silent state latches: more than 2^31 us without a frame in steps, still silent */
    wb_aem_cfg();
    tc.canWbo2_type = CE_WBO_DISABLED;
    memset(d, 0, sizeof d);
    d[0] = 0x1F; d[1] = 0x40; d[6] = (unsigned char)(1 << 1 | 1 << 7);
    frame(&f, 0x180, 1, 8, d);
    rxd(&f, d);
    EQ(ce_rcan_wbo_state(&H, &tc, 0, now)->can_silent, 0);
    advance(100000u);
    EQ(ce_rcan_wbo_state(&H, &tc, 0, now)->can_silent, 1);
    for (i = 0; i < 70; i++) {
        advance(0x3FFFFFFFu);                /* 70 steps of about 1073 s: past 2^32 in total */
        st = ce_rcan_wbo_state(&H, &tc, 0, now);
        EQ(st->can_silent, 1);
        EQ(st->is_valid, 0);
    }
    /* a frame stamped after the caller's clock sample is fresh, not silent */
    rxd(&f, d);
    st = ce_rcan_wbo_state(&H, &tc, 0, now - 10u);
    EQ(st->can_silent, 0);
    /* without enableAemXSeries the decoding runs (the engine's lambda_src), the registry stays with the analog sensor */
    fresh();
    tc.canWbo1_type = CE_WBO_AEM;
    EQ(ce_rcan_configure(&H, &tc, &S.reg), 0);
    rxd(&f, d);
    EQ(H.wbo[0].st.is_valid, 1);
    EQ(H.wbo[0].raw, 8000);
    CHECK(!ce_sensor_has(&S.reg, CE_ST_Lambda1));
}

static ce_engine eng;
static ce_sensrt srt;
static ce_canio io;
static ce_can_frame sent[16];
static int nsent;
static p_u16 adc[16];

static int send_fn(void *ctx, int bus, const ce_can_frame *f)
{
    (void)ctx;
    (void)bus;
    if (nsent < (int)P_ARRAY_LEN(sent))
        sent[nsent++] = *f;
    return 1;
}

/* what the platform does when a checked tune changed */
static void apply(int force)
{
    ce_p2_sens_configure(&eng, now, force);
    (void)ce_canio_configure(&io, &eng, &srt.S.reg);
}

static ce_sres eget(int type)
{
    return ce_sensor_get(&srt.S.reg, type);
}

static void obd_answer(int pid, int a, int b)
{
    ce_can_frame f;

    frame(&f, 0x7E8, 0, 8, 0);
    f.d[0] = 4;
    f.d[1] = 0x41;
    f.d[2] = (unsigned char)pid;
    f.d[3] = (unsigned char)a;
    f.d[4] = (unsigned char)b;
    (void)ce_canio_rx(&io, &eng, 0, &f, now / 1000u);
}

static void slow(void)
{
    ce_p2_sens_slow(&eng, now / 1000u, now, adc);
}

static void t_stack(void)
{
    ce_can_frame f;
    unsigned char b[CE_OCH_SIZE];
    static const unsigned char aem[8] = { 0x1F, 0x40, 0, 0, 0, 0, 0x82, 0 };       /* lambda 0.8 */
    static const unsigned char re[8] = { 0xA0, 1, 0x58, 0x1B, 0xD2, 0x04, 0, 0 };   /* 0.7, 1234 C */
    static const int pids[4] = { 0x0C, 0x05, 0x0F, 0x11 };
    int i, seen[4] = { 0, 0, 0, 0 };

    fresh();
    tc.can_on = 0;
    CE_SETB(&tc, sens_en, 1);
    tc.clt_adcChannel = 5;
    tc.iat_adcChannel = 6;
    memset(&srt, 0, sizeof srt);
    memset(&io, 0, sizeof io);
    ce_engine_init(&eng, &tc);
    eng.sr = &srt;
    eng.canio = &io;
    apply(1);                                              /* the first restart runs before ce_canio_init */
    ce_canio_init(&io, &eng, 2, "CEFI-TEST");
    apply(1);
    CHECK(ce_sensor_of_type(&srt.S.reg, CE_ST_Rpm) == &srt.rpm_s);
    CHECK(ce_sensor_has(&srt.S.reg, CE_ST_Clt));
    CHECK(ce_sensor_of_type(&srt.S.reg, CE_ST_VehicleSpeed) == &srt.vss_eng);

    /* consumeObdSensors on: the library lets go of the inputs, the CAN consumers provide them */
    CE_SETB(&tc, consumeObdSensors, 1);
    apply(0);
    EQ(srt.S.reg.errors, 0);
    CHECK(io.obds_on);
    CHECK(ce_sensor_of_type(&srt.S.reg, CE_ST_Rpm) == &io.obds[0].s);
    CHECK(ce_sensor_of_type(&srt.S.reg, CE_ST_Clt) == &io.obds[1].s);
    CHECK(ce_sensor_of_type(&srt.S.reg, CE_ST_Iat) == &io.obds[2].s);
    CHECK(ce_sensor_of_type(&srt.S.reg, CE_ST_Tps1) == &io.obds[3].s);
    CHECK(!eget(CE_ST_Clt).ok);
    /* the request round robin: every PID is asked for, one per 300 ms */
    nsent = 0;
    for (i = 0; i < 1300; i++)
        ce_canio_service(&io, &eng, 1000u + (p_u32)i, send_fn, 0);
    CHECK(nsent >= 4 && nsent <= 5);
    for (i = 0; i < nsent; i++) {
        int k;

        EQ(sent[i].id, 0x7DF);
        EQ(sent[i].len, 8);
        EQ(sent[i].d[0], 2);
        EQ(sent[i].d[1], 1);
        for (k = 0; k < 4; k++)
            if (sent[i].d[2] == pids[k])
                seen[k] = 1;
    }
    EQ(seen[0] + seen[1] + seen[2] + seen[3], 4);
    /* responses on 0x7E8: byte 2 is the PID */
    obd_answer(0x0C, 0x1F, 0x40);                          /* 8000 / 4: 2000 rpm */
    obd_answer(0x05, 130, 0);                              /* coolant 90 C */
    obd_answer(0x0F, 65, 0);                               /* intake 25 C */
    obd_answer(0x11, 65, 0);                               /* throttle, 65 / 2.55 */
    XEQ(eget(CE_ST_Rpm).v, 2000.0f);
    XEQ(eget(CE_ST_Clt).v, 90.0f);
    XEQ(eget(CE_ST_Iat).v, 25.0f);
    XEQ(eget(CE_ST_Tps1).v, 65.0f / 2.55f);
    XEQ(eget(CE_ST_DriverThrottleIntent).v, 65.0f / 2.55f);
    mix_f(eget(CE_ST_Tps1).v);
    /* two-byte rpm with the high byte >= 0x80 (int may be 16 bits): 65535 / 4; a negative temperature */
    obd_answer(0x0C, 0xFF, 0xFF);
    XEQ(eget(CE_ST_Rpm).v, 16383.75f);
    obd_answer(0x0C, 0x80, 0);
    XEQ(eget(CE_ST_Rpm).v, 8192.0f);
    obd_answer(0x05, 0, 0);
    XEQ(eget(CE_ST_Clt).v, -40.0f);
    obd_answer(0x05, 130, 0);
    /* the engine takes them as any other sensor of the library, and they never expire */
    CE_SETB(&tc, sens_use_clt, 1);
    CE_SETB(&tc, sens_use_tps, 1);
    now += 60000000u;
    slow();
    EQ(eng.clt10, 900);
    EQ(eng.tps10, 255);
    /* a tune edit that changes nothing here keeps the values; a restart of the library too */
    apply(0);
    XEQ(eget(CE_ST_Clt).v, 90.0f);
    apply(1);
    XEQ(eget(CE_ST_Clt).v, 90.0f);
    EQ(srt.S.reg.errors, 0);
    /* off again: the library's own thermistors and the engine's speed are back */
    CE_SETB(&tc, consumeObdSensors, 0);
    apply(0);
    CHECK(!io.obds_on);
    CHECK(ce_sensor_of_type(&srt.S.reg, CE_ST_Rpm) == &srt.rpm_s);
    CHECK(ce_sensor_of_type(&srt.S.reg, CE_ST_Clt) == &srt.S.clt.s);
    EQ(srt.S.reg.errors, 0);

    /* enableAemXSeries: canWbo[0] an AEM, canWbo[1] a rusEFI controller (id 1) are Lambda1 and Lambda2 */
    CE_SETB(&tc, enableAemXSeries, 1);
    CE_SETB(&tc, sens_use_lambda, 1);
    tc.canWbo1_type = CE_WBO_AEM;
    apply(0);
    CHECK(ce_sensor_of_type(&srt.S.reg, CE_ST_Lambda1) == &io.rcan.wbo[0].s);
    CHECK(ce_sensor_of_type(&srt.S.reg, CE_ST_Lambda2) == &io.rcan.wbo[1].s);
    slow();
    frame(&f, 0x180, 1, 8, aem);
    EQ(ce_canio_rx(&io, &eng, 0, &f, now / 1000u), 1);
    frame(&f, 0x192, 0, 8, re);
    EQ(ce_canio_rx(&io, &eng, 0, &f, now / 1000u), 0);      /* the second one: not the engine's sample */
    FEQ(eget(CE_ST_Lambda1).v, 0.8f);
    FEQ(eget(CE_ST_Lambda2).v, 0.7f);
    FEQ(eget(CE_ST_SmoothedLambda2).v, 0.7f);
    EQ(eng.wbo_lam, 800);
    slow();
    EQ(eng.lam_meas, 800);
    EQ(eng.lam_ok, 1);
    memset(b, 0, sizeof b);
    ce_p2_candash_och(&eng, b);
    EQ(ce_rd16le(b + 672), 8000);
    EQ(ce_rd16le(b + 674), 7000);
    EQ(ce_rd16le(b + 678), 7000);
    EQ(b[680], CE_WBS_RUNNING);
    /* a sensor fault: the engine's sample is not valid from this frame on */
    frame(&f, 0x180, 1, 8, aem);
    f.d[7] = 0x40;
    EQ(ce_canio_rx(&io, &eng, 0, &f, now / 1000u), 1);
    EQ(eng.wbo_valid, 0);
    CHECK(!eget(CE_ST_Lambda1).ok);
    /* a rusEFI controller that reports a fault while the engine runs: rusEFI's warning 2900, and 2133 for a wrong version */
    tc.canWbo1_type = CE_WBO_RUSEFI;
    frame(&f, 0x190, 0, 8, re);
    EQ(ce_canio_rx(&io, &eng, 0, &f, now / 1000u), 1);
    EQ(eng.wbo_lam, 700);
    EQ(eng.wbo_temp, 1234);
    frame(&f, 0x191, 0, 8, 0);
    f.d[5] = CE_WBS_OVERHEAT;
    EQ(ce_canio_rx(&io, &eng, 0, &f, now / 1000u), 1);
    EQ(eng.wbo_status, CE_WBS_OVERHEAT);
    CHECK(!ce_dtc_code_now(&eng.dtc, 2900, (p_u64)now));    /* the heater is not allowed: no error */
    eng.run_ms = 100;
    eng.rpm = 900;
    EQ(ce_canio_rx(&io, &eng, 0, &f, now / 1000u), 1);
    CHECK(ce_dtc_code_now(&eng.dtc, 2900, (p_u64)now));
    frame(&f, 0x190, 0, 8, re);
    f.d[0] = 0x9F;
    EQ(ce_canio_rx(&io, &eng, 0, &f, now / 1000u), 0);
    CHECK(ce_dtc_code_now(&eng.dtc, 2133, (p_u64)now));
    EQ(io.rcan.wbo[0].st.fw_unsupported, 1);
    eng.run_ms = 0;
    eng.rpm = 0;
    /* off: the analog sensor's slot is free again */
    CE_SETB(&tc, enableAemXSeries, 0);
    apply(0);
    CHECK(ce_sensor_of_type(&srt.S.reg, CE_ST_Lambda1) != &io.rcan.wbo[0].s);

    /* enableCanVss: the vehicle speed is the CAN one, whatever order the two are configured in */
    CE_SETB(&tc, enableCanVss, 1);
    apply(0);
    CHECK(ce_sensor_of_type(&srt.S.reg, CE_ST_VehicleSpeed) == &io.vss.speed_s);
    apply(1);
    CHECK(ce_sensor_of_type(&srt.S.reg, CE_ST_VehicleSpeed) == &io.vss.speed_s);
    CE_SETB(&tc, enableCanVss, 0);
    apply(0);
    CHECK(ce_sensor_of_type(&srt.S.reg, CE_ST_VehicleSpeed) == &srt.vss_eng);
    EQ(srt.S.reg.errors, 0);
}

void test_sensx(void)
{
    t_sent_tps();
    t_sent_pressure();
    t_obd_lib();
    t_egt();
    t_wbo_start();
    t_wbo_accept0();
    t_wbo_accept1();
    t_wbo_aem();
    t_wbo_rusefi();
    t_wbo_version();
    t_silent();
    t_stack();
}
