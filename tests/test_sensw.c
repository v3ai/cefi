/* test_sensw.c - the rusEFI sensor layer wired into the engine (ce_p2_sens.c): the page-2
 * fields, the main-loop feed, the output channels, the overrides, and "off" changing nothing. */
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_engine.h"

/* ADC counts for `mv` millivolts at the connector (before the board's divider) */
static p_u16 cnt(p_s32 mv)
{
    return (p_u16)ce_udiv_round((p_u64)mv * 4095000UL, (p_u64)3300UL * (p_u64)1560UL);
}

static unsigned char och_buf[CE_OCH_SIZE];

static p_s32 s16at(int off)
{
    p_u32 u = (p_u32)och_buf[off] | ((p_u32)och_buf[off + 1] << 8);

    return u > 32767u ? (p_s32)u - 65536L : (p_s32)u;
}

typedef struct {
    ce_cfg c;
    ce_engine e;
    p_u16 adc[CE_NAN];
    p_u32 ms;
} rig;

static rig R;
static ce_sensrt RT;

static void rig_init(void)
{
    memset(&R, 0, sizeof(R));
    ce_cfg_defaults(&R.c);
    R.adc[CE_AN_VBAT] = cnt(14000L * 1000L / 5853L);
    R.adc[CE_AN_VIGN] = R.adc[CE_AN_VBAT];
    R.adc[CE_AN_MAP] = cnt(1560L);         /* with the default MAP curve: some kPa */
    R.adc[CE_AN_CLT] = cnt(523L);
    R.adc[CE_AN_IAT] = cnt(2198L);
    R.adc[CE_AN_TPS] = cnt(1000L);
    R.ms = 5000u;
    ce_engine_init(&R.e, &R.c);
    memset(&RT, 0, sizeof(RT));
    R.e.sr = &RT;
}

/* n main-loop passes of 1 ms */
static void run(int n)
{
    int i;

    for (i = 0; i < n; i++) {
        R.ms++;
        ce_engine_slow(&R.e, R.ms, R.ms * 1000u, R.adc);
    }
}

static void get_och(void)
{
    ce_engine_och(&R.e, och_buf);
}

static int block_zero(void)
{
    int i;

    for (i = 336; i < 384; i++)
        if (och_buf[i])
            return 0;
    return 1;
}

static void t_defaults(void)
{
    ce_cfg c;

    ce_cfg_defaults(&c);
    EQ(c.sens_en, 0);
    EQ(c.sens_use_map, 0);
    EQ(c.sens_use_clt, 0);
    EQ(c.sens_use_iat, 0);
    EQ(c.sens_use_tps, 0);
    EQ(c.sens_use_lambda, 0);
    EQ(c.sens_use_vss, 0);
    /* rusEFI's defaults (ce_scfg_defaults, default_base_engine.cpp) */
    EQ(c.map_sensor_type, CE_MT_MPX4250);
    EQ(c.map_sensor_hwChannel, 0);
    EQ(c.mapErrorDetectionTooLow, 50);
    EQ(c.mapErrorDetectionTooHigh, 4100);
    EQ(c.mapHighValueVoltage, 5000);
    EQ(c.baroSensor_highValue, 5000);
    EQ(c.clt_tempC_2, 2389);
    EQ(c.clt_resistance_1, 9500);
    EQ(c.clt_bias_resistor, 1500);
    EQ(c.afr_type, CE_ES_14POINT7_FREE);
    EQ(c.afrExpAverageAlpha, 10000);
    EQ(c.tpsMax, 1000);
    EQ(c.tps1SecondaryMin, 1000);
    EQ(c.wastegatePositionOpenedVoltage, 5000);
    EQ(c.idlePositionMax, 5000);
    EQ(c.fuelLevelAveragingAlpha, 10);
    EQ(c.fuelLevelUpdatePeriodSec, 100);
    EQ(c.fuelLevelBins[7], 5000);
    EQ(c.oilPressure_value2, 6895);
    EQ(c.etbSplit, 50);
    EQ(c.vssFilterReciprocal, 3);
    EQ(c.vssGearRatio, 3730);
    EQ(c.driveWheelRevPerKm, 1000);
    EQ(c.tpsExpAverageAlpha, 10000);
    EQ(ce_cfg_check(&c) == 0 ? 0 : 1, 0);
}

/* sens_en off: the channel block, and every reading, are what they were without this feature */
static void t_off(void)
{
    static unsigned char ref[CE_OCH_SIZE];
    p_s32 map, clt, iat, tps;

    rig_init();
    R.c.map_sensor_hwChannel = 4;          /* set, but the master switch is off */
    R.c.oilPressure_hwChannel = 8;
    R.c.sens_use_map = 1;
    run(200);
    get_och();
    CHECK(block_zero());
    EQ(R.e.sr->run, 0);
    map = R.e.map10; clt = R.e.clt10; iat = R.e.iat10; tps = R.e.tps10;
    memcpy(ref, och_buf, sizeof(ref));
    t_mix(och_buf, sizeof(och_buf));

    /* the same tune with the sensor fields at their defaults reads the same */
    rig_init();
    run(200);
    get_och();
    EQ(R.e.map10, map);
    EQ(R.e.clt10, clt);
    EQ(R.e.iat10, iat);
    EQ(R.e.tps10, tps);
    CHECK(memcmp(ref, och_buf, sizeof(ref)) == 0);
}

static void t_run(void)
{
    p_s32 own;

    /* a custom MAP 0..200 kPa on the MAP input: 0 - 5 V sensor side */
    rig_init();
    run(100);
    own = R.e.map10;
    R.c.sens_en = 1;
    R.c.map_sensor_type = CE_MT_CUSTOM;
    R.c.map_sensor_hwChannel = 4;
    R.c.map_sensor_lowValue = 0;
    R.c.map_sensor_highValue = 2000;       /* 200.0 kPa */
    R.c.mapLowValueVoltage = 0;
    R.c.mapHighValueVoltage = 5000;
    R.adc[CE_AN_MAP] = cnt(2000L);         /* 2 V = 80 kPa */
    run(300);
    get_och();
    EQ(R.e.sr->run, 1);
    EQ(och_buf[380], 1);
    NEAR(s16at(336), 800, 3);              /* sens_map, 0.1 kPa */
    CHECK((s16at(376) & 1) != 0);          /* the valid mask: map */
    CHECK(R.e.map10 > 1500);               /* the engine's own reading of 2 V: not replaced without sens_use_map */
    t_mix(och_buf + 336, 48);

    /* the library's MAP replaces the engine's */
    R.c.sens_use_map = 1;
    run(300);
    NEAR(R.e.map10, 800, 3);
    NEAR(R.e.map10, s16at(336), 1);

    /* a burn that changes the calibration reconfigures the library within 50 ms */
    R.c.map_sensor_highValue = 1000;       /* 100 kPa: the same 2 V is now 40 kPa */
    run(300);
    get_och();
    NEAR(s16at(336), 400, 3);
    NEAR(R.e.map10, 400, 3);

    /* a second sensor: oil pressure on AUX1, rusEFI's 0.5 - 4.5 V = 0 - 689.476 kPa */
    R.c.oilPressure_hwChannel = CE_AN_AUX1 + 1;
    R.adc[CE_AN_AUX1] = cnt(2500L);
    run(300);
    get_och();
    NEAR(s16at(348), 3447, 15);            /* 344.7 kPa at the middle */
    CHECK((s16at(376) & 0x40) != 0);

    /* fuel level on AUX2: bins 0..5 V map to the values set */
    R.c.fuelLevelSensor = CE_AN_AUX2 + 1;
    {
        int i;
        for (i = 0; i < 8; i++)
            R.c.fuelLevelValues[i] = (ce_t_U08)(i * 100 / 7);
        R.c.fuelLevelAveragingAlpha = 10000;   /* no filtering */
        R.c.fuelLevelLowThresholdVoltage = 0;
    }
    R.adc[CE_AN_AUX2] = cnt(2500L);
    run(400);
    get_och();
    CHECK(s16at(354) > 300 && s16at(354) < 700);
    CHECK((s16at(376) & 0x200) != 0);

    /* a thermistor: CLT with rusEFI's default points and bias, on the CLT input */
    R.c.sens_use_clt = 1;
    R.adc[CE_AN_CLT] = cnt(2917L);         /* 2100 ohm on the 1500 ohm pull-up: 23.9 C */
    R.c.clt_adcChannel = CE_AN_CLT + 1;
    run(300);
    get_och();
    CHECK((s16at(376) & 4) != 0);
    NEAR(s16at(340), 239, 10);
    NEAR(R.e.clt10, s16at(340), 1);

    /* TPS from the library: the 0 - 5 V primary sensor of rusEFI's defaults (0..1000 counts) */
    R.c.sens_use_tps = 1;
    R.c.tps1_1AdcChannel = CE_AN_TPS + 1;
    R.adc[CE_AN_TPS] = cnt(2500L);
    run(400);
    get_och();
    CHECK((s16at(376) & 0x1000) != 0);
    NEAR(s16at(360), 500, 8);
    NEAR(R.e.tps10, s16at(360), 1);

    /* a second thermistor (oil temperature on AUX3) with the same points as CLT */
    R.c.oilTempSensor_tempC_1 = R.c.clt_tempC_1;
    R.c.oilTempSensor_tempC_2 = R.c.clt_tempC_2;
    R.c.oilTempSensor_tempC_3 = R.c.clt_tempC_3;
    R.c.oilTempSensor_resistance_1 = R.c.clt_resistance_1;
    R.c.oilTempSensor_resistance_2 = R.c.clt_resistance_2;
    R.c.oilTempSensor_resistance_3 = R.c.clt_resistance_3;
    R.c.oilTempSensor_bias_resistor = R.c.clt_bias_resistor;
    R.c.oilTempSensor_adcChannel = CE_AN_AUX3 + 1;
    R.adc[CE_AN_AUX3] = cnt(2917L);
    run(300);
    get_och();
    CHECK((s16at(376) & 0x10) != 0);
    NEAR(s16at(344), s16at(340), 2);       /* the same sensor on another input */
    EQ(R.e.sr->S.config_errors, 0);

    /* the dedicated barometer: a custom 0 - 500 kPa on 0 - 5 V on AUX1 (shared with oil) */
    R.c.baroSensor_hwChannel = CE_AN_AUX1 + 1;
    R.adc[CE_AN_AUX1] = cnt(1000L);        /* 1 V = 100 kPa */
    run(300);
    get_och();
    CHECK((s16at(376) & 2) != 0);
    NEAR(s16at(338), 1000, 5);

    /* a wideband on the AFR input: rusEFI's "14Point7" preset, 0 - 5 V = AFR 9.996 - 19.992 */
    R.c.sens_use_lambda = 1;
    R.c.afr_hwChannel = CE_AN_AFR + 1;
    R.adc[CE_AN_AFR] = cnt(2500L);         /* mid scale: AFR 14.99, lambda about 1.02 */
    run(300);
    get_och();
    CHECK((s16at(376) & 0x400) != 0);
    CHECK(s16at(356) > 950 && s16at(356) < 1100);
    EQ(R.e.lam_ok, 1);
    NEAR(R.e.lam_meas, s16at(356), 1);

    /* a channel that is not wired reads nothing: an invalid sensor never replaces the engine's */
    R.c.sens_use_iat = 1;
    own = R.e.iat10;
    run(100);
    EQ(R.e.iat10, own);

    /* switched off again: stops, the channels read zero */
    R.c.sens_en = 0;
    run(10);
    get_och();
    EQ(R.e.sr->run, 0);
    CHECK(block_zero());
}

static void t_vss(void)
{
    int i;
    p_s32 own;

    rig_init();
    R.c.sens_en = 1;
    R.c.sens_vss_en = 1;
    R.c.sens_use_vss = 1;
    R.c.vssToothCount = 1;
    R.c.driveWheelRevPerKm = 500;
    R.c.vssGearRatio = 1000;               /* 1.000 */
    R.c.vssFilterReciprocal = 3;
    run(100);
    own = R.e.speed10;
    EQ(own, 0);
    /* 100 Hz of edges: 100 / (1 pulse per rev) * 3600 / 500 rev per km = 720 km/h of the formula;
       whatever the exact value, it is a valid reading and it replaces the engine's */
    for (i = 0; i < 2000; i++) {
        ce_p2_sens_vss_edge(&R.e, R.ms * 1000u + 1u);
        run(10);
    }
    get_och();
    CHECK((s16at(376) & 0x8000) != 0);
    CHECK(s16at(368) > 0);
    CHECK(R.e.speed10 > 0);
    t_mix(och_buf + 368, 2);
}

static void t_tune(void)
{
    ce_cfg c, d;
    unsigned char *pg;
    static unsigned char page[CE_PAGE2_SIZE];

    /* the fields round trip through the page like every other page-2 field, and a refused value
       (a channel above the ten inputs) is caught by the range check */
    ce_cfg_defaults(&c);
    c.sens_en = 1;
    c.map_sensor_hwChannel = 4;
    c.oilPressure_value2 = 7000;
    c.auxAnalogInputs[3] = 9;
    ce_cfg2_encode(&c, page);
    pg = page;
    memset(&d, 0, sizeof(d));
    ce_cfg2_decode(&d, pg);
    EQ(d.sens_en, 1);
    EQ(d.map_sensor_hwChannel, 4);
    EQ(d.oilPressure_value2, 7000);
    EQ(d.auxAnalogInputs[3], 9);
    c.map_sensor_hwChannel = 11;
    CHECK(ce_cfg_check(&c) != 0);
}

/* a page 2 stored before the area existed has zeros in it: it must still be accepted */
static void t_zeroed(void)
{
    ce_cfg c, d;
    static unsigned char page[CE_PAGE2_SIZE];

    ce_cfg_defaults(&c);
    ce_cfg2_encode(&c, page);
    memset(page + CE_P2_SENS_OFF, 0, 431);          /* 4352 .. 4782 */
    ce_cfg_defaults(&d);
    ce_cfg2_decode(&d, page);
    EQ(d.sens_en, 0);
    EQ(d.vssFilterReciprocal, 0);
    EQ(d.tpsMax, 0);
    CHECK(ce_cfg_check(&d) == 0);
    /* and 0 is the library's default for the filter, whatever else is set */
    d.sens_en = 1;
    ce_scfg_defaults(&RT.cfg);
    ce_p2_sens_scfg(&d, &RT.cfg);
    CHECK(RT.cfg.vss_filter_recip >= 3);
    /* tpsMax is in volts in the tune (rusEFI's tps_limit_t): 4.65 V is 930 counts */
    d.tpsMax = 930;
    CHECK(ce_cfg_check(&d) == 0);
    d.tpsMax = 1001;
    CHECK(ce_cfg_check(&d) != 0);
}

void test_sensw(void)
{
    t_zeroed();
    t_defaults();
    t_off();
    t_run();
    t_vss();
    t_tune();
}
