/* hellen.h - what the Hellen-platform boards have in common (rusEFI firmware/config/boards/
 * hellen/, hellen_common.cpp setHellenAnalogDividers() and hellen_logic.h
 * setDefaultHellenAtPullUps()). Included from the Hellen boards' board.h.
 *
 * Analog front end: 4.7k/4.7k input divider (rusEFI analogInputDividerCoefficient 2.0),
 * battery through 33k/6.8k (rusEFI vbattDividerCoeff (33 + 6.8) / 6.8), 3.3 V reference
 * (adcVcc 3.3), CLT and IAT thermistors pulled up to 5 V through the board's bias
 * resistor (4700 ohm by default, rusEFI HELLEN_DEFAULT_AT_PULLUP; 2700 on some boards).
 *
 * The thermistor tables below are the voltage at the connector pin for rusEFI's common NTC
 * curve (setCommonNTCSensorParameters(): -20 C 18000 ohm, 23.8889 C 2100 ohm, 120 C
 * 100 ohm, a Steinhart-Hart fit), 16 points from 150 C down to -40 C, at 5 V through the
 * bias resistor (the model rusEFI's thermistor code uses). Deviation from rusEFI: the
 * base CLT curve of rusEFI's defaults (0 C 9500 ohm, 23.8889 C 2100 ohm, 48.8889 C
 * 1000 ohm) extrapolates to nonsense outside 0..50 C; cefi uses the common curve for
 * both sensors, which is what rusEFI's uaEFI board sets for both. */
#ifndef HELLEN_H
#define HELLEN_H

#define HELLEN_NTC_T { 1500, 1300, 1150, 1000, 900, 800, 700, 600, 500, 400, 300, 200, \
                       100, 0, -200, -400 }
#define HELLEN_NTC_MV_2700 { 93, 142, 201, 289, 373, 486, 638, 840, 1108, 1455, 1886, \
                             2392, 2942, 3486, 4348, 4792 }
#define HELLEN_NTC_MV_4700 { 54, 83, 117, 170, 221, 291, 387, 520, 703, 954, 1290, \
                             1725, 2255, 2847, 3965, 4649 }

/* statements: the Hellen analog front end for pull-up `bias` (2700 or 4700), the two spare temperature inputs
   included (rusEFI setHellenAtPullUps) */
#define HELLEN_TUNE(c, bias) do { \
        HELLEN_FRONT(c, bias); \
        (c)->auxTempSensor1_bias_resistor = (bias); \
        (c)->auxTempSensor2_bias_resistor = (bias); \
    } while (0)

/* the same without the spare inputs (the microRusEFI sets CLT and IAT only) */
#define HELLEN_FRONT(c, bias) do { \
        static const p_s16 ntc_t_[16] = HELLEN_NTC_T; \
        static const p_s16 ntc_mv_[16] = HELLEN_NTC_MV_##bias; \
        int j_; \
        (c)->vref = 3300; \
        (c)->an_div = 2000; \
        (c)->vbat_div = 5853; \
        (c)->adcVcc = 3.3f;    /* rusEFI setHellenAnalogDividers (and the microRusEFI's board configuration) */ \
        for (j_ = 0; j_ < 16; j_++) { \
            (c)->clt_mv[j_] = ntc_mv_[j_]; \
            (c)->clt_t[j_] = ntc_t_[j_]; \
            (c)->iat_mv[j_] = ntc_mv_[j_]; \
            (c)->iat_t[j_] = ntc_t_[j_]; \
        } \
        (c)->clt_bias_resistor = (bias);   /* the sensor layer's pull-ups (rusEFI clt/iat.config.bias_resistor) */ \
        (c)->iat_bias_resistor = (bias); \
    } while (0)

#endif
