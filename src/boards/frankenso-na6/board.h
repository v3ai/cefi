/* board.h - Frankenso (rusEFI firmware/config/boards/frankenso_na6, a Discovery STM32F407
 * with the Frankenso carrier board, set up for the Mazda Miata NA6 plug-and-play harness),
 * STM32F4 build. Pin map from rusEFI at 4185dc5: engines/custom_engine.cpp
 * setFrankensoConfiguration() (HW_FRANKENSO branch: pins, analog inputs, battery divider),
 * boards/f407-discovery/board_configuration.cpp (trigger input PC6, CAN, comms LED PD15),
 * boards/frankenso_na6/connectors/main.yaml (the outputs of the connector),
 * engines/ford_festiva.cpp (secondary trigger input PA5), board.mk. Not yet run on a
 * Frankenso. Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "frankenso-na6"
/* rusEFI measures the crystal at boot; so does cefi (used only if that fails) */
#define BOARD_HSE_HZ 8000000u

/* outputs as the tune numbers them (all active high); connector pin names from main.yaml:
    1 PB9  injector 1 (3W)    5 PE14 coil 1 (1G)     9 PE4  fuel pump (3T)
    2 PE2  injector 2 (3V)    6 PC7  coil 2 (1H)    10 PD7  main relay (2N)
    3 PB8  injector 3 (3Y)    7 PC9  coil 3 (1F)    11 PC13 idle valve (2M)
    4 PB7  injector 4 (3Z)    8 PE10 coil 4 (1I)    12 PE5  fan (2O)
   13 PE6 (2P)  14 PE3 (3S)  15 PD3 (3U)  16 PD5 (3X)  17 PE8 (1L)  18 PE12 (1M)
   19 PD8 (1O)  20 PD9 (1P): spare outputs of the connector */
#define BOARD_OUTS { \
    { GPIOB, 9 }, { GPIOE, 2 }, { GPIOB, 8 }, { GPIOB, 7 }, \
    { GPIOE, 14 }, { GPIOC, 7 }, { GPIOC, 9 }, { GPIOE, 10 }, \
    { GPIOE, 4 }, { GPIOD, 7 }, { GPIOC, 13 }, { GPIOE, 5 }, \
    { GPIOE, 6 }, { GPIOE, 3 }, { GPIOD, 3 }, { GPIOD, 5 }, \
    { GPIOE, 8 }, { GPIOE, 12 }, { GPIOD, 8 }, { GPIOD, 9 } }

/* Factory tune on this board: the NA6 harness (rusEFI engine type 41 FRANKENSO_MIATA_NA6_MAP
   pairs injectors 1&3 and 2&4 on two outputs, wasted spark on coils 1 and 3); cefi keeps
   one output per injector and per coil, wasted spark through the firing order. Analog
   front end of rusEFI's Frankenso: reference 3.0 V (adcVcc), input divider 2.0
   (analogInputDividerCoefficient), battery (10k + 33k) / 10k * 2 = 8.6, CLT and IAT
   pull-ups 2700 ohm. */
#define BOARD_TUNE_BOARD(c) do { \
        int k_; \
        for (k_ = 0; k_ < 12; k_++) { \
            (c)->inj_pin[k_] = 0; \
            (c)->ign_pin[k_] = 0; \
        } \
        (c)->inj_pin[0] = 1; (c)->inj_pin[1] = 2; (c)->inj_pin[2] = 3; (c)->inj_pin[3] = 4; \
        (c)->ign_pin[0] = 5; (c)->ign_pin[1] = 6; (c)->ign_pin[2] = 7; (c)->ign_pin[3] = 8; \
        (c)->pin_iacv = 11; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_fp = 9; (c)->pin_mainrly = 10; (c)->pin_ac = 0; (c)->pin_fan = 12; \
        (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
        (c)->vref = 3000; (c)->an_div = 2000; (c)->vbat_div = 8600; \
        { \
            static const p_s16 ntc_t_[16] = { 1500, 1300, 1150, 1000, 900, 800, 700, 600, \
                                              500, 400, 300, 200, 100, 0, -200, -400 }; \
            static const p_s16 ntc_mv_[16] = { 93, 142, 201, 289, 373, 486, 638, 840, 1108, \
                                               1455, 1886, 2392, 2942, 3486, 4348, 4792 }; \
            int j_; \
            for (j_ = 0; j_ < 16; j_++) { \
                (c)->clt_mv[j_] = ntc_mv_[j_]; \
                (c)->clt_t[j_] = ntc_t_[j_]; \
                (c)->iat_mv[j_] = ntc_mv_[j_]; \
                (c)->iat_t[j_] = ntc_t_[j_]; \
            } \
            (c)->clt_bias_resistor = 2700; (c)->iat_bias_resistor = 2700; \
        } \
        /* rusEFI engine type 41: MT_GM_3_BAR MAP, tpsMin 100 / tpsMax 650 (counts of 5 mV: 0.5 V and 3.25 V) */ \
        (c)->map_v0 = 631; (c)->map_p0 = 400; (c)->map_v1 = 4914; (c)->map_p1 = 3040; \
        (c)->tps_v0 = 500; (c)->tps_v1 = 3250; \
    } while (0)

/* The factory tune: the board's settings, then the car (rusEFI: the board callback, then the
   engine type's function). BOARD_TUNE_BOARD alone is the board without a car: what
   ce_etype_apply (a rusEFI engine type picked in TunerStudio) runs, as rusEFI's
   setBoardDefaultConfiguration sets no car. The year preset keeps the board's calibration,
   pins (not the knock enable: the board tune sets it again). */
#define BOARD_TUNE_DEFAULTS(c) do { \
        BOARD_TUNE_BOARD(c); \
        (void)ce_cfg_preset((c), CE_PRESET_NA6); \
        (c)->knock_on = 1;            /* the board enables software knock; a preset resets it */ \
    } while (0)

/* inputs */
#define PIN_CRANK   { GPIOC, 6 }    /* rusEFI triggerInputPins[0] (f407-discovery), EXTI6 */
#define PIN_CAM     { GPIOA, 5 }    /* second trigger input (ford_festiva.cpp: PA5), EXTI5 */

/* CAN2 (rusEFI setCanFrankensoDefaults: tx PB6, rx PB12) */
#define BOARD_CAN   2
#define PIN_CAN_RX  { GPIOB, 12 }
#define PIN_CAN_TX  { GPIOB, 6 }

/* the Discovery's blue LED, as rusEFI's comms LED (active high) */
#define PIN_LED_COMM { GPIOD, 15 }

/* ADC1 channels in the core's CE_AN_* order, rusEFI's Frankenso inputs: VBAT PC4 (14),
   VIGN the same, TPS PA2 (2), MAP PA0 (0), CLT PC2 (12), IAT PC1 (11), AFR PC3 (13);
   AUX1..3: PA1 (1), PA4 (4), PA3 (3) */
#define BOARD_ADC_CH { 14, 14, 2, 0, 12, 11, 13, 1, 4, 3 }

#endif
