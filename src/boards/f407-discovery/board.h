/* board.h - rusEFI f407-discovery: the STM32F4DISCOVERY (STM32F407VGT6, 8 MHz crystal)
 * wired as a Frankenso, rusEFI's first target. Pin map from rusEFI
 * firmware/config/boards/f407-discovery/{board_configuration.cpp,board.mk,knock_config.h}
 * and, for what the board configuration inherits (engine type DEFAULT_FRANKENSO),
 * config/engines/custom_engine.cpp setFrankensoConfiguration() and
 * controllers/algo/engine_configuration.cpp commonFrankensoAnalogInputs(), at 4185dc5. Where rusEFI names no pin (the auxiliary
 * ADC inputs, VIGN) cefi's choice is said so. Not yet run on a board.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "f407-discovery"
#define BOARD_HSE_HZ 8000000u

/* outputs as the tune numbers them (all active high; Frankenso low side outputs):
    1 injector 1 PB9   2 injector 2 PE2   3 injector 3 PB8   4 injector 4 PB7
    5 ignition 1 PE14  6 ignition 2 PC7   7 ignition 3 PC9   8 ignition 4 PE10
    9 idle valve PC13  10 fuel pump PE4   11 main relay PD7   12 fan PE5
   (rusEFI Frankenso: low out #9 PB9, #8 PE2, #11 PB8, #12 PB7, #4 PC13 idle, #6 PE4 pump,
    #3 PD7 main relay, fan PE5; ignition PE14, PC7, PC9, PE10.) */
#define BOARD_OUTS { \
    { GPIOB, 9 }, { GPIOE, 2 }, { GPIOB, 8 }, { GPIOB, 7 }, \
    { GPIOE, 14 }, { GPIOC, 7 }, { GPIOC, 9 }, { GPIOE, 10 }, \
    { GPIOC, 13 }, { GPIOE, 4 }, { GPIOD, 7 }, { GPIOE, 5 } }

/* Factory tune: cylinder n on injector output n and ignition output 4 + n (rusEFI's
   injectionPins / ignitionPins order); idle valve, fuel pump, main relay and fan as
   rusEFI sets them; nothing else. Battery divider (10 + 33) / 10 * 2 = 8.6 (rusEFI). */
#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 4; k_++) { \
            (c)->inj_pin[k_] = (p_u8)(1 + k_); \
            (c)->ign_pin[k_] = (p_u8)(5 + k_); \
        } \
        (c)->pin_iacv = 9; (c)->pin_fp = 10; (c)->pin_mainrly = 11; (c)->pin_fan = 12; \
        (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; (c)->pin_ac = 0; \
        (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
        (c)->vbat_div = 8600; \
    } while (0)

/* inputs: rusEFI's trigger input is PC6 (triggerInputPins[0]); there is no cam input */
#define PIN_CRANK   { GPIOC, 6 }    /* EXTI6, or TIM3_CH1 input capture: */
/* BOARD_TRIG_ICU 1 would timestamp the edges by TIM3 CH1 (icu.c); left at 0 until the
   capture code has been checked on hardware (this board is the intended test target) */
#define PIN_CAM     PIN_NONE
#define PIN_KNOCK   { GPIOA, 3 }    /* knock_config.h: ADC3_IN3 */
#define BOARD_KNOCK_CH 3u

/* CAN2: rusEFI's Frankenso defaults canRxPin PB12, canTxPin PB6 */
#define BOARD_CAN   2
#define PIN_CAN_RX  { GPIOB, 12 }
#define PIN_CAN_TX  { GPIOB, 6 }

/* the blue LED is rusEFI's comms LED (communityCommsLedPin); no running or warning LED */
#define PIN_LED_RUN  PIN_NONE
#define PIN_LED_COMM { GPIOD, 15 }
#define PIN_LED_WARN PIN_NONE
#define PIN_LED_ERR  PIN_NONE

/* ADC1 channels in the core's CE_AN_* order: rusEFI's DEFAULT_FRANKENSO configuration
   (setFrankensoConfiguration, which board.mk's VAR_DEF_ENGINE_TYPE selects):
   VBAT PC4 (IN14, commonFrankensoAnalogInputs); VIGN: no rusEFI input, shares the battery
   sense; TPS PA2 (IN2); MAP PA0 (IN0); CLT PC2 (IN12); IAT PC1 (IN11); AFR PC3 (IN13).
   AUX1..3 (cefi's choice, free Frankenso analog inputs): PA1, PA4, PC5.
   Caveats: (1) the board's own f407_discovery_DefaultConfiguration sets MAP IN4, CLT IN6,
   IAT IN7, AFR IN14, but rusEFI's applyEngineType runs after it, so under
   DEFAULT_FRANKENSO those are overwritten and we follow the Frankenso values (rusEFI
   itself keeps MAP on IN4 only under HARDWARE_CI). (2) board.mk passes
   $(DEFAULT_ENGINE_TYPE) to DDEFS, not $(VAR_DEF_ENGINE_TYPE), so a plain rusEFI build of
   this board may in fact come up as MINIMAL_PINS (no injector or ignition pins); this
   header follows the intent, DEFAULT_FRANKENSO. rusEFI sets the CLT and IAT bias
   resistors to 2700 ohm; cefi has no such tune fields, its sensor tables assume their own
   pull-up. */
#define BOARD_ADC_CH { 14, 14, 2, 0, 12, 11, 13, 1, 4, 15 }

#endif
