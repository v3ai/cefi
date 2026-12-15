/* board.h - rusEFI Hellen81 (STM32H743, the "original MCU module" before the mega-module
 * generation). Translated from rusEFI firmware/config/boards/hellen/hellen81/
 * (board_configuration.cpp, board.mk, meta-info.disabled_env, connectors/main.yaml) and the
 * Hellen headers config/boards/hellen_meta.h, hellen_original_mcu_meta.h, hellen_logic.h,
 * hellen/hellen_common.cpp, hellen/hellen-common.mk, at 4185dc5, (C) rusEFI contributors,
 * GPL v3.
 * rusEFI's meta-info.disabled_env names PROJECT_CPU=ARCH_STM32H7 and is disabled in its CI,
 * exactly as Atlas is; board.mk sets no linker override, so this is the plain H743 build.
 * Where cefi picks something rusEFI does not, it says so. Included through board_cfg.h.
 * Deviations: rusEFI's default engine (4 cylinders, 1-3-4-2, individual coils, sequential)
 * is the cefi factory tune already, so the tune defaults below only place the outputs. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "hellen81"
/* no crystal is named by hellen81's files: the platform measures it against the HSI as
   rusEFI does; this is only the fallback (the 8 MHz of the common H743 boards, cefi's choice) */
#define BOARD_HSE_HZ 8000000u

/* outputs as the tune numbers them (all active high; connector pin in brackets, main.yaml):
    1..8   INJ1..INJ8: G7 (27), G8 (6), D11 (7), D10 (47), D9, F12 (25), F13, F14
    9..16  IGN1..IGN8: I8 (5), E5 (1), E4 (2), E3 (4), E2 (24), B8 (23), B9 (22), E6 (21)
   17..20  rusEFI's defaults: fuel pump G2 (OUT_IO9), fan D12 (OUT_PWM8), main relay I2
           (OUT_LOW3), tach D14 (OUT_PWM6, pin 8)
   21..30  the connector's other outputs, free for the tune's aux slots: A/C relay H15,
           check-engine lamp G4, fuel consumption D15, canister purge G3, O2 heater A9,
           O2 LSF heater H14, canister heater I1, starter relay I0, reserved push-pull D13,
           reserved high side H13 */
#define BOARD_OUTS { \
    { GPIOG, 7 }, { GPIOG, 8 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOD, 9 }, { GPIOF, 12 }, { GPIOF, 13 }, { GPIOF, 14 }, \
    { GPIOI, 8 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 }, \
    { GPIOE, 2 }, { GPIOB, 8 }, { GPIOB, 9 }, { GPIOE, 6 }, \
    { GPIOG, 2 }, { GPIOD, 12 }, { GPIOI, 2 }, { GPIOD, 14 }, \
    { GPIOH, 15 }, { GPIOG, 4 }, { GPIOD, 15 }, { GPIOG, 3 }, { GPIOA, 9 }, \
    { GPIOH, 14 }, { GPIOI, 1 }, { GPIOI, 0 }, { GPIOD, 13 }, { GPIOH, 13 } }

/* Factory tune, hellen81_boardDefaultConfiguration + hellen81_boardConfigOverrides:
   injectors 1..4 and coils 1..4 on their own outputs (injectionPins[0..3], ignitionPins[0..3]: an
   engine with more cylinders names the others in the tune), fuel pump, fan, main relay, tach.
   setHellenAnalogDividers: the sensor inputs divide by 2.0 (4.7k/4.7k) and the battery by
   (33k + 6.8k) / 6.8k = 5.853. setDefaultHellenAtPullUps: CLT and IAT bias resistor
   HELLEN_DEFAULT_AT_PULLUP = 4700 ohm: the 16-point table is the one of the uaEFI board
   (rusEFI's common NTC, 18000 / 2100 / 100 ohm at -20 / 23.8889 / 120 C, behind 4.7k to
   5 V; see ../uaefi-h7/board.h for how it was computed and tests/test_board_uaefi_h7.c): HELLEN_TUNE of
   ../../plat/stm32f4/hellen.h, as the F4 and F7 Hellen boards, with the 3.3 V reference and the sensor layer's
   bias resistors; the pull-up is forced after every load (BOARD_NTC_PULLUP). */
#include "../../plat/stm32f4/hellen.h"
#define BOARD_NTC_PULLUP 4700   /* setDefaultHellenAtPullUps(): CLT/IAT pull-up the rusEFI board forces after every load */
#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 12; k_++) { \
            (c)->inj_pin[k_] = (p_u8)(k_ < 4 ? 1 + k_ : 0); \
            (c)->ign_pin[k_] = (p_u8)(k_ < 4 ? 9 + k_ : 0); \
        } \
        (c)->pin_fp = 17; (c)->pin_fan = 18; (c)->pin_mainrly = 19; (c)->pin_tach = 20; \
        (c)->pin_iacv = 0; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_ac = 0; (c)->pin_cel = 0; (c)->pin_ls7 = 0; \
        HELLEN_TUNE(c, 4700);         /* setHellenVbatt, setDefaultHellenAtPullUps: the dividers, 3.3 V, the 4.7k pull-ups */ \
    } while (0)

/* inputs (setupDefaultSensorInputs): trigger B1 (H144_IN_CRANK, also ADC EFI_ADC_9), cam A6
   (H144_IN_CAM, hall only); VSS F11 (H144_IN_VSS, DIN5). cefi's choices from the connector:
   A/C switch C4, clutch switch A7 (rusEFI names no default for them) */
#define PIN_CRANK   { GPIOB, 1 }    /* EXTI1 */
#define PIN_CAM     { GPIOA, 6 }    /* EXTI6 */
#define PIN_VSS     { GPIOF, 11 }   /* EXTI11 */
#define PIN_SW_AC   { GPIOC, 4 }    /* EXTI4 (cefi's choice) */
#define PIN_SW_CLU  { GPIOA, 7 }    /* EXTI7 (cefi's choice) */

/* SD card on SPI2 (setHellenSdCardSpi2, "Hellen81a uses SPI2 for SD-card"; H_SPI2_*): SCK
   PB13, MISO PB14, MOSI PB15, CS PB12; CAN1 on PD0 (RX) / PD1 (TX) (H176_CAN_RX/TX) */
#define BOARD_SD_SPI 2
#define PIN_SD_SCK  { GPIOB, 13 }
#define PIN_SD_MISO { GPIOB, 14 }
#define PIN_SD_MOSI { GPIOB, 15 }
#define PIN_SD_CS   { GPIOB, 12 }
#define BOARD_CAN   1
#define PIN_CAN_RX  { GPIOD, 0 }
#define PIN_CAN_TX  { GPIOD, 1 }

/* LEDs: comms H10 (getCommsLedPin), warning H11 (getWarningLedPin), no running LED
   (getRunningLedPin is Unassigned), critical error red H8 (LED_CRITICAL_ERROR_BRAIN_PIN =
   H176_ORIGINAL_MCU_LED1_RED); hellen-common.mk LED_PIN_MODE=OM_INVERTED */
#define PIN_LED_COMM { GPIOH, 10 }
#define PIN_LED_WARN { GPIOH, 11 }
#define PIN_LED_ERR  { GPIOH, 8 }
#define BOARD_LEDS_INVERTED 1

/* Wiring that cefi has no driver for yet, as data. The idle stepper on H-bridge pins
   (useStepperIdle, useHbridgesToDriveIdleStepper; stepperDcIo[0].directionPin1/2,
   stepperDcIo[1].directionPin1/2): COIL_A1 C6 (OUT_PWM2), COIL_A2 C7 (OUT_PWM3), COIL_B1 C8
   (OUT_PWM4), COIL_B2 C9 (OUT_PWM5). rusEFI's setHellenVbatt also sets up the 5 V
   diagnostic pin only where DIAG_5VP_PIN is defined: it is not for this board, so none. */
#define PIN_STEP_A1 { GPIOC, 6 }
#define PIN_STEP_A2 { GPIOC, 7 }
#define PIN_STEP_B1 { GPIOC, 8 }
#define PIN_STEP_B2 { GPIOC, 9 }
#define BOARD_WIRING_PINS { PIN_STEP_A1, PIN_STEP_A2, PIN_STEP_B1, PIN_STEP_B2 }

/* ADC1 channels in the core's CE_AN_* order (ADC1_INPn numbers of the pins):
   rusEFI's comments call the CLT and IAT pins ADC3_0 and ADC3_1, the analog-only pads PC2_C and PC3_C;
   cefi reads PC2 and PC3 through ADC1, see docs/STM32H7.md, "Verification".
   VBAT and VIGN: PA5 (H144_IN_VBATT = EFI_ADC_5, INP19); TPS: PA4 (EFI_ADC_4, INP18);
   MAP: PC0 (EFI_ADC_10, INP10); CLT: PC2 (H144_IN_CLT = EFI_ADC_12, INP12); IAT: PC3
   (H144_IN_IAT = EFI_ADC_13, INP13); AFR: PA0 (EFI_ADC_0, INP16); cefi's choices for
   AUX1..3: MAP2 PC1 (EFI_ADC_11, INP11), MAP3 PA2 (EFI_ADC_2, INP14), PPS PA3 (EFI_ADC_3,
   INP15) */
#define BOARD_ADC_CH { 19, 19, 18, 10, 12, 13, 16, 11, 14, 15 }

#endif
