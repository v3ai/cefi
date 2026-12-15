/* board.h - rusEFI uaEFI, the STM32H723 build. Translated from the rusEFI files named
 * below at 4185dc5, (C) rusEFI contributors, GPL v3. (firmware/config/boards/hellen/uaefi: board.mk
 * ARCH_STM32H7 branch, board_configuration.cpp, knock_config.h; the pin names are the Hellen
 * MM100 module's: config/boards/hellen_mm100_meta.h, hellen_meta.h, hellen_logic.h,
 * hellen/hellen_common.cpp, hellen/hellen_leds_100.cpp, and the connectors in
 * hellen/uaefi/connectors (the .yaml files); the default pin assignments are uaefi/board_configuration.cpp
 * and ../uaefi121/mega-uaefi.cpp). rusEFI has no meta-info for this build (uaefi is
 * built for the F4 and, as uaefi_pro, the F7); board.mk's H7 branch is the part:
 *  - H723 (linker script STM32H723xG_ITCM64k_AXI_NC.ld), crystal 20 MHz fixed
 *    (STM32_HSECLK=20000000, ENABLE_AUTO_DETECT_HSE=FALSE), 1 MB flash;
 *  - no software knock ("H723 has ADC3 of other type and there is no ChibiOS driver"): the
 *    knock input of the uaEFI is PA2, ADC2 (knock_config.h, ADC12_INP14); cefi's knock
 *    is on ADC3 only, so there is none here (listed in the wiring below);
 *  - MAX31855 EGT chip, LIS2DH12 accelerometer on the SD card's SPI, 1 H-bridge board
 *    (BOARD_HBRIDGE_GPIO_COUNT=1), 5 V diagnostic pin, FDCAN1 for the boot loader.
 * Where cefi picks something rusEFI does not, it says so. Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "uaefi-h7"
/* the crystal is a given (no measurement): rusEFI STM32_HSECLK */
#define BOARD_HSE_HZ 20000000u
#define BOARD_HSE_FIXED 1

/* outputs as the tune numbers them (all active high; the MM100 pin names in brackets are
   the connector B pins of uaefi/connectors/B.yaml; rusEFI's own order, in its OUTPUTS list,
   is B1..B18 and is only the TunerStudio menu order):
    1..8   INJ1..INJ8 (B6 B5 B4 B3 B2 B1 B7 B18): low sides, injectors 7 and 8 are plain
           low-side outputs 1 and 2
    9..10  OUT_PWM1 (B17, low side 3), OUT_PWM2 (B16, low side 4; rusEFI's fuel pump)
   11..16  IGN1..IGN6 (B15 B14 B12 B11 B13 B10): coil drivers
   17..18  IGN7 (B9, weak low side; rusEFI's main relay), IGN8 (B8, weak low side; fan relay) */
#define BOARD_OUTS { \
    { GPIOD, 3 }, { GPIOA, 9 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOD, 2 }, { GPIOA, 8 }, { GPIOD, 15 }, { GPIOD, 12 }, \
    { GPIOD, 13 }, { GPIOC, 6 }, \
    { GPIOC, 13 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 }, \
    { GPIOE, 2 }, { GPIOB, 8 }, \
    { GPIOB, 9 }, { GPIOE, 6 } }

/* Factory tune, rusEFI's uaEFI defaults (setUaefiBoardDefaultConfiguration,
   uaefi_boardDefaultConfiguration): injectors 1..6 on INJ1..INJ6, coils 1..6 on IGN1..IGN6,
   main relay on IGN7, fan on IGN8, fuel pump on OUT_PWM2. The aux slots (idle, VVT, boost,
   alternator, A/C, CEL, tach, spare) have no default in rusEFI: none here. The sensor
   inputs divide by 2.0 (4.7k/4.7k, setHellenAnalogDividers) and the battery by
   (33k + 6.8k) / 6.8k = 5.853.
   Sensors: setCommonNTCSensor(clt / iat, HELLEN_DEFAULT_AT_PULLUP = 4700) is rusEFI's
   -20 C 18000 ohm, 23.8889 C 2100 ohm, 120 C 100 ohm Steinhart-Hart sensor behind a 4.7k
   pull-up to 5 V; cefi's curve is a 16-point table (voltage at the pin in mV, at the
   temperatures of cefi's default table, 150 .. -40 C), computed with rusEFI's
   ThermistorFunc::configure / convert float math (the three calibration points come out
   at -19.99998, 23.88889 and 120.00003 C) and V = 5000 * R / (R + 4700) (ResistanceFunc).
   setTPS1Calibration(100, 650) is 0.5 .. 3.25 V (rusEFI's tpsMin / tpsMax are tps_limit_t, units of 5 mV
   (PACK_MULT_RAW_VOLTAGE 0.005), so 100 / 650 are exactly 500 / 3250 mV: an exact translation).
   The table is HELLEN_NTC_MV_4700 of ../../plat/stm32f4/hellen.h (the F4 and F7 Hellen boards' HELLEN_TUNE, which
   also sets the 3.3 V reference, rusEFI's adcVcc, and the sensor layer's bias resistors, rusEFI's
   clt/iat/auxTempSensor bias_resistor); the pull-up is forced after every load (BOARD_NTC_PULLUP). */
#include "../../plat/stm32f4/hellen.h"
#define BOARD_NTC_PULLUP 4700   /* setDefaultHellenAtPullUps(): CLT/IAT pull-up the rusEFI board forces after every load */
#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        (c)->tps_v0 = 500; (c)->tps_v1 = 3250; \
        for (k_ = 0; k_ < 12; k_++) { \
            (c)->inj_pin[k_] = (p_u8)(k_ < 6 ? 1 + k_ : 0); \
            (c)->ign_pin[k_] = (p_u8)(k_ < 6 ? 11 + k_ : 0); \
        } \
        (c)->pin_fp = 10; (c)->pin_fan = 18; (c)->pin_mainrly = 17; \
        (c)->pin_iacv = 0; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_ac = 0; (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
        HELLEN_TUNE(c, 4700);         /* setHellenVbatt, setDefaultHellenAtPullUps: the dividers, 3.3 V, the 4.7k pull-ups */ \
        (c)->fps_comp = 1;            /* injectorCompensationMode = ICM_FixedRailPressure, */ \
        (c)->fps_ref = 3000; (c)->fps_rail = 3000;   /* fuelReferencePressure 300 kPa (rusEFI default) */ \
    } while (0)

/* inputs (setupDefaultSensorInputs): the trigger on VR2 (the MAX9924 conditioner on the
   UART8_TX pad PE1, "the safer default"), cam on HALL1 (MM100_IN_D1, PE12), vehicle speed
   on HALL3 (MM100_IN_D3, PE14). cefi's choices, where rusEFI sets none: flex fuel on
   MM100_IN_VSS (PE11, the mega-uaefi's flex pin MEGA_UAEFI_IN_FLEX), clutch switch on
   MM100_IN_D4 (PE15). HALL2 (PE13) is the second cam input, rusEFI's camInputs[1].
   NOTE: the VR2 trigger needs the VR threshold output: rusEFI sets the MAX9924's threshold
   with a PWM / DAC pin, vrThreshold[0].pin = MM100_OUT_PWM6 (PD14, PIN_VR_THRESH below).
   That output is PENDING (no VR-threshold library yet): until it exists PD14 is only a
   reset-state (floating) pin, so the default VR2 trigger runs with an undefined threshold
   on a real board. Use a Hall input (cam on HALL1 as the trigger) or drive PD14 externally
   until then. */
#define PIN_CRANK   { GPIOE, 1 }    /* VR2, EXTI1 */
#define PIN_CAM     { GPIOE, 12 }   /* HALL1, EXTI12 */
#define PIN_CAM2    { GPIOE, 13 }   /* HALL2 (MM100_IN_D2), EXTI13 */
#define PIN_VSS     { GPIOE, 14 }   /* HALL3, EXTI14 */
#define PIN_FLEX    { GPIOE, 11 }   /* EXTI11 (cefi's choice) */
#define PIN_SW_CLU  { GPIOE, 15 }   /* HALL4, EXTI15 (cefi's choice) */

/* SD card on SPI1 (hellenMegaSdWithAccelerometer -> setHellenSdCardSpi1Hardware): SCK PB3,
   MISO PB4, MOSI PB5, CS PB6 (H_SPI1_*, AF5); CAN1 on PD0 (RX) / PD1 (TX), AF9 */
#define BOARD_SD_SPI 1
#define PIN_SD_SCK  { GPIOB, 3 }
#define PIN_SD_MISO { GPIOB, 4 }
#define PIN_SD_MOSI { GPIOB, 5 }
#define PIN_SD_CS   { GPIOB, 6 }
#define BOARD_CAN   1
#define PIN_CAN_RX  { GPIOD, 0 }
#define PIN_CAN_TX  { GPIOD, 1 }

/* LEDs (hellen_leds_100.cpp, LED_CRITICAL_ERROR_BRAIN_PIN): running = green PD7, comms =
   blue PE7, warning = yellow PE8, error = red PD4; LED_PIN_MODE=OM_INVERTED: they light
   when the pin is low */
#define PIN_LED_RUN  { GPIOD, 7 }
#define PIN_LED_COMM { GPIOE, 7 }
#define PIN_LED_WARN { GPIOE, 8 }
#define PIN_LED_ERR  { GPIOD, 4 }
#define BOARD_LEDS_INVERTED 1

/* The MM100 power enable (GP8 = PWR_EN, PE10): rusEFI's setHellenMegaEnPin() turns it on
   at start-up; it powers the SD card and the wideband. The accelerometer (LIS2DH12) shares
   SPI1 with the SD card: its chip select PB7 is held high from reset
   (hellenMegaAccelerometerPreInitCS2Pin) so it stays off the bus. */
#define PIN_PWR_EN  { GPIOE, 10 }
#define PIN_ACC_CS  { GPIOB, 7 }
#define BOARD_SAFE_HIGH { PIN_ACC_CS }

/* Wiring that cefi has no driver for yet, as data; BOARD_WIRING_PINS lists the pins that
   are not shared, for the host pin-conflict test. */
/* two TLE9201 H-bridges, setUaefiBoardDefaultETBPins: setupTLE9201IncludingStepper(PWM, DIR,
   DISABLE): ETB 1 (OUT_PWM3 PC7, OUT_PWM4 PC8, SPI2_MISO PB14), ETB 2 (OUT_PWM5 PC9,
   SPI2_MOSI PB15, USB1ID PA10); rusEFI's etbFunctions[0] = DC_Throttle1 */
#define PIN_ETB1_PWM { GPIOC, 7 }
#define PIN_ETB1_DIR { GPIOC, 8 }
#define PIN_ETB1_DIS { GPIOB, 14 }
#define PIN_ETB2_PWM { GPIOC, 9 }
#define PIN_ETB2_DIR { GPIOB, 15 }
#define PIN_ETB2_DIS { GPIOA, 10 }
/* MAX31855 EGT chip on SPI3, one way (no MOSI): SCK PC10, MISO PC11 (AF6), CS PA15 */
#define PIN_SPI3_SCK  { GPIOC, 10 }
#define PIN_SPI3_MISO { GPIOC, 11 }
#define PIN_EGT_CS    { GPIOA, 15 }
/* the second CAN bus (setHellenCan2): FDCAN2 RX PB12, TX PB13 (AF9). The third one
   (MM100_CAN3, FDCAN3 on PD12/PD13) shares its pins with INJ8 and OUT_PWM1: the tune
   chooses; not in BOARD_WIRING_PINS */
#define PIN_CAN2_RX { GPIOB, 12 }
#define PIN_CAN2_TX { GPIOB, 13 }
#define PIN_CAN3_RX { GPIOD, 12 }
#define PIN_CAN3_TX { GPIOD, 13 }
/* the VR threshold DAC output (vrThreshold[0].pin = MM100_OUT_PWM6, PD14), the LPS25 barometer I2C (setHellenMMbaro: SCL PB10,
   SDA PB11, I2C2 AF4), the serial port TunerStudio can use (setHellenUart2: RX PD5, TX PD6,
   USART2), the 5 V peripheral diagnostic input (DIAG_5VP_PIN = SPI3_MOSI, PC12) */
#define PIN_VR_THRESH { GPIOD, 14 }
#define BOARD_I2C     2                      /* I2C2, AF4 */
#define PIN_I2C_SCL   { GPIOB, 10 }
#define PIN_I2C_SDA   { GPIOB, 11 }
/* USART2 by its silicon function (AF7: PD5 = USART2_TX, PD6 = USART2_RX), as
   hellen_mm100_meta.h names them (MM100_UART2_RX D6, MM100_UART2_TX D5). Deviation: rusEFI's
   setHellenUart2 (hellen_common.cpp) assigns binarySerialRxPin = D5 and binarySerialTxPin =
   D6, the opposite of its own meta header and of the STM32H7 alternate-function table (it
   looks like a rusEFI bug); cefi stores the pins by function so a driver cannot swap them */
#define PIN_UART2_TX  { GPIOD, 5 }
#define PIN_UART2_RX  { GPIOD, 6 }
#define PIN_DIAG_5VP  { GPIOC, 12 }
/* the knock input: PA2, ADC2_INP14 (knock_config.h). Not a cefi input on the H723 (see the
   top), so it is not PIN_KNOCK */
#define PIN_KNOCK_ADC2 { GPIOA, 2 }
/* (PIN_CAM2 is a live input; it is in the list for the test's clash check) */
#define BOARD_WIRING_PINS { \
    PIN_ETB1_PWM, PIN_ETB1_DIR, PIN_ETB1_DIS, PIN_ETB2_PWM, PIN_ETB2_DIR, PIN_ETB2_DIS, \
    PIN_SPI3_SCK, PIN_SPI3_MISO, PIN_EGT_CS, PIN_CAN2_RX, PIN_CAN2_TX, \
    PIN_VR_THRESH, PIN_CAM2, PIN_I2C_SCL, PIN_I2C_SDA, PIN_UART2_RX, PIN_UART2_TX, \
    PIN_DIAG_5VP, PIN_KNOCK_ADC2, PIN_PWR_EN, PIN_ACC_CS }

/* ADC1 channels in the core's CE_AN_* order (ADC1_INPn numbers, MM100 meta):
   VBAT and VIGN: PA5 (MM100_IN_VBATT, INP19); TPS: PA4 (INP18); MAP: PC0 (MM100_IN_MAP1,
   rusEFI's default; PC1 is the on-board MAP, MM100_IN_MAP2); CLT: PC2 (INP12); IAT: PC3
   (INP13); AFR: PA0 (MM100_IN_O2S, INP16; rusEFI's default is the AEM CAN wideband);
   AUX1..3: PB0 (MM100_IN_AUX1, INP9), PC4 (MM100_IN_AUX2, INP4), PA7 (MM100_IN_AUX3, INP7) */
#define BOARD_ADC_CH { 19, 19, 18, 10, 12, 13, 16, 9, 4, 7 }

#endif
