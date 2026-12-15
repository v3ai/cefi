/* board.h - rusEFI super-uaEFI (hellen/super-uaefi: STM32F7 on the MM100 module, 2 MB flash).
 * Pin map from rusEFI firmware/config/boards/hellen/super-uaefi/board_configuration.cpp,
 * ../uaefi121/mega-uaefi.cpp, board.mk, connectors/ and hellen/mm100.h
 * (hellen_mm100_meta.h), at 4185dc5. Not yet run on a board. Included through board_cfg.h.
 *
 * Outputs as the tune numbers them (all active high), rusEFI's output list order:
 *    1.. 6  INJ_1..INJ_6 (MM100_INJ1..6)
 *    7, 8   INJ_7, INJ_8 (MM100_SPI2_CS PB12, MM100_SPI2_SCK PB13)
 *    9,10   LS1, LS2 (MM100_INJ7, MM100_INJ8)
 *   11,12   LS3, LS4 (MM100_OUT_PWM1, OUT_PWM2: fuel pump)
 *   13,14   LS5_HOT, LS6_HOT (MM100_IGN7 main relay, MM100_IGN8 fan)
 *   15..20  coils 1..6 (MM100_IGN1..6)
 *   21      high side output (the pin of LED2 green, PD7) */
#ifndef BOARD_SUPER_UAEFI_H
#define BOARD_SUPER_UAEFI_H

#include "../shared/smart.h"
#include "../hellen/mm100.h"
#include "../hellen/h144.h"
#include "../hellen/common.h"
#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "super-uaefi"
#define BOARD_NTC_PULLUP 4700   /* forced after every load: setDefaultHellenAtPullUps() in super_uaefi_boardConfigOverrides */
#define BOARD_LUA_SIZE 25000          /* the Lua script page: LUA_SCRIPT_SIZE in rusEFI's super-uaefi/prepend.txt */

#define BOARD_OUTS { \
    MM100_INJ1, MM100_INJ2, MM100_INJ3, MM100_INJ4, MM100_INJ5, MM100_INJ6, \
    MM100_SPI2_CS, MM100_SPI2_SCK, MM100_INJ7, MM100_INJ8, MM100_OUT_PWM1, MM100_OUT_PWM2, \
    MM100_IGN7, MM100_IGN8, \
    MM100_IGN1, MM100_IGN2, MM100_IGN3, MM100_IGN4, MM100_IGN5, MM100_IGN6, \
    MM100_LED2_GREEN }

/* setUaefiBoardDefaultETBPins: (PWM3 control, PWM4 direction, SPI2_MISO disable) and
   (PWM5, SPI2_MOSI, USB1ID) */
#define BOARD_ETBS { \
    { MM100_OUT_PWM3, MM100_OUT_PWM4, MM100_SPI2_MISO }, \
    { MM100_OUT_PWM5, MM100_SPI2_MOSI, MM100_USB1ID } }

/* the MAX31855 thermocouple chip on SPI3: its chip select, SCK and MISO (MOSI PC12 is the
   5V-rail diagnostic input, DIAG_5VP_PIN); the VR threshold PWM (PWM6); the UART2 pins (the
   serial console / TunerStudio port); the accelerometer CS2 */
#define BOARD_EXTRA_PINS MM100_SPI3_CS, MM100_SPI3_SCK, MM100_SPI3_MISO, MM100_SPI3_MOSI, \
    MM100_OUT_PWM6, MM100_UART2_RX, MM100_UART2_TX, HELLEN_ACCEL_CS,

#define BOARD_SAFE_HIGH { MM100_SPI3_CS, HELLEN_ACCEL_CS }
#define PIN_PWR_EN   HELLEN_PWR_EN

/* Factory tune: injector n on INJ_n (six, as setUaefiInjectorPins), coil n on coil n,
   fuel pump LS4, main relay LS5_HOT, fan LS6_HOT (rusEFI's board defaults). */
#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 6; k_++) { \
            (c)->inj_pin[k_] = (p_u8)(1 + k_); \
            (c)->ign_pin[k_] = (p_u8)(15 + k_); \
        } \
        (c)->pin_fp = 12; (c)->pin_mainrly = 13; (c)->pin_fan = 14; \
        (c)->pin_iacv = 0; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_ac = 0; (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 500; (c)->tps_v1 = 3250; \
        HELLEN_TUNE(c, 4700); \
        (c)->knock_on = 1;            /* enableSoftwareKnock = true */ \
        (c)->fps_comp = 1;            /* injectorCompensationMode = ICM_FixedRailPressure, */ \
        (c)->fps_ref = 3000; (c)->fps_rail = 3000;   /* fuelReferencePressure 300 kPa (rusEFI default) */ \
    } while (0)

/* inputs: triggerInputPins[0] = MM100_UART8_TX (PE1, "VR2 max9924 is the safer default"),
   camInputs = MM100_IN_D1 / D2 (HALL1 / HALL2), vehicleSpeedSensorInputPin = MM100_IN_D3 */
#define PIN_CRANK   MM100_UART8_TX      /* PE1, EXTI1 */
#define PIN_CAM     MM100_IN_D1         /* PE12, EXTI12 */
#define PIN_VSS     MM100_IN_D3         /* PE14, EXTI14 */
/* knock: KNOCK_ADC_CH1 = ADC_CHANNEL_IN2 (PA2) in rusEFI's super-uaefi/knock_config.h */
#define PIN_KNOCK   { GPIOA, 2 }
#define BOARD_KNOCK_CH 2u

#define BOARD_CAN   1
#define PIN_CAN_RX  MM100_CAN_RX
#define PIN_CAN_TX  MM100_CAN_TX
#define BOARD_SD_SPI HELLEN_SD_SPI
#define PIN_SD_SCK  MM100_SPI1_SCK
#define PIN_SD_MISO MM100_SPI1_MISO
#define PIN_SD_MOSI MM100_SPI1_MOSI
#define PIN_SD_CS   MM100_SPI1_CS1

/* LEDs (super-uaefi/board_configuration.cpp): comms blue, warning yellow, no running LED
   (the green LED pin is high side output 21); the red LED is LED_CRITICAL_ERROR (MM100_LED1_RED) */
#define PIN_LED_COMM MM100_LED3_BLUE
#define PIN_LED_WARN MM100_LED4_YELLOW
#define PIN_LED_ERR  MM100_LED1_RED

/* ADC1: VBAT = VIGN MM100_IN_VBATT (PA5); TPS PA4; MAP MM100_IN_MAP1_ANALOG (PC0; rusEFI's
   board sets none); CLT PC2; IAT PC3; AFR O2S (PA0; none in rusEFI); AUX1 PPS (PA3);
   AUX2 MM100_IN_AUX1_ANALOG (PB0, the second TPS); AUX3 MM100_IN_AUX2_ANALOG (PC4, the
   second PPS) */
#define BOARD_ADC_CH { MM100_IN_VBATT, MM100_IN_VBATT, MM100_IN_TPS_ANALOG, MM100_IN_MAP1_ANALOG, \
    MM100_IN_CLT_ANALOG, MM100_IN_IAT_ANALOG, MM100_IN_O2S_ANALOG, MM100_IN_PPS_ANALOG, \
    MM100_IN_AUX1_ANALOG, MM100_IN_AUX2_ANALOG }

/* fixed board ID (HW_HELLEN_SKIP_BOARD_TYPE): STATIC_BOARD_ID_SUPER_UAEFI 0xF000 + 65 */
#define BOARD_STATIC_ID 0xF041u

#endif
