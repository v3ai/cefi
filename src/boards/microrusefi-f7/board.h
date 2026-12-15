/* board.h - rusEFI microRusEFI, F7 build (microrusefi, meta-info-mre_f7.env: STM32F7). Pin
 * map from rusEFI firmware/config/boards/microrusefi/board_configuration.cpp, mre_meta.h,
 * board.mk, knock_config.h and the TLE8888 table in firmware/hw_layer/smart_gpio.cpp, at
 * 4185dc5. Not yet run on a board. Included through board_cfg.h.
 *
 * The injectors, the idle solenoid and the GP outputs are TLE8888 channels. Four injector
 * inputs (IN1..IN4 on PE14..PE11) and four remappable inputs (IN9..IN12 on PE10..PE7,
 * mapped to outputs 5, 6, 21, 22) are wired to MCU pins, so those channels are driven by a
 * pin once the chip is set up over SPI1 (PD5 chip select; ignition enable PD10, injector
 * enable PD11); GP out 3 (output 23) has no pin and is SPI-only.
 *
 * Outputs as the tune numbers them (all active high):
 *    1.. 4  TLE8888 OUT1..4: injectors 1..4 (MRE_INJ_1..4, pins PE14 PE13 PE12 PE11)
 *    5.. 8  ignition 1..4 (PD4 PD3 PD2 PD1): MCU pins, but they only feed the TLE8888's IGN
 *           pre-drivers, which also need IGN_EN (PD10): low until the TLE8888 driver has
 *           set the chip up, like the injectors' INJ_EN (PD11)
 *    9      TLE8888 OUT5 "lowside 2" (MRE_LS_2, idle solenoid, pin PE10)
 *   10      TLE8888 OUT6 "open drain 4.5 A" (MRE_LS_1, pin PE9)
 *   11, 12  TLE8888 OUT21 / OUT22: GP out 1 fuel pump, GP out 2 fan (pins PE8, PE7)
 *   13      TLE8888 OUT23: GP out 3 (SPI only)
 *   14      PB1 (MRE_AV9_REUSE, boost on the M111 harness) */
#ifndef BOARD_MICRORUSEFI_F7_H
#define BOARD_MICRORUSEFI_F7_H

#include "../shared/smart.h"
#include "../../plat/stm32f4/hellen.h"   /* only its NTC curves: the MRE has 2.7k pull-ups too */

#define BOARD_NAME   "microrusefi-f7"
#define BOARD_NTC_PULLUP 2700   /* forced after every load: clt/iat bias_resistor = 2700 in microrusefi_boardConfigOverrides */
#define BOARD_LUA_SIZE 10000          /* the Lua script page: LUA_SCRIPT_SIZE in rusEFI's microrusefi/prepend.txt */
#define BOARD_HSE_HZ 8000000u

#define BOARD_OUTS { \
    { GPIOE, 14 }, { GPIOE, 13 }, { GPIOE, 12 }, { GPIOE, 11 }, \
    { GPIOD, 4 }, { GPIOD, 3 }, { GPIOD, 2 }, { GPIOD, 1 }, \
    { GPIOE, 10 }, { GPIOE, 9 }, { GPIOE, 8 }, { GPIOE, 7 }, \
    PIN_NONE, { GPIOB, 1 } }

#define BOARD_SMART_OUTS { \
    { 1, CHIP_TLE8888, 0, 1, 1 }, { 2, CHIP_TLE8888, 0, 2, 1 }, \
    { 3, CHIP_TLE8888, 0, 3, 1 }, { 4, CHIP_TLE8888, 0, 4, 1 }, \
    { 9, CHIP_TLE8888, 0, 5, 1 }, { 10, CHIP_TLE8888, 0, 6, 1 }, \
    { 11, CHIP_TLE8888, 0, 21, 1 }, { 12, CHIP_TLE8888, 0, 22, 1 }, \
    { 13, CHIP_TLE8888, 0, 23, 0 } }

/* TLE8888 on SPI1 (PB3 SCK, PB4 MISO, PB5 MOSI), cs PD5; en = ignition enable, aux1 =
   injector enable. io[0..3] are IN1..IN4, io[4..7] the remappable IN9..IN12 */
#define BOARD_CHIPS { \
    { CHIP_TLE8888, 0, 1, { GPIOD, 5 }, { GPIOD, 10 }, PIN_NONE, { GPIOD, 11 }, \
      { { GPIOE, 14 }, { GPIOE, 13 }, { GPIOE, 12 }, { GPIOE, 11 }, \
        { GPIOE, 10 }, { GPIOE, 9 }, { GPIOE, 8 }, { GPIOE, 7 } } } }
#define BOARD_CHIPS_SPI 1
#define PIN_CHIPS_SCK  { GPIOB, 3 }
#define PIN_CHIPS_MISO { GPIOB, 4 }
#define PIN_CHIPS_MOSI { GPIOB, 5 }

/* the chips the firmware has (ce_chips.h): build.sh passes these lines to every translation unit, so plain digits */
#define CE_CHIPS_N_TLE9104 0
#define CE_CHIPS_HAVE_TLE8888 1
#define CE_CHIPS_HAVE_MC33810 0
#define CE_CHIPS_HAVE_L9779 0
#define CE_CHIPS_HAVE_TLE6240 0

/* the TLE8888 chip select stays deselected from reset (rusEFI starts it as an output pin) */
#define BOARD_SAFE_HIGH { { GPIOD, 5 } }

/* setupEtb: setupTLE9201(PWM control PC7, direction PA8, disable PC8) */
#define BOARD_ETBS { { { GPIOC, 7 }, { GPIOA, 8 }, { GPIOC, 8 } } }

/* SPI1 bus pins of the TLE8888; the expansion header SPI3 (not enabled by default) is not
   listed; the console / K-line USART3 pins (PB10 / PB11 console TX / RX, PD8 / PD9 K-line) */
#define BOARD_EXTRA_PINS { GPIOB, 3 }, { GPIOB, 4 }, { GPIOB, 5 }, { GPIOB, 10 }, \
    { GPIOB, 11 }, { GPIOD, 8 }, { GPIOD, 9 },

/* Factory tune (rusEFI: 4 cylinders 1-3-4-2, individual coils, simultaneous injection):
   injector n on OUT n, coil n on PD(5-n); fuel pump GP out 1, fan GP out 2, idle solenoid
   LS2; the main relay is the TLE8888's own (EFI_MAIN_RELAY_CONTROL is off): none here.
   Battery sense: analogInputDividerCoefficient 16.8 / 10, vbattDividerCoeff 8.232. */
#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 4; k_++) { \
            (c)->inj_pin[k_] = (p_u8)(1 + k_); \
            (c)->ign_pin[k_] = (p_u8)(5 + k_); \
        } \
        (c)->ign_mode = CE_IGN_COP; (c)->inj_mode = CE_INJ_SIMUL; \
        (c)->pin_iacv = 9; (c)->pin_fp = 11; (c)->pin_fan = 12; \
        (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; (c)->pin_mainrly = 0; \
        (c)->pin_ac = 0; (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 204; (c)->map_p0 = 200; (c)->map_v1 = 4896; (c)->map_p1 = 2500; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        HELLEN_FRONT(c, 2700);         /* 2.7k thermistor pull-ups: the NTC tables and 3.3 V */ \
        (c)->an_div = 1680; (c)->vbat_div = 8232; \
        (c)->tle8888spiDevice = 1;     /* SPI_DEVICE_1 (the chip select, D5, is BOARD_CHIPS') */ \
    } while (0)

/* inputs: triggerInputPins[0] = PC6 (through the TLE8888's VR conditioner), camInputs[0] =
   PA5 (direct Hall) */
#define PIN_CRANK   { GPIOC, 6 }        /* EXTI6 */
#define PIN_CAM     { GPIOA, 5 }        /* EXTI5 */
/* knock: knock_config.h ADC_CHANNEL_IN3 (PA3) */
#define PIN_KNOCK   { GPIOA, 3 }
#define BOARD_KNOCK_CH 3u

/* CAN2 on PB12 (RX) / PB6 (TX); SD card on SPI2 (PB13 / PB14 / PB15, CS PE15) */
#define BOARD_CAN   2
#define PIN_CAN_RX  { GPIOB, 12 }
#define PIN_CAN_TX  { GPIOB, 6 }
#define BOARD_SD_SPI 2
#define PIN_SD_SCK  { GPIOB, 13 }
#define PIN_SD_MISO { GPIOB, 14 }
#define PIN_SD_MOSI { GPIOB, 15 }
#define PIN_SD_CS   { GPIOE, 15 }

/* LEDs (getCommsLedPin PE2 blue, getRunningLedPin PE4 green, getWarningLedPin PE1 orange,
   LED_CRITICAL_ERROR_BRAIN_PIN PE3), active high */
#define PIN_LED_RUN  { GPIOE, 4 }
#define PIN_LED_COMM { GPIOE, 2 }
#define PIN_LED_WARN { GPIOE, 1 }
#define PIN_LED_ERR  { GPIOE, 3 }

/* ADC1 (mre_meta.h): VBAT = VIGN EFI_ADC_11 (PC1, "+12 from the main relay"); TPS
   MRE_IN_TPS EFI_ADC_13 (PC3); MAP MRE_IN_MAP EFI_ADC_10 (PC0); CLT EFI_ADC_0 (PA0); IAT
   EFI_ADC_1 (PA1); AFR EFI_ADC_14 (PC4); AUX1 AN volt 2 EFI_ADC_6 (TPS2); AUX2 AN volt 3
   EFI_ADC_7 (PPS); AUX3 AN volt 4 EFI_ADC_12 (PC2). The temperature inputs have 2.7k
   pull-ups (MRE_DEFAULT_AT_PULLUP), as the factory sensor calibration assumes. */
#define BOARD_ADC_CH { 11, 11, 13, 10, 0, 1, 14, 6, 7, 12 }

/* STATIC_BOARD_ID_MRE_F7 0xF000 + 29 */
#define BOARD_STATIC_ID 0xF01Du

#endif
