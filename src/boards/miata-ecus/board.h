/* board.h - miata-ecus daughterboard (STM32F405VGT6; STM32F407VGT6 up to rev 0.11).
 * Pin map from the miata-ecus repository, firmware/board/miata_pins.h and its README
 * (rev 0.8+ LED and driver layout). Every low-side driver input goes through a 5 V
 * level shifter whose shared output enable (PA8, open drain, active low) is pulled up
 * on the board: the drivers are off through reset and boot until the firmware pulls
 * PA8 low. Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "miata-ecus"
#define BOARD_HSE_HZ 8000000u
/* CLT/IAT front end: 2.7k pull-up to 5 V loaded by the 15.6k input divider, seen from the
   thermistor as 5000*15600/18300 = 4262 mV behind 2700||15600 = 2302 ohm. Reproduces the
   factory table (16150 ohm: 3730 mV, table 3726). */
#define BOARD_NTC_PULLUP  2302
#define BOARD_NTC_VSUP_MV 4262

/* outputs as the tune numbers them (all active high):
    1 INJ1  2 INJ2  3 INJ3  4 INJ4  5 IGN1  6 IGN2  7 IGN3  8 IGN4
    9 IACV 10 VVT  11 BOOST 12 ALT 13 FP (PC14, backup domain: LSE must stay off)
   14 MAIN RELAY (PC13) 15 A/C 16 FAN 17 CEL (rev 0.10+: not behind the enable)
   18 TACH 19 LS7 */
#define BOARD_OUTS { \
    { GPIOB, 7 }, { GPIOB, 6 }, { GPIOB, 5 }, { GPIOB, 4 }, \
    { GPIOE, 1 }, { GPIOE, 0 }, { GPIOB, 9 }, { GPIOB, 8 }, \
    { GPIOB, 3 }, { GPIOD, 7 }, { GPIOD, 6 }, { GPIOD, 5 }, { GPIOC, 14 }, \
    { GPIOC, 13 }, { GPIOE, 6 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 }, { GPIOE, 2 } }
/* the factory tune (ce_cfg_defaults.c) already uses this numbering */
#define BOARD_TUNE_DEFAULTS(c) ((void)(c))

#define PIN_DRV_EN  { GPIOA, 8 }    /* open drain, low = drivers enabled */

/* inputs */
#define PIN_CRANK   { GPIOE, 7 }    /* HALL1: NA CAS SGT / NB CKP, EXTI7 */
#define PIN_CAM     { GPIOE, 8 }    /* HALL2: NA CAS SGC / NB CMP, EXTI8 */
#define PIN_VSS     { GPIOE, 9 }    /* SW1: vehicle speed, EXTI9 */
#define PIN_SW_AC   { GPIOE, 10 }   /* SW2: A/C request, low = on (pull-up R21, rev 0.12+) */
#define PIN_SW_CLU  { GPIOE, 11 }   /* SW3: clutch switch, low = pressed (R22) */
#define PIN_FLEX    { GPIOC, 6 }    /* flex fuel sensor, EXTI6 */
#define PIN_N2O     { GPIOC, 7 }    /* nitrous arming switch, high = armed */
#define PIN_KNOCK   { GPIOA, 3 }    /* ADC123_IN3, after the board's knock amplifier */
#define BOARD_KNOCK_CH 3u

/* SD card on SPI2; CAN2 500 kbit/s; wideband F103 on USART3 */
#define BOARD_SD_SPI 2
#define PIN_SD_SCK  { GPIOB, 10 }
#define PIN_SD_MISO { GPIOB, 14 }
#define PIN_SD_MOSI { GPIOB, 15 }
#define PIN_SD_CS   { GPIOD, 13 }
#define BOARD_CAN   2
#define PIN_CAN_RX  { GPIOB, 12 }
#define PIN_CAN_TX  { GPIOB, 13 }
#define BOARD_HAS_WBO 1
#define PIN_WBO_TX  { GPIOD, 8 }
#define PIN_WBO_RX  { GPIOD, 9 }
#define PIN_WBO_BOOT0 { GPIOD, 10 }
#define PIN_WBO_NRST  { GPIOD, 11 }

/* LEDs, active high */
#define PIN_LED_RUN  { GPIOD, 12 }
#define PIN_LED_COMM { GPIOC, 8 }
#define PIN_LED_WARN { GPIOC, 9 }
#define PIN_LED_ERR  { GPIOD, 15 }

/* ADC1 channels in the core's CE_AN_* order:
   VBAT PA1, VIGN PA2, TPS PA4, MAP PA5, CLT PA6, IAT PA7, AFR PC4, AUX1 PC5, AUX2 PB0, AUX3 PB1 */
#define BOARD_ADC_CH { 1, 2, 4, 5, 6, 7, 14, 15, 8, 9 }

#endif
