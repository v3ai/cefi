/* common.h - what every Hellen board shares: the module's fixed peripherals, as board.h
 * macros. Included by the board headers after h144.h / mm100.h / mm176.h.
 * Translated from rusEFI firmware/config/boards/hellen/hellen_common.cpp, hellen-common*.mk,
 * hellen_leds_*.cpp, hellen_knock_config.h, hellen_board_id_resistors.h and
 * firmware/config/boards/hellen_logic.h at 4185dc5, (C) rusEFI contributors, GPL v3. */
#ifndef HELLEN_COMMON_H
#define HELLEN_COMMON_H

/* setHellenAnalogDividers(): analogInputDividerCoefficient 2.0 (4.7k / 4.7k) and
   vbattDividerCoeff (33 + 6.8) / 6.8 = 5.853 on the 33k / 6.8k battery divider.
   Values in the tune's 0.001 units (an_div, vbat_div). */
#define HELLEN_AN_DIV   2000
#define HELLEN_VBAT_DIV 5853
/* setDefaultHellenAtPullUps(): clt / iat / aux temp pull-ups 4.7k (HELLEN_DEFAULT_AT_PULLUP) */
#define HELLEN_AT_PULLUP_OHM 4700

/* crystal: rusEFI measures it (and so does cefi); 8 MHz is the value it falls back to */
#define BOARD_HSE_HZ 8000000u

/* LEDs: rusEFI sets LED_PIN_MODE=OM_INVERTED for Hellen boards (low = lit).
   hellen_leds_144.cpp / hellen_leds_100.cpp: comms blue, running green, warning yellow;
   LED_CRITICAL_ERROR_BRAIN_PIN is the red one. */
#define BOARD_LEDS_INVERTED 1

/* on-board SD card: SPI1 (setHellenSdCardSpi1Hardware: CS PB6), shared with the LIS2DH12
   accelerometer whose CS2 (PB7) must stay high (hellenMegaAccelerometerPreInitCS2Pin) */
#define HELLEN_SD_SPI 1
#define HELLEN_ACCEL_CS H_SPI1_CS2

/* mega module and MM144/176: software knock on ADC3 channel 5 (PF7), hellen_knock_config.h
   (KNOCK_ADC_CH1 = ADC_CHANNEL_IN5) */
#define HELLEN_KNOCK_PIN { GPIOF, 7 }
#define HELLEN_KNOCK_CH  5u

/* board-ID resistor/capacitor pins: HELLEN_BOARD_ID_PIN_1/2 in hellen-common144.mk and
   hellen-common176.mk; MM100: hellen_mm100_meta.h MM100_BOARD_ID1/2 */
#define HELLEN_ID_PINS_144 { { GPIOF, 0 }, { GPIOF, 1 } }
#define HELLEN_ID_PINS_100 { { GPIOD, 9 }, { GPIOD, 8 } }

/* ADC_MUX_PIN = Gpio::F2 in hellen-common-mega144.mk / hellen-common-mega176.mk. rusEFI's
   stm32_adc_v2.cpp drives it low for the primary conversion and high for the "+16" pseudo
   channels (H144_IN_TPS2 = 20, PPS2 = 19, AT1 = 29, AT2 = 28, O2S2 = 17, MAP2 = 26,
   AUX4 = 31), so ADC1 channels 1, 3, 4, 10, 12, 13 and 15 read one of two inputs. Deviation:
   cefi keeps it low (BOARD_SAFE_LOW) and reads only the base channels. */
#define HELLEN_ADC_MUX_PIN { GPIOF, 2 }

/* Hellen power enable "megaEn", OUT_PWR_EN: H144_GP8 = PE10 (setHellenMegaEnPin) */
#define HELLEN_PWR_EN H144_GP8

#endif
