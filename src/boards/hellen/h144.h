/* h144.h - Hellen mega-module / MM144 pin names, as pin initialisers.
 * Translated from rusEFI firmware/config/boards/hellen_meta.h (and hellen_logic.h's
 * H_SPI* names) at 4185dc5, (C) rusEFI contributors, GPL v3. rusEFI's `Gpio::X` and `X`
 * pin names become `{ GPIOx, n }` (the board_cfg.h `pin`); `EFI_ADC_n` become the plain
 * ADC channel number n. Only names that name a pin or an ADC1 channel are kept
 * (channels above 15 are rusEFI's multiplexed/other-ADC channels: cefi's ADC1 scan reads
 * 0..15 only, so a board that wants one of those leaves the input out).
 * Generated once from the rusEFI header, then edited by hand: this file is the source. */
#ifndef HELLEN_H144_H
#define HELLEN_H144_H

#define H144_UART8_RX { GPIOE, 0 }
#define H144_UART8_TX { GPIOE, 1 }
#define H144_UART2_RX { GPIOD, 6 }
#define H144_UART2_TX { GPIOD, 5 }
#define H144_LED1_RED { GPIOG, 0 }
#define H144_LED2_GREEN { GPIOG, 1 }
#define H144_LED3_BLUE { GPIOE, 7 }
#define H144_LED4_YELLOW { GPIOE, 8 }
#define H144_USB1ID { GPIOA, 10 }
#define H176_MCU_MEGA_LED1_RED { GPIOG, 0 }
#define H144_LS_1 { GPIOG, 7 }
#define H144_LS_2 { GPIOG, 8 }
#define H144_LS_3 { GPIOD, 11 }
#define H144_LS_4 { GPIOD, 10 }
#define H144_LS_5 { GPIOD, 9 }
#define H144_LS_6 { GPIOF, 12 }
#define H144_LS_7 { GPIOF, 13 }
#define H144_LS_8 { GPIOF, 14 }
#define H144_IGN_1 { GPIOC, 13 }
#define H144_IGN_2 { GPIOE, 5 }
#define H144_IGN_3 { GPIOE, 4 }
#define H144_IGN_4 { GPIOE, 3 }
#define H144_IGN_5 { GPIOE, 2 }
#define H144_IGN_6 { GPIOB, 8 }
#define H144_IGN_7 { GPIOB, 9 }
#define H144_IGN_8 { GPIOE, 6 }
#define H176_IGN_1 { GPIOI, 8 }
#define H176_IGN_2 { GPIOE, 5 }
#define H176_IGN_3 { GPIOE, 4 }
#define H176_IGN_4 { GPIOE, 3 }
#define H176_IGN_5 { GPIOE, 2 }
#define H144_OUT_PWM1 { GPIOD, 13 }
#define H144_OUT_PWM2 { GPIOC, 6 }
#define H144_OUT_PWM3 { GPIOC, 7 }
#define H144_OUT_PWM4 { GPIOC, 8 }
#define H144_OUT_PWM5 { GPIOC, 9 }
#define H144_OUT_PWM6 { GPIOD, 14 }
#define H144_OUT_PWM7 { GPIOD, 15 }
#define H144_OUT_PWM8 { GPIOD, 12 }
#define H144_GP_IO1 { GPIOD, 4 }
#define H144_GP_IO2 { GPIOD, 7 }
#define H144_GP_IO3 { GPIOG, 10 }
#define H144_GP_IO4 { GPIOG, 9 }
#define H144_GP_IO5 { GPIOG, 15 }
#define H144_GP_IO6 { GPIOD, 8 }
#define H144_GP_IO7 { GPIOF, 15 }
#define H144_GP8 { GPIOE, 10 }
#define H144_GP9 { GPIOF, 2 }
#define H144_OUT_IO1 { GPIOD, 3 }
#define H144_OUT_IO2 { GPIOA, 9 }
#define H144_OUT_IO3 { GPIOG, 14 }
#define H144_OUT_IO4 { GPIOG, 5 }
#define H144_OUT_IO5 { GPIOD, 2 }
#define H144_OUT_IO6 { GPIOG, 11 }
#define H144_OUT_IO7 { GPIOG, 3 }
#define H144_OUT_IO8 { GPIOG, 4 }
#define H144_OUT_IO9 { GPIOG, 13 }
#define H144_OUT_IO10 { GPIOG, 12 }
#define H144_OUT_IO11 { GPIOG, 2 }
#define H144_OUT_IO12 { GPIOA, 8 }
#define H144_OUT_IO13 { GPIOG, 6 }
#define H144_IN_CRANK { GPIOB, 1 }
#define H144_IN_CRANK_ANALOG 9
#define H144_IN_CAM { GPIOA, 6 }
#define H144_IN_CAM_ANALOG 6
#define H144_IN_VSS { GPIOF, 11 }
#define H144_IN_CLT 12
#define H144_IN_AT2 28
#define H144_IN_IAT 13
#define H144_IN_IAT_DIGITAL { GPIOC, 3 }
#define H144_IN_AT1 29
#define H144_IN_PPS 3
#define H144_IN_TPS 4
#define H144_IN_VBATT 5
#define H144_IN_PPS2 19
#define H144_IN_TPS2 20
#define H144_IN_MAP1 10
#define H144_IN_MAP1_DIGITAL { GPIOC, 0 }
#define H144_IN_MAP2 11
#define H144_IN_MAP2_DIGITAL { GPIOC, 1 }
#define H144_IN_MAP3 2
#define H144_IN_MAP3_DIGITAL { GPIOA, 2 }
#define H144_IN_RES1 { GPIOF, 9 }
#define H144_IN_RES2 { GPIOF, 10 }
#define H144_ADC_IN_RES2 8
#define H144_IN_RES3 { GPIOF, 8 }
#define H144_ADC_IN_RES3 6
#define H144_IN_AUX1_ANALOG 8
#define H144_IN_AUX1_DIGITAL { GPIOB, 0 }
#define H144_IN_AUX2 { GPIOC, 4 }
#define H144_IN_AUX2_ANALOG 14
#define H144_IN_AUX2_DIGITAL { GPIOE, 9 }
#define H144_IN_AUX3 { GPIOC, 5 }
#define H144_IN_AUX3_ANALOG 7
#define H144_IN_AUX3_DIGITAL { GPIOA, 7 }
#define H144_IN_AUX4 { GPIOA, 7 }
#define H144_IN_AUX4_ANALOG 15
#define H144_IN_AUX4_DIGITAL { GPIOC, 5 }
#define H144_IN_SENS1 { GPIOF, 3 }
#define H144_IN_SENS2 { GPIOF, 4 }
#define H144_IN_SENS3 { GPIOF, 5 }
#define H144_IN_SENS4 { GPIOF, 6 }
#define H144_IN_O2S 0
#define H144_IN_O2S_DIGITAL { GPIOA, 0 }
#define H144_IN_O2S2 1
#define H144_IN_O2S2_DIGITAL { GPIOA, 1 }
#define H144_IN_D_1 { GPIOE, 12 }
#define H144_IN_D_2 { GPIOE, 13 }
#define H144_IN_D_3 { GPIOE, 14 }
#define H144_IN_D_4 { GPIOE, 15 }
#define H144_ORIGINAL_MCU_IN_D_AUX3 { GPIOC, 5 }
#define H144_ORIGINAL_MCU_IN_D_AUX3_ANALOG 15
#define H144_ORIGINAL_MCU_IN_D_AUX4 { GPIOA, 7 }
#define H144_CAN_RX { GPIOD, 0 }
#define H144_CAN_TX { GPIOD, 1 }
#define H176_CAN_RX H144_CAN_RX
#define H176_CAN_TX H144_CAN_TX
#define H176_IN_A16 { GPIOF, 10 }
#define H_SPI1_MOSI { GPIOB, 5 }
#define H_SPI1_MISO { GPIOB, 4 }
#define H_SPI1_SCK { GPIOB, 3 }
#define H_SPI1_CS1 { GPIOB, 6 }
#define H_SPI1_CS2 { GPIOB, 7 }
#define H_SPI2_MOSI { GPIOB, 15 }
#define H_SPI2_MISO { GPIOB, 14 }
#define H_SPI2_SCK { GPIOB, 13 }
#define H_SPI2_CS { GPIOB, 12 }
#define H_SPI3_MOSI { GPIOC, 12 }
#define H_SPI3_MISO { GPIOC, 11 }
#define H_SPI3_SCK { GPIOC, 10 }
#define H_SPI3_CS { GPIOA, 15 }

#endif
