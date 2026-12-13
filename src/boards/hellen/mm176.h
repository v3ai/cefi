/* mm176.h - Hellen MM176 module / mega-mcu176 pin names (alphax-8chan), as pin initialisers.
 * Translated from rusEFI firmware/config/boards/hellen_mm176_meta.h at 4185dc5,
 * (C) rusEFI contributors, GPL v3. Conventions as in h144.h. */
#ifndef HELLEN_MM176_H
#define HELLEN_MM176_H

#define MM176_IGN1 { GPIOC, 13 }
#define MM176_IGN2 { GPIOE, 5 }
#define MM176_IGN3 { GPIOE, 4 }
#define MM176_IGN4 { GPIOE, 3 }
#define MM176_IGN5 { GPIOE, 2 }
#define MM176_IGN6 { GPIOB, 8 }
#define MM176_IGN7 { GPIOB, 9 }
#define MM176_IGN8 { GPIOE, 6 }
#define MM176_INJ1 { GPIOG, 7 }
#define MM176_INJ2 { GPIOG, 8 }
#define MM176_INJ3 { GPIOD, 11 }
#define MM176_INJ4 { GPIOD, 10 }
#define MM176_INJ5 { GPIOD, 9 }
#define MM176_INJ6 { GPIOF, 12 }
#define MM176_INJ7 { GPIOF, 13 }
#define MM176_INJ8 { GPIOF, 14 }
#define MM176_OUT_PWM1 { GPIOD, 13 }
#define MM176_OUT_PWM2 { GPIOC, 6 }
#define MM176_OUT_PWM3 { GPIOC, 7 }
#define MM176_OUT_PWM4 { GPIOC, 8 }
#define MM176_OUT_PWM5 { GPIOC, 9 }
#define MM176_OUT_PWM6 { GPIOD, 14 }
#define MM176_OUT_PWM7 { GPIOD, 15 }
#define MM176_OUT_PWM8 { GPIOD, 12 }
#define MM176_OUT_PWM9 { GPIOH, 12 }
#define MM176_OUT_PWM10 { GPIOH, 11 }
#define MM176_OUT_PWM11 { GPIOH, 10 }
#define MM176_OUT_PWM12 { GPIOH, 9 }
#define MM176_OUT_PWM13 { GPIOH, 6 }
#define MM176_OUT_PWM14 { GPIOI, 7 }
#define MM176_OUT_PWM15 { GPIOI, 6 }
#define MM176_OUT_PWM16 { GPIOI, 5 }
#define MM176_OUT_PWM17 { GPIOI, 2 }
#define MM176_OUT_PWM18 { GPIOI, 0 }
#define MM176_OUT_IO1 { GPIOD, 3 }
#define MM176_OUT_IO2 { GPIOA, 9 }
#define MM176_OUT_IO3 { GPIOG, 14 }
#define MM176_OUT_IO4 { GPIOG, 5 }
#define MM176_OUT_IO5 { GPIOD, 2 }
#define MM176_OUT_IO6 { GPIOG, 11 }
#define MM176_OUT_IO7 { GPIOG, 3 }
#define MM176_OUT_IO8 { GPIOG, 4 }
#define MM176_OUT_IO9 { GPIOG, 13 }
#define MM176_OUT_IO10 { GPIOG, 12 }
#define MM176_OUT_IO11 { GPIOG, 2 }
#define MM176_OUT_IO12 { GPIOA, 8 }
#define MM176_OUT_IO13 { GPIOG, 6 }
#define MM176_IN_CRANK { GPIOB, 1 }
#define MM176_IN_CRANK_ANALOG 9
#define MM176_IN_CAM { GPIOA, 6 }
#define MM176_IN_CAM_ANALOG 6
#define MM176_IN_VSS { GPIOF, 11 }
#define MM176_IN_TPS_ANALOG 4
#define MM176_IN_TPS2_ANALOG 20
#define MM176_IN_PPS1_ANALOG 3
#define MM176_IN_PPS2_ANALOG 19
#define MM176_IN_IAT_ANALOG 13
#define MM176_IN_AT1_ANALOG 29
#define MM176_IN_CLT_ANALOG 12
#define MM176_IN_AT2_ANALOG 28
#define MM176_IN_O2S_ANALOG 1
#define MM176_IN_O2S2_ANALOG 17
#define MM176_IN_MAP1_ANALOG 10
#define MM176_IN_MAP2_ANALOG 26
#define MM176_IN_AUX1 { GPIOB, 0 }
#define MM176_IN_AUX1_ANALOG 8
#define MM176_IN_AUX2 { GPIOC, 4 }
#define MM176_IN_AUX2_DIGITAL { GPIOE, 9 }
#define MM176_IN_AUX2_ANALOG 24
#define MM176_IN_AUX3 { GPIOC, 5 }
#define MM176_IN_AUX3_ANALOG 15
#define MM176_IN_AUX4 { GPIOA, 7 }
#define MM176_IN_AUX4_ANALOG 31
#define MM176_IN_AUX4_DIGITAL { GPIOE, 11 }
#define MM176_IN_MAP3 { GPIOA, 2 }
#define MM176_IN_MAP3_ANALOG 2
#define MM176_IN_AUX5 { GPIOE, 9 }
#define MM176_IN_AUX5_ANALOG 14
#define MM176_IN_AUX6 { GPIOE, 11 }
#define MM176_IN_AUX6_ANALOG 7
#define MM176_IN_AUX7 { GPIOC, 1 }
#define MM176_IN_AUX7_ANALOG 11
#define MM176_IN_AUX8 { GPIOA, 0 }
#define MM176_IN_AUX8_ANALOG 0
#define MCU176_IN_AUX1_DIGITAL_ALT { GPIOH, 2 }
#define MCU176_IN_AUX2_DIGITAL_ALT { GPIOH, 4 }
#define MCU176_IN_AUX3_DIGITAL_ALT { GPIOH, 3 }
#define MCU176_IN_AUX4_DIGITAL_ALT { GPIOH, 5 }
#define MM176_IN_RES1 { GPIOF, 9 }
#define MM176_ADC_IN_RES1 7
#define MM176_IN_RES2 { GPIOF, 10 }
#define MM176_ADC_IN_RES2 8
#define MM176_IN_RES3 { GPIOF, 8 }
#define MM176_ADC_IN_RES3 6
#define MM176_IN_SENS1 { GPIOF, 3 }
#define MM176_IN_SENS2 { GPIOF, 4 }
#define MM176_IN_SENS3 { GPIOF, 5 }
#define MM176_IN_SENS4 { GPIOF, 6 }
#define MM176_IN_D1 { GPIOE, 12 }
#define MM176_IN_D2 { GPIOE, 13 }
#define MM176_IN_D3 { GPIOE, 14 }
#define MM176_IN_D4 { GPIOE, 15 }
#define MM176_IN_VBATT 5
#define MM176_SPI1_MOSI { GPIOB, 5 }
#define MM176_SPI1_MISO { GPIOB, 4 }
#define MM176_SPI1_SCK { GPIOB, 3 }
#define MM176_SPI1_CS2 { GPIOB, 7 }
#define MM176_SPI2_MOSI { GPIOB, 15 }
#define MM176_SPI2_MISO { GPIOB, 14 }
#define MM176_SPI2_SCK { GPIOB, 13 }
#define MM176_SPI2_CS { GPIOB, 12 }
#define MM176_SPI3_MOSI { GPIOC, 12 }
#define MM176_SPI3_MISO { GPIOC, 11 }
#define MM176_SPI3_SCK { GPIOC, 10 }
#define MM176_SPI3_CS { GPIOA, 15 }
#define MM176_CAN_RX { GPIOD, 0 }
#define MM176_CAN_TX { GPIOD, 1 }
#define MM176_UART8_RX { GPIOE, 0 }
#define MM176_UART8_TX { GPIOE, 1 }
#define MM176_UART2_RX { GPIOD, 6 }
#define MM176_UART2_TX { GPIOD, 5 }
#define MM176_USB1ID { GPIOA, 10 }
#define MM176_GP1 { GPIOD, 4 }
#define MM176_GP2 { GPIOD, 7 }
#define MM176_GP3 { GPIOG, 10 }
#define MM176_GP4 { GPIOG, 9 }
#define MM176_GP5 { GPIOG, 15 }
#define MM176_GP6 { GPIOD, 8 }
#define MM176_GP7 { GPIOF, 15 }
#define MM176_GP8 { GPIOE, 10 }
#define MM176_EN_PIN MM176_GP8
#define MM176_GP9 { GPIOF, 2 }
#define MM176_GP10 { GPIOI, 3 }
#define MM176_GP11 { GPIOI, 1 }
#define MM176_GP12 { GPIOH, 15 }
#define MM176_GP13 { GPIOH, 14 }
#define MM176_GP14 { GPIOH, 13 }
#define MM176_GP15 { GPIOH, 8 }
#define MM176_GP16 { GPIOH, 7 }
#define MM176_GP17 { GPIOH, 5 }
#define MM176_GP18 { GPIOH, 4 }
#define MM176_GP19 { GPIOH, 3 }
#define MM176_GP20 { GPIOH, 2 }
#define MM176_GP21 { GPIOI, 11 }
#define MM176_GP22 { GPIOI, 10 }
#define MM176_GP23 { GPIOI, 9 }
#define MM176_GP24 { GPIOI, 8 }
#define MM176_GP25 { GPIOI, 4 }
#define MM176_LED1_RED { GPIOG, 0 }
#define MM176_LED2 { GPIOG, 1 }
#define MM176_LED3 { GPIOE, 7 }
#define MM176_LED4 { GPIOE, 8 }

#endif
