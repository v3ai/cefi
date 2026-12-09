/* mm100.h - Hellen MM100 module pin names (uaEFI, super-uaEFI), as pin initialisers.
 * Translated from rusEFI firmware/config/boards/hellen_mm100_meta.h at 4185dc5,
 * (C) rusEFI contributors, GPL v3. Conventions as in h144.h. */
#ifndef HELLEN_MM100_H
#define HELLEN_MM100_H

#define MM100_IGN1 { GPIOC, 13 }
#define MM100_IGN2 { GPIOE, 5 }
#define MM100_IGN3 { GPIOE, 4 }
#define MM100_IGN4 { GPIOE, 3 }
#define MM100_IGN5 { GPIOE, 2 }
#define MM100_IGN6 { GPIOB, 8 }
#define MM100_IGN7 { GPIOB, 9 }
#define MM100_IGN8 { GPIOE, 6 }
#define MM100_INJ1 { GPIOD, 3 }
#define MM100_MEGA_UAEFI_INJ1 { GPIOD, 0 }
#define MM100_INJ2 { GPIOA, 9 }
#define MM100_INJ3 { GPIOD, 11 }
#define MM100_INJ4 { GPIOD, 10 }
#define MM100_INJ5 { GPIOD, 2 }
#define MM100_INJ6 { GPIOA, 8 }
#define MM100_INJ7 { GPIOD, 15 }
#define MM100_INJ8 { GPIOD, 12 }
#define MM100_OUT_PWM1 { GPIOD, 13 }
#define MM100_OUT_PWM2 { GPIOC, 6 }
#define MM100_OUT_PWM3 { GPIOC, 7 }
#define MM100_OUT_PWM4 { GPIOC, 8 }
#define MM100_OUT_PWM5 { GPIOC, 9 }
#define MM100_OUT_PWM6 { GPIOD, 14 }
#define MM100_IN_CRANK { GPIOB, 1 }
#define MM100_IN_CRANK_ANALOG 9
#define MM100_IN_CAM { GPIOA, 6 }
#define MM100_IN_CAM_ANALOG 6
#define MM100_IN_VSS { GPIOE, 11 }
#define MEGA_UAEFI_IN_FLEX { GPIOE, 11 }
#define MM100_IN_TPS { GPIOA, 4 }
#define MM100_IN_TPS_ANALOG 4
#define MM100_IN_PPS { GPIOA, 3 }
#define MM100_IN_PPS_ANALOG 3
#define MM100_IN_IAT { GPIOC, 3 }
#define MM100_IN_IAT_ANALOG 13
#define MM100_IN_CLT { GPIOC, 2 }
#define MM100_IN_CLT_ANALOG 12
#define MM100_IN_O2S { GPIOA, 0 }
#define MM100_IN_O2S_ANALOG 0
#define MM100_IN_O2S2 { GPIOA, 1 }
#define MM100_IN_O2S2_ANALOG 1
#define MM100_IN_MAP1 { GPIOC, 0 }
#define MM100_IN_MAP1_ANALOG 10
#define MM100_IN_MAP2 { GPIOC, 1 }
#define MM100_IN_MAP2_ANALOG 11
#define MM100_IN_AUX1 { GPIOB, 0 }
#define MM100_IN_AUX1_ANALOG 8
#define MM100_IN_AUX2 { GPIOC, 4 }
#define MM100_IN_AUX2_ANALOG 14
#define MM100_IN_AUX2_DIGITAL { GPIOE, 9 }
#define MM100_IN_AUX3 { GPIOA, 7 }
#define MM100_IN_AUX3_ANALOG 7
#define MM100_MEGA_UAEFI_IN_AUX3 { GPIOD, 1 }
#define MM100_IN_AUX4 { GPIOC, 5 }
#define MM100_IN_AUX4_ANALOG 15
#define MM100_IN_D1 { GPIOE, 12 }
#define MEGA_UAEFI_IN_HALL1 { GPIOE, 12 }
#define MM100_IN_D2 { GPIOE, 13 }
#define MEGA_UAEFI_IN_HALL2 { GPIOE, 13 }
#define MM100_IN_D3 { GPIOE, 14 }
#define MEGA_UAEFI_IN_HALL3 { GPIOE, 14 }
#define MM100_IN_D4 { GPIOE, 15 }
#define MM100_IN_VBATT 5
#define MM100_SPI1_MOSI { GPIOB, 5 }
#define MM100_MEGA_UAEFI_SPI1_MOSI { GPIOA, 7 }
#define MM100_SPI1_MISO { GPIOB, 4 }
#define MM100_SPI1_SCK { GPIOB, 3 }
#define MM100_SPI1_CS1 { GPIOB, 6 }
#define MM100_SPI1_CS2 { GPIOB, 7 }
#define MM100_SPI2_MOSI { GPIOB, 15 }
#define MM100_SPI2_MISO { GPIOB, 14 }
#define MM100_SPI2_SCK { GPIOB, 13 }
#define MM100_MEGA_UAEFI_SPI2_SCK { GPIOD, 3 }
#define MM100_SPI2_CS { GPIOB, 12 }
#define MM100_SPI3_MOSI { GPIOC, 12 }
#define MM100_SPI3_MISO { GPIOC, 11 }
#define MM100_SPI3_SCK { GPIOC, 10 }
#define MM100_SPI3_CS { GPIOA, 15 }
#define MM100_CAN_RX { GPIOD, 0 }
#define MM100_CAN_TX { GPIOD, 1 }
#define MM100_MEGA_UAEFI_CAN2_RX { GPIOB, 5 }
#define MM100_MEGA_UAEFI_CAN2_TX { GPIOB, 13 }
#define MM100_CAN3_RX { GPIOD, 12 }
#define MM100_CAN3_TX { GPIOD, 13 }
#define MM100_UART8_RX { GPIOE, 0 }
#define MM100_UART8_TX { GPIOE, 1 }
#define MM100_UART2_RX { GPIOD, 6 }
#define MM100_UART2_TX { GPIOD, 5 }
#define MM100_USB1ID { GPIOA, 10 }
#define MM100_GP8 { GPIOE, 10 }
#define MM100_LED1_RED { GPIOD, 4 }
#define MM100_LED2_GREEN { GPIOD, 7 }
#define MM100_LED3_BLUE { GPIOE, 7 }
#define MM100_LED4_YELLOW { GPIOE, 8 }
#define MM100_BOARD_ID1 { GPIOD, 9 }
#define MM100_BOARD_ID2 { GPIOD, 8 }

#endif
