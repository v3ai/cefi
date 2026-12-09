/* board.h - rusEFI Atlas, an STM32H743 board (firmware/config/boards/atlas: board.mk,
 * board_configuration.cpp, prepend.txt; rusEFI keeps it disabled: meta-info.env-disabled).
 *
 * What rusEFI says about Atlas, and nothing more (it has no connector files and no default
 * pin assignments: every injector, coil, trigger and sensor pin is left Unassigned):
 *  - STM32H743, FIRMWARE_ID "atlas", HW_ATLAS, WiFi (USE_WIFI);
 *  - SPI4 enabled: SCK PE2, MISO PE5, MOSI PE6; the WiFi module (ATWINC1500) on SPI4 with
 *    chip select PE4, reset PE1, interrupt PE3;
 *  - no comms, warning or running LED (getCommsLedPin etc. return Unassigned);
 *  - no electronic throttle (ts_show_etb_pins false), no software knock ("doesn't work on
 *    H7 yet" in board.mk), crystal measured at boot as on the Proteus (no STM32_HSECLK);
 *  - 8 ignition RPM bins, 4 GPPWM and 4 boost RPM bins in the tune (prepend.txt).
 * That is all of it, so the engine I/O below is NOT from rusEFI: cefi's outputs are a board
 * table, so something has to fill it. It is the Proteus H7 pin map (../proteus-h7/board.h)
 * without the pins Atlas's own wiring takes (PE1..PE6: Proteus low sides 15 and 16 and its
 * LEDs), so the clash check holds. Replace it with the real connector map when the Atlas
 * schematic is available. SD card, CAN and knock are left out: rusEFI configures none of
 * them for Atlas. Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "atlas"
/* rusEFI measures the crystal at boot (no STM32_HSECLK in board.mk); so does cefi, this is
   only used if the measurement fails (assumed: the Proteus's 8 MHz) */
#define BOARD_HSE_HZ 8000000u

/* outputs as the tune numbers them (all active high; the Proteus H7 pins, see above):
    1..14  low side 1..14 (Proteus LS1..LS14)
   15..26  ignition 1..12 (Proteus IGN1..IGN12)
   27..30  high side 1..4 */
#define BOARD_OUTS { \
    { GPIOD, 7 }, { GPIOG, 9 }, { GPIOG, 10 }, { GPIOG, 11 }, \
    { GPIOG, 12 }, { GPIOG, 13 }, { GPIOG, 14 }, { GPIOB, 4 }, \
    { GPIOB, 5 }, { GPIOB, 6 }, { GPIOB, 7 }, { GPIOB, 8 }, \
    { GPIOB, 9 }, { GPIOE, 0 }, \
    { GPIOD, 4 }, { GPIOD, 3 }, { GPIOC, 9 }, { GPIOC, 8 }, \
    { GPIOC, 7 }, { GPIOG, 8 }, { GPIOG, 7 }, { GPIOG, 6 }, \
    { GPIOG, 5 }, { GPIOG, 4 }, { GPIOG, 3 }, { GPIOG, 2 }, \
    { GPIOA, 9 }, { GPIOA, 8 }, { GPIOD, 15 }, { GPIOD, 14 } }

/* Factory tune: injector n on low side n, coil n on output 14 + n; fuel pump 10, fan 11,
   main relay 12 (the Proteus defaults), idle 13, VVT 14. */
#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 12; k_++) { \
            (c)->inj_pin[k_] = (p_u8)(1 + k_); \
            (c)->ign_pin[k_] = (p_u8)(15 + k_); \
        } \
        (c)->pin_fp = 10; (c)->pin_fan = 11; (c)->pin_mainrly = 12; \
        (c)->pin_iacv = 13; (c)->pin_vvt = 14; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_ac = 0; (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
    } while (0)

/* inputs, as on the Proteus H7 (Digital 1..6 on PC6, PE11, PE12, PE14, PE13, PE15) */
#define PIN_CRANK   { GPIOC, 6 }    /* EXTI6 */
#define PIN_CAM     { GPIOE, 11 }   /* EXTI11 */
#define PIN_VSS     { GPIOE, 12 }   /* EXTI12 */
#define PIN_FLEX    { GPIOE, 13 }   /* EXTI13 */
#define PIN_SW_CLU  { GPIOE, 14 }   /* EXTI14 */
#define PIN_SW_AC   { GPIOE, 15 }   /* EXTI15 */

/* Atlas's own wiring (board_configuration.cpp): SPI4 and the WiFi module on it. No cefi
   driver yet (ATWINC1500 is PARITY "WiFi"); listed for the pin-conflict test. SPI4 is AF5
   on PE2 / PE5 / PE6. */
#define PIN_SPI4_SCK  { GPIOE, 2 }
#define PIN_SPI4_MISO { GPIOE, 5 }
#define PIN_SPI4_MOSI { GPIOE, 6 }
#define PIN_WIFI_CS   { GPIOE, 4 }
#define PIN_WIFI_RST  { GPIOE, 1 }
#define PIN_WIFI_ISR  { GPIOE, 3 }
#define BOARD_WIRING_PINS { PIN_SPI4_SCK, PIN_SPI4_MISO, PIN_SPI4_MOSI, \
                            PIN_WIFI_CS, PIN_WIFI_RST, PIN_WIFI_ISR }

/* ADC1 channels in the core's CE_AN_* order (the H743's ADC1_INPn numbers): the Proteus H7
   analog map (PA7 battery, PC1 TPS, PC0 MAP, PB0 CLT, PC5 IAT, PA5 AFR, PC2, PC3, PA0 aux). */
#define BOARD_ADC_CH { 7, 7, 11, 10, 9, 8, 19, 12, 13, 16 }

#endif
