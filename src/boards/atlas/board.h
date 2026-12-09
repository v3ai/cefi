/* board.h - rusEFI Atlas, an STM32H743 board (firmware/config/boards/atlas: board.mk,
 * board_configuration.cpp, prepend.txt; rusEFI keeps it disabled: meta-info.env-disabled).
 * Translated from those rusEFI files at 4185dc5, (C) rusEFI contributors, GPL v3.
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
 * That is all of it, so this image is SAFE BY DEFAULT: it declares no engine output and no
 * trigger or switch input. BOARD_OUTS is one unfitted placeholder (port 0, which every pin
 * helper of the platform ignores) and the factory tune assigns no injector, coil or
 * auxiliary output, so on a real Atlas no engine pin is driven from reset. The image gives
 * comms (USB, TunerStudio) and analog logging only; the engine I/O needs the Atlas
 * schematic, and nothing is invented until then. The ADC channels below only give the
 * analog scan pins to read (analog mode is high impedance and cannot fight another chip's
 * output); they are the Proteus H7 analog pins and are NOT a claim about Atlas's connector.
 * SD card, CAN and knock are left out: rusEFI configures none of them for Atlas.
 * Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "atlas"
/* rusEFI measures the crystal at boot (no STM32_HSECLK in board.mk); so does cefi, this is
   only used if the measurement fails (assumed: the Proteus's 8 MHz) */
#define BOARD_HSE_HZ 8000000u

/* no engine outputs: one unfitted placeholder, so the table is not empty (the host test
   board_check.h accepts it because of BOARD_NO_ENGINE_IO) */
#define BOARD_NO_ENGINE_IO 1
#define BOARD_OUTS { PIN_NONE }

/* Factory tune: nothing assigned, so a tune that is loaded cannot fire anything either */
#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 12; k_++) { \
            (c)->inj_pin[k_] = 0; \
            (c)->ign_pin[k_] = 0; \
        } \
        (c)->pin_fp = 0; (c)->pin_fan = 0; (c)->pin_mainrly = 0; \
        (c)->pin_iacv = 0; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_ac = 0; (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
    } while (0)

/* inputs: none (rusEFI leaves the trigger and cam Unassigned) */
#define PIN_CRANK   PIN_NONE
#define PIN_CAM     PIN_NONE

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

/* ADC1 channels in the core's CE_AN_* order (the H743's ADC1_INPn numbers): stand-ins, the
   Proteus H7 analog pins (PA7 battery, PC1 TPS, PC0 MAP, PB0 CLT, PC5 IAT, PA5 AFR, PC2,
   PC3, PA0 aux), analog mode only. */
#define BOARD_ADC_CH { 7, 7, 11, 10, 9, 8, 19, 12, 13, 16 }

#endif
