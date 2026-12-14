/* board.h - rusEFI m74_9: Itelma M74.9 ECU (AT32F435ZMT7, 8 MHz crystal) with an ST L9779
 * engine driver and a TLE9201 throttle bridge. Pin map from rusEFI
 * firmware/config/boards/m74_9/{board_configuration.cpp,board.mk,readme.md,efifeatures.h}
 * at 4185dc5.
 *
 * What cefi does and does not do on this board:
 *  - The L9779 drives the injectors and ignition pre-drivers, each by the logical AND of
 *    an SPI control bit and a direct input pin of the MCU. cefi switches the direct input
 *    pins (outputs 1..11 below, rusEFI's L9779_DIRECT_DRIVE_MASK 0x7FF); it does not yet
 *    set the SPI bits (the L9779 driver, PARITY drivers row 3, is another item), so the
 *    outputs only move once the chip has been enabled over SPI (SPI1: SCK PE13, MISO PE14,
 *    MOSI PE15, chip select PE12). The relay, fan and fuel pump drivers (OUT13 ..) are
 *    SPI-only and cannot be reached.
 *  - The board has no USB wired out (board.mk, efifeatures.h), so the tuner link has no
 *    transport yet (rusEFI uses UDS over CAN, EFI_UDS); BOARD_NO_USB.
 *  - ETB: TLE9201 PWM PB14, DIR PB15, DIS inverted on PB13 (high enables the bridge); cefi
 *    has no throttle body control yet; the pins are held low (bridge disabled).
 *  - rusEFI leaves CLT, IAT, MAP, AFR and battery inputs as todo; cefi reads PA0 (a
 *    floating pin) for VBAT, VIGN, MAP, CLT, IAT and AFR. So until the board gets real
 *    inputs the core sees an arbitrary battery voltage (dead-time correction, low-voltage
 *    handling) and arbitrary coolant/air/MAP values; the sensor-fault checks may or may
 *    not trip. This board is not usable for running an engine as it stands.
 * Not yet run on a board (docs/AT32F435.md). Included through board_cfg.h. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_NAME   "m74_9"
#define BOARD_HSE_HZ 8000000u
#define BOARD_FLASH_KB 4032u
#define BOARD_NO_USB 1

/* outputs as the tune numbers them: the L9779's direct input pins (l9779_cfg.direct_gpio)
    1..4 OUT1..4 on IN1..IN4  PE8, PE9, PE10, PE11   (rusEFI injectors 1..4: L9779_OUT_1..4)
    5..8 IGN1..4 pre-drivers  PF12, PF13, PF14, PF15 (rusEFI ignition 1..4: L9779_IGN_1..4)
    9 OUT5 (IN5) PG5 (EVAP solenoid), 10 OUT6 (IN6) PG6 and 11 OUT7 (IN7) PG7 (O2 heaters) */
#define BOARD_OUTS { \
    { GPIOE, 8 }, { GPIOE, 9 }, { GPIOE, 10 }, { GPIOE, 11 }, \
    { GPIOF, 12 }, { GPIOF, 13 }, { GPIOF, 14 }, { GPIOF, 15 }, \
    { GPIOG, 5 }, { GPIOG, 6 }, { GPIOG, 7 } }

/* Factory tune: 4 cylinders, cylinder n on injector n and coil n (rusEFI: firing order
   1-3-4-2, wasted spark, sequential); nothing on the other outputs. */
#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 4; k_++) { \
            (c)->inj_pin[k_] = (p_u8)(1 + k_); \
            (c)->ign_pin[k_] = (p_u8)(5 + k_); \
        } \
        (c)->pin_iacv = 0; (c)->pin_fp = 0; (c)->pin_mainrly = 0; (c)->pin_fan = 0; \
        (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; (c)->pin_ac = 0; \
        (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
    } while (0)

/* more pins to hold low from reset: the TLE9201 throttle bridge (PB13 DIS enable, PB14
   PWM, PB15 DIR) */
#define BOARD_SAFE_LOW { { GPIOB, 13 }, { GPIOB, 14 }, { GPIOB, 15 } }

/* inputs: rusEFI triggerInputPins[0] PF8, camInputs[0] PB9 */
#define PIN_CRANK   { GPIOF, 8 }    /* EXTI8 */
#define PIN_CAM     { GPIOB, 9 }    /* EXTI9 */

/* CAN1: rusEFI canRxPin PG0, canTxPin PG1 */
#define BOARD_CAN   1
#define PIN_CAN_RX  { GPIOG, 0 }
#define PIN_CAN_TX  { GPIOG, 1 }

/* no LEDs (rusEFI: all unassigned) */

/* ADC1 channels in the core's CE_AN_* order. rusEFI: TPS1 EFI_ADC_12 / 13 (PC2 / PC3),
   pedal EFI_ADC_10 / 11 (PC0 / PC1); CLT and IAT are on ADC3 (PF5, PF6, not scanned by
   cefi), MAP, VBAT and the divider are todo in rusEFI. VBAT, VIGN, MAP, CLT, IAT, AFR:
   placeholder PA0 (floating; see the header comment for the effect). TPS PC2; AUX1 PC3 (TPS 2), AUX2 PC0 and AUX3 PC1 (pedal). */
#define BOARD_ADC_CH { 0, 0, 12, 0, 0, 0, 0, 13, 10, 11 }

#endif
