/* board.h - rusEFI alphaX Silver (hellen/alphax-silver: STM32F4 on the MM100 module, three TLE9104 (BOARD_TLE9104_COUNT 3)).
 * Pin map from rusEFI firmware/config/boards/hellen/alphax-silver/board_configuration.cpp,
 * board.mk, connectors/ and the Hellen MM100 names in hellen_mm100_meta.h / hellen_meta.h,
 * hellen_logic.h, hellen_common.cpp, hellen-common100.mk, hellen_leds_100.cpp, at 4185dc5.
 * Not yet run on a board. Included through board_cfg.h.
 *
 * The injectors, fuel pump, idle, tach, VVT and boost outputs are TLE9104
 * channels on SPI3 (C10 SCK, C11 MISO, C12 MOSI; chip selects A15, B12, E1; RESN B14 and EN B15 are
 * driven high by the board code and shared by the chips, the driver's own pins are Unassigned).
 * Each channel also has a direct input pin on the MCU, which is what rusEFI's driver uses to
 * switch it. The ignition outputs are MCU pins. rusEFI's board assigns no job but injectors and
 * coils (setInjectorPins / setIgnitionPins); the others are left for the user.
 *
 * Outputs as the tune numbers them (the TLE9104 inputs are active low: the platform drives those
 * slots inverted, smart.h CHIP_LOW_ON; the others are active high):
 *    1.. 4  injectors 1..4: TLE9104 #0 direct pins PD3, PA9, PD11, PD10 (rusEFI wires
 *           cylinder 1..4 to OUT_0, OUT_2, OUT_1, OUT_3)
 *    5.. 8  ignition 1..4 (MM100_IGN1..4: PC13 PE5 PE4 PE3)
 *    9      TLE9104 #1 OUT_1 fuel pump relay (connector 5A; direct pin PD15)
 *   10      TLE9104 #1 OUT_2 idle output (6A; PD2)
 *   11      TLE9104 #1 OUT_0 tach output (14A; PA8)
 *   12      TLE9104 #2 OUT_0 VVT1 output (aux X4; PD12)
 *   13      TLE9104 #2 OUT_1 VVT2 output (aux X3; PD14)
 *   14      TLE9104 #2 OUT_3 boost output (aux X2; PA10) */
#ifndef BOARD_H
#define BOARD_H

/* the chip tables need the platform's pin type; clock.c includes this header without it */
#ifdef PIN_NONE
#include "../shared/smart.h"
#endif
#include "../../plat/stm32f4/hellen.h"

#define BOARD_NAME   "alphax-silver"
#define BOARD_NTC_PULLUP 4700   /* setDefaultHellenAtPullUps() (hellenMegaModule): clt/iat/aux temp 4.7k */
#define BOARD_HSE_HZ 8000000u
/* the smart chips this board has, for the size of ce_chips (build.sh reads these lines, ce_chips.h) */
#define CE_CHIPS_N_TLE9104 3
#define CE_CHIPS_HAVE_TLE8888 0
#define CE_CHIPS_HAVE_MC33810 0
#define CE_CHIPS_HAVE_L9779 0
#define CE_CHIPS_HAVE_TLE6240 0

#define BOARD_OUTS { \
    { GPIOD, 3 }, { GPIOA, 9 }, { GPIOD, 11 }, { GPIOD, 10 }, \
    { GPIOC, 13 }, { GPIOE, 5 }, { GPIOE, 4 }, { GPIOE, 3 }, \
    { GPIOD, 15 }, { GPIOD, 2 }, { GPIOA, 8 }, \
    { GPIOD, 12 }, { GPIOD, 14 }, { GPIOA, 10 } }

#define BOARD_SMART_OUTS { \
    { 1, CHIP_TLE9104, 0, 0, 1 }, { 2, CHIP_TLE9104, 0, 2, 1 }, \
    { 3, CHIP_TLE9104, 0, 1, 1 }, { 4, CHIP_TLE9104, 0, 3, 1 }, \
    { 9, CHIP_TLE9104, 1, 1, 1 }, { 10, CHIP_TLE9104, 1, 2, 1 }, \
    { 11, CHIP_TLE9104, 1, 0, 1 }, { 12, CHIP_TLE9104, 2, 0, 1 }, \
    { 13, CHIP_TLE9104, 2, 1, 1 }, { 14, CHIP_TLE9104, 2, 3, 1 } }

/* TLE9104 chips on SPI3: kind, inst, spi, cs, en (EN, B15), rst (RESN, B14), aux1, io[] =
   the MCU pins wired to the chip's IN1..IN4 in channel order (rusEFI direct_io) */
#define BOARD_CHIPS_SPI 3
#define PIN_CHIPS_SCK  { GPIOC, 10 }
#define PIN_CHIPS_MISO { GPIOC, 11 }
#define PIN_CHIPS_MOSI { GPIOC, 12 }
#define BOARD_CHIPS { \
    { CHIP_TLE9104, 0, 3, { GPIOA, 15 }, { GPIOB, 15 }, { GPIOB, 14 }, PIN_NONE, \
      { { GPIOD, 3 }, { GPIOD, 11 }, { GPIOA, 9 }, { GPIOD, 10 }, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE } }, \
    { CHIP_TLE9104, 1, 3, { GPIOB, 12 }, { GPIOB, 15 }, { GPIOB, 14 }, PIN_NONE, \
      { { GPIOA, 8 }, { GPIOD, 15 }, { GPIOD, 2 }, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE } }, \
    { CHIP_TLE9104, 2, 3, { GPIOE, 1 }, { GPIOB, 15 }, { GPIOB, 14 }, PIN_NONE, \
      { { GPIOD, 12 }, { GPIOD, 14 }, PIN_NONE, { GPIOA, 10 }, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE } } }

/* Board-switched controls (board_configuration.cpp InitHardware / OnConfigurationChange), set by the
   tune's boardUse... / boardEn... bits (page 2): temperature pull-up switch MM100_IGN8 (PE6), tach
   pull-up select PWM1 (PD13), Hall 1 / 2 / 3+4 pull-ups IGN5..IGN7 (PE2 PB8 PB9). Until the tune is
   read they have rusEFI's defaults: boardUseTempPullUp on (setupDefaultSensorInputs), the CLT/IAT
   pull-ups in circuit, the others off. The TLE9104 RESN and EN (PB14, PB15) are driven high at
   start-up. */
#define BOARD_CONTROLS(c, W) do { \
        W(GPIOE, 6, CE_B(c, boardUseTempPullUp)); W(GPIOD, 13, CE_B(c, boardSelTachPullUp)); \
        W(GPIOE, 2, CE_B(c, boardEnHall1PullUp)); W(GPIOB, 8, CE_B(c, boardEnHall2PullUp)); \
        W(GPIOB, 9, CE_B(c, boardEnHall34PullUp)); \
    } while (0)
#define BOARD_INIT_HIGH { { GPIOE, 6 }, { GPIOB, 14 }, { GPIOB, 15 } }
#define BOARD_SAFE_LOW { { GPIOD, 13 }, { GPIOE, 2 }, { GPIOB, 8 }, { GPIOB, 9 } }
/* chip selects of the TLE9104s (initPin + setValue(1) in board_init_ext_gpios) and the
   accelerometer CS2 (hellenMegaAccelerometerPreInitCS2Pin, H_SPI1_CS2 = PB7) stay deselected
   from reset */
#define BOARD_SAFE_HIGH { { GPIOA, 15 }, { GPIOB, 12 }, { GPIOE, 1 }, { GPIOB, 7 } }
/* SPI3 bus (enableHellenSpi3), the VR threshold pin (vrThreshold[0] = MM100_OUT_PWM2, PC6: not driven, cefi's
   threshold PWM (ce_vrpwm.h) has no timer on the platform yet), the
   pull-up controls above, the I2C pins of the LPS25 baro (setHellenMMbaro: PB10 SCL, PB11 SDA),
   USART2 (PD5 / PD6, PRIMARY_COMMUNICATION_PORT_USART2) and the board-ID pins (PD8 / PD9) */
#define BOARD_EXTRA_PINS PIN_CHIPS_SCK, PIN_CHIPS_MISO, PIN_CHIPS_MOSI, { GPIOC, 6 }, \
    { GPIOB, 10 }, { GPIOB, 11 }, { GPIOD, 5 }, { GPIOD, 6 }, { GPIOD, 8 }, { GPIOD, 9 },

/* Power management (setHellenMegaEnPin: H144_GP8 = MM100_GP8 = PE10, "Force PWR_EN as TLE9104s
   are powered from +5VA"): high at start-up */
#define PIN_PWR_EN  { GPIOE, 10 }

/* Factory tune (rusEFI: setInline4 = 4 cylinders 1-3-4-2; injectors and coils as above; the
   other jobs are unassigned; MPXH6400 on-board MAP (H144_IN_MAP2)). rusEFI's silver leaves ignitionMode at
   the base's one coil, which would fire one of the four coils wired: this factory tune keeps cefi's wasted
   spark, which fires them all (an engine type starts from one coil, as rusEFI's). Analog front end
   HELLEN_TUNE (hellen.h): 2.0 input divider, 33k/6.8k battery divider, 3.3 V, 4.7k NTC pull-ups. */
#define BOARD_TUNE_DEFAULTS(c) do { \
        int k_; \
        for (k_ = 0; k_ < 12; k_++) { \
            (c)->inj_pin[k_] = 0; \
            (c)->ign_pin[k_] = 0; \
        } \
        for (k_ = 0; k_ < 4; k_++) { \
            (c)->inj_pin[k_] = (p_u8)(1 + k_); \
            (c)->ign_pin[k_] = (p_u8)(5 + k_); \
        } \
        (c)->pin_iacv = 0; (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; \
        (c)->pin_fp = 0; (c)->pin_mainrly = 0; (c)->pin_ac = 0; (c)->pin_fan = 0; \
        (c)->pin_cel = 0; (c)->pin_tach = 0; (c)->pin_ls7 = 0; \
        (c)->map_v0 = 200; (c)->map_p0 = 200; (c)->map_v1 = 4800; (c)->map_p1 = 4000; \
        (c)->tps_v0 = 0; (c)->tps_v1 = 5000; \
        (c)->inj_mode = CE_INJ_SEQ;   /* rusEFI's base (IM_SEQUENTIAL) */ \
        CE_SETB(c, boardUseTempPullUp, 1);   /* setupDefaultSensorInputs() */ \
        HELLEN_TUNE(c, 4700); \
        (c)->adcVcc = 3.0f;    /* rusEFI's default: this board's configuration does not call setHellenAnalogDividers */ \
    } while (0)

/* Inputs. rusEFI's silver sets no trigger input (the user picks one): cefi takes the
   connector's "VR max9924 positive" 24A25A = MM100_IN_CRANK (PB1) as the crank input and leaves
   the cam (MM100_IN_CAM PA6, "VR discrete positive") unset. No software knock (the MM100 has no
   PF7; EFI_SOFTWARE_KNOCK is a mega-module option). */
#define PIN_CRANK   { GPIOB, 1 }
#define PIN_CAM     PIN_NONE

/* SD card on SPI1 (setHellenSdCardSpi1Hardware), CAN (setHellenCan: H176_CAN = PD0 / PD1) */
#define BOARD_SD_SPI 1
#define PIN_SD_SCK  { GPIOB, 3 }
#define PIN_SD_MISO { GPIOB, 4 }
#define PIN_SD_MOSI { GPIOB, 5 }
#define PIN_SD_CS   { GPIOB, 6 }
#define BOARD_CAN   1
#define PIN_CAN_RX  { GPIOD, 0 }
#define PIN_CAN_TX  { GPIOD, 1 }

/* LEDs (hellen_leds_100.cpp, MM100_LED*): rusEFI drives them inverted (LED_PIN_MODE
   OM_INVERTED), low = on */
#define BOARD_LEDS_INVERTED 1
#define PIN_LED_RUN  { GPIOD, 7 }
#define PIN_LED_COMM { GPIOE, 7 }
#define PIN_LED_WARN { GPIOE, 8 }
#define PIN_LED_ERR  { GPIOD, 4 }

/* ADC1 channels in the core's CE_AN_* order: VBAT = VIGN MM100_IN_VBATT (5), TPS
   MM100_IN_TPS_ANALOG (4), MAP H144_IN_MAP2 = on-board MAP (11), CLT MM100_IN_CLT_ANALOG (12),
   IAT MM100_IN_IAT_ANALOG (13), AFR O2S (0; rusEFI assigns none), AUX1 MM100_IN_AUX1 (8), AUX2
   MM100_IN_AUX2 (14), AUX3 MM100_IN_AUX3 (7) */
#define BOARD_ADC_CH { 5, 5, 4, 11, 12, 13, 0, 8, 14, 7 }

/* STATIC_BOARD_ID_ALPHAX_SILVER 0xF000 + 53 (both revisions: board.mk) */
#define BOARD_STATIC_ID 0xF035u

#endif
