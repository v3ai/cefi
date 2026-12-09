/* board.h - rusEFI Subaru EG33 ECU (subaru_eg33, meta-info-subaru_eg33_f7.env: STM32F767,
 * 2 MB flash). Pin map from rusEFI firmware/config/boards/subaru_eg33/board_configuration.cpp,
 * board_io.h, board.mk, efifeatures.h and connectors/, at 4185dc5. Not yet run on a board.
 * Included through board_cfg.h.
 *
 * Eight injectors and eight coil pre-drivers through two MC33810 chips on SPI5 (their direct
 * input pins are MCU pins, listed below), a TLE6240 (16 low-side outputs, SPI4 chip select
 * PE15) for the fan, tach, fuel pump, MIL, idle solenoids and A/C relay, and an MC33972
 * (22 switch inputs, SPI4 chip select PE10) for the A/C switch and the rest.
 *
 * Outputs as the tune numbers them (all active high), cylinder order of rusEFI's EG33
 * defaults:
 *    1.. 8  injectors 1..8: MC33810 #0 OUT_0..3 = injectors 1, 3, 5, 7 and
 *           MC33810 #1 OUT_0..3 = injectors 2, 4, 6, 8 (direct pins PI6 PE3 PI5 PE4 PI4 PE5 PB9 PE6)
 *    9..16  coils 1..8: coil 1 = #1 GD_3, 2 = #1 GD_2, 3 = #0 GD_1, 4 = #0 GD_0, 5 = #0 GD_3,
 *           6 = #1 GD_1, 7 = #0 GD_2, 8 = #1 GD_0 (direct pins PC13 PC14 PB4 PB3 PB8 PC15 PB5 PI9)
 *   17..23  TLE6240 (SPI only, no MCU pin): PIN_1 fan, PIN_2 tach, PIN_5 fuel pump,
 *           PIN_7 MIL, PIN_11 idle solenoid, PIN_12 second idle solenoid, PIN_15 A/C relay */
#ifndef BOARD_SUBARU_EG33_H
#define BOARD_SUBARU_EG33_H

#include "../shared/smart.h"

#define BOARD_NAME   "subaru-eg33"
#define BOARD_HSE_HZ 8000000u
/* the LEDs are inverted (LED_PIN_MODE=OM_INVERTED in board.mk) */
#define BOARD_LEDS_INVERTED 1

#define BOARD_OUTS { \
    { GPIOI, 6 }, { GPIOE, 3 }, { GPIOI, 5 }, { GPIOE, 4 }, \
    { GPIOI, 4 }, { GPIOE, 5 }, { GPIOB, 9 }, { GPIOE, 6 }, \
    { GPIOC, 13 }, { GPIOC, 14 }, { GPIOB, 4 }, { GPIOB, 3 }, \
    { GPIOB, 8 }, { GPIOC, 15 }, { GPIOB, 5 }, { GPIOI, 9 }, \
    PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE }

/* slot, kind, chip, channel, direct */
#define BOARD_SMART_OUTS { \
    { 1, CHIP_MC33810, 0, 0, 1 }, { 2, CHIP_MC33810, 1, 0, 1 }, \
    { 3, CHIP_MC33810, 0, 1, 1 }, { 4, CHIP_MC33810, 1, 1, 1 }, \
    { 5, CHIP_MC33810, 0, 2, 1 }, { 6, CHIP_MC33810, 1, 2, 1 }, \
    { 7, CHIP_MC33810, 0, 3, 1 }, { 8, CHIP_MC33810, 1, 3, 1 }, \
    { 9, CHIP_MC33810, 1, 7, 1 }, { 10, CHIP_MC33810, 1, 6, 1 }, \
    { 11, CHIP_MC33810, 0, 5, 1 }, { 12, CHIP_MC33810, 0, 4, 1 }, \
    { 13, CHIP_MC33810, 0, 7, 1 }, { 14, CHIP_MC33810, 1, 5, 1 }, \
    { 15, CHIP_MC33810, 0, 6, 1 }, { 16, CHIP_MC33810, 1, 4, 1 }, \
    { 17, CHIP_TLE6240, 0, 1, 0 }, { 18, CHIP_TLE6240, 0, 2, 0 }, \
    { 19, CHIP_TLE6240, 0, 5, 0 }, { 20, CHIP_TLE6240, 0, 7, 0 }, \
    { 21, CHIP_TLE6240, 0, 11, 0 }, { 22, CHIP_TLE6240, 0, 12, 0 }, \
    { 23, CHIP_TLE6240, 0, 15, 0 } }

/* the chips. MC33810 #0 "odd" (schematic DA3): SPI5, CS PF1, EN PI7 (shared by both chips),
   SCK PF7; #1 "even" (DA22): CS PF2. TLE6240 on SPI4 (SCK PE12, MISO PE13, MOSI PE14), CS PE15
   (open drain, tle6240_csPinMode); MC33972 on SPI4, CS PE10. SPI5: SCK PF7, MISO PF8, MOSI PF9 */
#define BOARD_CHIPS { \
    { CHIP_MC33810, 0, 5, { GPIOF, 1 }, { GPIOI, 7 }, PIN_NONE, { GPIOF, 7 }, \
      { { GPIOI, 6 }, { GPIOI, 5 }, { GPIOI, 4 }, { GPIOB, 9 }, \
        { GPIOB, 3 }, { GPIOB, 4 }, { GPIOB, 5 }, { GPIOB, 8 } } }, \
    { CHIP_MC33810, 1, 5, { GPIOF, 2 }, PIN_NONE, PIN_NONE, { GPIOF, 7 }, \
      { { GPIOE, 3 }, { GPIOE, 4 }, { GPIOE, 5 }, { GPIOE, 6 }, \
        { GPIOI, 9 }, { GPIOC, 15 }, { GPIOC, 14 }, { GPIOC, 13 } } }, \
    { CHIP_TLE6240, 0, 4, { GPIOE, 15 }, PIN_NONE, PIN_NONE, PIN_NONE, \
      { PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE } }, \
    { CHIP_MC33972, 0, 4, { GPIOE, 10 }, PIN_NONE, PIN_NONE, PIN_NONE, \
      { PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE, PIN_NONE } } }

/* SPI4 and SPI5 bus pins; the optional display SPI2 (PI1 SCK, PI2 MISO, PI3 MOSI); the
   knock IC clock out PA8 and hold / test PH8 / PH9; the trigger simulator test pads PH2 / PH3;
   the bluetooth / wifi serial PE0 / PE1 */
#define BOARD_EXTRA_PINS { GPIOE, 12 }, { GPIOE, 13 }, { GPIOE, 14 }, { GPIOF, 8 }, \
    { GPIOF, 9 }, { GPIOI, 1 }, { GPIOI, 2 }, { GPIOI, 3 }, { GPIOA, 8 }, { GPIOH, 8 }, \
    { GPIOH, 9 }, { GPIOH, 2 }, { GPIOH, 3 }, { GPIOE, 0 }, { GPIOE, 1 },

/* Factory tune (setSubaruEG33Defaults): 6 cylinders 1-6-3-2-5-4, 3.3 l, coil on plug, sequential
   injection; fan, tach, fuel pump, MIL, idle solenoid, second idle solenoid and A/C relay on
   TLE6240 outputs as rusEFI wires them (the second solenoid is on the spare slot). The ADC
   reference is 2.5 V on this board (efifeatures.h ADC_VCC): the tune's vref field starts at
   3.0 V, so the 2.5 / 3.3 ratio is folded into the dividers (1.56 -> 1.182, 11 -> 8.333).
   Coolant: rusEFI sets clt.config.bias_resistor = 1000 (1k pull-up to 5 V). Deviation: the
   table below is rusEFI's common NTC curve (setCommonNTCSensorParameters(): -20 C 18000
   ohm, 23.8889 C 2100 ohm, 120 C 100 ohm) at 5 V through 1000 ohm, built like
   HELLEN_NTC_MV_2700 / _4700 in plat/stm32f4/hellen.h (rusEFI's own default CLT curve
   extrapolates to nonsense outside 0..50 C). The car has no IAT sensor: deviation, the
   IAT input reads the coolant channel (BOARD_ADC_CH) so it is a defined, plausible value
   instead of a floating pin, with the same curve. */
#define SUBARU_NTC_T { 1500, 1300, 1150, 1000, 900, 800, 700, 600, 500, 400, 300, 200, \
                       100, 0, -200, -400 }
#define SUBARU_NTC_MV_1000 { 244, 367, 507, 711, 894, 1126, 1415, 1765, 2174, 2628, 3102, \
                             3562, 3971, 4307, 4737, 4921 }
#define BOARD_TUNE_DEFAULTS(c) do { \
        static const p_s16 ntc_t_[16] = SUBARU_NTC_T; \
        static const p_s16 ntc_mv_[16] = SUBARU_NTC_MV_1000; \
        int j_; \
        int k_; \
        for (j_ = 0; j_ < 16; j_++) { \
            (c)->clt_mv[j_] = ntc_mv_[j_]; \
            (c)->clt_t[j_] = ntc_t_[j_]; \
            (c)->iat_mv[j_] = ntc_mv_[j_]; \
            (c)->iat_t[j_] = ntc_t_[j_]; \
        } \
        for (k_ = 0; k_ < 8; k_++) { \
            (c)->inj_pin[k_ % 12] = (p_u8)(1 + k_); \
            (c)->ign_pin[k_ % 12] = (p_u8)(9 + k_); \
        } \
        (c)->cylinders = 6; (c)->displacement_cc = 3300; \
        (c)->firing_order[0] = 1; (c)->firing_order[1] = 6; (c)->firing_order[2] = 3; \
        (c)->firing_order[3] = 2; (c)->firing_order[4] = 5; (c)->firing_order[5] = 4; \
        (c)->firing_order[6] = 0; (c)->firing_order[7] = 0; \
        (c)->ign_mode = CE_IGN_COP; (c)->inj_mode = CE_INJ_SEQ; \
        (c)->pin_fan = 17; (c)->pin_tach = 18; (c)->pin_fp = 19; (c)->pin_cel = 20; \
        (c)->pin_iacv = 21; (c)->pin_ls7 = 22; (c)->pin_ac = 23; \
        (c)->pin_vvt = 0; (c)->pin_boost = 0; (c)->pin_alt = 0; (c)->pin_mainrly = 0; \
        (c)->an_div = 1182; (c)->vbat_div = 8333; \
    } while (0)

/* inputs: rusEFI triggerInputPins[0] = PH12 (the camshaft, "always trigger #1"),
   triggerInputPins[1] = PH10 (crank position #1). cefi's two inputs are in the same order. */
#define PIN_CRANK   { GPIOH, 12 }       /* EXTI12 */
#define PIN_CAM     { GPIOH, 10 }       /* EXTI10 */

#define BOARD_CAN   1
#define PIN_CAN_RX  { GPIOD, 0 }
#define PIN_CAN_TX  { GPIOD, 1 }
/* the SD card is on SDIO, which the platform does not drive: no BOARD_SD_SPI */

/* LEDs: getCommsLedPin PG6 (LD1, green), getRunningLedPin PG8 (LD3, yellow),
   LED_CRITICAL_ERROR_BRAIN_PIN PG7; no warning LED */
#define PIN_LED_RUN  { GPIOG, 8 }
#define PIN_LED_COMM { GPIOG, 6 }
#define PIN_LED_WARN PIN_NONE
#define PIN_LED_ERR  { GPIOG, 7 }

/* ADC1: VBAT = VIGN EFI_ADC_6 (PA6, 10k + 1k divider); TPS EFI_ADC_12 (PC2); MAP EFI_ADC_10
   (PC0, reserved; the stock car has none); CLT EFI_ADC_14 (PC4, 1k pull-up); IAT: rusEFI has
   none; deviation: it reads channel 14 too (the PA5 / PA4 "n.u." pins of board_io.h would
   float); AFR: none, channel 14 likewise (the factory lambda source is CAN, not read);
   AUX3 the MAF EFI_ADC_3 (PA3): cefi's core reads the MAF only from CE_AN_AUX3
   (ce_engine.c), so the MAF is on AUX3 and the ignition current sensors PA1 / PA2 (EFI_ADC_1 /
   2) are on AUX1 / AUX2 (a deviation in slot order only). The knock IC output is PA7
   (channel 7), not read here.
   The default tune stays on speed density (load_mode 0) and its MAP slot reads PC0, which is an
   unpopulated input on this board (rusEFI: map.sensor.hwChannel = EFI_ADC_NONE): until the EG33
   preset is applied the load reads a floating pin. rusEFI's setSubaruEG33Defaults runs
   LM_REAL_MAF, i.e. load_mode = CE_LOAD_MAF plus a MAF curve (maf_mv / maf_gs), and sets
   useLinearCltSensor = true (a linear CLT curve, a further deviation from the NTC table above,
   which stays the board default): all three belong to the EG33 engine preset. */
#define BOARD_ADC_CH { 6, 6, 12, 10, 14, 14, 14, 1, 2, 3 }

/* STATIC_BOARD_ID_SUBARU_EG33_F7 0xF000 + 37 */
#define BOARD_STATIC_ID 0xF025u

#endif
