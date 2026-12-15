/* test_board_microrusefi_f4.c - the microRusEFI F4 board (mre_f4): factory tune, pin map,
 * TLE8888 / ETB wiring. The expected pins are rusEFI's (microrusefi/board_configuration.cpp,
 * mre_meta.h, board.mk, the TLE8888 table of hw_layer/smart_gpio.cpp), resolved by hand. */
#include "board_check.h"
#include "../src/boards/microrusefi-f4/board.h"
/* the engine presets refused on this board (board_check_post.h): Sachs: the board injects simultaneously, a two-stroke needs sequential injection */
#define BOARD_ETYPE_REFUSED { 1, 7, 8, 29, 77, 90, 98 }
#include "board_check_post.h"
#include "board_check_smart.h"

/* the TLE8888 channel (rusEFI Gpio::TLE8888_PIN_n) behind a tune output slot, 0 = none */
static int mre_ch(const board_smart_out *sm, int n, int slot)
{
    int i;
    for (i = 0; i < n; i++)
        if (sm[i].slot == slot)
            return sm[i].ch;
    return 0;
}

void test_board_microrusefi_f4(void)
{
    static const pin outs[] = BOARD_OUTS;
    static const board_smart_out sm[] = BOARD_SMART_OUTS;
    static const board_chip chips[] = BOARD_CHIPS;
    static const board_etb etbs[] = BOARD_ETBS;
    static const pin shigh[] = BOARD_SAFE_HIGH;
    static const p_s16 ntc[16] = HELLEN_NTC_MV_2700;
    static const pin p_crank = PIN_CRANK, p_cam = PIN_CAM, p_knock = PIN_KNOCK;
    static const pin x_crank = { GPIOC, 6 }, x_cam = { GPIOA, 5 }, x_knock = { GPIOA, 3 };
    static const pin sd_cs = PIN_SD_CS, can_rx = PIN_CAN_RX, can_tx = PIN_CAN_TX;
    static const unsigned char adc[] = BOARD_ADC_CH;
    static ce_cfg c;
    int k;

    BOARD_CHECK();
    BOARD_CHECK_WIRING();
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    EQ(c.tle8888spiDevice, 1);
    {
        /* a year preset without the board's hook keeps the chip settings (the chips area) as they are; the button's
           preset (with the hook) gives them their board values back, as rusEFI's reset does, undoing a user's edit */
        static ce_cfg py;
        for (k = 1; k <= CE_NPRESETS; k++) {
            py = c;
            EQ(ce_cfg_preset(&py, k), 1);
            EQ(py.tle8888spiDevice, 1);
            py = c;
            py.tle8888spiDevice = 2;
            py.mc33810Nomi = 20;
            CE_SETB(&py, verboseTLE8888, 1);
            EQ(ce_cfg_preset_board(&py, k, board_part_), 1);
            EQ(py.tle8888spiDevice, 1);
            EQ(py.mc33810Nomi, c.mc33810Nomi);
            EQ(CE_B(&py, verboseTLE8888), CE_B(&c, verboseTLE8888));
            py = c;
            py.tle8888spiDevice = 2;
            EQ(ce_cfg_preset(&py, k), 1);
            EQ(py.tle8888spiDevice, 2);
        }
    }
    /* the TLE8888: inputs active high, frames LSB first, TLE8888_PIN_1 is the driver's channel 0 */
    CHECK(!CHIP_LOW_ON(CHIP_TLE8888) && CHIP_LSB_FIRST(CHIP_TLE8888));
    EQ(CHIP_PIN(CHIP_TLE8888, 24), 23);
    EQ(N_OF(outs), 24);
    /* MRE_INJ_1..4 = TLE8888_PIN_1..4, direct pins PE14..PE11 */
    for (k = 0; k < 4; k++) {
        EQ(c.inj_pin[k], 1 + k);
        EQ(mre_ch(sm, N_OF(sm), c.inj_pin[k]), 1 + k);
        EQ(outs[c.inj_pin[k] - 1].port, GPIOE);
        EQ(outs[c.inj_pin[k] - 1].bit, 14 - k);
    }
    /* ignitionPins = D4 D3 D2 D1 */
    for (k = 0; k < 4; k++) {
        EQ(outs[c.ign_pin[k] - 1].port, GPIOD);
        EQ(outs[c.ign_pin[k] - 1].bit, 4 - k);
    }
    EQ(c.inj_pin[4], 0);
    EQ(c.ign_pin[4], 0);
    /* idle.solenoidPin = MRE_LS_2 = TLE8888_PIN_5, fuelPumpPin = MRE_GPOUT_1 = _21,
       fanPin = MRE_GPOUT_2 = _22 */
    EQ(mre_ch(sm, N_OF(sm), c.pin_iacv), 5);
    EQ(mre_ch(sm, N_OF(sm), c.pin_fp), 21);
    EQ(mre_ch(sm, N_OF(sm), c.pin_fan), 22);
    /* nothing else is assigned (the main relay is the TLE8888's own) */
    EQ(c.pin_vvt, 0);
    EQ(c.pin_boost, 0);
    EQ(c.pin_alt, 0);
    EQ(c.pin_mainrly, 0);
    EQ(c.pin_ac, 0);
    EQ(c.pin_cel, 0);
    EQ(c.pin_tach, 0);
    /* MRE_LS_1 = _6 (VVT, connector 7); GP out 3 / 4 = _23 / _24 have no MCU pin */
    EQ(mre_ch(sm, N_OF(sm), 10), 6);
    CHECK(outs[12].port == 0UL && outs[13].port == 0UL);
    EQ(mre_ch(sm, N_OF(sm), 13), 23);
    EQ(mre_ch(sm, N_OF(sm), 14), 24);
    /* MRE_AV9_REUSE = PB1; connector pins 13 / 14 = D6 / D7 */
    EQ(outs[14].port, GPIOB);
    EQ(outs[14].bit, 1);
    EQ(outs[15].port, GPIOD);
    EQ(outs[15].bit, 6);
    EQ(outs[16].port, GPIOD);
    EQ(outs[16].bit, 7);
    /* ignition and injection modes, cylinders, firing order 1-3-4-2 */
    EQ(c.ign_mode, CE_IGN_COP);
    EQ(c.inj_mode, CE_INJ_SIMUL);
    EQ(c.cylinders, 4);
    EQ(c.firing_order[0], 1);
    EQ(c.firing_order[1], 3);
    EQ(c.firing_order[2], 4);
    EQ(c.firing_order[3], 2);
    /* inputs: triggerInputPins[0] = C6, camInputs[0] = A5, knock PA3 on ADC3 channel 3 */
    CHECK(same_pin(p_crank, x_crank));
    CHECK(same_pin(p_cam, x_cam));
    CHECK(same_pin(p_knock, x_knock));
    EQ(BOARD_KNOCK_CH, 3u);
    CHECK(p_crank.bit != p_cam.bit);       /* different EXTI lines */
    /* analog front end: analogInputDividerCoefficient 16.8 / 10, vbattDividerCoeff 8.232, 3.3 V,
       2.7k pull-ups on CLT / IAT */
    EQ(c.an_div, 1680);
    EQ(c.vbat_div, 8232);
    EQ(c.vref, 3300);
    FLT_EQ(c.adcVcc, 3.3f);           /* microrusefi board configuration */
    EQ(BOARD_NTC_PULLUP, 2700);
    for (k = 0; k < 16; k++) {
        EQ(c.clt_mv[k], ntc[k]);
        EQ(c.iat_mv[k], ntc[k]);
    }
    /* ADC: vbatt EFI_ADC_11, TPS _13, MAP _10, CLT _0, IAT _1, AFR _14 */
    EQ(adc[0], 11);
    EQ(adc[1], 11);
    EQ(adc[2], 13);
    EQ(adc[3], 10);
    EQ(adc[4], 0);
    EQ(adc[5], 1);
    EQ(adc[6], 14);
    /* TLE8888 on SPI1: chip select PD5 (held high from reset), ignition enable PD10, injector
       enable PD11 */
    EQ(N_OF(chips), 1);
    EQ(chips[0].kind, CHIP_TLE8888);
    EQ(chips[0].spi, 1);
    EQ(chips[0].cs.port, GPIOD);
    EQ(chips[0].cs.bit, 5);
    EQ(chips[0].en.port, GPIOD);
    EQ(chips[0].en.bit, 10);
    EQ(chips[0].aux1.port, GPIOD);
    EQ(chips[0].aux1.bit, 11);
    /* the board data through the platform's wire builder (CHIP_WIRE_FILL) to the driver, as rusEFI's smart_gpio.cpp
       tle8888_cfg: IN1..IN4 drive OUT1..OUT4 and the remappable IN9..IN12 (PE10..PE7, the board's io[4..7], the driver's
       inputs 8..11) are mapped to OUT5, OUT6, OUT21, OUT22; IN5..IN8 (ignition) are not wired (BOARD_CHECK_WIRING ran it) */
    EQ(CHIP_IO_INPUT(CHIP_TLE8888, 4), 8u);
    EQ(CHIP_INPUT_IO(CHIP_TLE8888, 11), 7);
    EQ(CHIP_INPUT_IO(CHIP_TLE8888, 5), -1);
    EQ(bw_chips.tle8888.drv, CE_TLE8888_READY);
    EQ(bw_chips.tle8888.o_direct_mask, 0x30003Fu);
    EQ(bw_chips.tle8888.InConfig[0], 0);
    EQ(bw_chips.tle8888.InConfig[1], 1);
    EQ(bw_chips.tle8888.InConfig[2], 16);
    EQ(bw_chips.tle8888.InConfig[3], 17);
    /* setupTLE9201(C7, A8, C8) */
    EQ(N_OF(etbs), 1);
    EQ(etbs[0].pwm.port, GPIOC);
    EQ(etbs[0].pwm.bit, 7);
    EQ(etbs[0].dir.port, GPIOA);
    EQ(etbs[0].dir.bit, 8);
    EQ(etbs[0].dis.port, GPIOC);
    EQ(etbs[0].dis.bit, 8);
    /* CAN: canTxPin B6, canRxPin B12 (CAN2); SD card on SPI2 with CS E15 */
    EQ(BOARD_CAN, 2);
    EQ(BOARD_SD_SPI, 2);
    EQ(sd_cs.port, GPIOE);
    EQ(sd_cs.bit, 15);
    EQ(can_rx.port, GPIOB);
    EQ(can_rx.bit, 12);
    EQ(can_tx.port, GPIOB);
    EQ(can_tx.bit, 6);
    /* active-high LEDs; only the TLE8888 chip select is held high, no board-switched pull-up */
#ifdef BOARD_LEDS_INVERTED
    CHECK(BOARD_LEDS_INVERTED == 0);
#endif
    EQ(N_OF(shigh), 1);
#ifdef BOARD_INIT_HIGH
    CHECK(0);
#endif
    EQ(BOARD_STATIC_ID, 0xF000u + 28u);
}
