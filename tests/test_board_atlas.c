/* test_board_atlas.c - the Atlas (STM32H743) board header: factory tune, no pin used twice,
 * rusEFI's own Atlas wiring (SPI4 and the WiFi module on PE1..PE6) on pins that carry those
 * signals and clash with nothing, and that rusEFI's "no LEDs" is kept */
#define BOARD_ADC_MAX 19u
/* a safe-by-default board: board_check.h expects only the unfitted placeholder output (the
   header defines the same macro; it must be known before board_check.h's functions) */
#define BOARD_NO_ENGINE_IO 1
#include "board_check.h"
#include "../src/boards/atlas/board.h"
#include "board_check_post.h"
#include "board_check_wiring.h"
#include "../src/plat/stm32h7/adc_pin.h"

void test_board_atlas(void)
{
    static const pin adc1[] = H743_ADC1_PINS;
    static const pin outs[] = BOARD_OUTS;
    /* the Proteus H7 analog map (the same pins as the Proteus F4 header) */
    static const pin want[10] = {
        { GPIOA, 7 }, { GPIOA, 7 }, { GPIOC, 1 }, { GPIOC, 0 }, { GPIOB, 0 },
        { GPIOC, 5 }, { GPIOA, 5 }, { GPIOC, 2 }, { GPIOC, 3 }, { GPIOA, 0 }
    };
    static const unsigned char adc[] = BOARD_ADC_CH;
    static const pin sck = PIN_SPI4_SCK, miso = PIN_SPI4_MISO, mosi = PIN_SPI4_MOSI;
    static const pin cs = PIN_WIFI_CS, rst = PIN_WIFI_RST, isr = PIN_WIFI_ISR;
    int i, j;

    BOARD_CHECK();
    BOARD_WIRING_CHECK();
    BOARD_EXTI_CHECK();
    for (i = 0; i < 10; i++) {
        CHECK(adc[i] >= 2u && adc[i] < 20u);
        CHECK(same_pin(adc1[adc[i]], want[i]));
        for (j = 0; j < N_OF(outs); j++)
            CHECK(!same_pin(adc1[adc[i]], outs[j]));
    }
    /* rusEFI board_configuration.cpp: spi4 SCK PE2, MISO PE5, MOSI PE6; WiFi CS PE4, reset
       PE1, interrupt PE3 */
    CHECK(sig_ok("SPI4_SCK", sck) && sck.port == GPIOE && sck.bit == 2u);
    CHECK(sig_ok("SPI4_MISO", miso) && miso.port == GPIOE && miso.bit == 5u);
    CHECK(sig_ok("SPI4_MOSI", mosi) && mosi.port == GPIOE && mosi.bit == 6u);
    CHECK(cs.port == GPIOE && cs.bit == 4u);
    CHECK(rst.port == GPIOE && rst.bit == 1u);
    CHECK(isr.port == GPIOE && isr.bit == 3u);
    /* no LEDs, no knock, no CAN and no SD card are named for Atlas by rusEFI */
#ifdef PIN_LED_RUN
    CHECK(0);
#endif
#ifdef PIN_KNOCK
    CHECK(0);
#endif
#if defined(BOARD_CAN) || defined(BOARD_SD_SPI)
    CHECK(0);
#endif
    {
        static ce_cfg c;
        p_u8 aux[CE_NAUX_PINS];
        int k;

        ce_cfg_defaults(&c);
        BOARD_TUNE_DEFAULTS(&c);
        /* safe by default: one unfitted placeholder output, nothing assigned by the factory
           tune, no trigger input (rusEFI leaves all of them Unassigned for Atlas) */
        EQ(N_OF(outs), 1);
        CHECK(outs[0].port == 0UL);
        for (k = 0; k < CE_MAXCYL; k++) {
            EQ(c.inj_pin[k], 0);
            EQ(c.ign_pin[k], 0);
        }
        ce_cfg_aux_pins(&c, aux);
        for (k = 0; k < CE_NAUX_PINS; k++)
            EQ(aux[k], 0);
        EQ(c.pin_tach, 0);
        {
            static const pin crank = PIN_CRANK, cam = PIN_CAM;
            CHECK(crank.port == 0UL && cam.port == 0UL);
        }
    }
}
