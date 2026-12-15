/* test_at32.c - the Artery AT32F435 platform arithmetic (src/core/ce_at32.c): device
 * table, flash geometry and tune region, clock plan, ADC divider, CAN timing, USART
 * divider and reset cause. The reset cause cases are those of rusEFI's
 * unit_tests/tests/controllers/test_at32_port.cpp (At32ResetCause), at 4185dc5; the
 * ADC divider cases are the encodings rusEFI's unit_tests/at32_adc/test_at32_adc_dma.py
 * checks against ChibiOS (divisor = code + 2). The rest has no rusEFI test: the values
 * are worked out by hand from the AT32F435 limits (see the comments). */
#include "t.h"
#include "ce_at32.h"
#include "ce_cbus.h"

static void pll_case(p_u32 hse, p_u32 want, p_u32 ms, p_u32 ns, p_u32 fp, p_u32 sys, p_u32 usb_div)
{
    ce_at32_pll p;
    EQ(ce_at32_pll_plan(hse, want, &p), 0);
    EQ(p.ms, ms);
    EQ(p.ns, ns);
    EQ(p.fp, fp);
    EQ(p.sys_hz, sys);
    EQ(p.usb_div, usb_div);
    CHECK(p.in_hz >= 2000000u && p.in_hz <= 16000000u);
    CHECK(p.vco_hz >= 500000000u && p.vco_hz <= 1200000000u);
    CHECK(p.apb_hz <= CE_AT32_PCLK_MAX);
    t_mix_u32(p.ms);
    t_mix_u32(p.ns);
    t_mix_u32(p.fp);
    t_mix_u32(p.sys_hz);
    t_mix_u32(p.usb_hz);
}

static void flash_case(p_u32 kb, p_u32 sector, p_u32 b1, p_u32 b2, p_u32 tune_off, int tune_bank,
                       p_u32 tune_sector)
{
    ce_at32_flash g;
    p_u32 off, sec;
    int bank;

    EQ(ce_at32_flash_geom(kb, &g), 0);
    EQ(g.sector, sector);
    EQ(g.bank_bytes[0], b1);
    EQ(g.bank_bytes[1], b2);
    EQ(ce_at32_flash_total(&g), b1 + b2);
    /* the tune area is the last 128 KB */
    EQ(ce_at32_tune_region(&g, 131072u, &off), 0);
    EQ(off, tune_off);
    EQ(ce_at32_flash_locate(&g, off, &bank, &sec), 0);
    EQ(bank, tune_bank);
    EQ(sec, tune_sector);
    /* its first and last byte lie in the flash, the byte after it does not */
    EQ(ce_at32_flash_locate(&g, off + 131071u, &bank, &sec), 0);
    EQ(ce_at32_flash_locate(&g, off + 131072u, &bank, &sec), -1);
    EQ(ce_at32_flash_locate(&g, b1 + b2, &bank, &sec), -1);
    /* sector and bank boundaries */
    EQ(ce_at32_flash_locate(&g, 0u, &bank, &sec), 0);
    EQ(bank, 0);
    EQ(sec, 0);
    EQ(ce_at32_flash_locate(&g, b1 - 1u, &bank, &sec), 0);
    EQ(bank, 0);
    EQ(sec, b1 / sector - 1u);
    if (b2 != 0u) {
        EQ(ce_at32_flash_locate(&g, b1, &bank, &sec), 0);
        EQ(bank, 1);
        EQ(sec, 0);
    }
    t_mix_u32(off);
    t_mix_u32(sec);
}

void test_at32(void)
{
    const ce_at32_type *t;
    ce_at32_flash g;
    ce_at32_pll p;
    p_u32 v, off;
    int bank;
    p_u32 sec;

    /* ---- device table (rusEFI at32GetMcuType) ---- */
    t = ce_at32_type_find(0x70084540u);
    CHECK(t != NULL);
    if (t != NULL) {
        CHECK(t->pn[0] == 'A' && t->pn[8] == 'Z' && t->pn[9] == 'M');   /* AT32F435ZMT7 */
        EQ(t->flash_kb, 4032);
        CHECK(t->package[0] == 'L' && t->package[4] == '1');             /* LQFP144 */
    }
    t = ce_at32_type_find(0x7008324Eu);                                  /* AT32F435CCU7 */
    CHECK(t != NULL);
    if (t != NULL) {
        EQ(t->flash_kb, 256);
        CHECK(t->package[0] == 'Q');                                      /* QFN48 */
    }
    t = ce_at32_type_find(0x70083257u);                                  /* AT32F437RCT7 */
    CHECK(t != NULL);
    if (t != NULL)
        EQ(t->pn[7], '7');
    CHECK(ce_at32_type_find(0x12345678u) == NULL);
    CHECK(ce_at32_type_find(0u) == NULL);

    /* ---- RAM size from EOPB0 (rusEFI at32GetRamSizeKb) ---- */
    EQ(ce_at32_ram_kb(4032u, 0u), 512);
    EQ(ce_at32_ram_kb(4032u, 6u), 128);
    EQ(ce_at32_ram_kb(4032u, 7u), 128);       /* clamped to 6 */
    EQ(ce_at32_ram_kb(1024u, 0xF1u), 448);    /* only the low 3 bits: 1 */
    EQ(ce_at32_ram_kb(1024u, 0x1F1u), 448);   /* the low byte only */
    EQ(ce_at32_ram_kb(448u, 5u), 192);
    EQ(ce_at32_ram_kb(448u, 7u), 192);        /* clamped to 5 */
    EQ(ce_at32_ram_kb(256u, 3u), 384);        /* 3 becomes 2 */
    EQ(ce_at32_ram_kb(256u, 1u), 448);
    EQ(ce_at32_ram_kb(999u, 0u), 0);

    /* ---- flash geometry (ChibiOS hal_efl_lld.c descriptors) ---- */
    flash_case(4032u, 4096u, 2097152u, 2031616u, 0x3D0000u, 1, 464u);
    flash_case(1024u, 2048u, 524288u, 524288u, 0xE0000u, 1, 192u);
    flash_case(448u, 4096u, 458752u, 0u, 0x50000u, 0, 80u);
    flash_case(256u, 2048u, 262144u, 0u, 0x20000u, 0, 64u);
    EQ(ce_at32_flash_geom(512u, &g), -1);
    EQ(ce_at32_flash_geom(0u, &g), -1);
    EQ(ce_at32_flash_geom(4032u, &g), 0);
    EQ(ce_at32_tune_region(&g, 0u, &off), -1);
    EQ(ce_at32_tune_region(&g, 4097u, &off), -1);                /* not whole sectors */
    EQ(ce_at32_tune_region(&g, 4096u * 1024u, &off), -1);       /* more than half the flash */
    /* the firmware's: two store sectors of 128 KB (ce_store.h, two copies), all in bank 2 */
    EQ(ce_at32_tune_region(&g, 262144u, &off), 0);
    EQ(off, 0x3B0000u);
    EQ(ce_at32_flash_locate(&g, off, &bank, &sec), 0);
    EQ(bank, 1);
    EQ(ce_at32_flash_geom(1024u, &g), 0);
    EQ(ce_at32_tune_region(&g, 262144u, &off), 0);
    EQ(off, 0xC0000u);
    EQ(ce_at32_flash_locate(&g, off, &bank, &sec), 0);
    EQ(bank, 1);
    EQ(ce_at32_flash_geom(448u, &g), 0);
    EQ(ce_at32_tune_region(&g, 262144u, &off), -1);              /* the small parts have no room for it */
    EQ(ce_at32_flash_geom(4032u, &g), 0);
    EQ(ce_at32_tune_region(&g, 4096u, &off), 0);
    EQ(off, 0x3EF000u);
    EQ(ce_at32_flash_locate(&g, off, &bank, &sec), 0);
    EQ(sec, 495);                                                 /* the last sector of bank 2 */

    /* ---- the code image against the tune storage ---- */
    EQ(ce_at32_image_fits(4032u, 131072u, 0x3D0000u), 0);
    EQ(ce_at32_image_fits(4032u, 131072u, 0x3D0001u), -1);
    EQ(ce_at32_image_fits(256u, 131072u, 131072u), 0);
    EQ(ce_at32_image_fits(256u, 131072u, 131073u), -1);
    EQ(ce_at32_image_fits(100u, 131072u, 1u), -1);

    /* ---- clock plan ---- */
    /* rusEFI mcuconf.h: 8 MHz crystal, /1 x144 /4 = 288 MHz, APB /2; USB 288/6 = 48 */
    pll_case(8000000u, 288000000u, 1u, 144u, 2u, 288000000u, 11u);
    EQ(ce_at32_pll_plan(8000000u, 288000000u, &p), 0);
    EQ(p.vco_hz, 1152000000u);
    EQ(p.apb_code, 4);
    EQ(p.apb_hz, 144000000u);
    EQ(p.tmr_hz, 288000000u);
    EQ(p.usb_hz, 48000000u);
    pll_case(12000000u, 288000000u, 1u, 96u, 2u, 288000000u, 11u);
    pll_case(16000000u, 288000000u, 1u, 72u, 2u, 288000000u, 11u);
    pll_case(24000000u, 288000000u, 2u, 96u, 2u, 288000000u, 11u);
    pll_case(4000000u, 288000000u, 1u, 288u, 2u, 288000000u, 11u);
    /* 25 MHz: no exact setting; 287.5 MHz (0.17 % low) with USB at 47.92 MHz (0.17 % low) */
    pll_case(25000000u, 288000000u, 2u, 92u, 2u, 287500000u, 11u);
    EQ(ce_at32_pll_plan(25000000u, 288000000u, &p), 0);
    EQ(p.usb_hz, 47916667u);
    /* ChibiOS hal_lld.h STM32_USBDIV_VALUE: PLL clock to 48 MHz, each from the 8 MHz crystal */
    {
        static const p_u32 usbt[][2] = {
            { 48000000u, 1u }, { 72000000u, 0u }, { 96000000u, 3u }, { 120000000u, 2u },
            { 144000000u, 5u }, { 168000000u, 4u }, { 192000000u, 7u }, { 216000000u, 6u },
            { 240000000u, 9u }, { 264000000u, 8u }, { 288000000u, 11u }
        };
        unsigned k;
        for (k = 0; k < sizeof(usbt) / sizeof(usbt[0]); k++) {
            EQ(ce_at32_pll_plan(8000000u, usbt[k][0], &p), 0);
            EQ(p.sys_hz, usbt[k][0]);
            EQ(p.usb_div, usbt[k][1]);
            EQ(p.usb_hz, 48000000u);
        }
    }
    /* a slower target; and a request above the maximum is limited to it */
    pll_case(8000000u, 100000000u, 1u, 100u, 3u, 100000000u, 0xFFu);
    EQ(ce_at32_pll_plan(8000000u, 400000000u, &p), 0);
    EQ(p.sys_hz, 288000000u);
    EQ(p.apb_code, 4);
    /* below 144 MHz the APB runs at the system clock and the timers at the same clock */
    EQ(ce_at32_pll_plan(8000000u, 96000000u, &p), 0);
    EQ(p.sys_hz, 96000000u);
    EQ(p.apb_code, 0);
    EQ(p.tmr_hz, 96000000u);
    EQ(p.usb_hz, 48000000u);                                    /* 96 / 2 */
    /* crystals the PLL cannot use: reference below 2 MHz */
    EQ(ce_at32_pll_plan(1000000u, 288000000u, &p), -1);
    EQ(ce_at32_pll_plan(0u, 288000000u, &p), -1);

    /* ---- ADC divider (code + 2) ---- */
    EQ(ce_at32_adc_div_code(288000000u, 36000000u), 6);       /* rusEFI: ADC_CCR_ADCPRE_DIV8 */
    EQ(ce_at32_adc_div_code(144000000u, 36000000u), 2);       /* DIV4 */
    EQ(ce_at32_adc_div_code(48000000u, 36000000u), 0);        /* DIV2 */
    EQ(ce_at32_adc_div_code(216000000u, 36000000u), 4);       /* DIV6 */
    EQ(ce_at32_adc_div_code(288000000u, 1000000u), 0xFF);
    /* knock sampling: 36 MHz ADC clock, 92.5 + 12.5 cycles = 210 half cycles */
    EQ(ce_at32_adc_rate(288000000u, 6u, 210u), 342857);
    EQ(ce_at32_adc_rate(144000000u, 2u, 210u), 342857);
    EQ(ce_at32_adc_rate(288000000u, 6u, 0u), 0);
    EQ(ce_at32_adc_rate(0u, 6u, 210u), 0);
    EQ(ce_at32_adc_rate(288000000u, 16u, 210u), 0);
    EQ(ce_at32_adc_div_code(288000000u, 0u), 0xFF);

    /* ---- USART divider: 42 MHz gives the STM32F4 code's 22.8125 (365) ---- */
    EQ(ce_at32_usart_div(144000000u, 115200u), 1250);
    EQ(ce_at32_usart_div(42000000u, 115200u), 365);
    EQ(ce_at32_usart_div(144000000u, 0u), 0);
    EQ(ce_at32_usart_div(1000u, 115200u), 0);

    /* ---- CAN timing ---- */
    /* 144 MHz, 500 kbit/s: 16 quanta (1 + 13 + 2), prescaler 18, sample point 87.5 % */
    EQ(ce_at32_can_btr(144000000u, 500000u, &v), 0);
    EQ(v, 0x1C0011u);
    t_mix_u32(v);
    EQ(ce_at32_can_btr(144000000u, 1000000u, &v), 0);        /* 8 or 16 quanta: 16, brp 9 */
    EQ((v & 0x3FFu) + 1u, 9);
    t_mix_u32(v);
    EQ(ce_at32_can_btr(144000000u, 250000u, &v), 0);
    EQ((v & 0x3FFu) + 1u, 36);
    /* 42 MHz (the STM32F4 board code): the same BTR as its fixed constant */
    EQ(ce_at32_can_btr(42000000u, 500000u, &v), 0);
    EQ(v, 0x1A0005u);
    EQ(ce_at32_can_btr(1000000u, 500000u, &v), -1);            /* 2 quanta only */
    EQ(ce_at32_can_btr(144000000u, 0u, &v), -1);
    EQ(ce_at32_can_btr(0xFFFFFFFFu, 0x10000000u, &v), -1);     /* bitrate * quanta wrapped to 0 */
    EQ(ce_at32_can_btr(0xFFFFFFFFu, 0xFFFFFFFFu, &v), -1);
    {
        /* rusEFI at32_can.cpp's 144 MHz table, built from its macros: CAN_BTR_BRP(brp - 1) |
           CAN_BTR_SJW(18 - 1) (ChibiOS: n << 24, which spills into the reserved bit 28) |
           CAN_BTR_TS1(15 - 1) | CAN_BTR_TS2(2 - 1) */
        static const int baud[7] = { CE_CB_B50K, CE_CB_B83K, CE_CB_B100K, CE_CB_B125K, CE_CB_B250K, CE_CB_B500K, CE_CB_B1M };
        static const unsigned brp[7] = { 160, 96, 80, 64, 32, 16, 8 };
        static const p_u32 bps[7] = { 50000u, 83333u, 100000u, 125000u, 250000u, 500000u, 1000000u };
        p_u32 r, m = 0u;
        int k;

        for (k = 0; k < 7; k++) {
            r = (p_u32)(brp[k] - 1u) | ((p_u32)17u << 24) | ((p_u32)14u << 16) | ((p_u32)1u << 20);
            EQ(ce_cb_btr_at32(baud[k]), r & ~((p_u32)1u << 28));
            EQ(144000000u / (((r & 0x3FFu) + 1u) * (1u + ((r >> 16) & 0xFu) + 1u + ((r >> 20) & 7u) + 1u)), bps[k]);
            t_mix_u32(ce_cb_btr_at32(baud[k]));
        }
        EQ(((p_u32)15u | ((p_u32)17u << 24) | ((p_u32)14u << 16) | ((p_u32)1u << 20)), 0x111E000Fu);
        EQ(ce_cb_btr_at32(CE_CB_B500K), 0x011E000Fu);
        /* no row in rusEFI's table: its 500 kbit/s default */
        EQ(ce_cb_btr_at32(CE_CB_B33K), 0x011E000Fu);
        EQ(ce_cb_btr_at32(CE_CB_B666K), 0x011E000Fu);
        EQ(ce_cb_btr_at32(-1), 0x011E000Fu);
        /* the computed timing (the reset clock): the same rate, 16 quanta, 87.5 %, SJW 1 */
        EQ(ce_at32_can_btr(144000000u, 500000u, &m), 0);
        EQ(144000000u / (((m & 0x3FFu) + 1u) * (1u + ((m >> 16) & 0xFu) + 1u + ((m >> 20) & 7u) + 1u)), 500000);
        EQ((m >> 24) & 3u, 0);
        EQ(ce_at32_can_btr(8000000u, 500000u, &m), 0);               /* HICK */
        EQ(m, 0x1C0000u);
    }

    /* ---- reset cause (rusEFI test_at32_port.cpp) ---- */
    EQ(ce_at32_reset_cause(1u << 26), CE_AT32_RST_NRST);
    EQ(ce_at32_reset_cause(1u << 27), CE_AT32_RST_POR);
    EQ(ce_at32_reset_cause(1u << 28), CE_AT32_RST_SOFT);
    EQ(ce_at32_reset_cause(1u << 29), CE_AT32_RST_IWDG);
    EQ(ce_at32_reset_cause(1u << 30), CE_AT32_RST_WWDG);
    EQ(ce_at32_reset_cause(1u << 31), CE_AT32_RST_ILLEGAL);
    /* an internal reset takes precedence over the pin flag it also sets */
    EQ(ce_at32_reset_cause((1u << 26) | (1u << 29)), CE_AT32_RST_IWDG);
    EQ(ce_at32_reset_cause((1u << 26) | (1u << 28)), CE_AT32_RST_SOFT);
    EQ(ce_at32_reset_cause((1u << 27) | (1u << 29)), CE_AT32_RST_POR);
    EQ(ce_at32_reset_cause((1u << 25) | (1u << 29)), CE_AT32_RST_IWDG);
    EQ(ce_at32_reset_cause(0u), CE_AT32_RST_UNKNOWN);
    EQ(ce_at32_reset_cause(1u << 25), CE_AT32_RST_UNKNOWN);     /* reserved on Artery */
}
