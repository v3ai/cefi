/* ce_at32.h - Artery AT32F435/437 platform arithmetic (universal C): the device table,
 * flash geometry, clock plan, CAN bit timing and the other pure calculations the
 * src/plat/at32f435 code uses, kept out of the platform code so the host tests can
 * check them. See ce_at32.c for the rusEFI files they come from. */
#ifndef CE_AT32_H
#define CE_AT32_H

#include "port.h"

/* ---- device identification (DBGMCU_IDCODE) ---- */
typedef struct {
    p_u32 id;               /* DBGMCU IDCODE */
    const char *pn;         /* part number */
    p_u32 flash_kb;         /* 4032, 1024, 448 or 256 */
    const char *package;
} ce_at32_type;

/* The table entry for an IDCODE, or NULL (rusEFI at32GetMcuType). */
const ce_at32_type *ce_at32_type_find(p_u32 id);

/* RAM in KB for a part of flash_kb, from the low byte of the user system data EOPB0
   (rusEFI at32GetRamSizeKb); 0 for an unknown flash size. */
p_u32 ce_at32_ram_kb(p_u32 flash_kb, p_u32 eopb0);

/* ---- flash geometry ---- */
/* AT32F435/437 flash: 4032 KB = 2 banks (2048 KB + 1984 KB) of 4 KB sectors; 1024 KB = 2
   banks of 512 KB, 2 KB sectors; 448 KB = one bank, 4 KB sectors; 256 KB = one bank,
   2 KB sectors (ChibiOS hal_efl_lld.c). Bank 2 has its own STS2/CTRL2/ADDR2 registers. */
typedef struct {
    p_u32 sector;           /* sector size, bytes */
    p_u32 bank_bytes[2];    /* bank 2 is 0 on one-bank parts */
} ce_at32_flash;

/* 0 on success, -1 for a flash size the family does not have */
int ce_at32_flash_geom(p_u32 flash_kb, ce_at32_flash *g);
p_u32 ce_at32_flash_total(const ce_at32_flash *g);
/* Where an offset from the flash base lies: bank 0 or 1 and the sector index in it.
   Returns -1 if the offset is outside the flash. */
int ce_at32_flash_locate(const ce_at32_flash *g, p_u32 offset, int *bank, p_u32 *sector);
/* The tune storage: the last tune_bytes of the flash (a whole number of sectors, at most
   half of the flash), so the code image below it can use the rest. Returns -1 if
   tune_bytes does not fit that rule; else 0 and *offset from the flash base. */
int ce_at32_tune_region(const ce_at32_flash *g, p_u32 tune_bytes, p_u32 *offset);

/* ---- clock plan (CRM) ---- */
typedef struct {
    p_u32 ms;               /* PLL_MS 1..15: reference divider */
    p_u32 ns;               /* PLL_NS 31..500: multiplier */
    p_u32 fp;               /* PLL_FP register value 2..5: output divider 2^fp */
    p_u32 in_hz, vco_hz, sys_hz;
    p_u32 apb_code;         /* CRM_CFG APB1DIV/APB2DIV field */
    p_u32 apb_hz;           /* PCLK1 = PCLK2 */
    p_u32 tmr_hz;           /* timer clock: 2 x PCLK when the APB divider is not 1 */
    p_u32 usb_div;          /* CRM_MISC2 USBDIV code, 0xFF: no 48 MHz clock available */
    p_u32 usb_hz;
} ce_at32_pll;

#define CE_AT32_SYSCLK_MAX 288000000u
#define CE_AT32_PCLK_MAX   144000000u

/* Plan the PLL for an external crystal of hse_hz: sys_hz as close to want_hz (at most
   288 MHz) as the ranges allow (reference 2..16 MHz, VCO 500..1200 MHz); ties go to the
   higher VCO (rusEFI: 8 MHz -> /1 x144 /4 = 288 MHz). Returns 0, or -1 if no setting
   comes within 1 % of want_hz. */
int ce_at32_pll_plan(p_u32 hse_hz, p_u32 want_hz, ce_at32_pll *p);

/* ---- peripherals ---- */
/* ADC_CCR ADCDIV code (4 bits at 16): the ADC clock is HCLK / (code + 2), unlike the
   STM32's PCLK2 / 2, 4, 6, 8 (ChibiOS ADCv2 hal_adc_lld.h, AT32F435xx branch). Returns
   the smallest code that keeps the ADC clock at or below max_hz (rusEFI: HCLK 288 MHz,
   36 MHz -> code 6, "DIV8"), or 0xFF if even code 15 is too fast. */
p_u32 ce_at32_adc_div_code(p_u32 hclk_hz, p_u32 max_hz);

/* Sample rate of a continuously converting ADC: the ADC clock is HCLK / (div_code + 2) and
   one conversion takes sample_halfcycles / 2 ADC cycles (sample time + 12.5 conversion
   cycles, in half cycles so the .5 stays integral). rusEFI: knock sampling, HCLK 288 MHz,
   code 6, 92.5 + 12.5 = 105 cycles = 210 half cycles -> 342857 Hz. 0 if an argument is 0. */
p_u32 ce_at32_adc_rate(p_u32 hclk_hz, p_u32 div_code, p_u32 sample_halfcycles);

/* USART_BAUDR value (16x oversampling) for a baud rate, rounded; 0 if out of range */
p_u32 ce_at32_usart_div(p_u32 pclk_hz, p_u32 baud);

/* bxCAN BTR for a bit rate: all time quanta whole, sample point nearest 87.5 %. Returns 0
   and *btr, or -1 when the clock does not divide into the rate. */
int ce_at32_can_btr(p_u32 pclk_hz, p_u32 bitrate, p_u32 *btr);
/* bxCAN BTR for a can_baudrate_e value (ce_cbus.h) at the 144 MHz APB: rusEFI's table (at32_can.cpp),
   18 quanta (1 + 15 + 2), sample point 88.9 %, SJW 2 quanta. Its CAN_BTR_SJW(18 - 1) overflows the
   two-bit field into the reserved bit 28; only the field (1) is kept. 33 and 666 kbit/s have no row
   there and get the 500 kbit/s default, as in rusEFI (144 MHz divides into neither). */
p_u32 ce_cb_btr_at32(int baud);

/* ---- reset cause (CRM_CTRLSTS flags, rusEFI at32_reset_cause.h) ---- */
#define CE_AT32_RST_UNKNOWN 0
#define CE_AT32_RST_POR     1
#define CE_AT32_RST_SOFT    2
#define CE_AT32_RST_IWDG    3
#define CE_AT32_RST_WWDG    4
#define CE_AT32_RST_ILLEGAL 5
#define CE_AT32_RST_NRST    6
int ce_at32_reset_cause(p_u32 flags);

/* ---- image check (build.sh) ---- */
/* 0 if an image of image_bytes fits below the tune storage of a part of flash_kb */
int ce_at32_image_fits(p_u32 flash_kb, p_u32 tune_bytes, p_u32 image_bytes);

#endif
