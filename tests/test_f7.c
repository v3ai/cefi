/* test_f7.c - the STM32F7 platform's pure parts on the host: the Proteus F7 board header
 * (it is the F4 pin map under the F7 platform) and the flash sector the tune is stored
 * in (src/plat/stm32f7/flash_geom.h): two sectors, each checked against a translation of
 * rusEFI's flashSectorSize() (stm32f7/mpu_util.cpp at 4185dc5). The register code itself (clock, SPI, USART, USB,
 * flash programming) can only be checked on hardware; build.sh fw checks the image. */
#include "board_check.h"
#include "../src/boards/proteus-f7/board.h"
/* the engine presets refused on this board (board_check_post.h): the Proteus F4's list (test_board_proteus.c), the same pins */
#define BOARD_ETYPE_REFUSED { 1, 7, 8, 40, 63, 77, 90, 98 }
#include "board_check_post.h"
#include "../src/plat/stm32f7/flash_geom.h"
#include "ce_cbus.h"

/* rusEFI's flashSectorSize(sector) (stm32f7/mpu_util.cpp), sector in rusEFI's numbering (the
   second bank from 12 on), for a part of kb KB in single or dual-bank mode */
static p_u32 rf_sector_size(int sector, p_u32 kb, int dual)
{
    p_u32 mul = dual ? 1u : 2u;

    if (sector >= 12)
        return rf_sector_size(sector - 12, kb, dual);
    if (kb == 1024UL && sector > 7 && sector < 12)
        return 0;
    if (sector <= 3)
        return 16UL * 1024UL * mul;
    if (sector == 4)
        return 64UL * 1024UL * mul;
    return 128UL * 1024UL * mul;
}

/* the start of the sector FLASH_CR.SNB names: SNB 0x10 | i is bank 2's sector i, rusEFI's 12 + i
   (flash_int.cpp); the sectors before it summed from flashSectorSize */
static p_u32 rf_sector_start(p_u32 snb, p_u32 kb, int dual)
{
    int idx = (snb & 0x10u) ? 12 + (int)(snb & 0xFu) : (int)snb, k;
    p_u32 a = 0x08000000UL;

    for (k = 0; k < idx; k++)
        a += rf_sector_size(k, kb, dual);
    return a;
}

static void geom(p_u32 kb, int ndbank_part, p_u32 optcr, p_u32 code_end, p_u32 addr_a, p_u32 size, p_u32 snb_a, p_u32 snb_b)
{
    f7_tune_geom g;
    int dual = ndbank_part && (optcr & F7_OPTCR_NDBANK) == 0u, k;

    f7_tune_geometry(&g, kb, ndbank_part, optcr, code_end);
    EQ(g.addr[0], addr_a);
    EQ(g.addr[1], size ? addr_a + size : 0UL);
    EQ(g.size, size);
    EQ(g.snb[0], snb_a);
    EQ(g.snb[1], snb_b);
    t_mix_u32(g.addr[0]);
    t_mix_u32(g.addr[1]);
    t_mix_u32(g.size);
    t_mix_u32(g.snb[0]);
    t_mix_u32(g.snb[1]);
    if (size == 0)
        return;
    for (k = 0; k < 2; k++) {            /* the SNB names a sector that starts there and is that big */
        int idx = (g.snb[k] & 0x10u) ? 12 + (int)(g.snb[k] & 0xFu) : (int)g.snb[k];
        EQ(rf_sector_start(g.snb[k], kb, dual), g.addr[k]);
        EQ(rf_sector_size(idx, kb, dual), g.size);
    }
    /* the last sector of the device, and above the image */
    EQ(g.addr[1] + g.size, 0x08000000UL + kb * 1024UL);
    CHECK(g.addr[0] >= code_end);
}

void test_f7(void)
{
    const p_u32 img768 = 0x08000000UL + 768UL * 1024UL, img512 = 0x08000000UL + 512UL * 1024UL;

    BOARD_CHECK();
    {
        static ce_cfg c;
        ce_cfg_defaults(&c);
        BOARD_TUNE_DEFAULTS(&c);
        EQ(c.inj_pin[0], 1);
        EQ(c.ign_pin[11], 28);
        EQ(c.vbat_div, 9200);
        CHECK(BOARD_NAME[8] == 'f' && BOARD_NAME[9] == '7' && BOARD_NAME[10] == 0);
    }
    /* F767 2 MB with nDBANK set (factory state): sectors 10 and 11, 256 KB, at 0x08180000 */
    geom(2048UL, 1, 0x20000000UL, img768, 0x08180000UL, 0x40000UL, 10UL, 11UL);
    /* F767 2 MB dual bank (nDBANK cleared): bank 2's last two 128 KB sectors, SNB 0x10 + 10, 11 */
    geom(2048UL, 1, 0UL, img768, 0x081C0000UL, 0x20000UL, 0x1AUL, 0x1BUL);
    /* F765 1 MB dual bank: bank 2's sectors 6 and 7 at 0x080C0000 / 0x080E0000, rusEFI's two
       config copies of this layout (sectors 18 and 19) */
    geom(1024UL, 1, 0UL, img768, 0x080C0000UL, 0x20000UL, 0x16UL, 0x17UL);
    /* F765 1 MB single bank: sectors 6 and 7 would start at 512 KB, inside the 768 KB image: no
       storage (rusEFI: critical error) */
    geom(1024UL, 1, 0x20000000UL, img768, 0UL, 0UL, 0UL, 0UL);
    /* F746 1 MB (single bank always), 512 KB image: sectors 6 and 7 */
    geom(1024UL, 0, 0UL, img512, 0x08080000UL, 0x40000UL, 6UL, 7UL);
    /* nDBANK does not exist on the F74x/F75x: its bit position is something else there */
    geom(1024UL, 0, 0x20000000UL, img512, 0x08080000UL, 0x40000UL, 6UL, 7UL);
    /* an unreadable or unknown size register: no tune storage (rusEFI: "Unrecognized flash
       memory layout"), with either bank setting */
    geom(0UL, 1, 0x20000000UL, img768, 0UL, 0UL, 0UL, 0UL);
    geom(0UL, 1, 0UL, img768, 0UL, 0UL, 0UL, 0UL);
    geom(1536UL, 1, 0UL, img768, 0UL, 0UL, 0UL, 0UL);
    /* the F7's CAN bit timing: rusEFI's table for the 54 MHz APB1 (stm32_can.cpp, STM32F7XX) gives
       the rate each entry names */
    {
        int b;
        EQ(ce_cb_btr_f7(CE_CB_B500K), 5UL | (14UL << 16) | (1UL << 20));
        EQ(ce_cb_btr_f7(CE_CB_B33K), 179UL | (6UL << 16));
        EQ(ce_cb_btr_f7(CE_CB_B666K), 8UL | (6UL << 16));
        EQ(ce_cb_btr_f7(99), ce_cb_btr_f7(CE_CB_B500K));
        for (b = CE_CB_B33K; b <= CE_CB_B1M; b++) {
            p_u32 r = ce_cb_btr_f7(b);
            p_u32 q = 1u + ((r >> 16) & 15u) + 1u + ((r >> 20) & 7u) + 1u;
            p_u32 rate = 54000000UL / ((r & 0x3FFu) + 1u) / q;
            NEAR((long)rate, (long)ce_cb_bps(b), (long)ce_cb_bps(b) / 100L);
            t_mix_u32(r);
        }
    }
}
