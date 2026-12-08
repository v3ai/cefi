/* test_f7.c - the STM32F7 platform's pure parts on the host: the Proteus F7 board header
 * (it is the F4 pin map under the F7 platform) and the flash sector the tune is stored
 * in (src/plat/stm32f7/flash_geom.h). The register code itself (clock, SPI, USART, USB,
 * flash programming) can only be checked on hardware; build.sh fw checks the image. */
#include "board_check.h"
#include "../src/boards/proteus-f7/board.h"
#include "board_check_post.h"
#include "../src/plat/stm32f7/flash_geom.h"

static void geom(p_u32 kb, p_u32 devid, p_u32 optcr, p_u32 addr, p_u32 size, p_u32 snb)
{
    f7_tune_geom g;

    f7_tune_geometry(&g, kb, devid, optcr);
    EQ(g.addr, addr);
    EQ(g.size, size);
    EQ(g.snb, snb);
}

void test_f7(void)
{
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
    /* F746, 1 MB, single bank: sector 7, 256 KB at 0x080C0000 */
    geom(1024UL, 0x449UL, 0UL, 0x080C0000UL, 0x40000UL, 7UL);
    /* F767 2 MB with nDBANK set (factory state): sector 11, 256 KB at 0x081C0000 */
    geom(2048UL, 0x451UL, 0x20000000UL, 0x081C0000UL, 0x40000UL, 11UL);
    /* F767 2 MB dual bank (nDBANK cleared): last 128 KB sector of bank 2, SNB 0x10 + 11 */
    geom(2048UL, 0x451UL, 0UL, 0x081E0000UL, 0x20000UL, 0x1BUL);
    /* F765 1 MB: single bank sector 7; dual bank sector 19 (0x10 + 7) at 0x080E0000, which is
       what rusEFI's mpu_util.cpp names as the second config copy of this layout */
    geom(1024UL, 0x451UL, 0x20000000UL, 0x080C0000UL, 0x40000UL, 7UL);
    geom(1024UL, 0x451UL, 0UL, 0x080E0000UL, 0x20000UL, 0x17UL);
    /* nDBANK does not exist on the F74x/F75x: its bit position is something else there */
    geom(1024UL, 0x449UL, 0x00000000UL, 0x080C0000UL, 0x40000UL, 7UL);
    /* an unreadable size register is taken as 1 MB: the tune stays inside every part */
    geom(0UL, 0x451UL, 0x20000000UL, 0x080C0000UL, 0x40000UL, 7UL);
    /* the code area (768 KB from 0x08000000) never reaches any of these */
    {
        f7_tune_geom g;
        f7_tune_geometry(&g, 1024UL, 0x451UL, 0x20000000UL);
        CHECK(g.addr >= 0x08000000UL + 768UL * 1024UL);
    }
}
