/* test_board_proteus_vr.c - the Proteus board with the trigger on the VR inputs: the same
 * tune and outputs as proteus-f4, crank on PROTEUS_VR_1 (PE7) and cam on PROTEUS_VR_2 (PE8)
 * (rusEFI proteus_meta.h, proteus/connectors/black23.yaml). */
#include "board_check.h"
#include "../src/boards/proteus-f4-vr/board.h"
/* the engine presets refused on this board (board_check_post.h): the BMW M73s, as on the Proteus (test_board_proteus.c) */
#define BOARD_ETYPE_REFUSED { 1, 7, 8, 40, 63, 77, 90, 98 }
#include "board_check_post.h"

void test_board_proteus_vr(void)
{
    static const pin p_crank = PIN_CRANK, p_cam = PIN_CAM;
    static const pin x_crank = { GPIOE, 7 }, x_cam = { GPIOE, 8 };
    static ce_cfg c;

    BOARD_CHECK();
    CHECK(same_pin(p_crank, x_crank));
    CHECK(same_pin(p_cam, x_cam));
    ce_cfg_defaults(&c);
    BOARD_TUNE_DEFAULTS(&c);
    EQ(c.inj_pin[0], 1);
    EQ(c.ign_pin[11], 28);
}
