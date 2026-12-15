/* board.h - rusEFI Proteus, F4 build, trigger from the VR inputs. The same board as
 * proteus-f4 (every pin, the factory tune); only the trigger inputs differ: crank on VR 1
 * and cam on VR 2, the two variable-reluctance inputs whose conditioners (the board's
 * MAX9924) drive PE7 and PE8 (rusEFI proteus_meta.h PROTEUS_VR_1 = E7, PROTEUS_VR_2 = E8;
 * proteus/board_configuration.cpp gives the Hall input PROTEUS_DIGITAL_1 = C6 as the
 * default and the VR inputs to presets like setSlingshot, setSubaru2011, setMercedesM111).
 * Pick this board when the engine has a VR crank sensor; pick proteus-f4 for Hall sensors.
 * Not yet run on a Proteus. Included through board_cfg.h. */
#ifndef BOARD_VR_H
#define BOARD_VR_H

#include "../proteus-f4/board.h"

#undef BOARD_NAME
#define BOARD_NAME   "proteus-f4-vr"

#undef PIN_CRANK
#undef PIN_CAM
#define PIN_CRANK   { GPIOE, 7 }    /* PROTEUS_VR_1, black23-?, EXTI7 */
#define PIN_CAM     { GPIOE, 8 }    /* PROTEUS_VR_2, EXTI8 */

#endif
