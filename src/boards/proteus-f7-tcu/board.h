/* board.h - rusEFI Proteus, F7 build for the TCU / transmission use (meta-info-proteus_f7_tcu.env).
 * It is the same firmware as proteus_f7 (SHORT_BOARD_NAME=proteus_f7, board.mk EFI_TCU=TRUE for
 * every F7 Proteus build) with Lua lookup off (EFI_LUA_LOOKUP=FALSE); the hardware and the pin
 * map are the Proteus ones, so this header is proteus-f7 under another name. The transmission
 * solenoids are ordinary Proteus low-side outputs picked in the tune; rusEFI sets no TCU
 * pin by default. Not yet run on a Proteus. Included through board_cfg.h. */
#ifndef BOARD_PROTEUS_F7_TCU_H
#define BOARD_PROTEUS_F7_TCU_H

#include "../proteus-f7/board.h"

#undef BOARD_NAME
#define BOARD_NAME   "proteus-f7-tcu"
#define BOARD_LUA_SIZE 48000          /* the Lua script page: LUA_SCRIPT_SIZE in rusEFI's proteus/prepend_proteus_f7.txt (the TCU build is proteus_f7) */

#endif
