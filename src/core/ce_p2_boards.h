/* ce_p2_boards.h - tune page 2, area "boards": declarations.
 * Board and engine preset pin assignments.
 *
 * Page-2 bytes [14592, 14592 + 512) and output-channel bytes [864, 864 + 16) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_boards.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_BOARDS_H
#define CE_P2_BOARDS_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_BOARDS_OFF      14592
#define CE_P2_BOARDS_SIZE     512
#define CE_P2_BOARDS_BUDGET   64   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_BOARDS_OCH_OFF  864
#define CE_P2_BOARDS_OCH_SIZE 16
#define CE_P2_BOARDS_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_BOARDS_OCH2_SIZE 0

#define CE_P2_BOARDS_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(boardUseTempPullUp, 14636, 0, "Piggyback Mode", "With Pull Ups", 23) \
 X(boardSelTachPullUp, 14636, 1, "+5V", "+12V", 23) \
 X(boardEnHall1PullUp, 14636, 2, "Disable", "Enable", 23) \
 X(boardEnHall2PullUp, 14636, 3, "Disable", "Enable", 23) \
 X(boardEnHall34PullUp, 14636, 4, "Disable", "Enable", 23) \
 X(boardEnHall3PullUp, 14636, 5, "Disable", "Enable", 23) \
 X(boardEnHall4PullUp, 14636, 6, "Disable", "Enable", 23) \
 X(boardUseTachPullUp, 14637, 0, "5v", "12v", 23) \
 X(boardUseCrankPullUp, 14637, 1, "VR", "Hall", 23) \
 X(boardUse2stepPullDown, 14637, 2, "With Pull Up", "With Pull Down", 23) \
 X(boardUseCamPullDown, 14637, 3, "With Pull Up", "With Pull Down", 23) \
 X(boardUseCamVrPullUp, 14637, 4, "VR", "Hall", 23) \
 X(boardUseD2PullDown, 14637, 5, "With Pull Up", "With Pull Down", 23) \
 X(boardUseD3PullDown, 14637, 6, "With Pull Up", "With Pull Down", 23) \
 X(boardUseD4PullDown, 14637, 7, "With Pull Up", "With Pull Down", 23) \
 X(boardUseD5PullDown, 14638, 0, "With Pull Up", "With Pull Down", 23) \
 X(boardUseH1PullDown, 14638, 1, "With Pull Up", "With Pull Down", 23) \
 X(boardUseH2PullDown, 14638, 2, "With Pull Up", "With Pull Down", 23) \
 X(boardUseH3PullDown, 14638, 3, "With Pull Up", "With Pull Down", 23) \
 X(boardUseH4PullDown, 14638, 4, "With Pull Up", "With Pull Down", 23) \
 X(boardUseH5PullDown, 14638, 5, "With Pull Up", "With Pull Down", 23) \
 X(boardUseFlexPullDown, 14638, 6, "With Pull Up", "With Pull Down", 23) \
 X(boardEnTempPullUp, 14638, 7, "Piggyback Mode", "With Pull Ups", 23) \
 X(boardEnKnock1PullUp, 14639, 0, "Disable", "Enable", 23) \
 X(boardEnKnock2PullUp, 14639, 1, "Disable", "Enable", 23) \
 X(boardEnHall5PullUp, 14639, 2, "Disable", "Enable", 23) \
 X(boardEnHall6PullUp, 14639, 3, "Disable", "Enable", 23)
/* the bits above: the board switches (pull-ups, pull-downs, the tachometer's supply) of the boards that have them, rusEFI's
   board_engine_configuration.txt and board_config.txt, live (BOARD_CONTROLS in their board.h); other boards ignore them.
   Byte 14636: the alphaX Silver (Hall 3+4 together) and rev A, and shared names. Bytes 14637 - 14639: the alphaX 4chan, 8chan
   and Gold */
#define CE_P2_BOARDS_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_BOARDS_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(triggerSimulatorPins, 4) X(camSimulatorPin, 4) X(logicAnalyzerPins, 4)
/* the trigger emulator's output pins, the cam emulator's, the logic analyzer's input pins (trigio, tune revision 4):
   the board's output / input numbers (0 none; rusEFI's are the chip's Gpio); hardware, so restart fields */
#define CE_P2_BOARDS_SCALARS(X) \
 X(camSimulatorPin, U16, 14596, "", "1", "0", "32", 0, "")
#define CE_P2_BOARDS_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \
 X(triggerSimulatorPins) X(camSimulatorPin) X(logicAnalyzerPins)
#define CE_P2_BOARDS_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */
#define CE_P2_BOARDS_ARRAYS(X) \
 X(triggerSimulatorPins, U16, 14592, 2, 1, "", "1", "0", "32", 0) \
 X(logicAnalyzerPins, U16, 14598, 4, 1, "", "1", "0", "32", 0)
#define CE_P2_BOARDS_OCH(X)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_boards_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_boards_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_boards_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_BOARDS_H */
