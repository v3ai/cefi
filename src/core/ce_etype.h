/* ce_etype.h - rusEFI engine presets by engine_type number (universal C).
 * Translated from rusEFI firmware/controllers/algo/engine_type_impl.cpp
 * (applyEngineType), controllers/algo/engine_type_e.h and the preset functions in
 * firmware/config/engines/ (the .cpp files) at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * ce_etype_apply(c, 10, board, pullup) does for cefi what rusEFI's `set engine_type 10` does, in
 * rusEFI's order (resetConfigurationExt): the tune is reset to rusEFI's base engine
 * (setDefaultEngineConfiguration: a 2 litre inline 4, 1-3-4-2, 60-2 crank wheel, 200 cc/min
 * injectors, 7000 rpm limit, 550 rpm cranking, one coil, sequential, fan 92/88 C ...), then
 * `board` runs (the board's setBoardDefaultConfiguration: pins, analog front end, MAP, TPS
 * and thermistor calibration, knock, fan, cranking ...: the board header's BOARD_TUNE_BOARD,
 * which sets no car), then the preset's changes go on top (applyEngineType), restricted to
 * the fields cefi's tune has: cylinders, displacement, firing order, trigger shape and
 * offset, ignition and injection mode, injector flow, rpm limit, cranking rpm, advance and
 * dwell, load model, cam (VVT) modes and offsets, MAP sensor calibration, TPS calibration,
 * thermistor curves (with the board's pull-up), fixed rail pressure, fan temperatures, software
 * knock. A preset applies exactly the fields its rusEFI function assigns (a per-row set mask
 * derived from rusEFI's functions), including a value equal to the base.
 * The fields of tune pages 2 and 4 (ETB, idle, sensors, gears, GDI, transmission, fans ...) are
 * set too (ce_etype_p2.c). What a preset sets in rusEFI that cefi's tune has no field for (pins,
 * Lua scripts, canned VE/ignition tables, ...) is listed per preset in ce_etype.c; the tables of
 * page 1 stay cefi's.
 */
#ifndef CE_ETYPE_H
#define CE_ETYPE_H

#include "ce_cfg.h"

P_BEGIN_DECLS

/* the rusEFI engine types cefi has a preset for: count, and the n-th one's number */
int         ce_etype_count(void);
int         ce_etype_id(int n);
/* rusEFI's engine_type_e name and its preset function ("setMazdaMiataNB2"), 0 if none */
const char *ce_etype_name(int engine_type);
const char *ce_etype_fn(int engine_type);
/* the rusEFI settings of the preset that cefi's tune has no field for, as text */
const char *ce_etype_unmapped(int engine_type);
/* the rusEFI types that have no preset, and why (a test or bench type, a body or CAN node, or
   one rusEFI applies nothing for): name and reason, 0 for a type that has a preset */
int         ce_etype_norow_count(void);
int         ce_etype_norow_id(int n);
const char *ce_etype_norow_name(int engine_type);
const char *ce_etype_norow_why(int engine_type);
/* Only the preset's own settings, on the tune as it is (no reset, no board): what a board
   whose rusEFI board configuration calls a preset function (the GM e67's setGmLs4) does.
   Only the fields rusEFI's function assigns are touched (see ce_etype.c). Returns 0 if
   cefi has no preset for the type. board_pullup as below. */
int         ce_etype_preset(ce_cfg *c, int engine_type, p_u32 board_pullup,
                           p_u32 board_vsup_mv);
/* board_pullup: the CLT/IAT pull-up resistor of the board in ohm where rusEFI's board forces one
   after every load (Hellen and uaEFI boards 4700, hellen88bmw/hellen128 and Proteus 2700), 0 if
   the board forces none (Frankenso: the preset's own pull-up, else 2700). A
   preset's thermistor curve (its three temperature/resistance points) is turned into the
   voltage table with that pull-up, as rusEFI's converter does.
   board_vsup_mv: the open-circuit voltage (mV) the pull-up is fed from, 0 = 5000. A board
   whose front end is loaded (miata-ecus: 2.7k to 5 V with the 15.6k input divider, seen from
   the thermistor 4262 mV behind 2302 ohm) gives that Thevenin source: board_pullup 2302,
   board_vsup_mv 4262. Used only with a board_pullup. Range: board_pullup <= 80000 and board_vsup_mv <= 5000 (larger
   values are clamped). cefi addition (rusEFI has no such). */
/* Apply the preset of rusEFI engine_type `engine_type` (0..105) on the board's tune:
   `board` (may be 0) is called on the reset tune first, as ce_cfg_load does. Returns 0 and
   leaves the tune unchanged if cefi has no preset for it (see ce_etype_norow_why). */
int         ce_etype_apply(ce_cfg *c, int engine_type, void (*board)(ce_cfg *),
                           p_u32 board_pullup, p_u32 board_vsup_mv);

/* cefi: disconnect the cam inputs the tune cannot use (ce_etype_preset does it last, with the board's
   CE_BOARD_CAM_INPUTS): those past the board's inputs, all on a two-stroke, one whose cam position has no VVT mode
   (rusEFI ignores its edges), input 1 under the MAP cam (Harley) or under a trigger whose shape uses the cam channel
   (cefi's second trigger channel is the board's cam channel, input 1), input 3 without input 1, and all of them when
   the engine sync cam (vvt_cam_sync) lost its input to these rules (a sync cam the board has no pin for is left
   connected-less, and the tune check refuses it: Honda K on a one-input board). rusEFI's camInputs[] are the board's and stay set; its decoder
   skips them in these cases, cefi's tune check refuses them instead. */
void        ce_etype_fit_cams(ce_cfg *c, int board_inputs);
/* 1 if the rusEFI trigger type's shape has a second wheel (needSecondTriggerInput), which runs on the board's cam
   channel in cefi */
int         ce_etype_tt_second(int tt);

/* the preset's fields on tune pages 2 and 4 (ce_etype_p2.c; ce_etype_preset calls it): 1, or 0 if the engine
   type has none */
int         ce_etype_page2(ce_cfg *c, int engine_type);

P_END_DECLS

#endif
