/* ce_etype.h - rusEFI engine presets by engine_type number (universal C).
 * Translated from rusEFI firmware/controllers/algo/engine_type_impl.cpp
 * (applyEngineType), controllers/algo/engine_type_e.h and the preset functions in
 * firmware/config/engines/ (the .cpp files) at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * ce_etype_apply(c, 10, board) does for cefi what rusEFI's `set engine_type 10` does, in
 * rusEFI's order (resetConfigurationExt): the tune is reset to rusEFI's base engine
 * (setDefaultBaseEngine, setDefaultFuel, setDefaultCranking, setDefaultIgnition: a 2 litre
 * inline 4, 1-3-4-2, 60-2 crank wheel, 200 cc/min injectors, 7000 rpm limit, 550 rpm
 * cranking, fan 92/88 C ...), then `board` runs (the board's pins, analog front end, MAP,
 * TPS and thermistor calibration: BOARD_TUNE_DEFAULTS), then the preset's changes go on
 * top, restricted to the fields cefi's tune has: cylinders, displacement, firing order,
 * trigger shape and offset, ignition and injection mode, injector flow, rpm limit,
 * cranking rpm, advance and dwell, load model, cam (VVT) modes and offsets, MAP sensor
 * calibration, TPS calibration, the Miata NA thermistor curve, fixed rail pressure, fan
 * temperatures, software knock. What a preset sets in rusEFI that cefi's tune has no field
 * for (pins, ETB, GDI, gear ratios, Lua, canned VE/ignition tables, ...) is listed per
 * preset in ce_etype.c; the tables stay cefi's.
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
/* Apply the preset of rusEFI engine_type `engine_type` (0..105) on the board's tune:
   `board` (may be 0) is called on the reset tune first, as ce_cfg_load does. Returns 0 and
   leaves the tune unchanged if cefi has no preset for it (a test or bench type, a board-only
   type, or one that needs a feature cefi does not have: see ce_etype.c). */
int         ce_etype_apply(ce_cfg *c, int engine_type, void (*board)(ce_cfg *));

P_END_DECLS

#endif
