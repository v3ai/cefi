/* ce_cyl.h - per-cylinder fuel trims, odd-fire engines, two-coil ignition, single point
 * injection and wall wetting per injection event (universal C).
 * Translated from rusEFI at 4185dc5 (rusefi/rusefi), (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/algo/fuel_math.cpp          getCylinderFuelTrim, getNumberOfInjections,
 *                                                    getInjectionModeDurationMultiplier
 *   firmware/controllers/algo/engine2.cpp            the per-cylinder trim in periodicFastCallback
 *   firmware/controllers/algo/engine_cylinder.cpp    OneCylinder::getAngleOffset (odd fire)
 *   firmware/controllers/engine_cycle/spark_logic.cpp getIgnitionPinForIndex, getNumberOfSparks
 *   firmware/controllers/engine_cycle/fuel_schedule.cpp InjectionEvent::calculateInjectorOutputMask
 *   firmware/controllers/engine_cycle/main_trigger_callback.cpp (wall wetting per event)
 * See ce_cyl.c for the deviations.
 *
 * A library: the settings are in ce_cyl_cfg (rusEFI's defaults in ce_cyl_defaults), which
 * only points into the tune (no table is copied). ce_engine.cyl == NULL keeps the stock
 * behaviour. Not wired to the tune: the platform (or a test) sets e->cyl. */
#ifndef CE_CYL_H
#define CE_CYL_H

#include "ce_fuel.h"
#include "ce_sched.h"
#include "ce_cfg.h"

P_BEGIN_DECLS

#define CE_CYL_TRIM_N   4       /* FUEL_TRIM_SIZE */

/* rusEFI ignition_mode_e / injection_mode_e values that cefi's own CE_IGN_* / CE_INJ_*
   do not have */
/* CE_IGN_TWO (IM_TWO_COILS) and CE_INJ_POINT (IM_SINGLE_POINT) are ce_cfg.h's */
#define CE_MODE_TUNE    (-1)    /* ce_cyl_cfg.ign_mode / inj_mode: use the tune's */

typedef struct ce_cyl_cfg {
    int ign_mode;               /* CE_MODE_TUNE, or CE_IGN_WASTED/COP/SINGLE/TWO */
    int inj_mode;               /* CE_MODE_TUNE, or CE_INJ_BATCH/SEQ/SIMUL/POINT */
    float timing_offset[CE_NCYL_MAX];   /* timing_offset_cylinder, deg, by cylinder number */
    /* fuelTrims[cyl].table: raw counts of 0.2 %, [cylinder][load][rpm] (CE_NCYL_MAX x 4 x 4
       signed chars in the tune); NULL: no trim tables */
    const signed char *fuel_trim;
    /* or one table per cylinder (the tune's fuelTrims1_table .. fuelTrims12_table are separate members): used when set */
    const signed char *fuel_trim_cyl[CE_NCYL_MAX];
    const p_u16 *fuel_load_bins;        /* fuelTrimLoadBins[4], load unit of the VE table */
    const p_u16 *fuel_rpm_bins;         /* fuelTrimRpmBins[4], rpm */
    p_bool wall_per_event;      /* wall wetting with one film per cylinder, advanced per injection */
} ce_cyl_cfg;

void ce_cyl_defaults(ce_cyl_cfg *c);
/* the tune's settings as the library's view (step 8, tune revision 13): timing_offset_cylinder1..12 are copied (12 floats), the
   trim tables and their axes are pointed at, wall_per_event is wallWettingPerEvent; ign_mode and inj_mode are the tune's.
   Rebuild it when the tune changes (the platform does, with the checked tune). */
void ce_cyl_view(ce_cyl_cfg *v, const ce_cfg *c);
/* any trim table is set */
p_bool ce_cyl_has_trim(const ce_cyl_cfg *c);

/* ---- fuel trim (getCylinderFuelTrim) */
/* the multiplier (100 + trim %) / 100 for a cylinder (0-based number) at rpm and load;
   1 without tables or for a cylinder out of range */
float ce_cyl_fuel_trim(const ce_cyl_cfg *c, int cyl, float rpm, float load);
/* the same as a trim in 0.1 % (what cefi's cyl_fuel works in) */
p_s32 ce_cyl_fuel_trim10(const ce_cyl_cfg *c, int cyl, float rpm, float load);

/* ---- odd fire (OneCylinder::updateCylinderNumber + getAngleOffset) */
/* deg of the cylinder at firing index `index` (0-based position in the firing order) with
   cylinder number `cyl`: cycle * index / ncyl + timing_offset_cylinder[cyl]; 0 when the
   count is not 1..CE_NCYL_MAX */
float ce_cyl_angle_offset(const ce_cyl_cfg *c, int ncyl, int index, int cyl, float cycle);
/* the same in cdeg wrapped to [0, 72000): the TDC of cylinder `cyl` in cefi's scheduler */
p_s32 ce_cyl_tdc_cdeg(const ce_cyl_cfg *c, int ncyl, int index, int cyl, p_s32 cycle);
/* any cylinder with a non-zero offset */
p_bool ce_cyl_is_odd_fire(const ce_cyl_cfg *c, int ncyl);

/* ---- ignition and injection modes */
/* the firing position of cylinder `cyl` (index into fire[], the cylinder at each position);
   0 when it is not in the list */
int ce_cyl_firing_pos(const int *fire, int ncyl, int cyl);
/* getIgnitionPinForIndex: the coil position (index into the firing order) which fires
   firing position `index`; mode is CE_IGN_*. One cylinder: always 0 */
int ce_cyl_coil_index(int mode, int ncyl, int index);
/* getNumberOfSparks: sparks per physical coil per cycle */
int ce_cyl_sparks(int mode, int ncyl);
/* getNumberOfInjections: injections per injector per cycle, mode CE_INJ_* */
int ce_cyl_injections(int mode, int ncyl);
/* getInjectionModeDurationMultiplier */
float ce_cyl_inj_multiplier(int mode, int ncyl);
/* calculateInjectorOutputMask: bit k = injector k; own_index the firing position, firing[]
   the cylinder at each position (0-based) */
p_u32 ce_cyl_inj_mask(int mode, int ncyl, int own_index, const int *firing);

/* ---- wall wetting per injection event */
typedef struct ce_cylst {
    ce_wall wall[CE_NCYL_MAX];  /* InjectionEvent::wallFuel, one per cylinder */
    p_u32 seen[CE_NCYL_MAX];    /* injections already applied to the film */
} ce_cylst;

void  ce_cyl_init(ce_cylst *s);
/* WallFuel::adjust without the film update: the mass to command for `desired` (g) */
float ce_cyl_wall_cmd(const ce_wall *w, int enable, float alpha, float beta, float desired);

P_END_DECLS

#endif
