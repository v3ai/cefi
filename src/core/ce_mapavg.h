/* ce_mapavg.h - MAP averaging over a crank-angle window per cylinder (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/controllers/modules/map_averaging/map_averaging.{h,cpp},
 *   firmware/util/efilib.cpp (isPhaseInRange), util/math/exp_average.h,
 *   firmware/controllers/algo/engine_configuration.cpp (the MAP window defaults),
 *   controllers/trigger/decoders/trigger_structure.cpp (wrapAngle),
 *   controllers/algo/engine_cylinder.cpp (getAngleOffset).
 *
 * rusEFI samples the MAP sensor in the fast ADC and, for every cylinder, averages the
 * samples inside an angle window (start angle and window by rpm, both from tune tables).
 * The averages of the last mapMinBufferLength windows are reduced to their minimum, low-
 * passed with an exponential average and published as the MapFast sensor.
 *
 * cefi splits it in four calls so that nothing here knows the scheduler or the ADC:
 *   ce_mapavg_update()   every fast loop (rusEFI onFastCallback): window start per cylinder
 *                        and duration from rpm;
 *   ce_mapavg_phase()    on every trigger tooth (onEnginePhase): which cylinders' windows
 *                        start between two engine phases, and how many degrees from the
 *                        current phase; the caller turns degrees into time and schedules
 *   ce_mapavg_start()    at that moment, then ce_mapavg_end() after M->duration degrees;
 *   ce_mapavg_adc()      from every fast ADC sample, in volts.
 * Interrupt context: start/end run from the scheduler, adc from the ADC interrupt. rusEFI
 * takes a critical section in start, submit and stop; here those three bracket their
 * shared state with CE_MAPAVG_LOCK()/CE_MAPAVG_UNLOCK() (empty by default: a platform whose
 * ADC interrupt can preempt the scheduler defines them). Deviations: "cefi:" in ce_mapavg.c.
 *
 * Settings are read from the tune where they are (const ce_cfg *): isMapAveragingEnabled,
 * measureMapOnlyInOneCylinder, mapMinBufferLength, mapExpAverageAlpha and the four
 * map_sampling* tables of docs/TUNE_LAYOUT.md (area "sens"); rusEFI's defaults are in
 * ce_p2_sens_defaults(). Interrupt code never reads the tune: ce_mapavg_configure() (main
 * loop, when the tune changed) and ce_mapavg_publish() (with interrupts masked, as
 * ce_engine_publish) hand it what it needs, as the derived members of ce_mapavg. */
#ifndef CE_MAPAVG_H
#define CE_MAPAVG_H

#include "ce_sens.h"

P_BEGIN_DECLS

#ifndef CE_MAPAVG_LOCK
#define CE_MAPAVG_LOCK()
#define CE_MAPAVG_UNLOCK()
#endif

struct ce_cfg;

#define CE_MAPAVG_MAX_CYL   12      /* rusEFI MAX_CYLINDER_COUNT */
#define CE_MAPAVG_TAB       8       /* MAP_ANGLE_SIZE, MAP_WINDOW_SIZE */

typedef struct {
    float angle;                    /* degrees from the current phase to the start of the window */
    p_u8 cyl;                       /* cylinder number, 0 based */
} ce_mapavg_ev;

typedef struct {
    ce_conv *conv;                  /* volts to pressure (MapAverager::setFunction), NULL: not ready */
    ce_sens *out;                   /* the MapFast sensor to publish into, NULL: none */
    /* derived from the tune by ce_mapavg_configure (main loop; read by the interrupts) */
    p_u8 enabled;                   /* isMapAveragingEnabled */
    p_u8 one_cylinder;              /* measureMapOnlyInOneCylinder */
    p_u8 cylinders;                 /* cylindersCount, 1..12 */
    float alpha;                    /* mapExpAverageAlpha after rusEFI's fixup (0 or above 1: 1) */
    /* engine state (rusEFI engineState): what ce_mapavg_update computes (nx_*) and what the
       interrupts read (ce_mapavg_publish copies one to the other) */
    float nx_start[CE_MAPAVG_MAX_CYL];
    float nx_duration, nx_cycle;
    float start[CE_MAPAVG_MAX_CYL]; /* mapAveragingStart: window start per cylinder, 0..cycle */
    float duration;                 /* mapAveragingDuration, degrees; 0 until the first publish */
    float cycle;                    /* engineCycle, 720 or 360 degrees */
    /* output channels */
    p_u8 is_averaging;              /* isMapAveraging */
    p_u8 is_valid;                  /* isMapValid */
    float instant;                  /* instantMAPValue, kPa */
    p_u8 per_cyl[CE_MAPAVG_MAX_CYL];/* mapPerCylinder, kPa */
    /* warnings (rusEFI raises CUSTOM_INSTANT_MAP_DECODING / CUSTOM_UNEXPECTED_MAP_VALUE) */
    p_u32 warn_instant, warn_no_samples;
    /* the MapAverager */
    p_u8 active, cyl;
    p_u32 counter, last_counter;
    float sum;
    /* the running minimum buffer and the exponential filter */
    float buf[CE_MAPAVG_MAX_CYL];
    p_u8 buf_len, buf_idx;
    ce_expavg filt;
} ce_mapavg;

/* init(): conv and out may be set later (they are plain fields) */
void ce_mapavg_init(ce_mapavg *M, ce_conv *conv, ce_sens *out);
/* onConfigurationChange: take what the interrupts need from the tune; the minimum buffer is
   restarted (applyMapMinBufferLength) only when mapMinBufferLength changed, as in rusEFI.
   The caller keeps the interrupts that use M off while it runs (docs/TUNE_LAYOUT.md) */
void ce_mapavg_configure(ce_mapavg *M, const struct ce_cfg *c);
/* each cylinder's TDC offset in the engine cycle (OneCylinder::getAngleOffset): the position
   in the firing order times cycle / cylinders, plus the per-cylinder adjustment (NULL: 0).
   firing_order[k] is the 0-based cylinder fired k-th. */
void ce_mapavg_offsets(float *out, int cylinders, const p_u8 *firing_order, float cycle,
                       const float *adjust);
/* onFastCallback; cyl_offset[i] = TDC offset of cylinder i. The result is what the next
   ce_mapavg_publish makes visible to the interrupts. cycle is 360 or 720 (anything else: 720) */
void ce_mapavg_update(ce_mapavg *M, const struct ce_cfg *c, float rpm, float cycle,
                      const float *cyl_offset);
/* make the last update's windows current (interrupts masked or not running) */
void ce_mapavg_publish(ce_mapavg *M);
/* onEnginePhase: windows starting in [cur, next); returns how many events were written to ev
   (room for CE_MAPAVG_MAX_CYL); 0 when averaging is disabled */
int  ce_mapavg_phase(const ce_mapavg *M, float cur_phase, float next_phase, ce_mapavg_ev *ev);
/* startAveraging: 1 when the caller must schedule ce_mapavg_end() M->duration degrees later;
   0 when aborted (duration 0: the engine is not spinning) */
int  ce_mapavg_start(ce_mapavg *M, int cyl);
/* MapAverager::stop: close the window, publish the averaged minimum (needs now_us for MapFast) */
void ce_mapavg_stop(ce_mapavg *M, p_u32 now_us);
/* endAveraging: stop() and clear isMapAveraging */
void ce_mapavg_end(ce_mapavg *M, p_u32 now_us);
/* MapAverager::submit: convert one sample (volts) and add it to the open window */
ce_sres ce_mapavg_submit(ce_mapavg *M, float volts);
/* MapAverager::onAdcSample; channel_ready = the ADC channel is set up */
void ce_mapavg_adc(ce_mapavg *M, float volts, int channel_ready);
/* filterMapValue: the exponential filter of the MapFast value */
float ce_mapavg_filter(ce_mapavg *M, float v);

P_END_DECLS

#endif
