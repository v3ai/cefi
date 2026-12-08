/* ce_ltft.h - long-term fuel trim (learn from the short-term trim, apply per cell,
 * fold into the VE table) translated from rusEFI (universal C).
 * Translated from rusEFI firmware/controllers/long_term_fuel_trim.{h,cpp} at 4185dc5
 * (rusefi/rusefi), (C) rusEFI contributors, GPL v3. See ce_ltft.c for the deviations.
 *
 * A library: the trims live in a ce_ltft_state (CE_LTFT_BANKS x load x rpm floats, the
 * rusEFI TS page 0x0200 layout minus the scaling); persistence (rusEFI storageWrite)
 * is the caller's: ce_ltft_hit() counts learn hits, and save_requested tells the caller
 * to write the state out. */
#ifndef CE_LTFT_H
#define CE_LTFT_H

#include "ce_prot.h"

P_BEGIN_DECLS

#define CE_LTFT_BANKS 2         /* FT_BANK_COUNT */
#define CE_LTFT_LOAD  16        /* VE_LOAD_COUNT */
#define CE_LTFT_RPM   16        /* VE_RPM_COUNT */
#define CE_LTFT_REGIONS 4       /* STFT_CELL_COUNT: idle, overrun, power, cruise */
#define CE_LTFT_SAVE_AFTER_HITS 1000
#define CE_LTFT_MAX_ADJ 0.25f   /* +-25 % maximum */

/* ft_region_e */
#define CE_FT_IDLE    0
#define CE_FT_OVERRUN 1
#define CE_FT_POWER   2
#define CE_FT_CRUISE  3

typedef struct ce_ltft_cfg {
    p_bool enabled;             /* ltft.enabled: gather */
    p_bool correction_enabled;  /* ltft.correctionEnabled: apply */
    float  deadband;            /* ltft.deadband, % */
    float  max_add;             /* ltft.maxAdd, % */
    float  max_remove;          /* ltft.maxRemove, % */
    float  time_constant[CE_LTFT_REGIONS];  /* ltft.timeConstant, s */
} ce_ltft_cfg;

/* ClosedLoopFuelResult */
typedef struct ce_cl_result {
    int   region;
    float banks[CE_LTFT_BANKS];
} ce_cl_result;

typedef struct ce_ltft_state {
    float trims[CE_LTFT_BANKS][CE_LTFT_LOAD][CE_LTFT_RPM];
} ce_ltft_state;

typedef struct ce_ltft {
    p_bool learning;            /* ltftLearning */
    p_bool correcting;          /* ltftCorrecting */
    p_bool save_pending, load_pending, load_error;
    p_bool save_requested;      /* a save should be queued (saveRequestNeeded) */
    unsigned long cnt_hit, cnt_miss, cnt_deadband;
    float  accumulated[CE_LTFT_BANKS];  /* ltftAccummulatedCorrection */
    float  correction[CE_LTFT_BANKS];   /* ltftCorrection */
    p_bool ve_need_refresh;
    p_bool show_update;
} ce_ltft;

void ce_ltft_cfg_defaults(ce_ltft_cfg *c);
void ce_ltft_state_reset(ce_ltft_state *s);        /* LtftState::reset: all trims 0 */
void ce_ltft_init(ce_ltft *l, ce_ltft_state *s);   /* init(): no load pending, reset */
void ce_ltft_reset(ce_ltft *l, ce_ltft_state *s);
/* learn: one fast-callback step of length dt_s; stft_enabled = the short-term trim is
   correcting (stftCorrectionState == stftEnabled), launch_active =
   launchController.isLaunchOrPreLaunchCondition(). load_bins/rpm_bins: the VE axes. */
void ce_ltft_learn(ce_ltft *l, ce_ltft_state *s, const ce_ltft_cfg *c, const ce_cl_result *in,
                   float rpm, float load, const float *load_bins, const float *rpm_bins,
                   float dt_s, p_bool stft_enabled, p_bool launch_active);
/* getTrims: per-bank multipliers (1 + trim), interpolated over the VE axes */
ce_cl_result ce_ltft_get_trims(ce_ltft *l, const ce_ltft_state *s, const ce_ltft_cfg *c,
                               float rpm, float load, const float *load_bins,
                               const float *rpm_bins);
/* LtftState::applyToVe + reset: ve[load][rpm] is multiplied by the mean of the banks'
   (1 + trim), the trims are cleared */
void ce_ltft_apply_to_ve(ce_ltft *l, ce_ltft_state *s, float *ve);
/* the storage load handshake (production init(): ltftLoadPending = storageReqestReadID).
   load_begin marks the read as requested; learning and correction wait for it.
   loaded(ok) is LongTermFuelTrim::load(), called by the storage manager when the record
   is ready: the caller has filled s->trims when ok, otherwise they are reset. */
void ce_ltft_load_begin(ce_ltft *l);
void ce_ltft_loaded(ce_ltft *l, ce_ltft_state *s, p_bool ok);
/* onSlowCallback: gives up waiting for the stored trims after 5 s of running */
void ce_ltft_slow(ce_ltft *l, ce_ltft_state *s, float secs_since_start);
/* the store/load status as in rusEFI: store() marks the save done */
void ce_ltft_stored(ce_ltft *l);
p_bool ce_ltft_ve_updated(ce_ltft *l);

P_END_DECLS
#endif
