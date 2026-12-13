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
#include "ce_cfg.h"
#include "ce_store.h"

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



/* ClosedLoopFuelResult */
typedef struct ce_cl_result {
    int   region;
    float banks[CE_LTFT_BANKS];
} ce_cl_result;

typedef struct ce_ltft_state {
    float trims[CE_LTFT_BANKS][CE_LTFT_LOAD][CE_LTFT_RPM];
    /* a page write that ends inside an element (a TunerStudio chunk boundary) whose bytes so far do not form a value the page takes:
       the merged bytes wait here for the rest of the element (ce_ltft_page_write) */
    unsigned char hold[4];
    p_u16 hold_e;               /* the element held */
    p_u8 hold_mask;             /* the bytes of it written since (bit k: byte k); 0: nothing held */
} ce_ltft_state;

/* TunerStudio's page 0x0200 (rusEFI TS_PAGE_LTFT_TRIMS): ltft_table_bank1 then ltft_table_bank2, F32 little-endian 16x16 each (the
   state's trims, percent), 2048 bytes. The firmware stores it as the record CEF5 (internal page CE_PG_LTFT) when it is changed and the
   engine stops; TunerStudio does not burn it. */
#define CE_LTFT_PAGE_SIZE (CE_LTFT_BANKS * CE_LTFT_LOAD * CE_LTFT_RPM * 4)
/* the page bytes [off, off + n) of the trims (n and off within the page) */
void ce_ltft_page_read(const ce_ltft_state *s, size_t off, unsigned char *out, size_t n);
/* a write into the page: whole and partial elements; a value that is not finite or is outside the page's limits (-0.35 .. 0.35, the .ini shows percent)
   is not taken (the element keeps its value). A chunk that ends inside an element is merged over the element's bytes: when that is a value the page
   takes it is taken at once; when it is not, the merged bytes are held until the rest of the element comes (one element at a time), and an element all
   four bytes of which have been written without forming a value the page takes is refused. Returns a mask: CE_LTFT_W_CHANGED when any element changed (the
   platform stores the trims), CE_LTFT_W_REFUSED when a value was refused (the platform answers the write with an error code, so TunerStudio's
   CRC check does not pass silently). A chunk can carry both: the accepted elements are live and are stored. */
#define CE_LTFT_W_CHANGED 1
#define CE_LTFT_W_REFUSED 2
int ce_ltft_page_write(ce_ltft_state *s, size_t off, const unsigned char *in, size_t n);
/* the stored record (CEF5: the page's bytes, trailing zero words trimmed) into the state; a record that is too long or has a bad
   element is refused (0), the state is then reset */
int ce_ltft_load_record(ce_ltft_state *s, const unsigned char *p, size_t n);
/* the streaming source of the record for ce_store_save */
typedef struct ce_ltft_src {
    ce_store_src src;
    const ce_ltft_state *s;
} ce_ltft_src;
void ce_ltft_src_init(ce_ltft_src *x, const ce_ltft_state *s);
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

void ce_ltft_state_reset(ce_ltft_state *s);        /* LtftState::reset: all trims 0 */
void ce_ltft_init(ce_ltft *l, ce_ltft_state *s);   /* init(): no load pending, reset */
void ce_ltft_reset(ce_ltft *l, ce_ltft_state *s);
/* learn: one fast-callback step of length dt_s; stft_enabled = the short-term trim is
   correcting (stftCorrectionState == stftEnabled), launch_active =
   launchController.isLaunchOrPreLaunchCondition(). load_bins/rpm_bins: the VE axes. */
void ce_ltft_learn(ce_ltft *l, ce_ltft_state *s, const ce_cfg *c, const ce_cl_result *in,
                   float rpm, float load, const float *load_bins, const float *rpm_bins,
                   float dt_s, p_bool stft_enabled, p_bool launch_active);
/* getTrims: per-bank multipliers (1 + trim), interpolated over the VE axes */
ce_cl_result ce_ltft_get_trims(ce_ltft *l, const ce_ltft_state *s, const ce_cfg *c,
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
