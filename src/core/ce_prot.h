/* ce_prot.h - shared helpers of the protection / launch / trim libraries (universal C):
 * rusEFI's Hysteresis, MaxLimitWithHysteresis and Timer, the table interpolation
 * (interpolate3d, getClosestBin), and the TinyMT32 random generator behind the spark
 * skip limiter.
 * Translated from rusEFI firmware/controllers/hysteresis.{h,cpp},
 * max_limit_with_hysteresis.h, libfirmware/util/{include/rusefi/timer.h,src/timer.cpp,
 * include/rusefi/interpolation.h}, firmware/util/tinymt32.{h,c} at 4185dc5, (C) rusEFI
 * contributors, GPL v3. Reference: rusefi/rusefi 4185dc5. */
#ifndef CE_PROT_H
#define CE_PROT_H

#include "port.h"

P_BEGIN_DECLS

/* ---- exact float zero test (no == on floats): true for 0.0 and -0.0 */
p_bool ce_pr_is0(float x);

/* ---- Hysteresis (hysteresis.h). */
typedef struct ce_hyst {
    p_bool state;
} ce_hyst;
void   ce_pr_hyst_reset(ce_hyst *h);
/* test(bool rising, bool falling): rising wins, then falling, else previous */
p_bool ce_pr_hyst_b(ce_hyst *h, p_bool rising, p_bool falling);
/* test<R, F>(value, rising, falling): rising when isBefore(rising, value), falling when
   isBefore(value, falling); isBefore is "<" (strict) or "<=" (unstrict). NaN: both false. */
p_bool ce_pr_hyst_f(ce_hyst *h, float value, float rising, float falling,
                    p_bool rising_unstrict, p_bool falling_unstrict);
/* MaxLimitWithHysteresis::checkIfLimitIsExceeded (rising = max, falling = max - hyst);
   unstrict selects UnstrictChecker for the rising comparison only (the falling one is
   strict, as the template default) */
p_bool ce_pr_maxlim(ce_hyst *h, float value, float max_limit, float hysteresis,
                    p_bool unstrict);

/* ---- Timer. Microseconds, p_u32. rusEFI's Timer saturates the elapsed time; here the
   clock wraps after 71.6 minutes, so ce_tmr_poll must run on every timer at least every
   35 minutes (the update functions of ce_limp, ce_als, ce_trq and ce_dfco do it): it
   latches "saturated" once half the range has passed, and a saturated timer reads
   0xFFFFFFFF until the next reset. A fresh timer was "reset far in the past": it has
   elapsed for any time. */
typedef struct ce_tmr {
    p_u32  last;
    p_bool set;
    p_bool sat;
} ce_tmr;
void  ce_tmr_poll(ce_tmr *t, p_u32 now_us);
void  ce_tmr_init(ce_tmr *t);
void  ce_tmr_reset(ce_tmr *t, p_u32 now_us);
p_bool ce_tmr_is_init(const ce_tmr *t);     /* never reset (Timer::InitialState) */
p_u32 ce_tmr_elapsed_us(const ce_tmr *t, p_u32 now_us);   /* 0xFFFFFFFF when never reset */
float ce_tmr_elapsed_s(const ce_tmr *t, p_u32 now_us);
p_bool ce_tmr_has_us(const ce_tmr *t, p_u32 now_us, float us);
p_bool ce_tmr_has_ms(const ce_tmr *t, p_u32 now_us, float ms);
p_bool ce_tmr_has_s(const ce_tmr *t, p_u32 now_us, float s);

/* ---- interpolation (libfirmware interpolation.h) */
typedef struct ce_bin {
    int   idx;
    float frac;
} ce_bin;
/* priv::getBin: clamped at both ends; n >= 2 */
ce_bin ce_pr_bin(float value, const float *bins, int n);
/* priv::getClosestBin: idx of the closest bin, frac = distance in bin steps */
ce_bin ce_pr_closest_bin(float value, const float *bins, int n);
/* interpolate3d: table[row][col] row-major with ncols columns; rows are indexed by
   row_bins/y, columns by col_bins/x (TS order: y first) */
float ce_pr_interp3d(const float *table, const float *row_bins, int nrows, float y,
                     const float *col_bins, int ncols, float x);
/* clampF(min, v, max) */
float ce_pr_clampf(float lo, float v, float hi);

/* ---- default axis helpers (table_helper.h, efilib.cpp) */
/* efiRound: precision 0 returns the value unchanged (rusEFI asserts); round to a multiple of precision (halves away from zero, no -0) */
float ce_pr_efi_round(float value, float precision);
/* setLinearCurve(array, from, to, precision): n >= 2 (n == 1 writes only from); n points from..to, each efiRounded */
void  ce_pr_linear_curve(float *a, int n, float from, float to, float precision);
/* setRpmTableBin: 800..7000 rpm axis, first cell 650 (setRpmBin special case) */
void  ce_pr_rpm_bin(float *a, int n);

/* ---- TinyMT32 (the generator behind SoftSparkLimiter) */
typedef struct ce_tinymt {
    p_u32 status[4];
    p_u32 mat1, mat2, tmat;
} ce_tinymt;
/* tinymt32_init with the parameters at zero, as rusEFI's file-scope generator has them */
void  ce_tinymt_init(ce_tinymt *r, p_u32 seed);
float ce_tinymt_float(ce_tinymt *r);        /* tinymt32_generate_float: [0, 1) */

/* ---- SoftSparkLimiter (launch_control.h). allow_hard_cut is the hard limiter. */
typedef struct ce_spark_lim {
    p_bool allow_hard_cut;
    p_bool was_just_skipped;
    float  target_skip_ratio;
    ce_tinymt rng;
} ce_spark_lim;
void  ce_spark_lim_init(ce_spark_lim *s, p_bool allow_hard_cut);
/* updateTargetSkipRatio; use_hard_skip_in_traction = useHardSkipInTraction; traction
   skip in percent; lua skip as a ratio */
void  ce_spark_lim_update(ce_spark_lim *s, p_bool use_hard_skip_in_traction,
                          float lua_skip, float traction_skip_pct, float launch_or_shift_ratio);
p_bool ce_spark_lim_skip(ce_spark_lim *s);

P_END_DECLS
#endif
