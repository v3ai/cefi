/* ce_fpid.h - floating point PID with rusEFI's semantics (universal C).
 * Translated from rusEFI firmware/util/math/efi_pid.h and efi_pid.cpp (class Pid) at
 * 4185dc5, (C) rusEFI contributors, GPL v3. */
#ifndef CE_FPID_H
#define CE_FPID_H

#include "port.h"

P_BEGIN_DECLS

/* rusEFI pid_s: the settings of one PID (a tune structure). */
typedef struct ce_pidcfg {
    float p;              /* pFactor */
    float i;              /* iFactor */
    float d;              /* dFactor */
    p_s16 offset;         /* offset: int16_t in rusEFI */
    p_s16 period_ms;      /* periodMs, used only by ce_fpid_out_period */
    p_s16 min_value;      /* minValue, output limit */
    p_s16 max_value;      /* maxValue, output limit */
} ce_pidcfg;

/* rusEFI Pid (with pid_state_s's public fields). */
typedef struct ce_fpid {
    const ce_pidcfg *par;      /* NULL until ce_fpid_init */
    float target, input, output;
    float d_term, i_term;
    float prev_error;
    float err_amp;             /* errorAmplificationCoef */
    p_s32 reset_counter;
    float i_term_min, i_term_max;
    p_bool cond_integration;   /* conditionalIntegration */
} ce_fpid;

void  ce_fpid_init(ce_fpid *p, const ce_pidcfg *par);   /* initPidClass */
void  ce_fpid_reset(ce_fpid *p);
/* getOutput(target, input, dTime): dTime in seconds */
float ce_fpid_out(ce_fpid *p, float target, float input, float dtime);
/* getOutput(target, input): dTime from par->period_ms, at least 5 ms */
float ce_fpid_out_period(ce_fpid *p, float target, float input);
float ce_fpid_unclamped(ce_fpid *p, float target, float input, float dtime);
/* getUnclampedOutputWithPFactor: P scheduled without changing the calibration */
float ce_fpid_unclamped_pf(ce_fpid *p, float target, float input, float dtime, float pfactor);
/* isSame: the five fields rusEFI compares (p, i, d, offset, period) */
p_bool ce_fpid_is_same(const ce_fpid *p, const ce_pidcfg *other);

P_END_DECLS

#endif
