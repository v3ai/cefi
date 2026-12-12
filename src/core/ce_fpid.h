/* ce_fpid.h - rusEFI's float PID (universal C): the Pid class with its industrial and CIC variants.
 * Translated from rusEFI firmware/util/math/efi_pid.{h,cpp} at 4185dc5, (C) rusEFI contributors, GPL v3. The one PID
 * of the controller libraries (ce_idlex, ce_boostx, ce_vvtx, later the ETB, the actuators and Lua's Pid classes).
 *
 * The settings are rusEFI's pid_s: F32 pFactor, iFactor, dFactor, S16 offset, periodMs, minValue, maxValue, as seven
 * members of the tune (<name>_pFactor ... <name>_maxValue, e.g. idleRpmPid). A ce_fpid_cfg is the small view of
 * them a library builds from the tune before it runs the PID (CE_FPID_VIEW below: seven loads, 28 bytes); the PID
 * reads the view live, as rusEFI's Pid reads its pid_s. */
#ifndef CE_FPID_H
#define CE_FPID_H

#include "port.h"

P_BEGIN_DECLS

/* rusEFI pid_s (pFactor, iFactor, dFactor, offset, periodMs, minValue, maxValue) as the view of it the PID reads. The
   tune stores offset/periodMs/minValue/maxValue as int16; here all are float. */
typedef struct ce_fpid_cfg {
    float p, i, d;
    float offset;
    float period_ms;
    float min_v, max_v;
} ce_fpid_cfg;

#define CE_FPID_MIN_PERIOD_MS 5      /* PID_MINIMAL_PERIOD_MS */
#define CE_FPID_CIC_SHIFT     5      /* PID_AVG_BUF_SIZE_SHIFT */
#define CE_FPID_CIC_SIZE      32     /* PID_AVG_BUF_SIZE */

#define CE_FPID_PARALLEL   0         /* Pid */
#define CE_FPID_INDUSTRIAL 1         /* PidIndustrial */
#define CE_FPID_CIC        2         /* PidCic */

typedef struct ce_fpid {
    const ce_fpid_cfg *cfg;
    int kind;                         /* CE_FPID_* */
    float target, input, output;      /* pid_state_s */
    float i_term, d_term, prev_err;
    p_u32 reset_counter;               /* unsigned: wraps without UB (rusEFI: int) */
    float err_amp;                    /* errorAmplificationCoef */
    float i_term_min, i_term_max;
    int cond_integration;             /* conditionalIntegration */
    float antiwindup_freq;            /* PidIndustrial */
    float deriv_filter_loss;
    float cic_buf[CE_FPID_CIC_SIZE];  /* PidCic */
    float cic_inv;
    p_u32 cic_count;                  /* unsigned; 2^32 is a multiple of 32*32 so the bucket position is continuous across the wrap */
} ce_fpid;

/* initPidClass(): kind = CE_FPID_*; the cfg must outlive the pid (it is read live,
   as rusEFI reads the configuration live) */
void  ce_fpid_init(ce_fpid *p, const ce_fpid_cfg *cfg, int kind);
void  ce_fpid_reset(ce_fpid *p);
/* getOutput(target, input) with dTime from the period; getOutput(.., dTime) */
float ce_fpid_out_period(ce_fpid *p, float target, float input);
float ce_fpid_out(ce_fpid *p, float target, float input, float dtime);
float ce_fpid_unclamped(ce_fpid *p, float target, float input, float dtime);
float ce_fpid_unclamped_pf(ce_fpid *p, float target, float input, float dtime, float pfactor);
void  ce_fpid_set_err_amp(ce_fpid *p, float coef);
/* isSame(): P, I, D, offset and period equal */
int   ce_fpid_same(const ce_fpid *p, const ce_fpid_cfg *other);
/* GET_PERIOD_LIMITED * 0.001 */
float ce_fpid_period_s(const ce_fpid_cfg *c);

P_END_DECLS

/* fill a ce_fpid_cfg `v` (a pointer) from the tune's pid_s members <n>_pFactor ... <n>_maxValue */
#define CE_FPID_VIEW(v, c, n) do { \
        (v)->p = (c)->n##_pFactor; (v)->i = (c)->n##_iFactor; (v)->d = (c)->n##_dFactor; \
        (v)->offset = (float)(c)->n##_offset; (v)->period_ms = (float)(c)->n##_periodMs; \
        (v)->min_v = (float)(c)->n##_minValue; (v)->max_v = (float)(c)->n##_maxValue; \
    } while (0)

#endif
