/* ce_ctlf.h - rusEFI's float controller helpers (universal C): the Pid class and the
 * 2-D table lookup. Translated from rusEFI firmware/util/math/efi_pid.{h,cpp} and
 * firmware/libfirmware/util/include/rusefi/interpolation.h at 4185dc5, (C) rusEFI contributors, GPL v3. The libraries
 * ce_idlex / ce_boostx / ce_vvtx / ce_igx are built on these. */
#ifndef CE_CTLF_H
#define CE_CTLF_H

#include "port.h"

P_BEGIN_DECLS

/* rusEFI pid_s (pFactor, iFactor, dFactor, offset, periodMs, minValue, maxValue). The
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

/* rusEFI's table_helper.h setLinearCurve(array, from, to, precision) and setRpmBin /
   setRpmTableBin (800 .. 7000): the default-axis builders the rusEFI defaults use. A
   2-entry rpm axis is {idle - 150, top} (rusEFI divides by zero there). */
void  ce_set_linear(float *a, int n, float from, float to, float precision);
void  ce_set_rpm_bin(float *a, int n, float idle_rpm, float top_rpm);
void  ce_set_rpm_table_bin(float *a, int n);

/* interpolate3d(table[rows][cols], rowBins, y, colBins, x): rusEFI's argument order
   (the table is table[row * cols + col]; rows follow y) */
float ce_f3d(const float *table, const float *row_bins, int rows, float y,
             const float *col_bins, int cols, float x);

/* ---- blend_table_s + calculateBlend (controllers/math/engine_math.h) ----
   The blend parameter is a gppwm channel in rusEFI; here the caller reads it and passes the
   value (and whether the channel exists). */
#define CE_BLEND_N      8            /* BLEND_TABLE_COUNT */
#define CE_BLEND_FACTOR 8            /* BLEND_FACTOR_SIZE */

typedef struct ce_blend_cfg {
    float table[CE_BLEND_N * CE_BLEND_N];     /* table[load][rpm], already scaled (BLEND_PRECISION) */
    float load_bins[CE_BLEND_N];
    float rpm_bins[CE_BLEND_N];
    int param_on;                             /* blendParameter != GPPWM_Zero */
    int yaxis_override;                       /* yAxisOverride != GPPWM_Zero */
    float blend_bins[CE_BLEND_FACTOR];        /* blendBins, in the parameter's unit */
    float blend_values[CE_BLEND_FACTOR];      /* blendValues, percent */
} ce_blend_cfg;

typedef struct ce_blend_res {
    float param, bias, value, y_axis;         /* BlendParameter, Bias, Value, TableYAxis */
} ce_blend_res;

/* a disabled blend with ascending bins */
void ce_blend_zero(ce_blend_cfg *b);
/* param_ok/param: readGppwmChannel(blendParameter); yo_ok/yo: readGppwmChannel(yAxisOverride)
   (value_or(0) when invalid) */
void ce_blend_calc(const ce_blend_cfg *cfg, float rpm, float load, int param_ok, float param,
                   int yo_ok, float yo, ce_blend_res *out);

P_END_DECLS

#endif
