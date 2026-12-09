/* ce_blend.h - fuel and ignition blend tables, the second VE / ignition tables and the
 * target lambda blends (universal C).
 * Translated from rusEFI firmware/controllers/math/engine_math.h (calculateBlend),
 * algo/airmass/airmass.cpp (getVe: second VE table and veBlends),
 * algo/ignition/ignition_state.cpp (second ignition table, ignBlends),
 * algo/fuel/fuel_computer.cpp (getTargetLambda: targetAfrBlends),
 * controllers/second_tables.{h,cpp}, algo/defaults/default_fuel.cpp and
 * default_ignition.cpp (blend axes) at 4185dc5 (rusefi/rusefi), (C) rusEFI contributors,
 * GPL v3. See ce_blend.c for the deviations.
 *
 * A library: the tables and settings are the C structs below (rusEFI's defaults in the
 * *_defaults functions); the input a table blends on is read through a callback, the way
 * rusEFI reads a gppwm channel. Not wired into ce_engine (no tune fields yet). */
#ifndef CE_BLEND_H
#define CE_BLEND_H

#include "ce_prot.h"

P_BEGIN_DECLS

#define CE_BLEND_N        8     /* BLEND_TABLE_COUNT */
#define CE_BLEND_FACTOR_N 8     /* BLEND_FACTOR_SIZE */
#define CE_VE_BLENDS      4     /* VE_BLEND_COUNT */
#define CE_IGN_BLENDS     4     /* IGN_BLEND_COUNT */
#define CE_AFR_BLENDS     2     /* TARGET_AFR_BLEND_COUNT */
#define CE_SECOND_VE_N    16    /* VE_LOAD_COUNT / VE_RPM_COUNT */
#define CE_SECOND_IGN_N   16    /* IGN_LOAD_COUNT / IGN_RPM_COUNT */

/* gppwm_channel_e (rusefi_enums.h): the inputs a blend can use */
#define CE_GPPWM_ZERO            0
#define CE_GPPWM_TPS             1
#define CE_GPPWM_MAP             2
#define CE_GPPWM_CLT             3
#define CE_GPPWM_IAT             4
#define CE_GPPWM_FUEL_LOAD       5
#define CE_GPPWM_IGN_LOAD        6
#define CE_GPPWM_AUX_TEMP1       7
#define CE_GPPWM_AUX_TEMP2       8
#define CE_GPPWM_ACCEL_PEDAL     9
#define CE_GPPWM_VBATT           10
#define CE_GPPWM_VVT_1I          11
#define CE_GPPWM_VVT_1E          12
#define CE_GPPWM_VVT_2I          13
#define CE_GPPWM_VVT_2E          14
#define CE_GPPWM_ETHANOL         15
#define CE_GPPWM_AUX_LINEAR1     16
#define CE_GPPWM_AUX_LINEAR2     17
#define CE_GPPWM_GPPWM_OUT1      18
#define CE_GPPWM_GPPWM_OUT2      19
#define CE_GPPWM_GPPWM_OUT3      20
#define CE_GPPWM_GPPWM_OUT4      21
#define CE_GPPWM_LUA_GAUGE1      22
#define CE_GPPWM_LUA_GAUGE2      23
#define CE_GPPWM_RPM             24
#define CE_GPPWM_DETECTED_GEAR   25
#define CE_GPPWM_BARO            26
#define CE_GPPWM_EGT1            27
#define CE_GPPWM_EGT2            28
#define CE_GPPWM_AUX_LINEAR3     29
#define CE_GPPWM_AUX_LINEAR4     30
#define CE_GPPWM_VEHICLE_SPEED   31
#define CE_GPPWM_OIL_PRESSURE    32
#define CE_GPPWM_OIL_TEMP        33
#define CE_GPPWM_FUEL_PRESSURE   34
#define CE_GPPWM_THROTTLE_RATIO  35

/* readGppwmChannel: gets the value of channel (never CE_GPPWM_ZERO here) into *out and
   returns true, or returns false when the sensor is not valid (rusEFI: expected<float>) */
typedef p_bool (*ce_blend_read_fn)(void *ctx, int channel, float *out);

/* blend_table_s (the values already in their units: rusEFI stores them scaled). table is
   [load][rpm]. */
typedef struct ce_blend_table {
    float table[CE_BLEND_N][CE_BLEND_N];   /* table, in the blend's units (%, deg, lambda) */
    float load_bins[CE_BLEND_N];           /* loadBins */
    float rpm_bins[CE_BLEND_N];            /* rpmBins */
    int   blend_parameter;                 /* blendParameter (gppwm_channel_e); 0 = off */
    int   y_axis_override;                 /* yAxisOverride (gppwm_channel_e); 0 = none */
    float blend_bins[CE_BLEND_FACTOR_N];   /* blendBins: the parameter axis */
    float blend_values[CE_BLEND_FACTOR_N]; /* blendValues, %: the weight at each bin */
} ce_blend_table;

/* BlendResult */
typedef struct ce_blend_result {
    float parameter;    /* BlendParameter: the input's value */
    float bias;         /* Bias: the weight, % */
    float value;        /* Value: weight * table, or the raw table value (flat tables) */
    float y_axis;       /* TableYAxis: the load used */
} ce_blend_result;

/* defaults of one blend table: the linear axes of default_fuel.cpp / default_ignition.cpp
   (load 0..100, rpm 0..7000, blend bins and values 0..100); table all 0, off */
void ce_blend_table_defaults(ce_blend_table *b);
/* the targetAfrBlends defaults: as above but the load bins stay 0 (default_fuel.cpp) */
void ce_blend_table_defaults_target_afr(ce_blend_table *b);

/* calculateBlend(blend_table_s, rpm, load) */
ce_blend_result ce_blend_calc(const ce_blend_table *b, ce_blend_read_fn rd, void *ctx,
                              float rpm, float load);

/* the settings and tables of TS page 4 (page4_s) */
typedef struct ce_second_tables {
    float  ve_table[CE_SECOND_VE_N][CE_SECOND_VE_N];     /* secondVeTable, % [load][rpm] */
    float  ve_load_bins[CE_SECOND_VE_N];                 /* secondVeLoadBins */
    float  ve_rpm_bins[CE_SECOND_VE_N];                  /* secondVeRpmBins */
    int    ve_blend_parameter;                           /* secondVeBlendParameter */
    float  ve_blend_bins[CE_BLEND_FACTOR_N];             /* secondVeBlendBins */
    float  ve_blend_values[CE_BLEND_FACTOR_N];           /* secondVeBlendValues, % */
    float  ign_table[CE_SECOND_IGN_N][CE_SECOND_IGN_N];  /* secondIgnitionTable, deg */
    float  ign_load_bins[CE_SECOND_IGN_N];               /* secondIgnitionLoadBins */
    float  ign_rpm_bins[CE_SECOND_IGN_N];                /* secondIgnitionRpmBins */
    int    ign_blend_parameter;                          /* secondIgnitionBlendParameter */
    float  ign_blend_bins[CE_BLEND_FACTOR_N];            /* secondIgnitionBlendBins */
    float  ign_blend_values[CE_BLEND_FACTOR_N];          /* secondIgnitionBlendValues, % */
    /* the pin inputs (secondVeTableInput, secondIgnitionTableInput) are read by the
       caller and passed as "pin active" */
} ce_second_tables;

/* secondTablesSetDefaults: the second tables start as copies of the primary ones, the
   blend curves 0..100; ve / ign are [load][rpm] with the given sizes (<= 16 each) */
void ce_second_tables_defaults(ce_second_tables *s,
                               const float *ve, const float *ve_load_bins, const float *ve_rpm_bins,
                               int ve_nload, int ve_nrpm,
                               const float *ign, const float *ign_load_bins, const float *ign_rpm_bins,
                               int ign_nload, int ign_nrpm);

/* what a blend did, for the output channels */
typedef struct ce_blend_info {
    p_bool active;          /* isSecondVeTableActive / isSecondIgnitionTableActive */
    float  parameter;       /* secondVeBlendParameter ... */
    float  bias;            /* secondVeBlendBias ... */
} ce_blend_info;

/* the second VE table in getVe: replaces ve (%) with the second table when pin_active,
   else blends toward it by the weight; returns the new ve in % */
float ce_second_ve(const ce_second_tables *s, ce_blend_read_fn rd, void *ctx, p_bool pin_active,
                   float rpm, float load, float ve, ce_blend_info *info);
/* the second ignition table in getAdvance: same, in degrees */
float ce_second_ign(const ce_second_tables *s, ce_blend_read_fn rd, void *ctx, p_bool pin_active,
                    float rpm, float load, float advance, ce_blend_info *info);

/* getVe: the veBlends loop, each result a percentage multiplier (+5 = x1.05); results
   are stored in res[n] when res is not null; returns the new ve in % */
float ce_ve_blends(const ce_blend_table *b, int n, ce_blend_read_fn rd, void *ctx,
                   float rpm, float load, float ve, ce_blend_result *res);
/* getAdvance: the ignBlends loop, each result added in degrees */
float ce_ign_blends(const ce_blend_table *b, int n, ce_blend_read_fn rd, void *ctx,
                    float rpm, float load, float advance, ce_blend_result *res);
/* getTargetLambda: targetAfrBlends added to the lambda table's value */
float ce_target_lambda_blends(const ce_blend_table *b, int n, ce_blend_read_fn rd, void *ctx,
                              float rpm, float load, float target, ce_blend_result *res);

P_END_DECLS
#endif
