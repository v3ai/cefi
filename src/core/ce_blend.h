/* ce_blend.h - the blend tables (universal C): rusEFI's calculateBlend over the tune's 14 blend_table_s instances.
 * Translated from rusEFI firmware/controllers/math/engine_math.h (calculateBlend) at 4185dc5 (rusefi/rusefi),
 * (C) rusEFI contributors, GPL v3. The one blend implementation of the ignition, the boost control, the fuel
 * (veBlends, targetAfrBlends) and the second tables: ignidle merged it first (step 7); fuel2 adds the second
 * tables and the fuel users on this file at step 8, without its own table copies.
 *
 * The instances are the tune's (area blend: ignBlends1..4, veBlends1..4, boostOpenLoopBlends1..2,
 * boostClosedLoopBlends1..2, targetAfrBlends1..2, rusEFI's order and layout), read in place on every call. The
 * blend parameter and the y-axis override are gppwm channels, read through a callback as rusEFI's
 * readGppwmChannel does. */
#ifndef CE_BLEND_H
#define CE_BLEND_H

#include "port.h"
#include "ce_cfg.h"

P_BEGIN_DECLS

/* the instance numbers, in the tune's order */
#define CE_BLEND_IGN(k)      (k)           /* ignBlends1..4: k = 0..3 */
#define CE_BLEND_VE(k)       (4 + (k))     /* veBlends1..4 */
#define CE_BLEND_BOOST_OL(k) (8 + (k))     /* boostOpenLoopBlends1..2: k = 0..1 */
#define CE_BLEND_BOOST_CL(k) (10 + (k))    /* boostClosedLoopBlends1..2 */
#define CE_BLEND_AFR(k)      (12 + (k))    /* targetAfrBlends1..2 */

#define CE_BLEND_N        8     /* BLEND_TABLE_COUNT: the table's axes */
#define CE_BLEND_FACTOR_N 8     /* BLEND_FACTOR_SIZE */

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

/* readGppwmChannel: the value of `channel` (never CE_GPPWM_ZERO here) into *out and true, or false when the sensor is
   not valid (rusEFI: expected<float>). A NULL callback reads nothing. */
typedef p_bool (*ce_blend_read_fn)(void *ctx, int channel, float *out);

/* BlendResult */
typedef struct ce_blend_result {
    float parameter;    /* BlendParameter: the input's value */
    float bias;         /* Bias: the weight, % */
    float value;        /* Value: weight * table (a ratio of the table's units), 0 when off */
    float y_axis;       /* TableYAxis: the load used */
} ce_blend_result;

/* calculateBlend(blend_table_s, rpm, load) of instance `which` (CE_BLEND_*; a number out of 0..13 gives zeros) */
ce_blend_result ce_blend_calc(const ce_cfg *c, int which, float rpm, float load, ce_blend_read_fn rd, void *ctx);

/* the instance's blendParameter and yAxisOverride (CE_GPPWM_*), for callers that read the channel themselves */
int ce_blend_parameter(const ce_cfg *c, int which);
int ce_blend_yaxis(const ce_cfg *c, int which);

/* what a second table's blend did, for the output channels */
typedef struct ce_blend_info {
    p_bool active;          /* isSecondVeTableActive */
    float  parameter;       /* secondVeBlendParameter */
    float  bias;            /* secondVeBlendBias */
} ce_blend_info;

/* the second VE table of getVe (rusEFI page 4: secondVe*): replaces ve (%) with the second table when pin_active (a hard
   switch), else blends toward it by the weight of the blend curve; returns the new ve in %. The second ignition table is
   ce_igx's. */
float ce_second_ve(const ce_cfg *c, ce_blend_read_fn rd, void *ctx, p_bool pin_active, float rpm, float load, float ve,
                   ce_blend_info *info);
/* getVe: the four veBlends, each result a percentage multiplier (+5 = x1.05); res (may be NULL) receives four results */
float ce_ve_blends(const ce_cfg *c, ce_blend_read_fn rd, void *ctx, float rpm, float load, float ve, ce_blend_result *res);
/* getTargetLambda: the two targetAfrBlends added to the lambda table's value; res (may be NULL) receives two results */
float ce_target_lambda_blends(const ce_cfg *c, ce_blend_read_fn rd, void *ctx, float rpm, float load, float target,
                              ce_blend_result *res);

P_END_DECLS

#endif /* CE_BLEND_H */
