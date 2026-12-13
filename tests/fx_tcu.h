/* fx_tcu.h - the old flat settings of the transmission control (the fixture of the ported tests).
 * The library reads the tune in place (ce_tcu_view); the ported rusEFI tests (tests/test_tcu.c) were written against this flat
 * struct, with rusEFI's defaults and its 4R70W preset, so they keep it: fx_tcu_bind writes it into a tune, rounded to the stored
 * types, and builds the library's view of that tune. tests/test_tcu.c compares the tune's own preset (ce_tcu_preset_4r70w) with it. */
#ifndef FX_TCU_H
#define FX_TCU_H

#include "ce_tcu.h"
#include "ce_cfg.h"

typedef struct ce_tcu_tune {
    p_u8  enabled, gear_mode, trans_mode;
    p_u8  solenoid[CE_TCU_SOLENOIDS];           /* tcu_solenoid */
    p_u8  solenoid_mode[CE_TCU_SOLENOIDS];      /* tcu_solenoid_mode */
    p_u8  tcc_onoff_pin, tcc_onoff_mode;        /* tcu_tcc_onoff_solenoid, _mode */
    p_u8  tcc_pwm_pin, tcc_pwm_mode;            /* tcu_tcc_pwm_solenoid, _mode */
    p_u16 tcc_pwm_freq;                         /* tcu_tcc_pwm_solenoid_freq */
    p_u8  pc_pin, pc_mode;                      /* tcu_pc_solenoid_pin, _mode */
    p_u16 pc_freq;                              /* tcu_pc_solenoid_freq */
    p_u8  s32_pin, s32_mode;                    /* tcu_32_solenoid_pin, _mode */
    p_u16 s32_freq;                             /* tcu_32_solenoid_freq */
    p_u8  up_pin, up_mode, down_pin, down_mode;
    p_u8  range_pin[CE_TCU_RANGE_INPUTS];
    p_u8  range_mode[CE_TCU_RANGE_INPUTS];
    p_u8  range_adc[CE_TCU_RANGE_INPUTS];
    float range_bias_ohm;
    p_u8  range_pulldown;
    p_u8  iss_pin, iss_teeth, iss_filter;
    p_u8  oss_pin, oss_teeth, oss_filter;
    float shift_time_ms;
    p_u8  sol_table[CE_TCU_SOLENOIDS * CE_TCU_GEARS];
    p_u8  pc_bins[CE_TCU_WIDTH];
    p_u8  pc_vals[12][CE_TCU_WIDTH];
    p_u8  tcc_tps_bins[8], tcc_lock[8], tcc_unlock[8];
    p_u8  s32_bins[8], s32_vals[8];
    p_u8  shift_tps_bins[CE_TCU_WIDTH];
    p_u8  shift_speed[6][CE_TCU_WIDTH];
    float range[CE_TCU_RANGES + 1][CE_TCU_RANGE_INPUTS];   /* [0] unused */
} ce_tcu_tune;

void fx_tcu_defaults(ce_tcu_tune *t);
void fx_tcu_defaults_4r70w(ce_tcu_tune *t);
/* write the settings into the fixture's tune and view it */
void fx_tcu_bind(ce_tcu_cfg *c, const ce_tcu_tune *t);
/* the same into a tune of the caller's */
void fx_tcu_sync(ce_cfg *dst, const ce_tcu_tune *t);

#endif /* FX_TCU_H */
