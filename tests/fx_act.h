/* fx_act.h - the old settings structs of the actuator libraries (the fixture of the ported tests).
 * The libraries read the tune in place (ce_act.h): their views hold pointers to the tune's tables. The ported rusEFI tests
 * (tests/test_act.c) were written against settings structs that own their tables, so they keep these (port-actuators'
 * cea_*_cfg of the same names, as fx_*_cfg); the wrappers below write one into a tune, rounded to the stored type, build
 * the library's view of that tune and make the call. The defaults here are port-actuators' (the ones its tests were run
 * with); tests/test_act.c compares them with the tune's own defaults (ce_p2_act_defaults), byte for byte. */
#ifndef FX_ACT_H
#define FX_ACT_H

#include "ce_act.h"
#include "ce_cfg.h"

typedef struct fx_pid_cfg {
    float p_factor, i_factor, d_factor;
    p_s16 offset, period_ms, min_value, max_value;
} fx_pid_cfg;

typedef struct fx_fan_cfg {
    p_s16 on_temp, off_temp;
    p_s8 disable_at_speed, disable_at_speed_hyst;
    p_u8 disable_when_stopped, pwm_enabled;
    p_u16 pwm_frequency;
    p_s16 temp_bins[CEA_FAN_CURVE];
    p_u8 pwm_values[CEA_FAN_CURVE];
    p_u8 min_pwm, max_pwm;
    float soft_start_sec;
    p_u8 ac_mode;
    p_u16 ac_pressure_on, ac_pressure_off;
} fx_fan_cfg;

typedef struct fx_fp_cfg {
    p_u8 mode;
    p_s16 prime_duration_s;
    p_u16 sec_rpm, sec_load;
    p_u8 sec_tps, sec_tps_hyst;
    p_u16 sec_rpm_hyst, sec_load_hyst;
    p_u16 pwm_frequency;
    p_u8 min_duty, max_duty;
    fx_pid_cfg pid;
    p_s16 iterm_min, iterm_max;
    p_u8 aggressive_relief;
    p_u16 relief_max_mass, relief_engage, relief_recover;
    p_u16 target_table[CEA_FP_TBL][CEA_FP_TBL];
    p_u16 target_load_bins[CEA_FP_TBL], target_rpm_bins[CEA_FP_TBL];
    p_u16 duty_table[CEA_FP_TBL][CEA_FP_TBL];
    p_u16 duty_fp_bins[CEA_FP_TBL], duty_rpm_bins[CEA_FP_TBL];
} fx_fp_cfg;

typedef struct fx_alt_cfg {
    p_u8 enabled;
    fx_pid_cfg pid;
    p_s16 iterm_min, iterm_max;
    p_s32 pwm_frequency;
    p_s16 cranking_rpm;
    p_u8 ac_adder;
    p_s16 target_table[CEA_ALT_TBL][CEA_ALT_TBL];
    p_u16 target_load_bins[CEA_ALT_TBL], target_rpm_bins[CEA_ALT_TBL];
} fx_alt_cfg;

typedef struct fx_ltit_cfg {
    p_u8 enabled, ema_alpha, stable_rpm, stable_time, correction_rate, ign_on_delay, ign_off_save_delay;
    float clamp_min, clamp_max, integrator_threshold;
    float clt_bins[CEA_LTIT_N];
    p_u16 table[CEA_LTIT_N];
} fx_ltit_cfg;

typedef struct fx_vvt_adv_cfg {
    p_u8 enabled;
    const float *dist_bins, *pfactor, *oil_bins, *duty;
    p_s16 iterm_min, iterm_max;
} fx_vvt_adv_cfg;

/* the old defaults (scalar-only settings keep their old names: the views are the same structs) */
void cea_ac_defaults(cea_ac_cfg *c);
void cea_tach_defaults(cea_tach_cfg *c);
void cea_speedo_defaults(cea_speedo_cfg *c);
void cea_cel_defaults(cea_cel_cfg *c);
void cea_acr_defaults(cea_acr_cfg *c);
void cea_bench_defaults(cea_bench_cfg *c);
void fx_fan_defaults(fx_fan_cfg *c, int which);
void fx_fp_defaults(fx_fp_cfg *c);
void fx_alt_defaults(fx_alt_cfg *c);
void fx_alt_preset_bins(fx_alt_cfg *c);
void fx_ltit_defaults(fx_ltit_cfg *c);
void fx_vvt_adv_defaults(fx_vvt_adv_cfg *c);

/* write the settings into a tune, rounded to the stored types; fan which: 0 = fan 1, 1 = fan 2 */
void fx_fan_sync(ce_cfg *t, const fx_fan_cfg *c, int which);
void fx_fp_sync(ce_cfg *t, const fx_fp_cfg *c);
void fx_alt_sync(ce_cfg *t, const fx_alt_cfg *c);
void fx_ltit_sync(ce_cfg *t, const fx_ltit_cfg *c);
void fx_vvt_adv_sync(ce_cfg *t, const fx_vvt_adv_cfg *c);
/* the scalar-only settings of the tune's defaults, as the views give them (for the comparison with the old defaults) */
ce_cfg *fx_act_tune(void);

/* the library calls on the old settings (the tune is written first, the view built from it) */
void  fx_fan_slow(cea_fan *f, const fx_fan_cfg *c, const cea_fan_in *in);
void  fx_fp_start(cea_fp *f, const fx_fp_cfg *c);
void  fx_fp_slow(cea_fp *f, const fx_fp_cfg *c, const cea_fp_in *in, p_u32 now_ms);
void  fx_fp_fast(cea_fp *f, const fx_fp_cfg *c, const cea_fp_in *in, float dt_s);
int   fx_alt_setpoint(const fx_alt_cfg *c, const cea_alt_in *in, float *out);
float fx_alt_open_loop(const fx_alt_cfg *c, const cea_alt_in *in);
float fx_alt_closed_loop(cea_alt *a, const fx_alt_cfg *c, const cea_alt_in *in, float target, float obs);
void  fx_alt_fast(cea_alt *a, const fx_alt_cfg *c, const cea_alt_in *in);
int   fx_ltit_has_valid_data(const fx_ltit_cfg *c);
void  fx_ltit_load(cea_ltit *l, const fx_ltit_cfg *c);
float fx_ltit_factor(const cea_ltit *l, const fx_ltit_cfg *c, float clt);
int   fx_ltit_valid_conditions(const cea_ltit *l, const fx_ltit_cfg *c, float idle_integral, p_u32 now_ms);
void  fx_ltit_update(cea_ltit *l, const fx_ltit_cfg *c, float rpm, int idling, int closed_loop, float clt,
                     float target_rpm, float idle_integral, p_u32 now_ms);
int   fx_ltit_check_save(cea_ltit *l, const fx_ltit_cfg *c, p_u16 *out, p_u32 now_ms);
void  fx_ltit_smooth(cea_ltit *l, const fx_ltit_cfg *c, float intensity);
int   fx_vvt_adv_allow(cea_vvt_adv *v, const fx_vvt_adv_cfg *a, int inverted, float target);
float fx_vvt_adv_closed_loop(cea_vvt_adv *v, const fx_vvt_adv_cfg *a, const fx_pid_cfg *pid, int inverted,
                             float target, float observation, float oil_pressure);

#endif /* FX_ACT_H */
