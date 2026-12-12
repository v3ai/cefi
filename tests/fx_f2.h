/* fx_f2.h - the old calls with a float settings struct: each wrapper writes the struct into the tune when it changed and
 * calls the library on the tune. A test includes this header after the library headers, and its calls to the library
 * functions with a settings struct go to the wrappers (test code only). */
#ifndef FX_F2_H
#define FX_F2_H

#include "fx_ignidle.h"
#include "fx_f2_types.h"

float fxw_ce_stage_fraction(ce_stage *s, const ce_stage_cfg *c, float rpm, float load);
#ifndef FX_NO_REDIRECT
#define ce_stage_fraction fxw_ce_stage_fraction
#endif
void fxw_ce_stage_split(ce_stage *s, const ce_stage_cfg *c, const ce_inj_model *primary, const ce_inj_cfg *pcfg, const ce_inj_model *secondary, const ce_inj_cfg *scfg, float rpm, float load, float mass_g, float *dur1_ms, float *dur2_ms);
#ifndef FX_NO_REDIRECT
#define ce_stage_split fxw_ce_stage_split
#endif
float fxw_ce_injph_offset(const ce_injph_cfg *c, float rpm, float load, float cycle);
#ifndef FX_NO_REDIRECT
#define ce_injph_offset fxw_ce_injph_offset
#endif
int fxw_ce_stft_bin(ce_stft *s, const ce_stft_cfg *c, const ce_stft_in *in, float rpm, float load);
#ifndef FX_NO_REDIRECT
#define ce_stft_bin fxw_ce_stft_bin
#endif
int fxw_ce_stft_correction_state(const ce_stft_cfg *c, const ce_stft_in *in);
#ifndef FX_NO_REDIRECT
#define ce_stft_correction_state fxw_ce_stft_correction_state
#endif
int fxw_ce_stft_learning_state(const ce_stft_cfg *c, const ce_stft_in *in, int bank);
#ifndef FX_NO_REDIRECT
#define ce_stft_learning_state fxw_ce_stft_learning_state
#endif
ce_cl_result fxw_ce_stft_correct(ce_stft *s, const ce_stft_cfg *c, const ce_stft_in *in);
#ifndef FX_NO_REDIRECT
#define ce_stft_correct fxw_ce_stft_correct
#endif
float fxw_ce_stft_cyl_trim(const ce_stft_cfg *c, int cylinder, const ce_cl_result *stft, const ce_cl_result *ltft);
float fx_stft_cyl3_trim_raw(const ce_stft_cfg *c, unsigned char raw, const ce_cl_result *stft, const ce_cl_result *ltft);
#ifndef FX_NO_REDIRECT
#define ce_stft_cyl_trim fxw_ce_stft_cyl_trim
#endif
float fxw_ce_lmon_max_allowed(const ce_lmon_cfg *c, const ce_lmon_in *in);
#ifndef FX_NO_REDIRECT
#define ce_lmon_max_allowed fxw_ce_lmon_max_allowed
#endif
p_bool fxw_ce_lmon_is_good(const ce_lmon_cfg *c, const ce_lmon_in *in);
#ifndef FX_NO_REDIRECT
#define ce_lmon_is_good fxw_ce_lmon_is_good
#endif
p_bool fxw_ce_lmon_restore_ok(const ce_lmon_cfg *c, const ce_lmon_in *in);
#ifndef FX_NO_REDIRECT
#define ce_lmon_restore_ok fxw_ce_lmon_restore_ok
#endif
void fxw_ce_lmon_update(ce_lmon *m, const ce_lmon_cfg *c, const ce_lmon_in *in);
#ifndef FX_NO_REDIRECT
#define ce_lmon_update fxw_ce_lmon_update
#endif
void fxw_ce_roll_slow(ce_roll *r, const ce_roll_cfg *c, p_u32 now_us, p_bool rpm_valid, float rpm, p_bool vss_valid, float vss, p_bool switch_pin);
#ifndef FX_NO_REDIRECT
#define ce_roll_slow fxw_ce_roll_slow
#endif
float fxw_ce_roll_fuel_coef(const ce_roll *r, const ce_roll_cfg *c);
#ifndef FX_NO_REDIRECT
#define ce_roll_fuel_coef fxw_ce_roll_fuel_coef
#endif

#endif
