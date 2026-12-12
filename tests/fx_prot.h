/* fx_prot.h - the old calls with a float settings struct: each wrapper writes the struct into the tune when it changed and
 * calls the library on the tune. A test includes this header after the library headers, and its calls to the library
 * functions with a settings struct go to the wrappers (test code only). */
#ifndef FX_PROT_H
#define FX_PROT_H

#include "fx_ignidle.h"
#include "fx_prot_types.h"

void fxw_ce_limp_update(ce_limp *l, const ce_limp_cfg *c, const ce_limp_in *in);
#ifndef FX_NO_REDIRECT
#define ce_limp_update fxw_ce_limp_update
#endif
void fxw_ce_limp_update_rev_limit(ce_limp *l, const ce_limp_cfg *c, p_bool clt_valid, float clt, float rpm);
#ifndef FX_NO_REDIRECT
#define ce_limp_update_rev_limit fxw_ce_limp_update_rev_limit
#endif
float fxw_ce_limp_timing_retard(const ce_limp *l, const ce_limp_cfg *c);
#ifndef FX_NO_REDIRECT
#define ce_limp_timing_retard fxw_ce_limp_timing_retard
#endif
float fxw_ce_limp_fuel_correction(const ce_limp *l, const ce_limp_cfg *c);
#ifndef FX_NO_REDIRECT
#define ce_limp_fuel_correction fxw_ce_limp_fuel_correction
#endif
p_bool fxw_ce_launch_inside_switch(const ce_launch_cfg *c, const ce_launch_in *in);
#ifndef FX_NO_REDIRECT
#define ce_launch_inside_switch fxw_ce_launch_inside_switch
#endif
p_bool fxw_ce_launch_inside_speed(const ce_launch_cfg *c, const ce_launch_in *in);
#ifndef FX_NO_REDIRECT
#define ce_launch_inside_speed fxw_ce_launch_inside_speed
#endif
p_bool fxw_ce_launch_inside_tps(const ce_launch_cfg *c, const ce_launch_in *in);
#ifndef FX_NO_REDIRECT
#define ce_launch_inside_tps fxw_ce_launch_inside_tps
#endif
int fxw_ce_launch_rpm_condition(const ce_launch_cfg *c, float rpm);
#ifndef FX_NO_REDIRECT
#define ce_launch_rpm_condition fxw_ce_launch_rpm_condition
#endif
int fxw_ce_launch_condition(ce_launch *l, const ce_launch_cfg *c, const ce_launch_in *in, float rpm);
#ifndef FX_NO_REDIRECT
#define ce_launch_condition fxw_ce_launch_condition
#endif
void fxw_ce_launch_update(ce_launch *l, const ce_launch_cfg *c, const ce_launch_in *in);
#ifndef FX_NO_REDIRECT
#define ce_launch_update fxw_ce_launch_update
#endif
float fxw_ce_launch_fuel_coefficient(const ce_launch *l, const ce_launch_cfg *c);
#ifndef FX_NO_REDIRECT
#define ce_launch_fuel_coefficient fxw_ce_launch_fuel_coefficient
#endif
p_bool fxw_ce_launch_spark_retard(const ce_launch *l, const ce_launch_cfg *c, float rpm);
#ifndef FX_NO_REDIRECT
#define ce_launch_spark_retard fxw_ce_launch_spark_retard
#endif
p_bool fxw_ce_launch_fuel_retard(const ce_launch *l, const ce_launch_cfg *c, float rpm);
#ifndef FX_NO_REDIRECT
#define ce_launch_fuel_retard fxw_ce_launch_fuel_retard
#endif
p_bool fxw_ce_launch_timing(const ce_launch *l, const ce_launch_cfg *c, float rpm, float advance, float *out);
#ifndef FX_NO_REDIRECT
#define ce_launch_timing fxw_ce_launch_timing
#endif
p_bool fxw_ce_launch_or_pre(const ce_launch *l, const ce_launch_cfg *c);
#ifndef FX_NO_REDIRECT
#define ce_launch_or_pre fxw_ce_launch_or_pre
#endif
p_bool fxw_ce_launch_owns_shared_trigger(const ce_launch *l, const ce_launch_cfg *c);
#ifndef FX_NO_REDIRECT
#define ce_launch_owns_shared_trigger fxw_ce_launch_owns_shared_trigger
#endif
void fxw_ce_trq_update(ce_trq *t, const ce_trq_cfg *c, const ce_trq_in *in, p_bool time_x_valid, float time_x, int gear);
#ifndef FX_NO_REDIRECT
#define ce_trq_update fxw_ce_trq_update
#endif
float fxw_ce_trq_spark_skip_ratio(const ce_trq *t, const ce_trq_cfg *c, p_bool x_valid, float x, int gear);
#ifndef FX_NO_REDIRECT
#define ce_trq_spark_skip_ratio fxw_ce_trq_spark_skip_ratio
#endif
float fxw_ce_trq_ignition_retard(const ce_trq_cfg *c, p_bool x_valid, float x, int gear);
#ifndef FX_NO_REDIRECT
#define ce_trq_ignition_retard fxw_ce_trq_ignition_retard
#endif
p_bool fxw_ce_trq_timing(const ce_trq *t, const ce_trq_cfg *c, p_bool x_valid, float x, int gear, float *out);
#ifndef FX_NO_REDIRECT
#define ce_trq_timing fxw_ce_trq_timing
#endif
void fxw_ce_nos_fast(ce_nos *n, const ce_nos_cfg *c, const ce_nos_in *in);
#ifndef FX_NO_REDIRECT
#define ce_nos_fast fxw_ce_nos_fast
#endif
void fxw_ce_nos_slow(ce_nos *n, const ce_nos_cfg *c, const ce_nos_in *in);
#ifndef FX_NO_REDIRECT
#define ce_nos_slow fxw_ce_nos_slow
#endif
float fxw_ce_nos_fuel_coefficient(const ce_nos *n, const ce_nos_cfg *c);
#ifndef FX_NO_REDIRECT
#define ce_nos_fuel_coefficient fxw_ce_nos_fuel_coefficient
#endif
float fxw_ce_nos_ignition_retard(const ce_nos *n, const ce_nos_cfg *c);
#ifndef FX_NO_REDIRECT
#define ce_nos_ignition_retard fxw_ce_nos_ignition_retard
#endif
p_bool fxw_ce_als_inside_timer(const ce_als *a, const ce_als_cfg *c, p_u32 now_us);
#ifndef FX_NO_REDIRECT
#define ce_als_inside_timer fxw_ce_als_inside_timer
#endif
void fxw_ce_als_update(ce_als *a, const ce_als_cfg *c, const ce_als_in *in);
#ifndef FX_NO_REDIRECT
#define ce_als_update fxw_ce_als_update
#endif
float fxw_ce_als_fuel_correction(const ce_als *a, const ce_als_cfg *c, float intent, float rpm);
#ifndef FX_NO_REDIRECT
#define ce_als_fuel_correction fxw_ce_als_fuel_correction
#endif
float fxw_ce_tc_etb_drop(const ce_tc_cfg *c, float slip, float speed);
#ifndef FX_NO_REDIRECT
#define ce_tc_etb_drop fxw_ce_tc_etb_drop
#endif
float fxw_ce_tc_timing_drop(const ce_tc_cfg *c, float slip, float speed);
#ifndef FX_NO_REDIRECT
#define ce_tc_timing_drop fxw_ce_tc_timing_drop
#endif
float fxw_ce_tc_ign_skip(const ce_tc_cfg *c, float slip, float speed);
#ifndef FX_NO_REDIRECT
#define ce_tc_ign_skip fxw_ce_tc_ign_skip
#endif
void fxw_ce_dfco_update(ce_dfco *d, const ce_dfco_cfg *c, const ce_dfco_in *in);
#ifndef FX_NO_REDIRECT
#define ce_dfco_update fxw_ce_dfco_update
#endif
p_bool fxw_ce_dfco_cut_fuel(const ce_dfco *d, const ce_dfco_cfg *c, p_u32 now_us);
#ifndef FX_NO_REDIRECT
#define ce_dfco_cut_fuel fxw_ce_dfco_cut_fuel
#endif
float fxw_ce_dfco_timing_retard(const ce_dfco *d, const ce_dfco_cfg *c, p_u32 now_us);
#ifndef FX_NO_REDIRECT
#define ce_dfco_timing_retard fxw_ce_dfco_timing_retard
#endif
void fxw_ce_ltft_learn(ce_ltft *l, ce_ltft_state *s, const ce_ltft_cfg *c, const ce_cl_result *in, float rpm, float load, const float *load_bins, const float *rpm_bins, float dt_s, p_bool stft_enabled, p_bool launch_active);
#ifndef FX_NO_REDIRECT
#define ce_ltft_learn fxw_ce_ltft_learn
#endif
ce_cl_result fxw_ce_ltft_get_trims(ce_ltft *l, const ce_ltft_state *s, const ce_ltft_cfg *c, float rpm, float load, const float *load_bins, const float *rpm_bins);
#ifndef FX_NO_REDIRECT
#define ce_ltft_get_trims fxw_ce_ltft_get_trims
#endif

#endif
