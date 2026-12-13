/* ce_ignidle_out.c - the libraries' states for the output channels, see ce_ignidle_out.h. */
#include <string.h>
#include "ce_ignidle_out.h"
#include "ce_fmath.h"
#include "ce_cfg.h"

#define FL(cond, bit) ((cond) ? (bit) : 0u)

void ce_ignidle_publish(ce_ignidle_out *o, const ce_igx *g, const ce_ix *x, const ce_bx *b, const ce_vx *v, const ce_vl *l)
{
    int i;

    memset(o, 0, sizeof(*o));
    if (g != 0) {
        o->traction_drop = g->traction_drop;
        o->iat_corr = g->iat_corr;
        o->clt_corr = g->clt_corr;
        o->pid_corr = g->pid_corr;
        o->dfco_retard = g->dfco_retard;
        o->base_dwell = g->base_dwell;
        o->spark_dwell = g->spark_dwell;
        o->dwell_angle = g->dwell_angle;
        o->dwell_volt_corr = g->dwell_volt_corr;
        o->traction_skip = g->traction_skip;
        o->load_dot = g->load_dot;
        o->rpm_dot = g->rpm_dot;
        o->rpm_idle_dot = g->rpm_idle_dot;
        o->second_blend_bias = g->second_blend_bias;
        o->multispark_count = g->ms_count;
        for (i = 0; i < CE_IGX_BLENDS; i++) {
            o->blend_param[i] = g->blend_param[i];
            o->blend_bias[i] = g->blend_bias[i];
            o->blend_out[i] = g->blend_out[i];
            o->blend_y[i] = g->blend_y[i];
        }
        o->second_table_active = g->second_table_active;
        o->ri_engaged = g->ri_engaged;
        o->ri_too_low_clt = g->ri_too_low_clt;
        o->ri_tps_too_high = g->ri_tps_too_high;
    }
    if (x != 0) {
        o->idle_state = x->idle_state;
        o->base_position = x->base_position;
        o->iac_by_rpm_taper = x->iac_by_rpm_taper;
        o->closed_loop = x->closed_loop_out;
        o->current_position = x->current_position;
        o->idle_target = x->idle_target;
        o->idle_entry = x->idle_entry;
        o->idle_exit = x->idle_exit;
        o->target_rpm_by_clt = x->target_rpm_by_clt;
        o->target_rpm_ac = x->target_rpm_ac;
        o->idle_target_airmass = (int)x->mfi.target_airmass;
        o->idle_target_flow = x->mfi.target_flow;
        o->idle_flags = FL(x->is_cranking, CE_IDF_CRANKING) | FL(x->is_iac_table_for_coasting, CE_IDF_IAC_COAST_TABLE) |
                        FL(x->need_reset, CE_IDF_NEED_RESET) | FL(x->in_dead_zone, CE_IDF_DEAD_ZONE) |
                        FL(x->bad_tps, CE_IDF_BAD_TPS) | FL(x->looks_like_running, CE_IDF_LOOKS_RUNNING) |
                        FL(x->looks_like_coasting, CE_IDF_LOOKS_COASTING) |
                        FL(x->looks_like_crank_to_idle, CE_IDF_LOOKS_CRANK_IDLE) |
                        FL(x->is_idle_coasting, CE_IDF_IDLE_COASTING) | FL(x->is_closed_loop, CE_IDF_CLOSED_LOOP) |
                        FL(x->is_idling, CE_IDF_IDLING) | FL(x->might_reset_pid, CE_IDF_MIGHT_RESET) |
                        FL(x->should_reset_pid, CE_IDF_SHOULD_RESET) | FL(x->was_reset_pid, CE_IDF_WAS_RESET);
    }
    if (b != 0) {
        o->boost_target = b->control_target;
        o->boost_output = b->output;
        o->open_loop_part = b->open_loop_part;
        o->lua_target_mult = b->lua_target_mult;
        o->lua_open_add = b->lua_open_add;
        o->lua_target_add = b->lua_target_add;
        o->open_loop_y = b->open_loop_y_axis;
        o->closed_loop_part = b->closed_loop_part;
        o->boost_flags = FL(b->is_plant_valid, CE_BXF_PLANT_VALID) | FL(b->is_not_closed_loop, CE_BXF_NOT_CLOSED_LOOP) |
                         FL(b->is_tps_invalid, CE_BXF_TPS_INVALID) | FL(b->is_zero_rpm, CE_BXF_ZERO_RPM) |
                         FL(b->is_below_cl_threshold, CE_BXF_BELOW_CL) | FL(b->rpm_too_low, CE_BXF_RPM_TOO_LOW) |
                         FL(b->tps_too_low, CE_BXF_TPS_TOO_LOW) | FL(b->map_too_low, CE_BXF_MAP_TOO_LOW) |
                         FL(b->is_boost_controlled, CE_BXF_CONTROLLED);
    }
    if (v != 0)
        for (i = 0; i < CE_VX_CAMS; i++) {
            o->vvt_target[i] = v[i].target;
            o->vvt_output[i] = v[i].output;
        }
    if (l != 0)
        o->vvl_flags = FL(l->tps_cond, CE_VLF_TPS) | FL(l->clt_cond, CE_VLF_CLT) | FL(l->map_cond, CE_VLF_MAP) |
                       FL(l->afr_cond, CE_VLF_AFR) | FL(l->rpm_cond, CE_VLF_RPM) | FL(l->cond, CE_VLF_COND);
}

/* ---------------------------------------------------------------- the channels */

static void p16(unsigned char *b, int off, p_s32 v)
{
    p_u32 u = (p_u32)v;

    b[off] = (unsigned char)(u & 0xFFu);
    b[off + 1] = (unsigned char)((u >> 8) & 0xFFu);
}

static void p32(unsigned char *b, int off, p_u32 v)
{
    p16(b, off, (p_s32)(v & 0xFFFFu));
    p16(b, off + 2, (p_s32)((v >> 16) & 0xFFFFu));
}

static void pf(unsigned char *b, int off, float v)
{
    p32(b, off, ce_f32_to_bits(ce_fisnan(v) ? 0.0f : v));
}

/* a scaled channel: round(v / scale) in the type's range */
static p_s32 sc16(float v, float scale)
{
    return ce_clamp(ce_f2i_round(v / scale), -32768L, 32767L);
}

static unsigned char sc8u(float v, float scale)
{
    return (unsigned char)ce_clamp(ce_f2i_round(v / scale), 0L, 255L);
}

void ce_ignidle_och_ign(const ce_ignidle_out *o, unsigned char *b)
{
    int i;

    p16(b, 1160, sc16(o->traction_drop, 0.02f));
    p16(b, 1162, sc16(o->iat_corr, 0.01f));
    p16(b, 1164, sc16(o->clt_corr, 0.01f));
    p16(b, 1166, sc16(o->pid_corr, 0.01f));
    p16(b, 1168, sc16(o->dfco_retard, 0.01f));
    pf(b, 1170, o->base_dwell);
    pf(b, 1174, o->spark_dwell);
    pf(b, 1178, o->dwell_angle);
    pf(b, 1182, o->dwell_volt_corr);
    pf(b, 1186, o->traction_skip);
    pf(b, 1190, o->load_dot);
    p16(b, 1194, o->rpm_dot);
    p16(b, 1196, o->rpm_idle_dot);
    b[1198] = sc8u(o->second_blend_bias, 0.5f);
    b[1199] = (unsigned char)(o->multispark_count < 0 ? 0 : (o->multispark_count > 255 ? 255 : o->multispark_count));
    for (i = 0; i < CE_IGX_BLENDS; i++) {
        p16(b, 1200 + 2 * i, sc16(o->blend_param[i], 0.1f));
        b[1208 + i] = sc8u(o->blend_bias[i], 0.5f);
        p16(b, 1212 + 2 * i, sc16(o->blend_out[i], 0.01f));
        p16(b, 1220 + 2 * i, sc16(o->blend_y[i], 0.1f));
    }
    b[1228] = (unsigned char)(FL(o->second_table_active, CE_IGF_SECOND_TABLE) | FL(o->ri_engaged, CE_IGF_RI_ENGAGED) |
                              FL(o->ri_too_low_clt, CE_IGF_RI_LOW_CLT) | FL(o->ri_tps_too_high, CE_IGF_RI_TPS_HIGH));
}

void ce_ignidle_och_idle(const ce_ignidle_out *o, unsigned char *b)
{
    p32(b, 1240, (p_u32)o->idle_state);
    pf(b, 1244, o->base_position);
    pf(b, 1248, o->iac_by_rpm_taper);
    pf(b, 1252, o->closed_loop);
    pf(b, 1256, o->current_position);
    p16(b, 1260, o->idle_target);
    p16(b, 1262, o->idle_entry);
    p16(b, 1264, o->idle_exit);
    p32(b, 1268, (p_u32)o->target_rpm_by_clt);
    p32(b, 1272, (p_u32)o->target_rpm_ac);
    p16(b, 1276, (p_s32)o->idle_flags);
    p16(b, 1280, o->idle_target_airmass);
    p16(b, 1282, sc16(o->idle_target_flow, 0.01f));
}

void ce_ignidle_och_boost(const ce_ignidle_out *o, unsigned char *b)
{
    p16(b, 1288, sc16(o->boost_target, 1.0f / 30.0f));
    p16(b, 1290, sc16(o->boost_output, 0.01f));
    pf(b, 1292, o->open_loop_part);
    pf(b, 1296, o->lua_target_mult);
    pf(b, 1300, o->lua_open_add);
    p16(b, 1304, sc16(o->lua_target_add, 0.5f));
    p16(b, 1306, sc16(o->open_loop_y, 0.1f));
    b[1308] = (unsigned char)ce_clamp(ce_f2i_round(o->closed_loop_part / 0.5f), -128L, 127L);
    p16(b, 1310, (p_s32)o->boost_flags);
}

void ce_ignidle_och_vvt(const ce_ignidle_out *o, unsigned char *b)
{
    int i;

    for (i = 0; i < CE_VX_CAMS; i++) {
        b[1360 + i] = (unsigned char)ce_clamp(ce_f2i_round(o->vvt_target[i]), -128L, 127L);
        b[1364 + i] = sc8u(o->vvt_output[i], 1.0f);
    }
    b[1368] = (unsigned char)o->vvl_flags;
}
