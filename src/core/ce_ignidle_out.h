/* ce_ignidle_out.h - what the ignition, idle, boost and VVT libraries publish for the output channels (universal C).
 * rusEFI's ignition_state_s, idle_state_s, boost_control_s, vvt state and vvl_controller_state_s, in real units. The platform
 * (or the engine, once the libraries are wired) fills one with ce_ignidle_publish from the libraries' states and points
 * ce_engine.ig at it; with no pointer the channels read zero. The channels are in the ign, idle, boost and vvt areas'
 * extension ranges (ce_p2_ign.h and the others). */
#ifndef CE_IGNIDLE_OUT_H
#define CE_IGNIDLE_OUT_H

#include "ce_igx.h"
#include "ce_idlex.h"
#include "ce_boostx.h"
#include "ce_vvtx.h"

P_BEGIN_DECLS

typedef struct ce_ignidle_out {
    /* ignition_state_s */
    float traction_drop, iat_corr, clt_corr, pid_corr, dfco_retard;      /* deg */
    float base_dwell, spark_dwell, dwell_angle, dwell_volt_corr, traction_skip, load_dot;
    int rpm_dot, rpm_idle_dot;
    float second_blend_bias;
    int multispark_count;
    float blend_param[CE_IGX_BLENDS], blend_bias[CE_IGX_BLENDS], blend_out[CE_IGX_BLENDS], blend_y[CE_IGX_BLENDS];
    int second_table_active, ri_engaged, ri_too_low_clt, ri_tps_too_high;
    /* idle_state_s */
    int idle_state;
    float base_position, iac_by_rpm_taper, closed_loop, current_position;
    int idle_target, idle_entry, idle_exit, target_rpm_by_clt, target_rpm_ac;
    unsigned idle_flags;
    int idle_target_airmass;                         /* mg, the modeled-flow idle (ce_mfi) */
    float idle_target_flow;                          /* kg/h */
    /* boost_control_s */
    float boost_target, boost_output, open_loop_part, lua_target_mult, lua_open_add, lua_target_add, open_loop_y;
    float closed_loop_part;
    unsigned boost_flags;
    /* the VVT controllers (cam 0..3) and the VVL controller */
    float vvt_target[CE_VX_CAMS], vvt_output[CE_VX_CAMS];
    unsigned vvl_flags;
} ce_ignidle_out;

/* the idle flag bits: CE_IDF_* (idleFlags), boost: CE_BXF_*, VVL: CE_VLF_* */
#define CE_IDF_CRANKING        0x0001u
#define CE_IDF_IAC_COAST_TABLE 0x0002u
#define CE_IDF_NEED_RESET      0x0004u
#define CE_IDF_DEAD_ZONE       0x0008u
#define CE_IDF_BAD_TPS         0x0010u
#define CE_IDF_LOOKS_RUNNING   0x0020u
#define CE_IDF_LOOKS_COASTING  0x0040u
#define CE_IDF_LOOKS_CRANK_IDLE 0x0080u
#define CE_IDF_IDLE_COASTING   0x0100u
#define CE_IDF_CLOSED_LOOP     0x0200u
#define CE_IDF_IDLING          0x0400u
#define CE_IDF_MIGHT_RESET     0x0800u
#define CE_IDF_SHOULD_RESET    0x1000u
#define CE_IDF_WAS_RESET       0x2000u

#define CE_BXF_PLANT_VALID     0x0001u
#define CE_BXF_NOT_CLOSED_LOOP 0x0002u
#define CE_BXF_TPS_INVALID     0x0004u
#define CE_BXF_ZERO_RPM        0x0008u
#define CE_BXF_BELOW_CL        0x0010u
#define CE_BXF_RPM_TOO_LOW     0x0020u
#define CE_BXF_TPS_TOO_LOW     0x0040u
#define CE_BXF_MAP_TOO_LOW     0x0080u
#define CE_BXF_CONTROLLED      0x0100u

#define CE_VLF_TPS  0x01u
#define CE_VLF_CLT  0x02u
#define CE_VLF_MAP  0x04u
#define CE_VLF_AFR  0x08u
#define CE_VLF_RPM  0x10u
#define CE_VLF_COND 0x20u

#define CE_IGF_SECOND_TABLE 0x01u
#define CE_IGF_RI_ENGAGED   0x02u
#define CE_IGF_RI_LOW_CLT   0x04u
#define CE_IGF_RI_TPS_HIGH  0x08u

/* copy the libraries' states (a library that is not running: 0) */
void ce_ignidle_publish(ce_ignidle_out *o, const ce_igx *g, const ce_ix *x, const ce_bx *b, const ce_vx *v, const ce_vl *l);

/* the channel writers of the four areas (b is the whole block) */
void ce_ignidle_och_ign(const ce_ignidle_out *o, unsigned char *b);
void ce_ignidle_och_idle(const ce_ignidle_out *o, unsigned char *b);
void ce_ignidle_och_boost(const ce_ignidle_out *o, unsigned char *b);
void ce_ignidle_och_vvt(const ce_ignidle_out *o, unsigned char *b);

P_END_DECLS

#endif
