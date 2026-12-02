/* ce_trig.h - crank/cam decoders for the Miata patterns (universal C).
 *
 * Channel 0 is the crank signal (NA: CAS SGT, NB: CKP), channel 1 the cam signal
 * (NA: CAS SGC, NB: CMP). Feed every edge of both with ce_trig_edge(); levels are
 * logic levels at the MCU pin after the board's input stage.
 */
#ifndef CE_TRIG_H
#define CE_TRIG_H

#include "ce_math.h"

P_BEGIN_DECLS

#define CE_SYNC_NONE 0
#define CE_SYNC_HALF 1    /* position known modulo 360 deg: wasted spark, batch fuel */
#define CE_SYNC_FULL 2    /* position known modulo 720 deg: sequential, coil on plug */

#define CE_TRIG_NOTHING 0
#define CE_TRIG_TOOTH   1  /* a position tooth: t->angle / t->t_tooth / t->next are new */

typedef struct ce_trig {
    /* configuration */
    int type;              /* CE_TRIG_NA_CAS / CE_TRIG_NB */
    p_s32 offset;          /* cdeg added to every tooth angle (base timing correction) */
    p_s32 cam_sync;        /* NB: cycle angle of the cam pair's second rising edge, cdeg */
    int invert[2];         /* invert channel 0 / 1 */

    /* outputs, valid after CE_TRIG_TOOTH */
    int sync;              /* CE_SYNC_* */
    p_s32 angle;           /* angle of the last tooth, in [0, period) */
    p_s32 period;          /* 36000 (half sync) or 72000 (full sync) */
    p_s32 next;            /* expected angle of the next tooth, > angle (may exceed period) */
    p_u32 t_tooth;         /* time of the last tooth, us */
    p_u32 rev_us;          /* time of one crank revolution, us; 0 = not known yet */

    /* statistics */
    p_u32 teeth;           /* position teeth seen */
    p_u32 errors;          /* pattern errors (sync lost) */
    p_u32 noise;           /* edges rejected as too early */
    p_u32 syncs;           /* times full or half sync was (re)gained */

    /* decoder state */
    int lvl[2];            /* current levels (after inversion) */
    int idx;               /* index of the last tooth in the pattern table */
    int nhist;
    p_u32 hist[4];         /* times of the last position teeth, [0] = newest */
    p_u32 gap_prev;        /* NB: previous crank gap, us */
    p_u32 gap_last;        /* NB: last crank gap, us */
    int nb_phase;          /* NB: 0 unknown, 1 = last tooth after the long gap, 2 = after the short */
    p_s32 nb_abs;          /* NB: unwrapped crank angle of the last tooth, cdeg */
    p_s32 cam_abs;         /* NB: unwrapped crank angle of the previous cam rise */
    int cam_seen;
    p_s32 cam_dev;         /* NB: cam pair edge minus its nominal angle, cdeg (+ = later) */
    p_u32 cam_n;           /* NB: cam phase measurements so far */
} ce_trig;

void ce_trig_init(ce_trig *t, int type, p_s32 offset_cdeg, p_s32 cam_sync_cdeg,
                  int invert_crank, int invert_cam);
/* Tell the decoder a channel's present level (at start-up), without an edge. */
void ce_trig_level(ce_trig *t, int ch, int level);
/* level: the channel's new level (0/1) after the edge, before inversion. */
int  ce_trig_edge(ce_trig *t, int ch, int level, p_u32 now);
/* Call every few ms: drops sync when the engine has stopped. Returns 1 if it did. */
int  ce_trig_timeout(ce_trig *t, p_u32 now);
/* rpm from rev_us (0 when stopped) */
p_u32 ce_trig_rpm(const ce_trig *t);

P_END_DECLS

#endif /* CE_TRIG_H */
