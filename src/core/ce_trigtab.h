/* ce_trigtab.h - table-driven trigger decoder (universal C). A trigger shape is a
 * const table, not decoder code:
 *
 *   crank wheel   the rising-edge angle of every tooth over one wheel turn (360 deg),
 *                 or over one cycle (720 deg) for a wheel on the cam;
 *   cam teeth     optional: the rising-edge angles of the cam signal over 720 deg;
 *   win           how many tooth gaps the decoder matches to find its place.
 *
 * All angles are centidegrees in the shape's own frame: tooth 0 is at 0, and the
 * cam angles use the same zero as the crank's first turn. trigger_offset is the
 * cycle angle of tooth 0 after TDC of cylinder 1.
 *
 * The decoder keeps the times of the last win+1 teeth and compares the measured gaps
 * with the table's gaps (the same speed in each, within a factor 1.3). When one place
 * in the pattern fits, it has the tooth index modulo the pattern's repeat length s
 * (the smallest shift after which the gaps repeat, computed from the table). Then:
 *   s equals the teeth of one crank turn   half sync (angle known modulo 360 deg);
 *   s equals the teeth of the cycle        full sync;
 *   s smaller than that                    no output yet: the pattern repeats within
 *                                          a turn and only the cam can tell.
 * The cam teeth are recorded as angles travelled since the gap match. Every cycle
 * position that fits all of them, and has no cam tooth missing, is a candidate; when
 * one is left the decoder has full sync. A cam edge that fits no table tooth is noise
 * and never moves the phase by itself.
 *
 * Tracking: each tooth's gap must be within 25 % of what the previous gap and the
 * table predict. Smaller than 62 % of that is noise (one such edge is ignored, two in
 * a row drop sync). Anything else outside the band drops sync (a lost or an extra
 * tooth, or a sudden speed change); sync comes back at the next unique gap match.
 */
#ifndef CE_TRIGTAB_H
#define CE_TRIGTAB_H

#include "ce_trig.h"

P_BEGIN_DECLS

typedef struct ce_shape {
    const char *name;
    p_s32 turn;              /* 36000: tooth table is one crank turn; 72000: one cycle */
    int n;                   /* teeth in the table */
    const p_s32 *tooth;      /* rising edge angles, ascending, tooth[0] = 0 */
    int ncam;                /* cam teeth over 720 deg, 0 = no cam signal */
    const p_s32 *cam;        /* ascending */
    p_s32 cam_tol;           /* cdeg: a cam edge this close to a table tooth is that tooth */
    int win;                 /* gaps matched to find sync (needs win + 1 teeth) */
} ce_shape;

/* shape indices (the tune's trig_shape) */
#define CE_SHAPE_TOYOTA_36_2     0
#define CE_SHAPE_SUBARU_36_2_2_2 1
#define CE_SHAPE_SUBARU_6_7      2
#define CE_NSHAPES               3

const ce_shape *ce_trigtab_shape(int index);          /* 0 if out of range */
/* places in the repeating part of the pattern whose gap window fits no other place:
   where the decoder can find sync. 0 = the shape cannot be synced from its gaps. */
int ce_trigtab_anchors(const ce_shape *s);
/* the repeat length in teeth, 0 for a shape that is not usable */
int ce_trigtab_repeat(const ce_shape *s);
/* nothing if the shape can be decoded with the cylinder count, else a message */
const char *ce_trigtab_check(const ce_shape *s, int cylinders);

/* used by ce_trig.c */
void ce_trigtab_reset(ce_trig *t);
int  ce_trigtab_crank(ce_trig *t, p_u32 now);
void ce_trigtab_cam(ce_trig *t, p_u32 now);
/* record a tooth `travel` cdeg after the previous one in the speed ring */
void ce_trig_ring(ce_trig *t, p_u32 now, p_s32 travel);

P_END_DECLS

#endif /* CE_TRIGTAB_H */
