/* ce_trig.h - crank/cam decoders (universal C): the Miata NA and NB patterns, table-driven
 * shapes (ce_trigtab.h),
 * generic missing-tooth wheels (36-1, 60-2, 24-1, 12-1, ... any N-M) on the crank or
 * the cam, with an optional one-tooth cam signal for 720-degree sync, and every
 * rusEFI trigger shape through rusEFI's own decoder (ce_trigrf.h).
 *
 * Channel 0 is the crank signal (NA: CAS SGT, NB: CKP, wheel: the toothed wheel),
 * channel 1 the cam signal (NA: CAS SGC, NB and wheel: CMP). Feed every edge of both
 * with ce_trig_edge(); levels are logic levels at the MCU pin after the board's input
 * stage. The wheel decoder uses rising edges (after inversion) only.
 */
#ifndef CE_TRIG_H
#define CE_TRIG_H

#include "ce_math.h"
#include "ce_tw.h"
#include "ce_tdec.h"
#include "ce_tcam.h"
#include "ce_trignf.h"
#include "ce_irpm.h"
#include "ce_spinup.h"

P_BEGIN_DECLS

struct ce_shape;

/* Settings of the two-stroke and no-sync trigger handling (ce_trigrf.c). The defaults
   (ce_tsk_defaults) are rusEFI's: a four-stroke engine; the shapes cefi has refused so far
   stay refused. The tune holds them: twoStroke and allow_no_sync (page 2, area sys), ce_tsk_tune. */
typedef struct ce_tsk_cfg {
    p_u8 two_stroke;               /* rusEFI engineConfiguration->twoStroke: the engine cycle is
                                      360 degrees (one crank turn): TWO_STROKE operation mode */
    p_u8 allow_no_sync;            /* run shapes with no single sync tooth (rusEFI
                                      shapeWithoutTdc, or !isSynchronizationNeeded with several
                                      edges per cycle: the first edge decoded is the sync
                                      point, as in rusEFI). cefi-only setting: rusEFI always
                                      allows them. 0 = refuse (cefi's behaviour so far) */
} ce_tsk_cfg;

/* State of the rusEFI trigger (CE_TRIG_RUSEFI, ce_trigrf.c): the shape, its decoder,
   the angle of every event, built once by ce_trig_rusefi(), and rusEFI's cam side
   (ce_tcam: engine phase from the cam, VVT position), set up by ce_trigrf_cams() */
typedef struct ce_trigrf {
    ce_tw s;                       /* rusEFI TriggerWaveform */
    ce_tdec d;                     /* rusEFI triggerState (PrimaryTriggerDecoder) */
    ce_tw_angles fa;               /* TriggerFormDetails: event angles from the sync point */
    p_s32 ph[2 * CE_TW_MAX_PHASE]; /* engine phase of each event of the cycle, cdeg after
                                      TDC 1 (eventAngles - tdcPosition), before the offset */
    p_s32 nx[2 * CE_TW_MAX_PHASE]; /* cdeg from that event to the next reported one */
    ce_tcam cam;                   /* rusEFI TriggerCentral's cam side and engine phase */
    int ok;                        /* the shape is usable */
    p_s32 cyc;                     /* engine cycle, cdeg: CE_CYCLE, or CE_REV on a two-stroke
                                      (rusEFI getEngineCycle(operation mode)) */
    ce_tsk_cfg k;                  /* the settings the shape was built with */
    int size, len, div;            /* events in the shape, in the cycle; div = len / size */
    int wait_phase;                /* no position until the cam gives the engine phase */
    int expect;                    /* the last event was decoded (expectedNextPhase valid) */
    p_s32 last_nx;                 /* cdeg from the last decoded event to the next */
    p_s32 cam_off;                 /* the trigger offset ce_tcam's tdc was worked out for */
    p_u32 cam_edges;               /* cam edges handed to the cam side (input 1 on channel 1) */
    int map_tdc;                   /* TDC marks seen since the stop (0..2): the MAP cam's rpm is known from the 2nd */
    float instant_map;             /* the instant MAP, kPa, for VVT_MAP_V_TWIN (ce_trigrf_map) */
    p_bool self_stim;              /* directSelfStimulation: the sensors are ignored (ce_engine) */
    ce_spinup_cfg ik;              /* isFasterEngineSpinUpEnabled, alwaysInstantRpm: the interrupt's copy
                                      (ce_trigrf_spinup_cfg; all off: cefi's own rpm) */
    ce_irpm irpm;                  /* rusEFI InstantRpmCalculator: the speed at each tooth */
    ce_spinup sp;                  /* the spinning-up state around it */
    int ir_ok;                     /* the shape fits the instant rpm (ce_spinup_usable) */
} ce_trigrf;

#define CE_SYNC_NONE 0
#define CE_SYNC_HALF 1    /* position known modulo 360 deg: wasted spark, batch fuel */
#define CE_SYNC_FULL 2    /* position known modulo 720 deg: sequential, coil on plug */

#define CE_TRIG_NOTHING 0
#define CE_TRIG_TOOTH   1  /* a position tooth: t->angle / t->t_tooth / t->next are new */

typedef struct ce_trig {
    /* configuration */
    int type;              /* CE_TRIG_NA_CAS / NB / WHEEL / SHAPE / RUSEFI (ce_cfg.h) */
    p_s32 offset;          /* cdeg added to every tooth angle (base timing correction);
                              wheel: the angle of the first tooth after the gap */
    p_s32 cam_sync;        /* NB: cycle angle of the cam pair's second rising edge, cdeg;
                              wheel: cycle angle of the cam tooth's rising edge */
    int mt_n, mt_m;        /* wheel: tooth spaces per turn, missing teeth */
    int mt_on_cam;         /* wheel turns once per cycle (on the cam) */
    int mt_use_cam;        /* crank wheel: a cam tooth gives 720-degree sync */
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
    int cam_odd;           /* cam readings in a row that disagree with full sync */
    int cam_good;          /* cam readings in a row that agreed (1 = just taken) */
    p_u32 cam_odd_t;       /* time of the first disagreeing reading, us */
    p_s32 cam_dev;         /* NB: cam pair edge minus its nominal angle, cdeg (+ = later) */
    p_u32 cam_n;           /* NB: cam phase measurements so far */
    int mt_k;              /* wheel: index of the last tooth, 0 = first after the gap */
    int mt_half;           /* crank wheel: which turn of the cycle (full sync) */
    int mt_camless;        /* crank wheel: gaps since the last cam tooth */
    p_u32 mt_norm;         /* wheel: last ordinary tooth gap, us */
    int mt_aftergap;       /* wheel: the last tooth ended a gap, so the next is ordinary */
    int mt_nr;             /* wheel: entries in the speed ring */
    p_u32 mt_t[16];        /* wheel: tooth times, [0] newest */
    p_s32 mt_a[16];        /* wheel: angle travelled to each tooth, cdeg, [0] = 0 */
    /* table shape (ce_trigtab.c) */
    const struct ce_shape *tt_shape;
    int tt_nt;             /* teeth in the 720 deg cycle */
    int tt_s;              /* repeat length of the gap pattern, teeth */
    int tt_trk;            /* position known modulo tt_s */
    int tt_k;              /* which repeat of the pattern the cycle is at: -1 unknown */
    int tt_i;              /* index of the last tooth: in the cycle if tt_k >= 0, else in [0, tt_s) */
    int tt_r0, tt_steps;   /* the tooth where cam edges are measured from, teeth since */
    p_s32 tt_abs;          /* angle travelled since that tooth, cdeg */
    int tt_nc;             /* cam edges recorded since then */
    p_s32 tt_ca[16];      /* their angles travelled */
    int tt_bad;            /* cam edges in a row that fit no table tooth */
    int tt_turns;          /* crank turns since the last cam edge that fit */
    int tt_nrej;           /* teeth in a row rejected as noise */
    int tt_conf;           /* teeth still to track before an acquired position counts */
    int tt_nteeth;         /* entries in tt_t */
    p_u32 tt_t[8];         /* times of the last accepted teeth, [0] newest */
    p_u32 tt_gd;           /* last gap, us, and the table's angle for it, cdeg */
    p_s32 tt_gn;
    ce_trigrf rf;          /* rusEFI trigger (ce_trigrf.c) */
    ce_trignf nf;          /* noiseless decoder filter for rf (ce_trignf.c), off by default */
} ce_trig;

void ce_tsk_defaults(ce_tsk_cfg *k);
struct ce_cfg;
/* the settings the tune holds (page 2, area sys: twoStroke, allow_no_sync) */
void ce_tsk_tune(ce_tsk_cfg *k, const struct ce_cfg *c);
/* isFasterEngineSpinUpEnabled and alwaysInstantRpm of the tune (page 2, area misc) */
void ce_spinup_tune(ce_spinup_cfg *k, const struct ce_cfg *c);

void ce_trig_init(ce_trig *t, int type, p_s32 offset_cdeg, p_s32 cam_sync_cdeg,
                  int invert_crank, int invert_cam);
/* Wheel geometry for CE_TRIG_WHEEL; call after ce_trig_init. */
void ce_trig_wheel(ce_trig *t, int teeth, int missing, int on_cam, int use_cam);
/* Pick the table shape (a CE_SHAPE_* index) for CE_TRIG_SHAPE; call after ce_trig_init. */
void ce_trig_shape(ce_trig *t, int shape);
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
