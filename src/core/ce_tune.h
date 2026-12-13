/* ce_tune.h - the tune in RAM, and the codec to and from the tuner's pages (universal C).
 *
 * There is ONE copy of pages 1 and 2: the decoded struct ce_cfg (the engine reads c->x
 * as it always has). The byte pages that TunerStudio reads and writes, and the flash
 * records, are never held in RAM: they are encoded from the struct a window at a time
 * (ce_tune_read) and decoded into it an element at a time (ce_tune_write), field by field,
 * by the tables of ce_cfg.h. Page 3 (the Lua script) is not a ce_cfg page.
 *
 * Edits go live as they do in rusEFI: a TunerStudio write takes effect at once. What keeps
 * the engine safe without a second candidate copy is two rules:
 *
 *  (I1) every element of the struct is always within its lo..hi limits. A write that is
 *       outside them is not stored in the struct but held (below), and the tune is flagged
 *       bad (tune.bad, CE_ST_TUNE_BAD). Code that reads the tune must be total for any
 *       in-range values (bins that do not ascend, a minimum above a maximum).
 *  (I2) the restart fields (CE_CFG_RESTART, CE_P2_<AREA>_RESTART: the trigger, the cams, the
 *       cylinder count, the output assignment) never change while the engine runs. A write
 *       to one is held; ce_tune_tick applies it with the engine stopped, after checking
 *       the whole tune, and tells the platform to restart the engine core.
 *  (I3) interrupts never read the tune (ce_engine_edge reads eng.cur and eng.trig); what an
 *       interrupt needs is copied into eng under irq_disable by the main loop (tune_live).
 *       The main loop is the only thread that touches the struct or the ce_tune.
 *
 * The hold is a small overlay of bytes the struct cannot take: out-of-range values, and
 * restart fields waiting for the engine to stop. A read gives the held bytes back, so
 * TunerStudio sees what it wrote (and its CRC check matches); it is the only place such
 * bytes exist. A burn is refused while anything is held. Bytes of a page that no field
 * covers are not kept: they read as zero (a documented difference from rusEFI).
 */
#ifndef CE_TUNE_H
#define CE_TUNE_H

#include "ce_cfg.h"
#include "ce_ts.h"
#include "ce_store.h"

P_BEGIN_DECLS

/* 768: the largest table (512 bytes, page 1 or 4) with every restart field held at once (about 170 bytes) and
   some to spare; step 4d took the other 256 of the CCM for the F405 tune cap (docs/TUNE_LAYOUT.md, "RAM") */
#define CE_HOLD_BYTES  768
#define CE_HOLD_RANGES 72
enum { CE_HOLD_RANGE = 1, CE_HOLD_RESTART = 2 };   /* why bytes are held */

typedef struct ce_tune_hold {
    unsigned char b[CE_HOLD_BYTES];
    struct { p_u16 off, n, at; p_u8 pg, why; } r[CE_HOLD_RANGES];  /* bytes [off, off+n) of page pg are b[at..] */
    p_u16 used;                   /* bytes of b in use */
    p_u8 nr;                      /* ranges in use */
} ce_tune_hold;

typedef struct ce_tune {
    ce_cfg *c;                    /* the one decoded tune */
    ce_tune_hold hold;
    p_u32 live_ver;               /* +1 whenever an element is applied */
    p_u32 ok_ver;                 /* +1 when ce_cfg_check passes after a change: libraries reconfigure */
    p_u32 act_ver;                /* +1 at each restart apply (rusEFI globalConfigurationVersion) */
    p_u32 holds_full;             /* writes answered busy because the hold was full */
    p_u32 dirty_ms;
    p_u32 rs_ms;                        /* when the restart hold last found the big buffer busy */
    p_u8 dirty, bad, rs_try, rs_bad;   /* rs_try: try the restart hold; rs_bad: its last swap-in failed */
} ce_tune;

/* ce_tune_set results */
#define CE_TUNE_APPLIED 0
#define CE_TUNE_HELD    1         /* out of range or a restart field: held, the tune is unchanged */
#define CE_TUNE_REFUSED 2         /* not a field, a bad index, or the hold is full */
/* ce_tune_tick results */
#define CE_TUNE_IDLE    0
#define CE_TUNE_RESTART 1         /* restart fields were applied: call restart_engine() now */

void ce_tune_init(ce_tune *t, ce_cfg *c);

/* Encode bytes [off, off+n) of page pg (CE_PG_SET1, CE_PG_SET2 or CE_PG_SECOND) into out, held bytes
   laid over; bytes no field covers are 0. Out of range windows are clipped (the rest is 0). Page 4
   reads on to its record's 4 revision bytes (CE_P4_RECORD_SIZE), which TunerStudio does not have. */
void ce_tune_read(const ce_tune *t, int pg, size_t off, unsigned char *out, size_t n);

/* Apply bytes [off, off+n) of page pg, element by element (see above for what each
   element does). CE_TS_OK, or CE_TS_BUSY if the hold is full (the elements before it are
   applied; the same write sent again completes). `ms` is the clock for the quiet check. */
int ce_tune_write(ce_tune *t, int pg, size_t off, const unsigned char *in, size_t n, p_u32 ms);

/* One element by name: v in the field's units (the scale applied), rounded to the nearest
   count. For Lua setCalibration, the console and auto-calibration; the same rules as a write. */
int ce_tune_set(ce_tune *t, int field, int idx, float v, p_u32 ms);
/* the live value of an element (not a held one); 1 if the field and index exist */
int ce_tune_get(const ce_tune *t, int field, int idx, float *v);
/* field index (in ce_cfg_fields) by name (rusEFI's name), -1 if none */
int ce_tune_find(const char *name);

/* Called by the platform every main-loop pass (1 ms). Two ms after the last change it runs
   ce_cfg_check on the whole tune (ok_ver++ on a pass, tune.bad otherwise); with the engine
   stopped it applies held restart fields (swap in, check, keep or swap back), and tries again
   after every later settled edit; while that check fails tune.bad stays 1. */
int ce_tune_tick(ce_tune *t, p_u32 ms, int engine_stopped);

/* NULL if the tune may be burned, else why not (something is held, or the check fails) */
const char *ce_tune_burn_check(const ce_tune *t);

/* The tune struct was replaced as a whole (a preset, a load): drop every hold, count it as
   an edit that restarts the engine. */
void ce_tune_replaced(ce_tune *t);

/* The tune to run at power-up, decoded in place into c from the stored records rec[0..CE_STORE_NPAGES-1]
   (by store index: 0 page 1, which must be exactly CE_PAGE_SIZE bytes, 1 page 2 of at most CE_PAGE2_SIZE,
   a shorter one reads zero-filled; 3 the second tables, exactly CE_P4_RECORD_SIZE; the others are not tune
   pages here; a record with p == NULL is none).
   The pages are judged one after the other, each on its own, and a refusal resets that page only:
     page 1  used when its layout is this firmware's and the tune passes ce_cfg_check; otherwise (or with
             nothing stored) it is the factory tune, adjusted for the board by `board` (may be 0), and for
             the car by the refused tune's year_preset if it names one.
     page 2  used when its tune2_layout is this firmware's and the whole tune passes; otherwise (or with
             nothing stored) it is the factory page 2 for this board and year.
     page 4  used when its tune4_layout is this firmware's and the whole tune passes; otherwise (or with
             nothing stored) it is copied from the primary tables of page 1 as they are now (rusEFI's
             secondTablesSetDefaults). Page 4 is judged after the other two and does not depend on
             them: a valid record survives a refused page 1 or page 2, as rusEFI's loadExtraPages.
   A stored page is decoded only for the fields of the tune revision it was written with (CE_TUNE_REV in
   ce_cfg.h): a field added later keeps its factory default. A tune stored before page 2 existed is a
   page 1 alone. Returns CE_LOAD_* flags. The records stay mapped and are read twice; no copy of the
   tune is made. */
int ce_tune_load(ce_cfg *c, const ce_rec rec[CE_STORE_NPAGES], void (*board)(ce_cfg *));

/* The flash source for ce_store_save: the tune's pages (1, 2 and 4) as they are now (encoded on the
   way, with the held bytes laid over as ce_tune_read does, so burn only when
   ce_tune_burn_check says so), and the
   third page from `p3` (CE_PAGE3_SIZE bytes of RAM; 0: no page 3). Pages 2 and 3 are trimmed
   of trailing zero words (ce_store_trim_src), page 1 is whole. Pass &s->src to ce_store_save. */
typedef struct ce_tune_src {
    const ce_tune *t;
    const unsigned char *p3;
    int empty3;                      /* p3 is 0 and page 3 is saved as the shortest record (an empty script) */
    ce_store_src src;
} ce_tune_src;
void ce_tune_src_init(ce_tune_src *s, const ce_tune *t, const unsigned char *p3);

P_END_DECLS

#endif /* CE_TUNE_H */
