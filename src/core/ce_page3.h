/* ce_page3.h - TunerStudio's page 3 (the Lua script), resident in RAM or not (universal C).
 *
 * Resident (ce_p3_resident; the F7, with rusEFI's script size for the board): the page is a plain
 * buffer of the platform, as rusEFI's luaConfigPageContainer. It is loaded from its record at boot,
 * edits go into it, a burn stores it, and nothing of it shares the big buffer (a write is never BUSY).
 *
 * Not resident: the F405 cannot spare 8 KB for it: it reads from its flash record, and the first
 * write takes the big buffer (CE_BB_LUA_EDIT), copies the record in and edits it there until it is
 * burned. While the buffer is the script's, the tooth log and scope are not running, and the
 * other way round: a write then answers CE_TS_BUSY.
 *
 * Reads never walk the store: the platform gives the index of the records (ce_store2_index), built
 * at boot and again after every save (a compaction moves them all), and a chunk read is a copy. */
#ifndef CE_PAGE3_H
#define CE_PAGE3_H

#include "port.h"
#include "ce_store.h"
#include "ce_tune.h"

P_BEGIN_DECLS

typedef struct ce_p3 {
    ce_store2_index idx;       /* where the records are (rebuilt by the platform after a save) */
    char *edit;               /* the page being edited: the big buffer, or NULL */
    int cleared;              /* no edit, but the page was reset to its default: reads give zeros, a burn
                                 stores an empty script; no buffer is held for it */
    char *ram;                /* the resident page (CE_PAGE3_SIZE bytes), or NULL; edit and cleared stay 0 with it */
    int dirty;                /* resident: changed since it was loaded or stored */
} ce_p3;

void ce_p3_init(ce_p3 *p);

/* Keep the page in `ram` (CE_PAGE3_SIZE bytes, the platform's): after ce_p3_init and once the index is
   built, the stored record is copied in (zero past its end; what a smaller page cannot hold is cut). */
void ce_p3_resident(ce_p3 *p, char *ram);

/* something to burn: an edit, or the page back at its default */
int ce_p3_pending(const ce_p3 *p);

/* bytes [off, off+n) of the page: the edit, else the stored record, zero past its end */
void ce_p3_read(const ce_p3 *p, size_t off, unsigned char *out, size_t n);

/* The script text as the Lua port reads it, in place: the edit if one is open (luareset starts from
   the buffer, rusEFI CMD_LUA_RESET), else the stored record. *len is the length up to the first zero
   byte, at most CE_PAGE3_SIZE - 1; NULL with *len 0 when there is no script. The pointer is valid
   until the next write, burn or save. */
const char *ce_p3_text(const ce_p3 *p, size_t *len);

/* A factory reset or a preset: the script page back to rusEFI's default (luaConfigPageSetDefaults, an
   empty script). Nothing is held: a page that is already empty (no record, or all zeros) is left alone,
   else it is marked cleared (reads give zeros, ce_p3_text no script, the next burn stores an empty
   record, the next write starts from zeros); an open edit is zeroed. Always CE_TS_OK. */
int ce_p3_defaults(ce_p3 *p);

/* CE_TS_OK, or CE_TS_BUSY when the big buffer is another user's */
int ce_p3_write(ce_p3 *p, size_t off, const unsigned char *in, size_t n);

/* the platform's save of page `id` from `src`; it also rebuilds the index after the save */
typedef int (*ce_p3_save_fn)(void *ctx, int id, const ce_store_src *src);

/* Store the edit (page 3, with the tune's other pages as ce_tune_src says) and give the buffer
   back. Returns 1 when stored or when nothing was edited, 0 when the save failed (the edit stays).
   TunerStudio sends page 1 and page 2 before page 3: ts_burn calls this first for them too,
   so the buffer is free when the tune is applied and checked. */
int ce_p3_burn(ce_p3 *p, const ce_tune *t, ce_p3_save_fn save, void *ctx);

P_END_DECLS

#endif /* CE_PAGE3_H */
