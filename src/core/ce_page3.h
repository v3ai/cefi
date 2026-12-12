/* ce_page3.h - TunerStudio's page 3 (the Lua script) for a platform that does not keep it in RAM
 * (universal C). The F405 cannot spare 8 KB for it: it reads from its flash record, and the first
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
} ce_p3;

void ce_p3_init(ce_p3 *p);

/* bytes [off, off+n) of the page: the edit, else the stored record, zero past its end */
void ce_p3_read(const ce_p3 *p, size_t off, unsigned char *out, size_t n);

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
