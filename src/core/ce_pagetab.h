/* ce_pagetab.h - the TunerStudio page table: which pages this firmware has, under which wire
 * identifier (rusEFI's tunerstudio.h TS_PAGE_*), and how big. One table for the firmware (the sizes
 * ce_ts answers with), mkini (the .ini's nPages, pageSize, pageIdentifier, burnCommand ... and the
 * ordinal of each `page = N`) and msq2cefi (the page numbers of a .msq). Universal C. */
#ifndef CE_PAGETAB_H
#define CE_PAGETAB_H

#include "port.h"
#include "ce_ts.h"

P_BEGIN_DECLS

typedef struct ce_page_desc {
    unsigned wire;          /* the page identifier as the .ini writes and TunerStudio sends it */
    int pg;                 /* the internal page index (CE_PG_*, ce_cfg.h) */
    size_t size;            /* bytes of the TunerStudio page; 0: not in this firmware */
    const char *burn;       /* the .ini burnCommand: "B%2i", or "" for a page the firmware saves itself */
    const char *name;
} ce_page_desc;

/* indexed by wire identifier >> 8, ascending (rusEFI's TSProjectConsumer order) */
extern const ce_page_desc ce_page_table[CE_TS_NPAGES];

/* the number of pages with a size */
int ce_page_count(void);
/* the ordinal (0-based: the position in the .ini's page list, TunerStudio's <page number> in an .msq)
   of the page with internal index pg; -1 if the firmware does not have it */
int ce_page_ordinal(int pg);

P_END_DECLS

#endif /* CE_PAGETAB_H */
