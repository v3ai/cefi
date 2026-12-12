/* ce_pagetab.c - the TunerStudio page table (ce_pagetab.h). */
#include "ce_pagetab.h"
#include "ce_cfg.h"
#include "ce_ltft.h"

/* The ports that add a page set its size: the tooth log scatter offsets (0x0100, 256 bytes, never
   stored, held by ce_ts: the tslog branch) and the LTFT trims (0x0200, 2048 bytes, saved by the
   firmware when the engine stops, no burn command: the platform's ltft state, step 8).
   The Lua page is rusEFI's TS_PAGE_LUA 0x0400; 0x0500 is cefi's own second settings page. */
const ce_page_desc ce_page_table[CE_TS_NPAGES] = {
    { 0x0000u, CE_PG_SET1,    (size_t)CE_PAGE_SIZE,  "B%2i", "settings page 1" },
    { 0x0100u, CE_PG_SCATTER, (size_t)(2 * CE_TS_SCATTER_COUNT), "", "tooth log scatter offsets" },
    { 0x0200u, CE_PG_LTFT,    (size_t)CE_LTFT_PAGE_SIZE, "", "LTFT trims" },
    { 0x0300u, CE_PG_SECOND,  (size_t)CE_P4_SIZE,    "B%2i", "second tables" },
    { 0x0400u, CE_PG_LUA,     (size_t)CE_PAGE3_SIZE, "B%2i", "Lua script" },
    { 0x0500u, CE_PG_SET2,    (size_t)CE_PAGE2_SIZE, "B%2i", "settings page 2" }
};

int ce_page_count(void)
{
    int i, n = 0;

    for (i = 0; i < CE_TS_NPAGES; i++)
        if (ce_page_table[i].size != 0u)
            n++;
    return n;
}

int ce_page_ordinal(int pg)
{
    int i, n = 0;

    for (i = 0; i < CE_TS_NPAGES; i++) {
        if (ce_page_table[i].size == 0u)
            continue;
        if (ce_page_table[i].pg == pg)
            return n;
        n++;
    }
    return -1;
}
