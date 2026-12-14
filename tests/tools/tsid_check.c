/* tsid_check.c - drives ce_ts with the page identifier bytes of ini/cefi.ini, as sent on
 * the wire (run by tests/msq2cefi_test.sh). Usage: tsid_check HEX4 ... (e.g. 0000 0300 0400 0500:
 * the bytes of pageIdentifier of the .ini's pages, in file order). The identifiers must be those of
 * the firmware's page table (ce_pagetab.c), page by page; every page then takes a write, a read, a CRC
 * and a burn on its own identifier and leaves the others alone. Prints "ok", or the failures, and
 * exits 1 on one. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ce_ts.h"
#include "ce_cfg.h"
#include "ce_pagetab.h"
#include "p_util.h"

#define MAXP 8
static unsigned char pg[CE_TS_NPAGES][64];     /* by internal page index */
static int burned = -1;
static int fails;

static void och(void *c, unsigned char *b, size_t o, size_t n)
{
    (void)c;
    (void)o;
    memset(b, 0, n);
}

static void page_rd(void *c, int p, size_t o, unsigned char *out, size_t n)
{
    (void)c;
    memcpy(out, pg[p] + o, n);
}

static int page_wr(void *c, int p, size_t o, const unsigned char *in, size_t n)
{
    (void)c;
    memcpy(pg[p] + o, in, n);
    return CE_TS_OK;
}

static int burn(void *c, int p)
{
    (void)c;
    burned = p;
    return CE_TS_BURN_OK;
}

/* the bytes of internal page ip: the scatter offsets are ce_ts's, the others the test's */
static unsigned char *pgb(ce_ts *s, int ip)
{
    return ip == CE_PG_SCATTER ? s->scatter : pg[ip];
}

static int ask(ce_ts *s, const unsigned char *cmd, size_t n, unsigned char *out, size_t *on)
{
    unsigned char buf[100];
    size_t len;

    int i;

    ce_wr16be(buf, (p_u32)n);
    memcpy(buf + 2, cmd, n);
    p_store_u32be(buf + 2 + n, ce_crc32(0, cmd, n));
    ce_ts_rx(s, buf, n + 6, 1000u);
    for (i = 0; i < 100 && s->txn == 0 && s->k_on; i++)     /* a 'k' is worked on per tick */
        ce_ts_tick(s, 1000u);
    if (s->txn < 7 || ce_ts_more(s))                        /* its reads are short */
        return -1;
    len = (size_t)ce_rd16be(s->tx);
    memcpy(out, s->tx + 3, len - 1);
    *on = len - 1;
    s->txn = 0;
    return s->tx[2];
}

static void want(const char *what, int got, int exp)
{
    if (got != exp) {
        printf("%s: got %02x want %02x\n", what, got & 0xFF, exp & 0xFF);
        fails++;
    }
}

static int hex(const char *s, unsigned char *id)
{
    int i;
    char t[3];

    if (strlen(s) != 4)
        return 0;
    for (i = 0; i < 2; i++) {
        t[0] = s[2 * i];
        t[1] = s[2 * i + 1];
        t[2] = 0;
        id[i] = (unsigned char)strtoul(t, 0, 16);
    }
    return 1;
}

int main(int argc, char **argv)
{
    static ce_ts s;
    ce_ts_hooks h;
    unsigned char id[MAXP][2], cmd[32], out[32];
    size_t on = 0;
    int p, q, np = argc - 1, w, k, internal[MAXP];

    if (np < 1 || np > MAXP || np != ce_page_count()) {
        printf("usage: tsid_check HEX4 ... (%d pages in this firmware)\n", ce_page_count());
        return 2;
    }
    for (p = 0; p < np; p++)
        if (!hex(argv[p + 1], id[p])) {
            printf("usage: tsid_check HEX4 ...\n");
            return 2;
        }
    memset(&h, 0, sizeof h);
    /* the page table: the identifier of ini page p is the p-th page that has a size, by ascending identifier */
    for (w = 0, p = 0; w < CE_TS_NPAGES; w++) {
        if (ce_page_table[w].size == 0u)
            continue;
        want("identifier of the .ini page", id[p][1] == (unsigned char)(ce_page_table[w].wire >> 8) &&
             id[p][0] == (unsigned char)(ce_page_table[w].wire & 0xFFu), 1);
        internal[p] = ce_page_table[w].pg;
        h.page_size[w] = sizeof pg[0];
        p++;
    }
    h.page_read = page_rd;
    h.page_write = page_wr;
    h.signature = "x";
    h.och = och;
    h.burn = burn;
    h.scatter = 1;                          /* the scatter offsets page is ce_ts's own: not through the hooks */
    ce_ts_init(&s, &h);
    for (k = 0; k < CE_TS_NPAGES; k++)
        memset(pg[k], 0, sizeof pg[k]);
    memset(s.scatter, 0, sizeof s.scatter);
    for (p = 0; p < np; p++) {
        cmd[0] = 'C';                       /* write 2 bytes at 4 */
        memcpy(cmd + 1, id[p], 2);
        ce_wr16le(cmd + 3, 4);
        ce_wr16le(cmd + 5, 2);
        cmd[7] = (unsigned char)(0x10 + p);
        cmd[8] = 0x77;
        want("C", ask(&s, cmd, 9, out, &on), CE_TS_OK);
        want("C landed in its page", pgb(&s, internal[p])[4], 0x10 + p);
        for (q = 0; q < np; q++)
            if (q != p)
                want("C left the other pages", pgb(&s, internal[q])[4], q < p ? 0x10 + q : 0);
        cmd[0] = 'R';
        want("R", ask(&s, cmd, 7, out, &on), CE_TS_OK);
        want("R data", on == 2 ? out[0] : -1, 0x10 + p);
        cmd[0] = 'k';
        ce_wr16le(cmd + 3, 0);
        ce_wr16le(cmd + 5, 16);
        want("k", ask(&s, cmd, 7, out, &on), CE_TS_OK);
        want("k crc", on == 4 && p_load_u32be(out) == ce_crc32(0, pgb(&s, internal[p]), 16), 1);
        burned = -1;
        cmd[0] = 'B';
        want("B", ask(&s, cmd, 3, out, &on), CE_TS_BURN_OK);
        want("B page", burned, internal[p] == CE_PG_SCATTER ? -1 : internal[p]);   /* nothing to burn */
    }
    if (fails == 0)
        printf("ok\n");
    return fails != 0;
}
