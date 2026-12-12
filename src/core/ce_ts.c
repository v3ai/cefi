/* ce_ts.c - TunerStudio protocol (universal C). */
#include <string.h>
#include "ce_ts.h"
#include "p_util.h"

void ce_ts_init(ce_ts *s, const ce_ts_hooks *h)
{
    memset(s, 0, sizeof(*s));
    s->h = *h;
}

/* --- response builders --- */
static void tx_begin(ce_ts *s, int status)
{
    s->txn = 2;
    s->tx[s->txn++] = (unsigned char)status;
}

static void tx_bytes(ce_ts *s, const unsigned char *p, size_t n)
{
    if (n > CE_TS_TXMAX - 4 - s->txn)
        n = CE_TS_TXMAX - 4 - s->txn;
    memcpy(s->tx + s->txn, p, n);
    s->txn += n;
}

static void tx_end(ce_ts *s)
{
    size_t len = s->txn - 2;
    ce_wr16be(s->tx, (p_u32)len);
    p_store_u32be(s->tx + s->txn, ce_crc32(0, s->tx + 2, len));
    s->txn += 4;
}

static void tx_status(ce_ts *s, int status)
{
    tx_begin(s, status);
    tx_end(s);
}

static void tx_raw(ce_ts *s, const char *str)
{
    size_t n = strlen(str);
    if (n > CE_TS_TXMAX)
        n = CE_TS_TXMAX;
    memcpy(s->tx, str, n);
    s->txn = n;
}

/* the wire identifier >> 8 (rusEFI's TS_PAGE_*) to the internal page index, and back (the same
   permutation): see ce_ts.h */
const unsigned char ce_ts_pg_of_id[CE_TS_NPAGES] = { 0, 5, 4, 3, 2, 1 };

/* the wire page number (identifier >> 8) of the identifier in p[1..2], -1 if there is no such page
   in this firmware (ids are 0x0000, 0x0100, ... as rusEFI's) */
static int get_wire(const ce_ts *s, const unsigned char *p)
{
    p_u32 id = ce_rd16le(p + 1), w;

    if ((id & 0xFFu) != 0u)
        return -1;
    w = id >> 8;
    if (w >= (p_u32)CE_TS_NPAGES || s->h.page_size[w] == 0)
        return -1;
    return (int)w;
}

/* the internal page index for the identifier in p[1..2]; -1 if there is no such page */
static int get_page(const ce_ts *s, const unsigned char *p)
{
    int w = get_wire(s, p);

    return w < 0 ? -1 : (int)ce_ts_pg_of_id[w];
}

/* page (internal index), offset, count from p[1..6]; P_FALSE if the range is outside the page */
static p_bool get_range(ce_ts *s, const unsigned char *p, size_t n, int *pg, size_t *off,
                        size_t *cnt)
{
    int w;

    if (n < 7)
        return P_FALSE;
    w = get_wire(s, p);
    if (w < 0)
        return P_FALSE;
    *pg = (int)ce_ts_pg_of_id[w];
    *off = (size_t)ce_rd16le(p + 3);
    *cnt = (size_t)ce_rd16le(p + 5);
    return (p_bool)(*off <= s->h.page_size[w] && *cnt <= s->h.page_size[w] - *off);
}

static void command(ce_ts *s, const unsigned char *p, size_t n)
{
    size_t off, cnt;
    int pg;
    unsigned char buf[CE_TS_OCHMAX];

    switch (p[0]) {
    case 'Q':
    case 'S':
        tx_begin(s, CE_TS_OK);
        tx_bytes(s, (const unsigned char *)s->h.signature, strlen(s->h.signature));
        tx_end(s);
        return;
    case 'F':
        tx_begin(s, CE_TS_OK);
        tx_bytes(s, (const unsigned char *)"001", 3);
        tx_end(s);
        return;
    case 'O':
        if (n < 5) {
            tx_status(s, CE_TS_RANGE);
            return;
        }
        off = (size_t)ce_rd16le(p + 1);
        cnt = (size_t)ce_rd16le(p + 3);
        if (cnt > CE_TS_OCHMAX) {
            tx_status(s, CE_TS_RANGE);
            return;
        }
        s->h.och(s->h.ctx, buf, off, cnt);
        tx_begin(s, CE_TS_OK);
        tx_bytes(s, buf, cnt);
        tx_end(s);
        return;
    case 'R':
        if (!get_range(s, p, n, &pg, &off, &cnt) || cnt > CE_TS_BLOCK) {
            tx_status(s, CE_TS_RANGE);
            return;
        }
        tx_begin(s, CE_TS_OK);
        s->h.page_read(s->h.ctx, pg, off, s->tx + s->txn, cnt);
        s->txn += cnt;
        tx_end(s);
        return;
    case 'C':
        if (!get_range(s, p, n, &pg, &off, &cnt) || n != 7 + cnt) {
            tx_status(s, CE_TS_RANGE);
            return;
        }
        tx_status(s, s->h.page_write(s->h.ctx, pg, off, p + 7, cnt));
        return;
    case 'B':
        if (n < 3 || (pg = get_page(s, p)) < 0) {
            tx_status(s, CE_TS_RANGE);
            return;
        }
        tx_status(s, s->h.burn ? s->h.burn(s->h.ctx, pg) : CE_TS_BUSY);
        return;
    case 'k':
        if (!get_range(s, p, n, &pg, &off, &cnt)) {
            tx_status(s, CE_TS_RANGE);
            return;
        }
        s->k_on = 1;                     /* ce_ts_tick works through it, then replies */
        s->k_pg = (unsigned char)pg;
        s->k_off = off;
        s->k_end = off + cnt;
        s->k_crc = 0;
        return;
    case 'Z':
        if (n < 5 || !s->h.command) {
            tx_status(s, n < 5 ? CE_TS_RANGE : CE_TS_UNKNOWN);
            return;
        }
        tx_status(s, s->h.command(s->h.ctx, (unsigned)ce_rd16be(p + 1), (unsigned)ce_rd16be(p + 3)));
        return;
    default:
        tx_status(s, CE_TS_UNKNOWN);
        return;
    }
}

static void drop(ce_ts *s, size_t k)
{
    memmove(s->rx, s->rx + k, s->rxn - k);
    s->rxn -= k;
}

/* handle at most one command at the start of rx */
static p_bool parse(ce_ts *s)
{
    size_t len;

    if (s->rxn == 0 || s->txn != 0 || s->k_on)
        return P_FALSE;
    /* frame lengths are < 0x0200, so a first byte of 'Q' (0x51) etc. is a plain probe */
    if (s->rx[0] >= 2u) {
        if (s->rx[0] == 'Q' || s->rx[0] == 'S')
            tx_raw(s, s->h.signature);
        else if (s->rx[0] == 'F')
            tx_raw(s, "001");
        drop(s, 1);
        return P_TRUE;
    }
    if (s->rxn < 2)
        return P_FALSE;
    len = (size_t)ce_rd16be(s->rx);
    if (len == 0 || len + 6 > CE_TS_RXMAX) {
        drop(s, 1);
        return P_TRUE;
    }
    if (s->rxn < len + 6)
        return P_FALSE;
    if (p_load_u32be(s->rx + 2 + len) != ce_crc32(0, s->rx + 2, len)) {
        s->crc_errors++;
        tx_status(s, CE_TS_CRC_ERR);
    } else {
        s->frames++;
        command(s, s->rx + 2, len);
    }
    drop(s, len + 6);
    return P_TRUE;
}

size_t ce_ts_rx(ce_ts *s, const unsigned char *data, size_t n, p_u32 ms)
{
    size_t used = 0, k;

    while (s->txn == 0 && !s->k_on && parse(s))      /* a command still buffered from before */
        ;
    while (used < n && s->txn == 0 && !s->k_on) {
        k = CE_TS_RXMAX - s->rxn;
        if (k > n - used)
            k = n - used;
        if (k == 0) {          /* cannot happen (a full buffer always parses); be safe */
            s->rxn = 0;
            continue;
        }
        memcpy(s->rx + s->rxn, data + used, k);
        s->rxn += k;
        used += k;
        s->rx_ms = ms;
        while (s->txn == 0 && !s->k_on && parse(s))
            ;
    }
    return used;
}

/* a pending 'k': the next CE_TS_KCHUNK bytes of the range into the CRC; the reply when done */
static void k_step(ce_ts *s)
{
    unsigned char buf[CE_TS_KCHUNK];
    size_t n = s->k_end - s->k_off;

    if (n > CE_TS_KCHUNK)
        n = CE_TS_KCHUNK;
    if (n > 0) {
        s->h.page_read(s->h.ctx, s->k_pg, s->k_off, buf, n);
        s->k_crc = ce_crc32(s->k_crc, buf, n);
        s->k_off += n;
    }
    if (s->k_off >= s->k_end) {
        s->k_on = 0;
        tx_begin(s, CE_TS_OK);
        p_store_u32be(buf, s->k_crc);
        tx_bytes(s, buf, 4);
        tx_end(s);
    }
}

void ce_ts_tick(ce_ts *s, p_u32 ms)
{
    if (s->k_on && s->txn == 0)
        k_step(s);
    if (s->rxn != 0 && !s->k_on && ce_time_since(ms, s->rx_ms) > 200u)
        s->rxn = 0;
    while (s->txn == 0 && !s->k_on && parse(s))
        ;
}
