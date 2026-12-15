/* ce_tslink.c - see ce_tslink.h (universal C). */
#include "ce_tslink.h"

static void flush(ce_tslink *l, ce_ts *ts, const ce_tslink_io *io, void *conn)
{
    if (ts->txn == 0u)
        return;
    l->off += io->write(conn, ts->tx + l->off, ts->txn - l->off);
    if (l->off >= ts->txn) {
        l->off = 0;
        ts->txn = 0;
    }
}

void ce_tslink_service(ce_tslink *l, ce_ts *ts, const ce_tslink_io *io, void *conn, int up,
                       unsigned long gen, p_u32 ms)
{
    const unsigned char *p;
    size_t k;

    if (!up || l->gen != gen) {
        ts->rxn = 0;
        ts->txn = 0;
        l->off = 0;
        l->gen = gen;
        if (!up)
            return;
    }
    flush(l, ts, io, conn);
    if (ts->txn != 0u)
        return;                             /* the response first: a request waits where it is */
    ce_ts_tick(ts, ms);                     /* a command left in the protocol buffer */
    k = io->peek(conn, &p);
    if (k != 0u)
        io->drop(conn, ce_ts_rx(ts, p, k, ms));
    flush(l, ts, io, conn);
}
