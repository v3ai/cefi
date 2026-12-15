/* ce_tslink.c - see ce_tslink.h (universal C). */
#include "ce_tslink.h"

static void flush(ce_tslink *l, ce_ts *ts, const ce_tslink_io *io, void *conn)
{
    size_t k;

    if (ts->txn == 0u)
        return;
    k = io->write(conn, ts->tx + l->off, ts->txn - l->off);
    if (k != 0u)
        ce_ts_alive(ts);                    /* the client takes it: a slow one is not a stalled one */
    l->off += k;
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
        /* the client went away, or another came: nothing of the old one's survives, neither its
           half-received frame nor the pieces of its response still to be made */
        ce_ts_drop(ts);
        l->off = 0;
        l->gen = gen;
        if (!up)
            return;
    }
    flush(l, ts, io, conn);
    /* also while a piece waits in tx: the next piece is made, or a client that stopped reading
       loses the rest of its response after CE_TS_STALL_MS (and the tooth buffer it held) */
    ce_ts_tick(ts, ms);
    if (ts->txn != 0u) {
        flush(l, ts, io, conn);
        return;                             /* the response first: a request waits where it is */
    }
    k = io->peek(conn, &p);
    if (k != 0u)
        io->drop(conn, ce_ts_rx(ts, p, k, ms));
    flush(l, ts, io, conn);
}
