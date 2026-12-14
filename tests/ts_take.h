/* ts_take.h - takes a whole TunerStudio response from a ce_ts, as a platform does: send the piece
   in tx, ask for the next. Tests only. */
#ifndef TS_TAKE_H
#define TS_TAKE_H

#include <string.h>
#include "ce_ts.h"

/* the response into out (at most cap bytes are stored); returns its length */
static size_t ts_take(ce_ts *s, unsigned char *out, size_t cap)
{
    size_t n = 0;

    while (s->txn != 0) {
        if (n + s->txn <= cap)
            memcpy(out + n, s->tx, s->txn);
        n += s->txn;
        s->txn = 0;
        if (!ce_ts_more(s))
            break;
        ce_ts_tick(s, 1000u);
    }
    return n;
}

#endif
