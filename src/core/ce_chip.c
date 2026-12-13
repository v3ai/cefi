/* ce_chip.c - frame sequencer shared by the smart driver chips (universal C).
 * See ce_chip.h. */
#include "ce_chip.h"

void ce_seq_clear(ce_seq *s)
{
    s->n = 0;
    s->i = 0;
    s->inflight = 0;
}

void ce_seq_add(ce_seq *s, p_u16 tx)
{
    if (s->n < CE_SEQ_MAX) {
        s->tx[s->n] = tx;
        s->rx[s->n] = 0;
        s->n++;
    }
}

int ce_seq_poll(ce_seq *s, const ce_chip_hw *hw, unsigned *k)
{
    p_u16 rx = 0;

    if (!s->inflight && s->i < s->n) {
        if (hw->xfer(hw->ctx, s->tx[s->i]) == 0)
            s->inflight = 1;
    }
    if (s->inflight && hw->done(hw->ctx, &rx)) {
        s->rx[s->i] = rx;
        *k = s->i;
        s->i++;
        s->inflight = 0;
        return 1;
    }
    return 0;
}

int ce_seq_done(const ce_seq *s)
{
    return s->n > 0 && s->i >= s->n && !s->inflight;
}

int ce_chip_due(p_u32 now, p_u32 t)
{
    return (p_u32)(now - t) < 0x80000000UL;
}

int ce_chip_odd_parity(p_u16 word)
{
    unsigned w = word;

    w ^= w >> 8;
    w ^= w >> 4;
    w ^= w >> 2;
    w ^= w >> 1;
    return (w & 1u) != 0;
}
