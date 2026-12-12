/* ce_bigbuf.c - the big buffer, see ce_bigbuf.h (universal C). */
#include "ce_bigbuf.h"

#ifdef CE_BOARD_RAM             /* the platform's build defines it and has board_ram.h on its path */
#include "board_ram.h"          /* CE_RAM_DMA: where the scope's DMA may write */
#endif
#ifndef CE_RAM_DMA
#define CE_RAM_DMA
#endif

static ce_bigbuf bb CE_RAM_DMA;
static volatile int bb_owner;   /* read by interrupts: the tooth log */
static void (*bb_stop)(int owner);

ce_bigbuf *ce_bigbuf_take(int user)
{
    if (user == CE_BB_NONE)
        return 0;
    if (bb_owner != CE_BB_NONE && bb_owner != user)
        return 0;
    bb_owner = user;
    return &bb;
}

void ce_bigbuf_give(int user)
{
    if (bb_owner == user)
        bb_owner = CE_BB_NONE;
}

int ce_bigbuf_owner(void)
{
    return bb_owner;
}

void ce_bigbuf_set_stop(void (*stop)(int owner))
{
    bb_stop = stop;
}

ce_bigbuf *ce_bigbuf_steal(int user)
{
    int o = bb_owner;

    if (o != CE_BB_NONE && o != user) {
        /* the script editor holds text that is stored nowhere else; the check scratch is lent
           for a moment, never across passes */
        if (o == CE_BB_LUA_EDIT || o == CE_BB_TRIGCHECK || bb_stop == 0)
            return 0;
        bb_stop(o);                    /* the logger / scope lets go */
        if (bb_owner != CE_BB_NONE)    /* it could not let go (a consumer still reads its
                                          buffer: the last return gives it back): never reuse
                                          memory somebody reads; the caller asks again */
            return 0;
    }
    return ce_bigbuf_take(user);
}
