/* ce_ring.h - byte ring buffer between a UART receive path and the TunerStudio channel
 * (universal C). One producer (the receive interrupt or the DMA drain), one consumer
 * (the main loop). The producer only writes `head`, the consumer only `tail`; both are
 * free-running counters (unsigned, so their wrap-around is defined), the size is a power
 * of two. Producer and consumer must run in the same context (today the main loop does
 * both): `head` and `tail` are volatile, but the stores into buf[] are plain, so C does
 * not order them before the `head` update; an interrupt producer would need a compiler
 * barrier (or a volatile buffer) there, and on a CPU without atomic word access the
 * consumer calls would need the interrupt masked.
 *
 * ce_ring_dma_sync() is rusEFI's UartDmaTsChannel::copyDataFromDMA
 * (console/connector_uart_dma.cpp): the DMA fills a small circular buffer and the ring
 * is the bigger FIFO behind it. */
#ifndef CE_RING_H
#define CE_RING_H

#include "ce_math.h"

P_BEGIN_DECLS

typedef struct ce_ring {
    unsigned char *buf;
    size_t size;                /* power of two */
    volatile size_t head;       /* total bytes put */
    volatile size_t tail;       /* total bytes taken */
    size_t dma_pos;             /* ce_ring_dma_sync: where the DMA buffer was read up to */
    p_u32 overflow;             /* bytes refused because the ring was full */
} ce_ring;

/* size must be a power of two (a size that is not is rounded down to one) */
void   ce_ring_init(ce_ring *r, unsigned char *buf, size_t size);
void   ce_ring_clear(ce_ring *r);
size_t ce_ring_count(const ce_ring *r);
/* append up to n bytes; returns how many fit (the rest counts in `overflow`) */
size_t ce_ring_put(ce_ring *r, const unsigned char *p, size_t n);
/* -1 when empty */
int    ce_ring_getc(ce_ring *r);
/* the next contiguous run of bytes (up to the end of the buffer); returns its length,
   0 when empty. Take them with ce_ring_drop(). */
size_t ce_ring_peek(const ce_ring *r, const unsigned char **p);
void   ce_ring_drop(ce_ring *r, size_t n);

/* Copy what the DMA has written to its circular buffer `dma` (dma_size bytes, a power of
   two) since the last call into the ring. `remaining` is the DMA's transfer counter (NDTR
   on the STM32: it counts down from dma_size and reloads). As rusEFI, when the ring is
   full the copy stops without consuming: the bytes are tried again next call (unless the
   DMA has lapped them). Returns the number of bytes copied. */
size_t ce_ring_dma_sync(ce_ring *r, const unsigned char *dma, size_t dma_size, size_t remaining);

P_END_DECLS

#endif /* CE_RING_H */
