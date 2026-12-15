/* ce_ring.c - byte ring buffer and the DMA drain (universal C).
 * ce_ring_dma_sync is translated from rusEFI firmware/console/connector_uart_dma.cpp at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Deviations: rusEFI's ChibiOS input queue
 * (iqPutI under chSysLockFromISR) is this lock-free single-producer ring; the DMA
 * position is derived by masking, so a transfer counter of 0 or dma_size both mean
 * position 0 (rusEFI's `TS_DMA_BUFFER_SIZE - NDTR`, wrapped); the DMA buffer is a
 * parameter, not the fixed 32 bytes. */
#include "ce_ring.h"

void ce_ring_init(ce_ring *r, unsigned char *buf, size_t size)
{
    size_t s = 1;

    while (s <= size / 2u)
        s *= 2u;                /* largest power of two not above size */
    r->buf = buf;
    r->size = size == 0u ? 0u : s;
    r->head = 0;
    r->tail = 0;
    r->dma_pos = 0;
    r->overflow = 0;
}

void ce_ring_clear(ce_ring *r)
{
    r->tail = r->head;
}

size_t ce_ring_count(const ce_ring *r)
{
    return r->head - r->tail;
}

size_t ce_ring_put(ce_ring *r, const unsigned char *p, size_t n)
{
    size_t i, h = r->head;

    for (i = 0; i < n; i++) {
        if (h - r->tail >= r->size)
            break;
        r->buf[h & (r->size - 1u)] = p[i];
        h++;
    }
    r->head = h;
    r->overflow += (p_u32)(n - i);
    return i;
}

int ce_ring_getc(ce_ring *r)
{
    int c;

    if (r->head == r->tail)
        return -1;
    c = r->buf[r->tail & (r->size - 1u)];
    r->tail++;
    return c;
}

size_t ce_ring_peek(const ce_ring *r, const unsigned char **p)
{
    size_t n = r->head - r->tail, t = r->tail & (r->size - 1u), to_end;

    if (n == 0u)
        return 0u;
    to_end = r->size - t;
    *p = r->buf + t;
    return n < to_end ? n : to_end;
}

void ce_ring_drop(ce_ring *r, size_t n)
{
    size_t have = r->head - r->tail;

    r->tail += n < have ? n : have;
}

size_t ce_ring_dma_sync(ce_ring *r, const unsigned char *dma, size_t dma_size, size_t remaining)
{
    size_t mask = dma_size - 1u, pos, rd = r->dma_pos & mask, got = 0;

    if (dma_size == 0u || (dma_size & mask) != 0u)
        return 0u;
    pos = (dma_size - (remaining & mask)) & mask;     /* 0-based position the DMA will write next */
    while (rd != pos) {
        if (ce_ring_put(r, dma + rd, 1u) != 1u) {
            r->overflow -= 1u;      /* not lost: tried again next time (rusEFI: break) */
            break;
        }
        rd = (rd + 1u) & mask;
        got++;
    }
    r->dma_pos = rd;
    return got;
}
