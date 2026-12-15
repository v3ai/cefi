/* ce_spi.c - SPI transaction helper for the chip drivers (universal C). See ce_spi.h.
 * Not from rusEFI: it is the acquire / start / select / polled exchange / unselect /
 * release sequence every rusEFI SPI chip driver repeats, written once. */
#include "ce_spi.h"

void ce_spi_xfer(const ce_spi_ops *s, const p_u16 *tx, p_u16 *rx, size_t n)
{
    size_t i;

    s->select(s->ctx);
    for (i = 0; i < n; i++) {
        p_u16 r = s->exchange(s->ctx, tx[i]);
        if (rx) {
            rx[i] = r;
        }
    }
    s->unselect(s->ctx);
}

int ce_spi_xfer8(const ce_spi_ops *s, const p_u8 *tx, p_u8 *rx, size_t n)
{
    size_t i;

    if (s == NULL) {
        return -1;
    }
    if (s->block) {
        return s->block(s->ctx, tx, rx, n);
    }
    if (s->exchange == NULL) {
        return -1;
    }
    s->select(s->ctx);
    for (i = 0; i < n; i++) {
        p_u16 r = s->exchange(s->ctx, (p_u16)(tx ? tx[i] : 0u));

        if (rx) {
            rx[i] = (p_u8)(r & 0xFFu);
        }
    }
    s->unselect(s->ctx);
    return 0;
}
