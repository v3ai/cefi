/* ce_hwio.c - helpers for the hardware abstraction of ce_hwio.h (universal C). */
#include "ce_hwio.h"

int ce_i2c_write(const ce_i2c *b, p_u8 addr, const p_u8 *tx, size_t n)
{
    return b->write ? b->write(b->ctx, addr, tx, n) : -1;
}

int ce_i2c_write_read(const ce_i2c *b, p_u8 addr, const p_u8 *tx, size_t tn, p_u8 *rx, size_t rn)
{
    if (b->write_read)
        return b->write_read(b->ctx, addr, tx, tn, rx, rn);
    /* a bus without a combined transfer: write, then read */
    if (!b->write || !b->read)
        return -1;
    if (b->write(b->ctx, addr, tx, tn) != 0)
        return -1;
    return b->read(b->ctx, addr, rx, rn);
}

int ce_spi_xfer(const ce_spi *b, int dev, const p_u8 *tx, p_u8 *rx, size_t n)
{
    return b->xfer ? b->xfer(b->ctx, dev, tx, rx, n) : -1;
}

int ce_wspi_xfer(const ce_wspi *b, int dev, const ce_wspi_cmd *c, const p_u8 *tx, p_u8 *rx,
                 size_t n)
{
    return b->xfer ? b->xfer(b->ctx, dev, c, tx, rx, n) : -1;
}
