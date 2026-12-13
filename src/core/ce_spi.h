/* ce_spi.h - the small SPI abstraction the chip drivers use (universal C).
 * rusEFI's drivers call spiAcquireBus / spiStart / spiSelect / spiPolledExchange (one 8 or
 * 16 bit word at a time, chip select held across the words) / spiUnselect /
 * spiReleaseBus on a ChibiOS SPIDriver; the three calls here are those sequences. The
 * platform provides them for a bus and its chip select and frame size; the tests provide
 * an emulated chip. A word is 8 bits wide on a bus configured for 8 bit frames and 16 on
 * one configured for 16, as in the driver's SPIConfig. */
#ifndef CE_SPI_H
#define CE_SPI_H

#include "port.h"

P_BEGIN_DECLS

typedef struct ce_spi_ops {
    void *ctx;
    /* acquire the bus, apply the chip's configuration, assert chip select */
    void (*select)(void *ctx);
    /* send tx, return what was received at the same time */
    p_u16 (*exchange)(void *ctx, p_u16 tx);
    /* release chip select and the bus */
    void (*unselect)(void *ctx);
} ce_spi_ops;

/* select, n words, unselect (a rusEFI "transaction"): rx may be NULL */
void ce_spi_xfer(const ce_spi_ops *s, const p_u16 *tx, p_u16 *rx, size_t n);

P_END_DECLS

#endif /* CE_SPI_H */
