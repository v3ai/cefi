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
    /* optional: a whole transaction of bytes in one call (chip select low, n bytes both ways, chip select high), for a
     * platform that moves blocks with DMA and for the chips that talk in bytes: tx NULL sends zeros, rx NULL drops the
     * reply, the result is 0 or nonzero for a failed transfer. NULL: ce_spi_xfer8 uses the calls above */
    int (*block)(void *ctx, const p_u8 *tx, p_u8 *rx, size_t n);
} ce_spi_ops;

/* select, n words, unselect (a rusEFI "transaction"): rx may be NULL */
void ce_spi_xfer(const ce_spi_ops *s, const p_u16 *tx, p_u16 *rx, size_t n);
/* the same in bytes (an 8 bit chip): tx and rx may be NULL; 0, or nonzero for a failed transfer or no bus (s NULL or
 * without any call) */
int ce_spi_xfer8(const ce_spi_ops *s, const p_u8 *tx, p_u8 *rx, size_t n);

P_END_DECLS

#endif /* CE_SPI_H */
