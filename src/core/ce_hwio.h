/* ce_hwio.h - the small hardware abstraction the chip drivers use (universal C).
 *
 * rusEFI's drivers talk to ChibiOS (i2cBus, SPIDriver, SerialDriver). cefi's chip
 * drivers (ce_xadc, ce_dac, ce_sflash, ce_hip, ce_egt, ce_lps, ce_accel, ce_kline) take
 * these callback tables instead, so they run on the host (emulated chips in tests/) and
 * on any platform that can provide the transfers. All callbacks return 0 for success
 * and non-zero for a failed transfer (a NACK, a timeout, a missing bus).
 */
#ifndef CE_HWIO_H
#define CE_HWIO_H

#include "port.h"

P_BEGIN_DECLS

/* An I2C bus. addr is the 7-bit address. */
typedef struct ce_i2c {
    void *ctx;
    int (*write)(void *ctx, p_u8 addr, const p_u8 *tx, size_t n);
    int (*read)(void *ctx, p_u8 addr, p_u8 *rx, size_t n);
    /* write, repeated start, read (rusEFI i2cBus::writeRead) */
    int (*write_read)(void *ctx, p_u8 addr, const p_u8 *tx, size_t tn, p_u8 *rx, size_t rn);
} ce_i2c;

/* An SPI bus. One call is one chip select assertion: CS low, n bytes exchanged, CS high.
 * tx may be 0 (zeros are sent), rx may be 0 (the reply is dropped). `dev` selects the
 * chip select and the bus settings (mode, speed) the platform keeps for it. */
typedef struct ce_spi {
    void *ctx;
    int (*xfer)(void *ctx, int dev, const p_u8 *tx, p_u8 *rx, size_t n);
} ce_spi;

/* A byte stream with a short read timeout (rusEFI ByteSource / chnReadTimeout): returns
 * the number of bytes put in buf (0 when nothing arrived in the idle gap). */
typedef size_t (*ce_byte_source)(void *ctx, p_u8 *buf, size_t max);
/* Writes bytes to a serial port; returns 0 for success. */
typedef int (*ce_byte_sink)(void *ctx, const p_u8 *buf, size_t n);

/* Helpers used by several drivers */
int ce_i2c_write(const ce_i2c *b, p_u8 addr, const p_u8 *tx, size_t n);
int ce_i2c_write_read(const ce_i2c *b, p_u8 addr, const p_u8 *tx, size_t tn, p_u8 *rx, size_t rn);
int ce_spi_xfer(const ce_spi *b, int dev, const p_u8 *tx, p_u8 *rx, size_t n);

P_END_DECLS

#endif
