/* ce_hwio.h - the byte streams the drivers use (universal C).
 *
 * rusEFI's drivers talk to ChibiOS (i2cBus, SPIDriver, SerialDriver). cefi's chip drivers take callback tables instead,
 * so they run on the host (emulated chips in tests/) and on any platform that can provide the transfers. The I2C bus is
 * ce_i2c.h's ce_i2c_bus and a chip on a SPI bus is ce_spi.h's ce_spi_ops, one interface for every driver; what is here
 * is the serial side.
 */
#ifndef CE_HWIO_H
#define CE_HWIO_H

#include "port.h"

P_BEGIN_DECLS

/* A byte stream with a short read timeout (rusEFI ByteSource / chnReadTimeout): returns
 * the number of bytes put in buf (0 when nothing arrived in the idle gap). */
typedef size_t (*ce_byte_source)(void *ctx, p_u8 *buf, size_t max);
/* Writes bytes to a serial port; returns 0 for success. */
typedef int (*ce_byte_sink)(void *ctx, const p_u8 *buf, size_t n);

P_END_DECLS

#endif
