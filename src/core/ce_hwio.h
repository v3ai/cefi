/* ce_hwio.h - the byte streams and the quad SPI bus the drivers use (universal C).
 *
 * rusEFI's drivers talk to ChibiOS (i2cBus, SPIDriver, SerialDriver). cefi's chip drivers take callback tables instead,
 * so they run on the host (emulated chips in tests/) and on any platform that can provide the transfers. The I2C bus is
 * ce_i2c.h's ce_i2c_bus and a chip on a SPI bus is ce_spi.h's ce_spi_ops, one interface for every driver; what is here
 * is the serial side, and the WSPI bus of the external flash (ce_sflash.h).
 */
#ifndef CE_HWIO_H
#define CE_HWIO_H

#include "port.h"

P_BEGIN_DECLS

/* A quad-SPI (WSPI, ChibiOS wspi_command_t) bus: one call is one chip select assertion
 * made of up to five phases, each with its own number of data lines (0 = phase absent,
 * else 1, 2 or 4): command (8 bits), address (addr_bytes bytes, most significant first),
 * alternate bytes (alt_bytes, 1..4), dummy clock cycles, then n data bytes. A call with
 * data_lines != 0 transfers n bytes: out of tx for a send, into rx for a receive (the
 * unused pointer is 0). `dev` selects the chip select. */
typedef struct ce_wspi_cmd {
    p_u8 cmd;
    p_u8 cmd_lines;             /* 0 = no command phase (WSPI_CFG_CMD_MODE_NONE) */
    p_u8 addr_lines;
    p_u8 addr_bytes;            /* 3 for all the flash commands */
    p_u32 addr;
    p_u8 alt_lines;
    p_u8 alt_bytes;
    p_u32 alt;
    p_u8 dummy;                 /* clock cycles, not bytes */
    p_u8 data_lines;
} ce_wspi_cmd;

typedef struct ce_wspi {
    void *ctx;
    int (*xfer)(void *ctx, int dev, const ce_wspi_cmd *c, const p_u8 *tx, p_u8 *rx, size_t n);
} ce_wspi;

/* A byte stream with a short read timeout (rusEFI ByteSource / chnReadTimeout): returns
 * the number of bytes put in buf (0 when nothing arrived in the idle gap). */
typedef size_t (*ce_byte_source)(void *ctx, p_u8 *buf, size_t max);
/* Writes bytes to a serial port; returns 0 for success. */
typedef int (*ce_byte_sink)(void *ctx, const p_u8 *buf, size_t n);

P_END_DECLS

#endif
