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

/* A quad-SPI (WSPI, ChibiOS wspi_command_t) bus: one call is one chip select assertion
 * made of up to five phases, each with its own number of data lines (0 = phase absent,
 * else 1, 2 or 4): command (8 bits), address (addr_bytes bytes, most significant first),
 * alternate bytes (alt_bytes, 1..4), dummy clock cycles, then n data bytes. A call with
 * data_lines != 0 transfers n bytes: out of tx for a send, into rx for a receive (the
 * unused pointer is 0). `dev` selects the chip select as for ce_spi. */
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

/* Helpers used by several drivers */
int ce_i2c_write(const ce_i2c *b, p_u8 addr, const p_u8 *tx, size_t n);
int ce_i2c_write_read(const ce_i2c *b, p_u8 addr, const p_u8 *tx, size_t tn, p_u8 *rx, size_t rn);
int ce_spi_xfer(const ce_spi *b, int dev, const p_u8 *tx, p_u8 *rx, size_t n);
int ce_wspi_xfer(const ce_wspi *b, int dev, const ce_wspi_cmd *c, const p_u8 *tx, p_u8 *rx,
                 size_t n);

P_END_DECLS

#endif
