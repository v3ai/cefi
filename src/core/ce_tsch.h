/* ce_tsch.h - a TunerStudio channel on a byte stream (universal C): a UART, a Bluetooth
 * module on a UART, or anything else that moves bytes. Each channel has its own protocol
 * state (ce_ts), receive ring and transmit position, so any number run at once on the
 * same tune: rusEFI gives every link its own TunerstudioThread and TsChannelBase
 * (console/binary/tunerstudio_io.h, tunerstudio_io_serial_ports.cpp); here each is a state
 * machine stepped from the main loop. A framing or CRC error, a half-received frame or a
 * stalled transmit on one channel does not touch another.
 *
 * Data path: the driver puts received bytes into the ring (ce_tsch_rx_put from an interrupt
 * or ce_tsch_dma_sync for a circular DMA buffer); ce_tsch_service() takes them out, runs
 * the protocol and sends the response through io.write.
 *
 * Bluetooth: a channel can carry a ce_bt setup (rusEFI: the secondary channel is the
 * bluetooth channel, getBluetoothChannel()). ce_tsch_bt_request() arms it; once the link
 * has had no byte for a second (TS_COMMUNICATION_TIMEOUT) the setup takes the UART over:
 * the protocol pauses, and resumes when the setup ends. */
#ifndef CE_TSCH_H
#define CE_TSCH_H

#include "ce_ts.h"
#include "ce_ring.h"
#include "ce_bt.h"

P_BEGIN_DECLS

#define CE_TSCH_RING     256    /* receive ring: cefi's own size (rusEFI's TS_FIFO_BUFFER_SIZE is
                                   BLOCKING_FACTOR + 30 = 1054); a request is at most the 256-byte
                                   blocking factor plus framing, and ce_ts holds 300 bytes itself,
                                   so a stalled loop costs a repeated request, not a lost frame */
#define CE_TSCH_BTX      64     /* one AT command line */
#define CE_TSCH_SILENT   1000u  /* ms without a byte before a pending Bluetooth setup starts */

/* ce_tsch_bt_request result besides ce_bt's: this channel has no Bluetooth module */
#define CE_TSCH_BT_NONE  -5

typedef struct ce_tsch_io {
    void *ctx;
    /* send up to n bytes; returns how many were taken (0 when the transmitter is busy) */
    size_t (*write)(void *ctx, const unsigned char *p, size_t n);
    /* optional: 1 while the transmitter still reads the bytes it took. A DMA driver gives it
       and sends straight from the buffer, which then stays as it is until this is 0; a driver
       that copies in write() leaves it 0. */
    int    (*busy)(void *ctx);
    /* stop and restart the UART at this speed (used by the Bluetooth setup) */
    void   (*set_baud)(void *ctx, p_u32 baud);
    /* optional: the Bluetooth setup's progress lines (rusEFI: efiPrintf) */
    void   (*log)(void *ctx, const char *line);
} ce_tsch_io;

typedef struct ce_tsch {
    ce_ts ts;
    ce_tsch_io io;
    ce_ring rx;
    unsigned char rxbuf[CE_TSCH_RING];
    size_t txpos;               /* how much of ts.tx has been taken by io.write */
    p_u32 last_rx_ms;           /* time the last received byte was noticed */
    size_t rx_seen;             /* rx.head at the last step */
    ce_bt *bt;                  /* the Bluetooth setup state (212 bytes on ARM; only for the
                                   channel that has a module): 0 = none, see ce_tsch_bt_attach */
    int bt_on;                  /* a Bluetooth setup was requested on this channel */
    unsigned char btx[CE_TSCH_BTX];
    size_t btx_n, btx_pos;      /* bytes in btx, and how many of them io.write has taken */
    p_u32 bytes_in, bytes_out;
} ce_tsch;

struct ce_cfg;
/* the TunerStudio UART settings of the tune (rusEFI field names in the comments) */
typedef struct ce_tsch_cfg {
    p_u32 console_speed;        /* uartConsoleSerialSpeed: the primary UART, default 115200 */
    p_u32 ts_speed;             /* tunerStudioSerialSpeed: the secondary UART / Bluetooth, default 38400 */
    unsigned char tx_pin;       /* binarySerialTxPin of the secondary UART: 0 none, else
                                   1 + 16 x port (A = 0) + bit, so C10 = 43 */
    unsigned char rx_pin;       /* binarySerialRxPin */
} ce_tsch_cfg;
#define CE_TSCH_DEFAULT_TS_SPEED 38400UL   /* TS_DEFAULT_SPEED */
#define CE_TSCH_PIN(port_letter_index, bit) ((unsigned char)(1 + 16 * (port_letter_index) + (bit)))

/* the settings as the tune has them (sys area) */
void ce_tsch_cfg_tune(ce_tsch_cfg *c, const struct ce_cfg *tune);
/* rusEFI's defaults: 115200, 38400, secondary UART pins C10 / C11 (setDefaultBasePins) */
void ce_tsch_cfg_defaults(ce_tsch_cfg *c);
/* The divisor of a UART that samples 16 times a bit (STM32 BRR: clock / baud, rounded) for a
   speed from the tune, which may be anything: kept to 16 .. 65535, the register's range. */
p_u32 ce_tsch_brr(p_u32 clk, p_u32 baud);
/* hooks: the protocol hooks (shared with the other channels) */
void ce_tsch_init(ce_tsch *c, const ce_ts_hooks *h, const ce_tsch_io *io);
/* give the channel a Bluetooth setup (the caller owns the storage); ts_speed is the speed
   the setup goes back to when no module answers (tunerStudioSerialSpeed) */
void ce_tsch_bt_attach(ce_tsch *c, ce_bt *storage, p_u32 ts_speed);
/* driver side: received bytes. Returns how many fit; the rest count in c->rx.overflow. */
size_t ce_tsch_rx_put(ce_tsch *c, const unsigned char *p, size_t n);
size_t ce_tsch_dma_sync(ce_tsch *c, const unsigned char *dma, size_t dma_size, size_t remaining);
/* Step the channel (call every loop pass or at least every millisecond). Returns 1 if it
   did something (bytes in or out), for the comm LED. */
int    ce_tsch_service(ce_tsch *c, p_u32 ms);
/* the Bluetooth setup of ce_bt on this channel: see ce_bt_request */
int    ce_tsch_bt_request(ce_tsch *c, ce_bt_module type, p_u32 baud, const char *name, const char *pin);
/* 1 while the Bluetooth setup is armed or running (ce_bt_busy); ce_bt_running on the
   channel's ce_bt is the stricter state in which it holds the UART */
int    ce_tsch_bt_active(const ce_tsch *c);

P_END_DECLS

#endif /* CE_TSCH_H */
