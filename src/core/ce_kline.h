/* ce_kline.h - K-line (Honda SEFMJ early 2000s body computer protocol) (universal C).
 * Reads the frames on the single-wire UART, checks the Honda CRC-8, takes the air
 * conditioning request from the BCM status packet and answers with the coolant
 * temperature gauge frame. */
#ifndef CE_KLINE_H
#define CE_KLINE_H

#include "ce_hwio.h"

P_BEGIN_DECLS

#define CE_KLINE_BAUD 10400              /* KLINE_BAUD_RATE of rusEFI's default */
#define CE_KLINE_OUT_SIZE 6
#define CE_KLINE_HONDA_BCM_STATUS_NIBBLE 0x0
#define CE_KLINE_HONDA_BCM_REQ_NIBBLE 0x1

typedef struct ce_kline_cfg {
    p_u8 enabled;                 /* enableKline */
    p_u32 baud;                   /* kLineBaudRate; under 100 means the default */
    p_u32 period_us;              /* kLinePeriodUs: the read idle gap */
    p_u8 do_honda_send;           /* kLineDoHondaSend */
    p_u8 verbose;                 /* verboseKLine (the platform logs through on_log) */
    float clt_gauge_adder;        /* hondaKcltGaugeAdder (50 when not a Hellen Honda board) */
} ce_kline_cfg;

typedef struct ce_kline {
    ce_kline_cfg cfg;
    p_u8 kvalues[8];              /* the frame sent back */
    int ac_request;               /* kAcRequestState */
    long total_bytes;
    int send_counter;
    int ignore_recent_transmit;   /* on a single wire everything sent is read back */
    p_u8 last_status1, last_status2;
    void (*on_log)(void *ctx, int event, int a, int b);
    void *log_ctx;
} ce_kline;

/* log events passed to on_log (rusEFI's efiPrintf lines) */
#define CE_KLINE_LOG_GOT 1            /* a = byte count */
#define CE_KLINE_LOG_CRC_OK 2         /* a = crc */
#define CE_KLINE_LOG_STATUS 3         /* a, b = status bytes 1 and 2 */
#define CE_KLINE_LOG_BCM_REQ 4        /* a = first byte */

void ce_kline_defaults(ce_kline_cfg *cfg);
void ce_kline_init(ce_kline *k, const ce_kline_cfg *cfg);
/* rusEFI's crc8hondak: CRC-8, reflected poly 0xB8, seed 0xFF, result inverted. */
p_u8 ce_kline_crc(const p_u8 *data, size_t len);
/* readWhileGives: reads until the source gives nothing or the buffer is full. */
size_t ce_kline_read_while_gives(ce_byte_source src, void *ctx, p_u8 *buf, size_t size);
/* One round of rusEFI's kLineThread: read what is on the line (up to 16 bytes), handle
 * it, and answer when enabled. clt_valid is 0 when the coolant sensor has no value (140
 * is used then). Returns the number of bytes read. */
size_t ce_kline_poll(ce_kline *k, ce_byte_source src, void *src_ctx, ce_byte_sink sink,
                     void *sink_ctx, float clt, int clt_valid);

P_END_DECLS

#endif
