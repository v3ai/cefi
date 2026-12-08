/* ce_ts.h - TunerStudio serial protocol, msEnvelope framing (universal C).
 *
 * Frame, both directions:  [u16 BE length][payload][u32 BE CRC-32 of payload]
 * A response payload starts with a status byte (0x00 ok, 0x04 burn ok, 0x80 underrun,
 * 0x82 CRC error, 0x83 unknown command, 0x84 out of range, 0x85 busy).
 * Commands (little-endian arguments, as the .ini declares). The command set is rusEFI's
 * (firmware/console/binary/tunerstudio.cpp, integration/ts_protocol.txt at 4185dc5):
 *   Q / S         signature                F    protocol version "001"
 *   V             firmware version text    e    error text (empty when none)
 *   O off cnt     output channels (O alone: all)      A    all output channels
 *   9             scattered output read (offsets in the scatter page)
 *   R page off cnt       read tune         ( page32 off32 cnt32   read, 32-bit arguments
 *   C page off cnt data  write tune        B page               burn to flash
 *   k page off cnt       CRC-32 of a range of the tune (big-endian)
 *   K page32 off32 cnt32 the same with 32-bit arguments
 *   Z sub idx     controller command (sub, idx: u16 big-endian, as rusEFI)
 *   G             text console output      E line   run a console command
 *   T / t         test: a text line, sent unframed
 *   L             bootloader query (1 byte)    j  board command (hook)
 *   l sub         logger switch: 1 composite start, 7 tooth start, 2 stop, 3 read
 *   8             composite read, starting the logger if it is not running
 * Unframed single-byte 'Q', 'S', 'F', 'T' and 't' are answered unframed, for probes.
 *
 * As rusEFI does, a command is only answered with an error code (bad size, unknown
 * command, bad CRC, short data) when the previous frame was good ("in sync"); while out
 * of sync garbage is skipped silently.
 */
#ifndef CE_TS_H
#define CE_TS_H

#include "ce_math.h"
#include "ce_tlog.h"

P_BEGIN_DECLS

#define CE_TS_RXMAX 300
#define CE_TS_TXMAX 2048      /* one composite logger buffer: 250 * 8 bytes + framing */
#define CE_TS_BLOCK 256       /* largest read/write chunk (the .ini's blockingFactor) */
#define CE_TS_SCATTER_COUNT 128   /* TS_SCATTER_OFFSETS_COUNT */
#define CE_TS_SCATTER_PAGE  0x0100u   /* TS_PAGE_SCATTER_OFFSETS: pageIdentifier "\x00\x01" */

#define CE_TS_OK        0x00
#define CE_TS_BURN_OK   0x04
#define CE_TS_UNDERRUN  0x80
#define CE_TS_OVERRUN   0x81
#define CE_TS_CRC_ERR   0x82
#define CE_TS_UNKNOWN   0x83
#define CE_TS_RANGE     0x84
#define CE_TS_BUSY      0x85

typedef struct ce_ts_hooks {
    void *ctx;
    unsigned char *page;            /* the tune page in RAM */
    size_t page_size;
    const char *signature;
    /* fill `n` bytes of output channels starting at `off` (n <= CE_TS_BLOCK) */
    void (*och)(void *ctx, unsigned char *buf, size_t off, size_t n);
    /* the page changed at [off, off+n) */
    void (*changed)(void *ctx, size_t off, size_t n);
    /* write the page to flash: returns CE_TS_BURN_OK or CE_TS_BUSY */
    int (*burn)(void *ctx);
    /* a controller command: returns CE_TS_OK, CE_TS_RANGE or CE_TS_BUSY */
    int (*command)(void *ctx, unsigned sub, unsigned idx);
    /* ---- optional, from here on; leave zero to do without */
    size_t och_size;                /* bytes of output channels (TS_TOTAL_OUTPUT_SIZE) */
    const char *version;            /* 'V' */
    const char *build;              /* 't': build date */
    p_u32 (*uptime)(void *ctx);     /* 't': seconds since start */
    /* 'e' and 't': the current fatal error text, NULL or "" when none; code for 't' */
    const char *(*error)(void *ctx, int *code);
    /* 'G': copy up to max bytes of pending console text, return how many */
    size_t (*text)(void *ctx, unsigned char *buf, size_t max);
    /* 'E': run a console line (trimmed, NUL-terminated) */
    void (*exec)(void *ctx, char *line);
    int (*bootloader)(void *ctx);   /* 'L': 0 none, 1 OpenBLT */
    /* 'j': a board's own command; payload in, response out (up to max bytes); returns the
       response length, or -1 for "not mine" (answered 0x83) */
    int (*board)(void *ctx, const unsigned char *in, size_t n, unsigned char *out, size_t max);
    ce_tlog *tlog;                  /* 'l' and '8': the tooth / composite logger */
    int scatter;                    /* enable '9' and the scatter offsets page */
    unsigned scatter_page;          /* its page number, default CE_TS_SCATTER_PAGE */
} ce_ts_hooks;

/* tunerstudio_counters_s */
typedef struct ce_ts_stats {
    p_u32 total, query, output, read_page, write_chunk, crc32_check, burn, test, text, scatter;
    p_u32 err_underrun, err_overrun, err_crc, err_unknown, err_range, err_other;
} ce_ts_stats;

typedef struct ce_ts {
    ce_ts_hooks h;
    unsigned char rx[CE_TS_RXMAX];
    size_t rxn;
    p_u32 rx_ms;
    unsigned char tx[CE_TS_TXMAX];
    size_t txn;
    p_u32 frames, crc_errors;
    int in_sync;
    ce_ts_stats st;
    unsigned char scatter[2 * CE_TS_SCATTER_COUNT];   /* page2.highSpeedOffsets, little-endian u16 */
} ce_ts;

void   ce_ts_init(ce_ts *s, const ce_ts_hooks *h);
/* Feed received bytes. A complete command leaves its response in s->tx / s->txn;
   the caller sends it and sets s->txn = 0. Returns how many bytes were taken: input
   stops being taken while a response is pending, so keep the rest and feed it again. */
size_t ce_ts_rx(ce_ts *s, const unsigned char *data, size_t n, p_u32 ms);
/* drop a partial frame after 200 ms of silence */
void   ce_ts_tick(ce_ts *s, p_u32 ms);

P_END_DECLS

#endif /* CE_TS_H */
