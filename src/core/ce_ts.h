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
 * page is the u16 page identifier, the bytes of the .ini's pageIdentifier as sent, read
 * little-endian, as rusEFI does. The identifiers are rusEFI's (tunerstudio.h TS_PAGE_*): "\x00\x00" is
 * 0x0000 (settings page 1), 0x0100 the tooth log scatter offsets (held by ce_ts itself, 256 bytes,
 * never stored), 0x0200 the LTFT trims, 0x0300 the second
 * tables (page4_s), 0x0400 the Lua script, and 0x0500, which rusEFI does not use, cefi's second
 * settings page. The hooks get the internal page index (CE_PG_*, ce_cfg.h), ce_ts_pg_of_id says
 * which; a page that has size 0 (not built into this firmware) and any other value answer
 * CE_TS_RANGE. Offsets restart in each page.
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
#define CE_TS_TXMAX 300       /* a piece of a response (up to CE_TS_BLOCK bytes of data) or a short one whole */
#define CE_TS_BLOCK 256       /* largest read/write chunk (the .ini's blockingFactor) */
#define CE_TS_READ_MAX 2040   /* the most one 'R' or '(' reads */
#define CE_TS_STALL_MS 1000   /* a piece not taken for this long ends its response (rusEFI BINARY_IO_TIMEOUT) */
#define CE_TS_KCHUNK 256      /* bytes of a page CRC worked on per ce_ts_tick */
#define CE_TS_SCATTER_COUNT 128   /* TS_SCATTER_OFFSETS_COUNT */
#define CE_TS_NPAGES 6        /* wire page identifiers 0x0000 .. 0x0500 (CE_NPAGES in ce_cfg.h) */
/* internal page index of the wire identifier w >> 8, and, the permutation is its own inverse, the
   wire identifier of the internal page index: 0 settings 1, 1 settings 2 (0x0500), 2 Lua (0x0400),
   3 second tables (0x0300), 4 LTFT (0x0200), 5 scatter (0x0100) */
extern const unsigned char ce_ts_pg_of_id[CE_TS_NPAGES];
#define CE_TS_PAGE_ID(i) ((p_u32)ce_ts_pg_of_id[(i)] << 8)   /* wire page identifier of internal page i */
#define CE_TS_SCATTER_PAGE  0x0100u   /* TS_PAGE_SCATTER_OFFSETS: pageIdentifier "\x00\x01" */

#define CE_TS_OK        0x00
#define CE_TS_BURN_OK   0x04
#define CE_TS_UNDERRUN  0x80
#define CE_TS_OVERRUN   0x81
#define CE_TS_CRC_ERR   0x82
#define CE_TS_UNKNOWN   0x83
#define CE_TS_RANGE     0x84
#define CE_TS_BUSY      0x85

/* the answers to the bootloader query 'L' (rusEFI TS_QUERY_BOOTLOADER_NONE / _OPENBLT) */
#define CE_TS_BOOTLOADER_NONE    0
#define CE_TS_BOOTLOADER_OPENBLT 1

typedef struct ce_ts_hooks {
    void *ctx;
    size_t page_size[CE_TS_NPAGES];      /* bytes of each tune page, by wire identifier >> 8; 0: no such page */
    const char *signature;
    /* fill `n` bytes of output channels starting at `off` (n <= CE_TS_BLOCK) */
    void (*och)(void *ctx, unsigned char *buf, size_t off, size_t n);
    /* The tune pages are not in RAM as bytes (ce_tune.h): a window of page `pg` is produced
       on demand and a write is applied as it comes. page_read fills out[0..n); page_write
       returns CE_TS_OK, or CE_TS_BUSY (the tuner retries). */
    void (*page_read)(void *ctx, int pg, size_t off, unsigned char *out, size_t n);
    int (*page_write)(void *ctx, int pg, size_t off, const unsigned char *in, size_t n);
    /* write page `pg` to flash: returns CE_TS_BURN_OK or CE_TS_BUSY */
    int (*burn)(void *ctx, int pg);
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
    int (*bootloader)(void *ctx);   /* 'L': CE_TS_BOOTLOADER_NONE or _OPENBLT */
    /* 'j': a board's own command; payload in, response out (up to max bytes); returns the
       response length, or -1 for "not mine" (answered 0x83) */
    int (*board)(void *ctx, const unsigned char *in, size_t n, unsigned char *out, size_t max);
    ce_tlog *tlog;                  /* 'l' and '8': the tooth / composite logger */
    int scatter;                    /* enable '9' and the scatter offsets page (0x0100, internal CE_PG_SCATTER:
                                       held by ce_ts, it sets page_size[1] to its 256 bytes) */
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
    unsigned char scatter[2 * CE_TS_SCATTER_COUNT];   /* highSpeedOffsets, little-endian u16 (page 0x0100) */
    /* a 'k' (page CRC) in progress: it is computed CE_TS_KCHUNK bytes per ce_ts_tick, the reply
       follows when the range is done, and no input is taken meanwhile */
    unsigned char k_on;
    unsigned char k_pg;
    size_t k_off, k_end;
    p_u32 k_crc;
    /* a long response in progress (output channels, a tune read, the scattered read, a tooth
       logger buffer), sent in pieces as rusEFI's writeCrcPacketLarge does: tx holds one piece, the
       next is made when the caller has sent it, and no input is taken meanwhile */
    unsigned char m_src;            /* CE_TS_M_*, 0 none */
    unsigned char m_pg;
    unsigned char m_crcd;           /* m_crc is the whole response's already (a long tune read) */
    p_u16 m_stall;                  /* ms the piece in tx has waited (CE_TS_STALL_MS) */
    size_t m_off, m_end;
    p_u32 m_crc, m_ms;
    ce_tl_buf *m_tb;                /* the tooth buffer being sent, lent by the logger: given back when its
                                       last piece is in tx, and not touched once the logger was stopped */
    p_u32 m_stamp;
} ce_ts;

void   ce_ts_init(ce_ts *s, const ce_ts_hooks *h);
/* Feed received bytes. A complete command leaves its response in s->tx / s->txn;
   the caller sends it and sets s->txn = 0. A long response comes in pieces: the next call of
   ce_ts_rx or ce_ts_tick puts the next one there, until ce_ts_more says there is none.
   Returns how many bytes were taken: input stops being taken while a response is pending, so
   keep the rest and feed it again. */
size_t ce_ts_rx(ce_ts *s, const unsigned char *data, size_t n, p_u32 ms);
/* 1 while the response in tx (or just sent) has another piece to come. It can still end early: the
   next call leaves txn 0 when the tooth log was stopped meanwhile. */
int    ce_ts_more(const ce_ts *s);
/* the link went away: forget the response, what is left of it and the buffered input */
void   ce_ts_drop(ce_ts *s);
/* The link is still taking the response: it sent a frame of a piece taken before. The piece waiting in tx
   has not stalled, and its CE_TS_STALL_MS wait starts again. For a channel that takes a whole piece at
   once and sends it slowly: over CAN a piece is about 40 frames, and ISO-TP lets the host ask for up to
   127 ms between them (ce_tscan_serve calls it for every frame). */
void   ce_ts_alive(ce_ts *s);
/* Call it every main-loop pass, also while a piece is in tx. Drops a partial frame after 200 ms
   of silence; makes the next piece of a long response, or gives up what is left of one whose
   piece in tx was not taken for CE_TS_STALL_MS (tx itself stays the caller's); works on a pending
   'k' (CE_TS_KCHUNK bytes per call); runs a command that was waiting. */
void   ce_ts_tick(ce_ts *s, p_u32 ms);

P_END_DECLS

#endif /* CE_TS_H */
