/* ce_ts.h - TunerStudio serial protocol, msEnvelope framing (universal C).
 *
 * Frame, both directions:  [u16 BE length][payload][u32 BE CRC-32 of payload]
 * A response payload starts with a status byte (0x00 ok, 0x04 burn ok, 0x82 CRC
 * error, 0x83 unknown command, 0x84 out of range, 0x85 busy).
 * Commands (little-endian arguments, as the .ini declares):
 *   Q / S         signature                F    protocol version "001"
 *   O off cnt     output channels          R page off cnt       read tune
 *   C page off cnt data   write tune       B page               burn to flash
 *   k page off cnt        CRC-32 of a range of the tune (big-endian)
 * page is the u16 page identifier, the bytes of the .ini's pageIdentifier as sent, read
 * little-endian, as rusEFI does. The identifiers are rusEFI's (tunerstudio.h TS_PAGE_*): "\x00\x00" is
 * 0x0000 (settings page 1), 0x0100 the tooth log scatter offsets, 0x0200 the LTFT trims, 0x0300 the second
 * tables (page4_s), 0x0400 the Lua script, and 0x0500, which rusEFI does not use, cefi's second
 * settings page. The hooks get the internal page index (CE_PG_*, ce_cfg.h), ce_ts_pg_of_id says
 * which; a page that has size 0 (not built into this firmware) and any other value answer
 * CE_TS_RANGE. Offsets restart in each page.
 *   Z sub idx     controller command (sub, idx: u16 big-endian, as rusEFI)
 * Unframed single-byte 'Q', 'S' and 'F' are answered unframed, for probes.
 */
#ifndef CE_TS_H
#define CE_TS_H

#include "ce_math.h"

P_BEGIN_DECLS

#define CE_TS_RXMAX 300
#define CE_TS_TXMAX 1100      /* a whole output channel block (CE_OCH_SIZE) fits in a reply */
#define CE_TS_BLOCK 256       /* largest read/write chunk (the .ini's blockingFactor) */
#define CE_TS_KCHUNK 256      /* bytes of a page CRC worked on per ce_ts_tick */
#define CE_TS_OCHMAX 1024     /* largest output channel read: CE_OCH_SIZE (ochBlockSize) */
#define CE_TS_NPAGES 6        /* wire page identifiers 0x0000 .. 0x0500 (CE_NPAGES in ce_cfg.h) */
/* internal page index of the wire identifier w >> 8, and, the permutation is its own inverse, the
   wire identifier of the internal page index: 0 settings 1, 1 settings 2 (0x0500), 2 Lua (0x0400),
   3 second tables (0x0300), 4 LTFT (0x0200), 5 scatter (0x0100) */
extern const unsigned char ce_ts_pg_of_id[CE_TS_NPAGES];
#define CE_TS_PAGE_ID(i) ((p_u32)ce_ts_pg_of_id[(i)] << 8)   /* wire page identifier of internal page i */

#define CE_TS_OK        0x00
#define CE_TS_BURN_OK   0x04
#define CE_TS_CRC_ERR   0x82
#define CE_TS_UNKNOWN   0x83
#define CE_TS_RANGE     0x84
#define CE_TS_BUSY      0x85

typedef struct ce_ts_hooks {
    void *ctx;
    size_t page_size[CE_TS_NPAGES];      /* bytes of each tune page, by wire identifier >> 8; 0: no such page */
    const char *signature;
    /* fill `n` bytes of output channels starting at `off` (n <= CE_TS_OCHMAX) */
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
} ce_ts_hooks;

typedef struct ce_ts {
    ce_ts_hooks h;
    unsigned char rx[CE_TS_RXMAX];
    size_t rxn;
    p_u32 rx_ms;
    unsigned char tx[CE_TS_TXMAX];
    size_t txn;
    p_u32 frames, crc_errors;
    /* a 'k' (page CRC) in progress: it is computed CE_TS_KCHUNK bytes per ce_ts_tick, the reply
       follows when the range is done, and no input is taken meanwhile */
    unsigned char k_on;
    unsigned char k_pg;
    size_t k_off, k_end;
    p_u32 k_crc;
} ce_ts;

void   ce_ts_init(ce_ts *s, const ce_ts_hooks *h);
/* Feed received bytes. A complete command leaves its response in s->tx / s->txn;
   the caller sends it and sets s->txn = 0. Returns how many bytes were taken: input
   stops being taken while a response is pending, so keep the rest and feed it again. */
size_t ce_ts_rx(ce_ts *s, const unsigned char *data, size_t n, p_u32 ms);
/* drop a partial frame after 200 ms of silence; work on a pending 'k' (CE_TS_KCHUNK bytes
   per call: call it every main-loop pass); run a command that was waiting */
void   ce_ts_tick(ce_ts *s, p_u32 ms);

P_END_DECLS

#endif /* CE_TS_H */
