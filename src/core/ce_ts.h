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
 *   L             the bootloader the firmware can reboot into: 0 none, 1 OpenBLT (rusEFI)
 *   Z sub idx     controller command (sub, idx: u16 big-endian, as rusEFI)
 * Unframed single-byte 'Q', 'S' and 'F' are answered unframed, for probes.
 */
#ifndef CE_TS_H
#define CE_TS_H

#include "ce_math.h"

P_BEGIN_DECLS

#define CE_TS_RXMAX 300
#define CE_TS_TXMAX 300
#define CE_TS_BLOCK 256       /* largest read/write chunk (the .ini's blockingFactor) */

#define CE_TS_OK        0x00
#define CE_TS_BURN_OK   0x04
#define CE_TS_CRC_ERR   0x82
#define CE_TS_UNKNOWN   0x83
#define CE_TS_RANGE     0x84
#define CE_TS_BUSY      0x85

/* the answers to the bootloader query 'L' (rusEFI TS_QUERY_BOOTLOADER_NONE / _OPENBLT) */
#define CE_TS_BOOTLOADER_NONE    0
#define CE_TS_BOOTLOADER_OPENBLT 1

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
    /* the answer to the bootloader query 'L': CE_TS_BOOTLOADER_NONE or _OPENBLT */
    unsigned char bootloader;
} ce_ts_hooks;

typedef struct ce_ts {
    ce_ts_hooks h;
    unsigned char rx[CE_TS_RXMAX];
    size_t rxn;
    p_u32 rx_ms;
    unsigned char tx[CE_TS_TXMAX];
    size_t txn;
    p_u32 frames, crc_errors;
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
