/* ce_winc_upd.h - the serial protocol of rusEFI's WiFi firmware updater (universal C).
 * Translated from rusEFI firmware/console/wifi_firmware_updater.cpp at 4185dc5, (C) rusEFI
 * contributors, GPL v3. rusEFI's thread puts the WINC1500 into download mode and then reads
 * packets from the USB serial port: command, address, argument, payload length (big
 * endian) and the payload, and answers by command. Here the byte parser is a state machine
 * fed byte by byte, and the flash access (Microchip's spi_flash_read/write/erase, which
 * need the module's download mode and are not part of this clean-room driver) is a set of
 * callbacks, so the protocol can be used with any flash backend and tested with a RAM one.
 *
 * Deviations: a READ longer than the 256 byte payload buffer is refused with "ER" (rusEFI
 * reads into its 256 byte buffer without a check); a payload longer than 256 bytes is
 * skipped and answered with "ER" (rusEFI would overflow); the tool's HELLO answer and
 * the other replies are byte-identical.
 */
#ifndef CE_WINC_UPD_H
#define CE_WINC_UPD_H

#include "port.h"

P_BEGIN_DECLS

#define CE_WUPD_CMD_READ     0x01u
#define CE_WUPD_CMD_WRITE    0x02u
#define CE_WUPD_CMD_ERASE    0x03u
#define CE_WUPD_CMD_MAXPAY   0x50u
#define CE_WUPD_CMD_HELLO    0x99u
#define CE_WUPD_MAX_PAYLOAD  256u
#define CE_WUPD_HELLO_ADDR   0x11223344UL
#define CE_WUPD_HELLO_ARG    0x55667788UL

typedef struct ce_wupd_flash {
    void *ctx;
    int (*read)(void *ctx, unsigned char *dst, p_u32 addr, p_u32 n);          /* 0 ok */
    int (*write)(void *ctx, const unsigned char *src, p_u32 addr, p_u32 n);
    int (*erase)(void *ctx, p_u32 addr, p_u32 n);
} ce_wupd_flash;

typedef struct ce_wupd {
    ce_wupd_flash fl;
    unsigned char hdr[11];
    size_t hn;                       /* header bytes taken */
    unsigned char payload[CE_WUPD_MAX_PAYLOAD];
    size_t pn, plen;                 /* payload bytes taken, announced */
    int skip;                        /* payload too long: dropping it */
    unsigned char out[CE_WUPD_MAX_PAYLOAD + 2u];
    size_t on;                       /* reply bytes waiting */
    p_u32 n_cmd;
} ce_wupd;

void ce_wupd_init(ce_wupd *u, const ce_wupd_flash *fl);
/* feed received bytes; a complete command leaves its reply in u->out / u->on (feeding
   stops when a reply is pending: returns how many bytes were taken) */
size_t ce_wupd_rx(ce_wupd *u, const unsigned char *p, size_t n);

P_END_DECLS

#endif /* CE_WINC_UPD_H */
