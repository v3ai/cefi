/* ce_tslink.h - the TunerStudio protocol on a connection that comes and goes (universal C): what
 * the TCP console of the Ethernet stack (ce_net) and the WiFi module's TCP server (ce_winc) have
 * in common. rusEFI's ethernet_console.cpp and wifi_console.cpp each derive a TsChannelBase for it.
 * The connection gives its received bytes, and takes the response in pieces as it has room. A
 * new client starts with a clean protocol: neither a half-received frame nor the rest of a
 * response of the client before it survives (ce_ts_drop). A long response goes out in pieces
 * (ce_ts.h): every byte the connection takes restarts its CE_TS_STALL_MS wait, and a client that
 * takes nothing for that long loses the rest of the response. */
#ifndef CE_TSLINK_H
#define CE_TSLINK_H

#include "ce_ts.h"

P_BEGIN_DECLS

typedef struct ce_tslink_io {
    size_t (*peek)(void *conn, const unsigned char **p);             /* received bytes, in place */
    void   (*drop)(void *conn, size_t n);                            /* that many were taken */
    size_t (*write)(void *conn, const unsigned char *p, size_t n);   /* how many it took, 0 if busy */
} ce_tslink_io;

typedef struct ce_tslink {
    size_t off;                 /* bytes of ts->tx the connection has taken */
    unsigned long gen;          /* the connection the protocol state belongs to */
} ce_tslink;

/* One step: up, whether a client is connected; gen, a number that changes with every new one. */
void ce_tslink_service(ce_tslink *l, ce_ts *ts, const ce_tslink_io *io, void *conn, int up,
                       unsigned long gen, p_u32 ms);

P_END_DECLS

#endif /* CE_TSLINK_H */
