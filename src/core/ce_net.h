/* ce_net.h - a small TCP/IP stack for the TunerStudio link over Ethernet (universal C): ARP,
 * IPv4, ICMP echo and one TCP server connection on port 29001, polled, no heap, no
 * blocking. It is what rusEFI gets from lwIP (console/lwipopts.h, controllers/modules/
 * ethernet_console) for the one thing the ECU uses it for: a TCP listener that serves the
 * TunerStudio binary protocol (rusEFI: ETHERNET_PORT 29001, static address 192.168.10.239).
 *
 * Why not lwIP: it needs <stdint.h> and C99, does not build clean under cefi's universal-C
 * warning set, and its socket API needs an RTOS (rusEFI runs two threads for it); its raw
 * API would work polled, but at 40-60 KB of code for a link that needs ARP, ICMP echo and
 * one passive TCP connection. This stack does that and no more: no DHCP (a fixed address,
 * as rusEFI), no UDP, no IP fragments, no options except the MSS, one connection at a time
 * (rusEFI's Ethernet_Connection_Count is 1), in-order receive only (out-of-order segments
 * are dropped and the peer resends), go-back-N retransmission, keep-alive as rusEFI sets it
 * (5 s idle, 1 s interval, 3 probes).
 *
 * The frames come and go through two callbacks (the MAC driver), the stack is stepped with
 * ce_net_poll(). Initial sequence numbers are not secret (this is a bench link).
 */
#ifndef CE_NET_H
#define CE_NET_H

#include "ce_tslink.h"

P_BEGIN_DECLS

#define CE_NET_MSS     1024u
#define CE_NET_RXBUF   1024u
#define CE_NET_TXBUF   2048u
#define CE_NET_FRAME   (14u + 20u + 24u + CE_NET_MSS + 8u)

/* the settings rusEFI has in lwipopts.h / the board: */
typedef struct ce_net_cfg {
    unsigned char mac[6];    /* LWIP_ETHADDR in ChibiOS' lwipthread: C2:AF:51:03:CF:46 */
    p_u32 ip;                /* LWIP_IPADDR: 192.168.10.239 (as a number, a.b.c.d = a<<24...) */
    unsigned port;           /* ETHERNET_PORT: 29001 */
} ce_net_cfg;

typedef struct ce_net_io {
    void *ctx;
    /* the next received frame (without FCS) into buf, its length; 0 if none */
    size_t (*rx)(void *ctx, unsigned char *buf, size_t max);
    /* send a frame (padded to 60 bytes by the stack); 1 queued, 0 not now */
    int (*tx)(void *ctx, const unsigned char *frame, size_t n);
} ce_net_io;

#define CE_NET_LISTEN   0
#define CE_NET_SYN_RCVD 1
#define CE_NET_ESTAB    2

typedef struct ce_net {
    ce_net_cfg cfg;
    ce_net_io io;
    int state;
    unsigned char peer_mac[6];
    p_u32 peer_ip;
    unsigned peer_port;
    unsigned peer_mss;
    p_u32 peer_wnd;
    p_u32 wl1, wl2;                /* SND.WL1 / SND.WL2: the segment that set peer_wnd (RFC 793) */
    p_u32 persist_t0, persist_ms;  /* zero-window probe timer */
    p_u32 iss, snd_una, snd_nxt, snd_max, rcv_nxt;
    int fin_rcvd, fin_sent, fin_acked, fin_pending, ack_needed;
    p_u32 fin_seq;               /* sequence number of our FIN, once it has been sent */
    int fin_seq_set;
    unsigned char rxbuf[CE_NET_RXBUF];
    size_t rx_n;
    unsigned char txbuf[CE_NET_TXBUF];
    size_t tx_n;                 /* bytes queued, the first one has sequence number snd_una */
    p_u32 rto, rto_t0, now;
    unsigned retries;
    p_u32 last_rx, probe_t0;
    unsigned probes;
    unsigned char in[CE_NET_FRAME];
    unsigned char out[CE_NET_FRAME];
    ce_tslink link;              /* the TunerStudio service's place in this connection */
    /* counters */
    p_u32 n_rx, n_tx, n_bad, n_arp, n_ping, n_conn, n_retx, n_reset;
} ce_net;

void ce_net_cfg_defaults(ce_net_cfg *c);
void ce_net_init(ce_net *n, const ce_net_io *io, const ce_net_cfg *c);
/* Step the stack: take up to 8 received frames, run the timers, send what is due. */
void ce_net_poll(ce_net *n, p_u32 ms);
int  ce_net_connected(const ce_net *n);        /* a client is connected and open for data */
/* received bytes not yet taken, and taking them */
size_t ce_net_rx_peek(const ce_net *n, const unsigned char **p);
void   ce_net_rx_drop(ce_net *n, size_t k);
/* queue bytes to send; returns how many fitted (0 when disconnected) */
size_t ce_net_write(ce_net *n, const unsigned char *p, size_t len);
size_t ce_net_tx_free(const ce_net *n);
/* close our side once everything queued is sent */
void   ce_net_close(ce_net *n);

/* The TunerStudio binary protocol on the connection: feed received bytes to the protocol
   and send its answer. Call after ce_net_poll(). A new connection drops a half-received
   frame. */
void ce_net_ts_service(ce_net *n, ce_ts *ts, p_u32 ms);

/* little-endian MAC as bytes: helper for the tests and drivers */
p_u32 ce_net_ip(unsigned a, unsigned b, unsigned c, unsigned d);

P_END_DECLS

#endif /* CE_NET_H */
