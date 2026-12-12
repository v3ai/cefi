/* ce_winc.h - ATWINC1500 WiFi module driver (universal C): the SPI client protocol, the host
 * interface (HIF) transport and a small socket service that serves the TunerStudio protocol
 * from a TCP server socket on the module. Polled, no heap, no blocking beyond short bounded
 * register polls.
 *
 * What rusEFI does (console/wifi_console.cpp, hw_layer/atwinc1500/wifi_bsp.cpp): reset the
 * chip, init Microchip's driver, run the ECU as an open access point (SSID, channel 1,
 * DHCP server 192.168.1.1), bind and listen on TCP port 17999, accept one client and pass
 * the bytes to the TunerStudio protocol, one send at a time.
 *
 * Clean room: rusEFI uses Microchip's ASF driver (ext/atwinc1500), whose licence is not
 * compatible with GPL v3, so none of it was read for this file. It is written from
 * Microchip's public ATWINC15x0 Wi-Fi Network Controller Software Design Guide (online
 * edition, onlinedocs.microchip.com, chapters 13 "Host Interface (HIF) Protocol" with
 * "Frame Transmit", and 14 "WINC SPI Protocol" with "Command Format", "Response Format",
 * "Data Packet Format", "Error Recovery", "Clockless Registers Access", "SPI Level Protocol
 * Example" 14.3.1 TX and 14.3.2 RX). What those pages do not give is listed in docs/WIFI.md;
 * the pieces that depend on it (the HIF group and opcode numbers, the layout of the access
 * point, bind, listen, accept, recv and send messages, the firmware version check) are NOT
 * guessed: they sit behind ce_winc_profile, which a board fills from the documentation
 * that has them. Everything below the profile is implemented and tested against a
 * simulated module (tests/test_winc.c).
 */
#ifndef CE_WINC_H
#define CE_WINC_H

#include "ce_ts.h"

P_BEGIN_DECLS

#define CE_WINC_OK          0
#define CE_WINC_ERR_BUS    (-1)   /* no SPI function set */
#define CE_WINC_ERR_RSP    (-2)   /* no response to a command */
#define CE_WINC_ERR_STATE  (-3)   /* the response carries an error state */
#define CE_WINC_ERR_TIMEOUT (-4)  /* a register poll ran out */
#define CE_WINC_ERR_PROFILE (-5)  /* no profile, or it refused */
#define CE_WINC_ERR_SIZE   (-6)   /* message too big */
#define CE_WINC_ERR_CRC    (-7)   /* data CRC16 mismatch */
/* ce_winc_hif_recv only: a message was acknowledged but not delivered (too big for ce_winc_msg,
   or a bogus size); not an error of the link */
#define CE_WINC_RECV_SKIPPED 2

/* SPI client commands (Command Format: CMD Type, with the start nibble 1100 in front) */
#define CE_WINC_CMD_DMA_WRITE       0xC1u
#define CE_WINC_CMD_DMA_READ        0xC2u
#define CE_WINC_CMD_REG_WRITE       0xC3u  /* internal (clockless) register write */
#define CE_WINC_CMD_REG_READ        0xC4u
#define CE_WINC_CMD_TERMINATE       0xC5u
#define CE_WINC_CMD_REPEAT          0xC6u
#define CE_WINC_CMD_DMA_EXT_WRITE   0xC7u
#define CE_WINC_CMD_DMA_EXT_READ    0xC8u
#define CE_WINC_CMD_WORD_WRITE      0xC9u  /* DMA single-word write */
#define CE_WINC_CMD_WORD_READ       0xCAu
#define CE_WINC_CMD_SOFT_RESET      0xCFu

/* registers named in the Frame Transmit and RX pages */
#define CE_WINC_REG_WAKE            0x001074UL
#define CE_WINC_REG_NMI_STATE       0x00108CUL  /* TX: the HIF header goes here */
#define CE_WINC_REG_RCV_CTRL_0      0x001070UL  /* RX: bit 0 new, bit 1 done, bits 2..13 size */
#define CE_WINC_REG_RCV_CTRL_1      0x001084UL  /* RX: address of the message */
#define CE_WINC_REG_RCV_CTRL_2      0x001078UL  /* TX: bit 1 = request, cleared by the chip */
#define CE_WINC_REG_RCV_CTRL_3      0x00106CUL  /* TX: (dma address << 2) | 2 = done */
#define CE_WINC_REG_TX_ADDR         0x150400UL  /* TX: the DMA address the chip allocated */
#define CE_WINC_WAKE_VALUE          0x5678UL
#define CE_WINC_SLEEP_VALUE         0x4321UL

#define CE_WINC_HIF_HDR            8u    /* the header in module memory (see docs/WIFI.md) */
#define CE_WINC_CTRL_MAX           128u
#define CE_WINC_MSG_MAX            640u  /* received message payload */
#define CE_WINC_RXQ                512u  /* rusEFI: recvBuffer[512] */

typedef struct ce_winc_spi {
    void *ctx;
    void (*select)(void *ctx, int on);        /* chip select, held for one transaction */
    /* full duplex: send n bytes (tx NULL: send 0x00), keep the n received (rx NULL: drop) */
    void (*xfer)(void *ctx, const unsigned char *tx, unsigned char *rx, size_t n);
} ce_winc_spi;

typedef struct ce_winc_hw {
    void *ctx;
    void (*reset)(void *ctx, int level);      /* the reset pin (0 = chip in reset) */
    int  (*irq)(void *ctx);                   /* the interrupt line is active (low) */
} ce_winc_hw;

/* rusEFI's settings (wifi_console.cpp) and the driver's knobs */
typedef struct ce_winc_cfg {
    char ssid[33];             /* "FOME EFI" in rusEFI's tree: the access point name */
    unsigned char channel;     /* apConfig.u8ListenChannel, 1 */
    unsigned char sec_open;    /* 1: open network (rusEFI: M2M_WIFI_SEC_OPEN) */
    unsigned char ssid_hide;   /* 0 */
    unsigned char ap_ip[4];    /* DHCP server address, 192.168.1.1 */
    unsigned port;             /* TCP port, 17999 */
    unsigned send_max;         /* largest single send (rusEFI: SOCKET_BUFFER_MAX_LENGTH) */
    unsigned reset_ms;         /* reset low time and settle time, rusEFI: 10 */
    unsigned boot_ms;          /* wait for the firmware after reset */
    unsigned retry_ms;         /* after a failure start over (rusEFI gives up) */
    unsigned event_ms;         /* longest wait for a bind/listen event or a send-done event */
    unsigned data_packet;      /* SPI DATA_PACKET_SIZE, a power of two 256..8192, 1024 */
    unsigned poll_max;         /* tries of a register poll */
    unsigned char crc;         /* CRC7/CRC16 on commands and data; the service probes at boot and
                                  overwrites this with what the module answers to */
    unsigned char rd_lsb_first; /* byte order of 32-bit read data on the wire (docs unclear) */
} ce_winc_cfg;

/* a HIF message, either way */
typedef struct ce_winc_req {
    unsigned char group, op;
    unsigned char ctrl[CE_WINC_CTRL_MAX];
    size_t ctrl_n;
    const unsigned char *data;
    size_t data_n;
    /* where the data buffer starts, counted from the end of the 8 byte header; it must be
       >= ctrl_n. 0 (not set) means directly behind the control buffer (= ctrl_n). The bytes
       between are left as the module had them. The header length word is 8 + data_off + data_n. */
    size_t data_off;
} ce_winc_req;

typedef struct ce_winc_msg {
    unsigned char group, op;
    unsigned len;                    /* total length field of the header */
    unsigned char payload[CE_WINC_MSG_MAX];
    size_t payload_n;
} ce_winc_msg;

/* what the socket service asks the profile to build */
#define CE_WINC_RQ_AP      1   /* start the access point (cfg) */
#define CE_WINC_RQ_BIND    2   /* bind the listener to cfg.port */
#define CE_WINC_RQ_LISTEN  3
#define CE_WINC_RQ_ACCEPT  4   /* a no-op in Microchip's socket API: build() should return 2 */
#define CE_WINC_RQ_RECV    5   /* arg = bytes wanted */
#define CE_WINC_RQ_SEND    6   /* data and data_n set by the service */
#define CE_WINC_RQ_CLOSE   7

/* what a received message means */
#define CE_WINC_EV_NONE     0
#define CE_WINC_EV_BIND     1  /* status: 0 ok */
#define CE_WINC_EV_LISTEN   2
#define CE_WINC_EV_ACCEPT   3  /* sock = the connection (< 0: none) */
#define CE_WINC_EV_RECV     4  /* data, n bytes (n <= 0: closed), remaining */
#define CE_WINC_EV_SEND     5
#define CE_WINC_EV_AP       6  /* informational */

typedef struct ce_winc_ev {
    int kind;
    int status;
    int sock;
    const unsigned char *data;
    int n;
    unsigned remaining;
} ce_winc_ev;

struct ce_winc;

/* The part that needs Microchip's message numbers and layouts, which the public pages do not
   give. A board supplies it. sock is the listener for BIND/LISTEN/ACCEPT and the connection
   for RECV/SEND/CLOSE. build() returns 1 when a request was built, 2 when no message is needed
   for this request (it is treated as done; ACCEPT is such a request: the module sends the
   accept events on its own), 0 when it cannot build it (the link fails). */
typedef struct ce_winc_profile {
    void *ctx;
    int (*build)(void *ctx, int kind, const ce_winc_cfg *cfg, int sock, unsigned arg,
                 ce_winc_req *r);
    /* decode a received message; EV_NONE if it is not one the service uses. RECV, SEND and
       ACCEPT events must carry the socket in ev->sock (a send-done of another socket than the
       current client's is ignored) */
    void (*parse)(void *ctx, const ce_winc_msg *m, ce_winc_ev *ev);
    /* optional, after the firmware had its boot time: 0 = firmware version is acceptable */
    int (*check)(void *ctx, struct ce_winc *w);
} ce_winc_profile;

#define CE_WINC_ST_OFF       0
#define CE_WINC_ST_RST_LOW   1
#define CE_WINC_ST_RST_HIGH  2
#define CE_WINC_ST_BOOT      3
#define CE_WINC_ST_AP        4
#define CE_WINC_ST_BIND      5
#define CE_WINC_ST_LISTEN    6
#define CE_WINC_ST_ACCEPT    7
#define CE_WINC_ST_UP        8   /* a client is connected */
#define CE_WINC_ST_FAIL      9

typedef struct ce_winc {
    ce_winc_cfg cfg;
    ce_winc_spi spi;
    ce_winc_hw hw;
    ce_winc_profile prof;
    int state;
    p_u32 t0, now;
    int lsock, csock;
    int sending;                    /* a send is outstanding */
    p_u32 t_ev;                     /* when the event we wait for (bind, listen, send) was asked */
    size_t ts_off;                  /* bytes of ts->tx already sent */
    unsigned conn_gen, ts_gen;      /* connection counter; the one the TS service last saw */
    int crc_probe;                  /* 0 not probed, 1 answers without CRC, 2 with CRC, -1 neither */
    unsigned char rxq[CE_WINC_RXQ];
    size_t rx_n;
    ce_winc_req req;
    ce_winc_msg msg;
    int last_err;
    p_u32 n_tx, n_rx, n_err, n_start, n_drop;
} ce_winc;

void ce_winc_cfg_defaults(ce_winc_cfg *c);

/* --- layer 1: the SPI client protocol --- */
int ce_winc_reg_read(ce_winc *w, unsigned reg, p_u32 *v);       /* clockless, usable in reset */
int ce_winc_reg_write(ce_winc *w, unsigned reg, p_u32 v);
int ce_winc_read32(ce_winc *w, p_u32 addr, p_u32 *v);           /* single word */
int ce_winc_write32(ce_winc *w, p_u32 addr, p_u32 v);
int ce_winc_dma_read(ce_winc *w, p_u32 addr, unsigned char *buf, size_t n);
int ce_winc_dma_write(ce_winc *w, p_u32 addr, const unsigned char *buf, size_t n);
int ce_winc_soft_reset(ce_winc *w);
unsigned ce_winc_crc7(const unsigned char *p, size_t n);        /* the byte sent: crc << 1 | 1 */
unsigned ce_winc_crc16(const unsigned char *p, size_t n);

/* --- layer 2: HIF --- */
int ce_winc_wake(ce_winc *w);
int ce_winc_sleep(ce_winc *w);
int ce_winc_hif_send(ce_winc *w, const ce_winc_req *r);          /* wakes and sleeps the chip */
/* if the chip signals a message, take it: 1 got one, 0 none, CE_WINC_RECV_SKIPPED when it was
   acknowledged but is too big for ce_winc_msg (not delivered), < 0 error */
int ce_winc_hif_recv(ce_winc *w, ce_winc_msg *m);

/* --- layer 3: the socket service for the TunerStudio link --- */
void ce_winc_init(ce_winc *w, const ce_winc_cfg *c, const ce_winc_spi *spi, const ce_winc_hw *hw,
                  const ce_winc_profile *p);
void ce_winc_start(ce_winc *w, p_u32 ms);          /* (re)start: reset the chip, bring the link up */
void ce_winc_poll(ce_winc *w, p_u32 ms);           /* every millisecond or so */
int  ce_winc_connected(const ce_winc *w);
size_t ce_winc_rx_peek(const ce_winc *w, const unsigned char **p);
void   ce_winc_rx_drop(ce_winc *w, size_t k);
/* send bytes: they go out in pieces of cfg.send_max, one outstanding send at a time (rusEFI
   waits for the send-done event); returns 0 when busy or not connected, else n (n <= send_max) */
size_t ce_winc_write(ce_winc *w, const unsigned char *p, size_t n);
int  ce_winc_tx_ready(const ce_winc *w);
/* TunerStudio on the connection, as ce_net_ts_service */
void ce_winc_ts_service(ce_winc *w, ce_ts *ts, p_u32 ms);

P_END_DECLS

#endif /* CE_WINC_H */
