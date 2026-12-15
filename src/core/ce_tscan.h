/* ce_tscan.h - TunerStudio over CAN (universal C): the byte stream of the TunerStudio
 * protocol (ce_ts.h) carried in ISO-TP (ISO 15765-2) messages on two CAN ids, as rusEFI's
 * serial_can.cpp / ts_can_channel.cpp do it.
 *
 * Translated from rusEFI console/binary/serial_can.{h,cpp}, console/binary/ts_can_channel.cpp
 * and controllers/can/isotp/isotp.{h,cpp} at 4185dc5 (CanStreamerState, the TX side of
 * IsoTpBase), (C) rusEFI contributors, GPL v3. Differences: no threads or blocking
 * waits (a state machine the platform polls once a millisecond, one frame at a time),
 * the TunerStudio response is handed over a piece at a time (ce_tscan_write; ce_tscan_serve
 * does it for a ce_ts) instead of byte by byte through a TX FIFO (the cut into 76-byte ISO-TP messages is the same), the frame-id
 * extension byte (isoHeaderByteIndex, for vendor addressing) and the
 * TS_CAN_DEVICE_SHORT_PACKETS_IN_ONE_FRAME shortcut (a commented-out option in rusEFI)
 * are not supported.
 *
 * Wire format (rusEFI defaults): host to ECU on standard id 0x710, ECU to host on 0x720,
 * every frame 8 bytes, padding 0x0A. Single frame 0x0n + n bytes (n <= 7); first frame
 * 0x1h 0xll + 6 bytes (12-bit length), consecutive frames 0x2i + 7 bytes (i counts 1..15,
 * 0, 1, ...), flow control 0x3s bs st from the receiver of a first frame (s 0 continue,
 * 1 wait, 2 abort; bs frames per block, 0 = all; st the minimum gap). A TunerStudio
 * response is sent as messages of at most 76 bytes (CAN_FIFO_BUF_SIZE). The ECU
 * announces the ids every 250 ms on extended id 0x770017 (ECU_ISO_TP_SETTINGS): the
 * 32-bit ECU-to-host id then the 32-bit host-to-ECU id, little-endian.
 */
#ifndef CE_TSCAN_H
#define CE_TSCAN_H

#include "ce_can.h"
#include "ce_isotp.h"       /* the frame types and flow statuses, the 76-byte message, the 10 s pause */
#include "ce_ts.h"

P_BEGIN_DECLS

#define CE_TSCAN_RX_ID     0x710UL      /* CAN_ECU_SERIAL_RX_ID: host -> ECU */
#define CE_TSCAN_TX_ID     0x720UL      /* CAN_ECU_SERIAL_TX_ID: ECU -> host */
#define CE_TSCAN_ANNOUNCE  0x770017UL   /* ECU_ISO_TP_SETTINGS (extended id) */
#define CE_TSCAN_MSG_MAX   CE_ISOTP_FIFO   /* CAN_FIFO_BUF_SIZE, 76 */
#define CE_TSCAN_RXQ       320          /* reassembled bytes waiting for the TS parser */
#define CE_TSCAN_TXQ       320          /* a response (CE_TS_TXMAX is 300) */

typedef struct ce_tscan_cfg {
    p_u32 rx_id, tx_id;                 /* rusEFI CAN_ECU_SERIAL_RX_ID / _TX_ID */
    unsigned char pad;                  /* paddingByte, 0x0A (no stuff bits on the bus) */
    p_u32 timeout_ms;                   /* BINARY_IO_TIMEOUT: wait for flow control */
    p_u32 pause_ms;                     /* CAN_SERIAL_PAUSE_MS: quiet broadcasts after traffic */
} ce_tscan_cfg;

/* rusEFI's defaults. The tune fields it needs, see the report: none are required (the
   ids are board constants in rusEFI, CAN_ECU_SERIAL_RX_ID / _TX_ID in the board's
   prepend.txt); the bus (EFI_SERIAL_CAN_BUS, a board define) too. */
void ce_tscan_cfg_defaults(ce_tscan_cfg *c);

enum { CE_TSCAN_TX_IDLE, CE_TSCAN_TX_WAIT_FC, CE_TSCAN_TX_CF };

typedef struct ce_tscan {
    ce_tscan_cfg cfg;
    /* receive: bytes of complete messages, and of the one being assembled */
    unsigned char rxq[CE_TSCAN_RXQ];
    size_t rq_n;                        /* bytes in rxq */
    size_t rq_msg;                      /* of which belong to the unfinished message */
    int waiting_bytes, waiting_idx;     /* waitingForNumBytes / waitingForFrameIndex */
    int fc_pending;                     /* a flow control frame is due after a first frame */
    /* transmit */
    unsigned char txq[CE_TSCAN_TXQ];
    size_t tx_n, tx_pos;                /* the response and how much of it is out */
    size_t msg_len, msg_sent;           /* the message in flight */
    int tx_state, tx_idx, fc_waits, block, in_block;
    p_u32 stmin_ms, next_cf, deadline;
    /* announce / quiet */
    p_u32 next_announce, quiet_until;
    int quiet_set;
    p_u32 rx_frames, tx_frames, rx_errors, tx_aborts;
    p_u32 seen_tx, seen_aborts;         /* ce_tscan_serve: tx_frames and tx_aborts as it last saw them */
    int ts_tail;                        /* ce_tscan_serve: the protocol has more of the answer it last wrote */
} ce_tscan;

void ce_tscan_init(ce_tscan *s, const ce_tscan_cfg *c);
/* is this frame addressed to the channel (the host's id, standard or extended as the id
   says) */
int  ce_tscan_is_ours(const ce_tscan *s, const ce_can_frame *f);
/* a received frame of the host's id: data frames feed the stream, flow control frames
   the sender */
void ce_tscan_rx(ce_tscan *s, const ce_can_frame *f, p_u32 ms);
/* take up to n reassembled bytes (the TunerStudio command stream) */
size_t ce_tscan_read(ce_tscan *s, unsigned char *buf, size_t n);
/* offer one TunerStudio response (up to CE_TSCAN_TXQ bytes); 0 if the last one is still
   being sent. It is cut into messages of CE_TSCAN_MSG_MAX bytes. */
int  ce_tscan_write(ce_tscan *s, const unsigned char *data, size_t n);
/* the next frame to send, if one is due: call until it returns 0 (or the CAN queue is
   full) every millisecond. Covers flow control replies, ISO-TP frames and the announcement. */
int  ce_tscan_poll(ce_tscan *s, p_u32 ms, ce_can_frame *out);
/* One main-loop pass of the TunerStudio session over CAN (rusEFI's CAN TS channel thread, as
   steps), before ce_tscan_poll: the bytes of complete messages go to the protocol ts (in place, what
   it does not take yet stays), and its response is offered to the sender. A response the host gave
   up (a flow control abort, or none within timeout_ms) is dropped whole while the protocol still has
   pieces of it, so neither its rest nor a half-received command survives into the next request; if
   its last piece was already out, the protocol is left alone: what it holds then answers a command
   the host sent during the wait, and goes out next (rusEFI answers it after BINARY_IO_TIMEOUT too).
   Every frame sent restarts the protocol's
   stall limit (ce_ts_alive), so a host that asks for up to 127 ms between frames gets all of a
   long response. */
void ce_tscan_serve(ce_tscan *s, ce_ts *ts, p_u32 ms);
/* a response is still being sent */
int  ce_tscan_busy(const ce_tscan *s);
/* 1 while a host is talking (rusEFI pauses its periodic CAN output for 10 s after the
   last frame, engine->pauseCANdueToSerialUntil) */
int  ce_tscan_quiet(const ce_tscan *s, p_u32 ms);

P_END_DECLS

#endif /* CE_TSCAN_H */
