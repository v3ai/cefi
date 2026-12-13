/* ce_isotp.h - ISO 15765-2 transport (ISO-TP) over CAN (universal C): single, first,
 * consecutive and flow-control frames, a non-blocking sender with flow control (block
 * size, separation time, wait and abort), a receiver that reassembles a message and sends
 * the flow control, timeouts for both, and the byte stream with its 76 byte TX FIFO that
 * rusEFI's TunerStudio-over-CAN uses.
 *
 * Translated from rusEFI firmware/controllers/can/isotp/isotp.{h,cpp} (IsoTpBase::sendFrame,
 * sendFlowControl, CanStreamerState::receiveFrame / sendDataTimeout / streamAddToTxTimeout /
 * streamFlushTx, IsoTpRx, IsoTpRxTx::writeTimeout) at 4185dc5, (C) rusEFI contributors,
 * GPL v3. The blocking calls with a timeout become state machines driven by ce_isotp_poll()
 * and ce_isotp_rx() from the loop, with the timeout kept as a deadline.
 *
 * Use: one ce_isotp per (bus, rx id, tx id) pair, with the caller's buffers.
 *   send:    ce_isotp_send(), then ce_isotp_poll() each loop; queue what it returns.
 *   receive: ce_isotp_rx() for every frame with the rx id; if it returns 1 send *fc;
 *            when ce_isotp_rx_ready() the message is in it->rxbuf (ce_isotp_rx_done()).
 */
#ifndef CE_ISOTP_H
#define CE_ISOTP_H

#include "ce_can.h"

P_BEGIN_DECLS

/* IsoTpFrameType */
#define CE_ISOTP_SINGLE  0
#define CE_ISOTP_FIRST   1
#define CE_ISOTP_CONSEC  2
#define CE_ISOTP_FLOW    3

/* CAN_FLOW_STATUS_* */
#define CE_ISOTP_FC_OK    0
#define CE_ISOTP_FC_WAIT  1
#define CE_ISOTP_FC_ABORT 2

#define CE_ISOTP_PAUSE_MS 10000u   /* CAN_SERIAL_PAUSE_MS: quiet periodic traffic during a session */
#define CE_ISOTP_FIFO     76       /* CAN_FIFO_BUF_SIZE: 6 + 10 * 7, ten full frames */
#define CE_ISOTP_MAX      4095     /* the 12 bit length of a first frame */

/* tx_err / rx_err */
#define CE_ISOTP_E_NONE    0
#define CE_ISOTP_E_NOFC    1       /* no flow control within fc_ms (rusEFI: return 0) */
#define CE_ISOTP_E_ABORT   2       /* receiver aborted (rusEFI: -4) */
#define CE_ISOTP_E_WAIT    3       /* receiver asked to wait more than 3 times (rusEFI: -5) */
#define CE_ISOTP_E_STATUS  4       /* unknown flow status or short flow frame (rusEFI: -6) */
#define CE_ISOTP_E_SEQ     5       /* rx: consecutive frame out of sequence, message dropped */
#define CE_ISOTP_E_TIMEOUT 6       /* rx: next consecutive frame did not come within cr_ms */
#define CE_ISOTP_E_BUSY    7       /* ce_isotp_send while a message is going out */

typedef struct ce_isotp_hdr {      /* IsoTpFrameHeader */
    int type;
    int nbytes;                    /* single/first */
    int index;                     /* consecutive */
    int fc_flag, block, sep;       /* flow control */
} ce_isotp_hdr;

typedef struct ce_isotp {
    /* setup (IsoTpBase) */
    int bus;
    p_u32 rx_id, tx_id;
    int tx_ext;                    /* IS_EXT_RANGE_ID(txFrameId) */
    int hdr;                       /* isoHeaderByteIndex: vendor bytes before the ISO-TP bytes; 0..5, clamped on use */
    unsigned char pad;             /* paddingByte, 0x0A */
    p_u32 fc_ms;                   /* wait for a flow control frame; rusEFI passes a timeout */
    p_u32 cr_ms;                   /* wait for the next consecutive frame; ISO 15765-2 N_Cr 1000 */
    unsigned char *txbuf; size_t txcap;
    unsigned char *rxbuf; size_t rxcap;

    /* sender */
    int tx_state;                  /* 0 idle, 1 first/single frame due, 2 consecutive frames, 3 waiting for flow control */
    size_t tx_len, tx_off;
    int tx_idx, tx_block, tx_in_block;
    p_u32 tx_sep_ms, tx_next_ms, tx_t0;
    int tx_waits;                  /* flow control frames received for this wait (numFcReceived) */
    int tx_err;

    /* receiver */
    int rx_state;                  /* 0 idle, 1 inside a multi-frame message */
    int rx_waiting;                /* waitingForNumBytes */
    int rx_idx;                    /* waitingForFrameIndex */
    size_t rx_len;                 /* bytes of the message so far */
    size_t rx_pos;                 /* bytes already read by ce_isotp_read */
    int rx_overflow;               /* the message was longer than rxcap */
    int rx_ready;
    int rx_err;
    p_u32 rx_t0;

    /* stream (CanStreamerState::txFifoBuf) */
    unsigned char fifo[CE_ISOTP_FIFO];
    int fifo_n;

    p_u32 pause_until_ms;          /* engine->pauseCANdueToSerialUntil */
    int pause_set;
    p_u32 n_tx, n_rx, n_drop;      /* frames; messages dropped because the last one was unread */
} ce_isotp;

void ce_isotp_init(ce_isotp *it, int bus, p_u32 rx_id, p_u32 tx_id,
                   unsigned char *txbuf, size_t txcap, unsigned char *rxbuf, size_t rxcap);

/* Build a frame of header h (IsoTpBase::sendFrame without the transmit): single/first/
   consecutive carry up to 7/6/7 bytes of data (minus hdr), flow control none. Returns the
   data bytes put in the frame, 0 for a bad frame type. */
int ce_isotp_frame(const ce_isotp *it, const ce_isotp_hdr *h, const unsigned char *data, int num,
                   ce_can_frame *out);
/* the flow control frame sendFlowControl() sends: continue, no block limit, no separation */
void ce_isotp_flow_frame(const ce_isotp *it, ce_can_frame *out);

/* ---- send ---- */
/* start sending len bytes (copied to txbuf); 0 if busy, empty, or longer than txcap or
   CE_ISOTP_MAX, else len. A message that fits one frame goes out on the next poll. */
int ce_isotp_send(ce_isotp *it, const unsigned char *data, size_t len, p_u32 now_ms);
/* frames due now, at most max (>= 1); returns how many were written to out */
int ce_isotp_poll(ce_isotp *it, p_u32 now_ms, ce_can_frame *out, int max);
/* 1 while a message is not completely out */
int ce_isotp_tx_busy(const ce_isotp *it);
/* error of the last message (CE_ISOTP_E_*), cleared by the next ce_isotp_send */
int ce_isotp_tx_error(const ce_isotp *it);

/* ---- receive ---- */
/* A frame with the rx id. Single/first/consecutive frames feed the receiver; flow control
   frames feed the sender. Returns 1 if *fc holds a flow control frame to send. */
int ce_isotp_rx(ce_isotp *it, const ce_can_frame *f, p_u32 now_ms, ce_can_frame *fc);
/* drop a half-received message whose next frame is overdue; call each loop */
void ce_isotp_rx_poll(ce_isotp *it, p_u32 now_ms);
/* 1 when a whole message is in rxbuf, length in *len; not cleared until ce_isotp_rx_done */
int ce_isotp_rx_ready(const ce_isotp *it, size_t *len);
void ce_isotp_rx_done(ce_isotp *it);
/* 1 if the ready message was longer than rxcap and was truncated (rusEFI's readTimeout
   returns 1 for it) */
int ce_isotp_rx_overflow(const ce_isotp *it);
/* read up to n bytes of the ready message (the stream view, streamReceiveTimeout); the
   message is released once all of it was read. Returns the bytes copied. */
size_t ce_isotp_read(ce_isotp *it, unsigned char *buf, size_t n);
void ce_isotp_reset(ce_isotp *it);          /* CanStreamerState::reset: both directions */

/* ---- stream (TunerStudio over CAN) ---- */
/* Add bytes to the TX FIFO; whenever it would fill it is sent as one message
   (streamAddToTxTimeout). Returns the bytes taken: less than n only if a full FIFO could
   not go out because the last message is still being sent (call again with the rest).
   Needs txcap >= CE_ISOTP_FIFO, else it always returns a short count. A message dropped
   by a flow control timeout is reported by ce_isotp_tx_error only (rusEFI returns
   CAN_MSG_TIMEOUT to the caller). */
size_t ce_isotp_stream_add(ce_isotp *it, const unsigned char *data, size_t n, p_u32 now_ms);
/* send what is in the FIFO (streamFlushTx); 1 when done or empty, 0 if the sender is busy */
int ce_isotp_stream_flush(ce_isotp *it, p_u32 now_ms);

/* 1 while periodic traffic should stay quiet (a serial session was active in the last
   CE_ISOTP_PAUSE_MS) */
int ce_isotp_paused(const ce_isotp *it, p_u32 now_ms);

P_END_DECLS

#endif /* CE_ISOTP_H */
