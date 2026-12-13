/* ce_slcan.h - the CAN sniffer: SLCAN (Lawicel ASCII) protocol over a byte stream
 * (universal C). The platform feeds the characters of a serial / USB channel to
 * ce_slcan_putc(), writes out what it returns, hands every received (and, if wanted,
 * transmitted) frame to ce_slcan_frame(), and queues the frame a transmit command asks for
 * (ce_cb_tx with CE_CB_CAT_SNIFFER).
 *
 * Translated from rusEFI firmware/controllers/can/can_sniffer.{cpp,h,txt} and
 * slcan_frame.h at 4185dc5, (C) rusEFI contributors, GPL v3. Deviations: see ce_slcan.c.
 *
 * rusEFI's trace extension: received frames of CAN1 carry no prefix, CAN2 '&', CAN3 '$';
 * a transmit command may start with '*' (CAN1), '&' (CAN2) or '$' (CAN3) to pick the bus,
 * else the canSnifferTxBus setting is used.
 */
#ifndef CE_SLCAN_H
#define CE_SLCAN_H

#include "ce_cbus.h"

P_BEGIN_DECLS

#define CE_SLCAN_LINE   64           /* char line[64] */
#define CE_SLCAN_FRAME_BUF 33        /* slcan::FrameBufferSize: prefix, 'T', 8 id, dlc, 16 data, 4 ts, CR, NUL */
#define CE_SLCAN_RESP   8            /* longest answer ("V1220\r" plus NUL, 7) */

/* The settings are the tune's (ce_p2_can.h), read in place: canSnifferIncludeBus, canSnifferTxBus (0 none, 1 CAN1, 2 CAN2, 3 CAN3) and
   per bus canSniffer1_read, canSniffer1_listenOurs, canSniffer1_handleInjected (and 2, 3): read shows the frames received on the bus,
   listenOurs the frames the ECU sent, handleInjected is stored (rusEFI 4185dc5 has no code using it). The defaults are rusEFI's:
   include_bus on (engine_configuration.cpp), no transmit bus, listenOurs on for every bus (setDefaultCanSettings,
   engine_configuration.cpp:345), read and handleInjected off. */
struct ce_cfg;

typedef struct ce_slcan {
    char line[CE_SLCAN_LINE];
    int len;                      /* characters in line */
    unsigned char terminal_open, transmit_enabled, baudrate_configured, ts;
    unsigned char include_bus;    /* fixed for each open session */
    unsigned char baud;
    unsigned char nbuses;         /* EFI_CAN_BUS_COUNT (not a tune field): buses the ECU has, 1 .. CE_CB_BUSES; the platform
                                     sets it equal to the bus layer's */
} ce_slcan;

void ce_slcan_init(ce_slcan *s, int nbuses);

/* A command that asks for a CAN frame: filled in by ce_slcan_putc, to be queued. */
typedef struct ce_slcan_tx {
    int pending;                  /* 1 if a frame is waiting */
    int bus;                      /* bus index 0 .. nbuses - 1 */
    ce_can_frame f;
} ce_slcan_tx;

/* One character from the host. Returns the number of characters of the answer written to
   resp (CE_SLCAN_RESP bytes, not NUL terminated; 0 if the line is not complete or a
   command has no answer). A complete line is executed at its CR. If it asked to transmit a
   frame, tx->pending is set to 1 (it is cleared at the start of every call). */
int ce_slcan_putc(ce_slcan *s, const struct ce_cfg *c, int ch, char *resp, ce_slcan_tx *tx);
/* The platform calls this after 100 ms without a character: a partial line is dropped
   (rusEFI's readLine timeout). */
void ce_slcan_idle(ce_slcan *s);
/* A whole line at once (executeCommandForUnitTest's way: no CR needed). Same answer. */
int ce_slcan_line(ce_slcan *s, const struct ce_cfg *c, const char *cmd, char *resp, ce_slcan_tx *tx);

/* slcan::formatFrame: one frame in trace format into buf (CE_SLCAN_FRAME_BUF, NUL
   terminated). Returns its length, 0 (and an empty string) if dlc > 8 or, with
   include_bus, bus > 2. rtr frames have no data. */
int ce_slcan_format(char *buf, int bus, int include_bus, p_u32 id, int ext, int rtr, int dlc,
                    const unsigned char *data, int timestamp, unsigned ts);
/* CanSniffer::handle_can_message: the trace line of a frame seen on a bus, 0 (empty) if the
   terminal is closed. `us` is the time in microseconds (the low 16 bits are sent when
   timestamps are on). rtr: the frame is a remote request (cefi's ce_can_frame has no flag,
   the platform says). */
int ce_slcan_frame(const ce_slcan *s, int bus, const ce_can_frame *f, int rtr, p_u32 us, char *buf);
/* Should the platform show a frame received (tx = 0) or sent (tx = 1) on bus n? tx = 1 is only for frames whose transmit
   succeeded (rusEFI: msg == MSG_OK && listenOurs, can_msg_tx.cpp:238). ce_slcan_frame reads the session state that
   ce_slcan_putc writes: call both from the same context (or with interrupts masked around ce_slcan_putc), as in rusEFI. */
int ce_slcan_wants(const ce_slcan *s, const struct ce_cfg *c, int bus, int tx);

P_END_DECLS

#endif /* CE_SLCAN_H */
