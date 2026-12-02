/* ce_can.h - CAN bus functions (universal C): the rusEFI wideband controller
 * (lambda in, ECU status out), a rusEFI-compatible data broadcast, and OBD-II
 * mode 01 for scan tools. The platform owns the controller; it hands every received
 * frame to ce_can_rx() and sends what ce_can_rx() / ce_can_tx() return.
 *
 * Wideband (rusEFI wideband firmware, MIT): data on 0x190 + 2 * idx,
 * diagnostics on 0x191 + 2 * idx; the ECU sends extended 0x0EF50000 with the battery
 * voltage and a "heater allowed" bit. Broadcast: rusEFI's "verbose" CAN set, 12
 * frames from can_base. OBD-II: requests on 0x7DF / 0x7E0, answers on 0x7E8.
 */
#ifndef CE_CAN_H
#define CE_CAN_H

#include "ce_engine.h"

P_BEGIN_DECLS

typedef struct ce_can_frame {
    p_u32 id;
    int ext;               /* 29-bit identifier */
    int len;
    unsigned char d[8];
} ce_can_frame;

typedef struct ce_can {
    p_u32 next_status, next_bcast;   /* ms */
    p_u32 rx, tx;                    /* frame counters */
    int started;
} ce_can;

#define CE_CAN_WBO_DATA   0x190u
#define CE_CAN_WBO_DIAG   0x191u
#define CE_CAN_WBO_ECU    0x0EF50000UL
#define CE_CAN_OBD_REQ    0x7DFu
#define CE_CAN_OBD_REQ1   0x7E0u
#define CE_CAN_OBD_RESP   0x7E8u
#define CE_CAN_NBCAST     12

void ce_can_init(ce_can *s);
/* a received frame; returns 1 and fills *reply if it must be answered (OBD-II) */
int  ce_can_rx(ce_can *s, ce_engine *e, const ce_can_frame *f, ce_can_frame *reply);
/* frames due at `ms`, at most `max` (16 covers everything); returns the count */
int  ce_can_tx(ce_can *s, ce_engine *e, p_u32 ms, ce_can_frame *out, int max);
/* the broadcast frame k (0 .. CE_CAN_NBCAST - 1) */
void ce_can_bcast(const ce_engine *e, int k, ce_can_frame *f);

P_END_DECLS

#endif /* CE_CAN_H */
