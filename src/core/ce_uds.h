/* ce_uds.h - the UDS identity read of rusEFI (universal C): ReadDataByIdentifier 0x22 for
 * the private DID F1A4 on 0x7E0, answered on 0x7E8 with "rEFI".
 * Translated from rusEFI firmware/controllers/can/uds.{cpp,h} at 4185dc5,
 * (C) rusEFI contributors, GPL v3. */
#ifndef CE_UDS_H
#define CE_UDS_H

#include "ce_cbus.h"

P_BEGIN_DECLS

#define CE_UDS_REQUEST   0x7E0u
#define CE_UDS_RESPONSE  0x7E8u

/* udsOnCanPacketRx: 1 and *reply filled if the frame is a request for the identity (a
   positive answer, or negative response 0x13 when the length byte is not 3); 0 for any other
   traffic, which is left to others (not rejected). */
int ce_uds_rx(const ce_can_frame *f, ce_can_frame *reply);
/* register on the bus layer: answers go to the bus the request came from */
int ce_uds_attach(ce_cb *cb);

P_END_DECLS

#endif /* CE_UDS_H */
