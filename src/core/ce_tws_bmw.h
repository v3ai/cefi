/* ce_tws_bmw.h - BMW trigger shapes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_bmw.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3. */
#ifndef CE_TWS_BMW_H
#define CE_TWS_BMW_H

#include "ce_tw.h"

P_BEGIN_DECLS

void ce_tws_initializeVvtVanosReluctor(ce_tw *s);      /* TT_BMW_VANOS_RELUCTOR */

P_END_DECLS

#endif /* CE_TWS_BMW_H */
