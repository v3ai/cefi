/* ce_tws_rover.h - Rover trigger shapes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_rover.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3. */
#ifndef CE_TWS_ROVER_H
#define CE_TWS_ROVER_H

#include "ce_tw.h"

P_BEGIN_DECLS

void ce_tws_initializeRoverK(ce_tw *s);                /* TT_ROVER_K */

P_END_DECLS

#endif /* CE_TWS_ROVER_H */
