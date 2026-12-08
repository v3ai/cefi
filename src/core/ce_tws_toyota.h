/* ce_tws_toyota.h - Toyota trigger shapes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_toyota.h at 4185dc5,
 * (C) rusEFI contributors, GPL v3. Names are rusEFI's, prefixed ce_tws_. */
#ifndef CE_TWS_TOYOTA_H
#define CE_TWS_TOYOTA_H

#include "ce_tw.h"

P_BEGIN_DECLS

/* TT_2JZ_3_34_SIMULATION_ONLY (rusEFI's header comment says TT_2JZ_3_34) */
void ce_tws_initialize2jzGE3_34_simulation_shape(ce_tw *s);

void ce_tws_initializeUzCam(ce_tw *s);           /* TT_TOYOTA_3_TOOTH_UZ */

P_END_DECLS

#endif /* CE_TWS_TOYOTA_H */
