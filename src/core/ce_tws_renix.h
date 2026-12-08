/* ce_tws_renix.h - Renix trigger shapes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_renix.h at 4185dc5,
 * (C) rusEFI contributors, GPL v3. Names are rusEFI's, prefixed ce_tws_. */
#ifndef CE_TWS_RENIX_H
#define CE_TWS_RENIX_H

#include "ce_tw.h"

P_BEGIN_DECLS

void ce_tws_initializeRenix44_2_2(ce_tw *s);         /* TT_RENIX_44_2_2 */
void ce_tws_initializeRenix66_2_2(ce_tw *s);         /* TT_RENIX_66_2_2_2 */
/* TT_JEEPRENIX_66_2_2_2 (rusEFI's header comment says TT_JEEPRENIX_62_2_2_2) */
void ce_tws_initializeJeepRenix66_2_2(ce_tw *s);

P_END_DECLS

#endif /* CE_TWS_RENIX_H */
