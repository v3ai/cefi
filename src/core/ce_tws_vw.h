/* ce_tws_vw.h - VW and Skoda trigger shapes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_vw.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3. */
#ifndef CE_TWS_VW_H
#define CE_TWS_VW_H

#include "ce_tw.h"

P_BEGIN_DECLS

void ce_tws_setVwConfiguration(ce_tw *s);              /* TT_60_2_WRONG_POLARITY */
/* I know Skoda was not owned by VAG back than but that's OK */
void ce_tws_setSkodaFavorit(ce_tw *s);                 /* TT_SKODA_FAVORIT */

P_END_DECLS

#endif /* CE_TWS_VW_H */
