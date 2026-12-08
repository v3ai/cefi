/* ce_tws_honda.h - Honda trigger shapes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_honda.h at 4185dc5,
 * (C) rusEFI contributors, GPL v3. Names are rusEFI's, prefixed ce_tws_. */
#ifndef CE_TWS_HONDA_H
#define CE_TWS_HONDA_H

#include "ce_tw.h"

P_BEGIN_DECLS

void ce_tws_configureHondaCbr600(ce_tw *s);          /* TT_HONDA_CBR_600 */

void ce_tws_configureHondaK_12_1(ce_tw *s);          /* TT_HONDA_K_CRANK_12_1 */
void ce_tws_configureHondaK_4_1(ce_tw *s);           /* TT_HONDA_K_CAM_4_1 */

void ce_tws_configureHondaJ30A2_24_1_1(ce_tw *s);    /* TT_HONDA_J30A2_24_1_1 */

P_END_DECLS

#endif /* CE_TWS_HONDA_H */
