/* ce_tws_ford.h - Ford trigger shapes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_ford.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3. */
#ifndef CE_TWS_FORD_H
#define CE_TWS_FORD_H

#include "ce_tw.h"

P_BEGIN_DECLS

void ce_tws_configureFordCoyote(ce_tw *s);             /* TT_VVT_FORD_COYOTE, TT_DEV */
void ce_tws_configureFordPip6(ce_tw *s);               /* TT_FORD_TFI_PIP_6 */
void ce_tws_configureFordPip8(ce_tw *s);               /* TT_FORD_TFI_PIP_8 */
void ce_tws_configureFordST170(ce_tw *s);              /* TT_FORD_ST170 */

P_END_DECLS

#endif /* CE_TWS_FORD_H */
