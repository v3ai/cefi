/* ce_tws_gm.h - GM trigger shapes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_gm.h at 4185dc5,
 * (C) rusEFI contributors, GPL v3. Names are rusEFI's, prefixed ce_tws_. */
#ifndef CE_TWS_GM_H
#define CE_TWS_GM_H

#include "ce_tw.h"

P_BEGIN_DECLS

void ce_tws_configureGm60_2_2_2(ce_tw *s);           /* TT_GM_60_2_2_2 */
void ce_tws_configureGmTriggerWaveform(ce_tw *s);    /* TT_GM_7X */
/* TT_GM_24x_5; rusEFI's switch also lets TT_TRI_TACH fall through to it */
void ce_tws_initGmLS24_5deg(ce_tw *s);
void ce_tws_initGmLS24_3deg(ce_tw *s);               /* TT_GM_24x_3 */
void ce_tws_initializeGmLt1Optispark8(ce_tw *s);     /* TT_GM_LT1_OPTISPARK_8 */

P_END_DECLS

#endif /* CE_TWS_GM_H */
