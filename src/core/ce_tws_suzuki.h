/* ce_tws_suzuki.h - Suzuki trigger shapes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_suzuki.h at 4185dc5,
 * (C) rusEFI contributors, GPL v3. Names are rusEFI's, prefixed ce_tws_. */
#ifndef CE_TWS_SUZUKI_H
#define CE_TWS_SUZUKI_H

#include "ce_tw.h"

P_BEGIN_DECLS

void ce_tws_initializeSuzukiG13B(ce_tw *s);      /* TT_SUZUKI_G13B */
void ce_tws_initializeSuzukiG16B(ce_tw *s);      /* TT_SUZUKI_G16B */
void ce_tws_initializeSuzukiK6A(ce_tw *s);       /* TT_SUZUKI_K6A */
void ce_tws_configureSuzuki36_2_2(ce_tw *s);     /* TT_SUZUKI_36_2_2 */

P_END_DECLS

#endif /* CE_TWS_SUZUKI_H */
