/* ce_tws_misc.h - miscellaneous trigger shapes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_misc.h at 4185dc5,
 * (C) rusEFI contributors, GPL v3. Names are rusEFI's, prefixed ce_tws_. */
#ifndef CE_TWS_MISC_H
#define CE_TWS_MISC_H

#include "ce_tw.h"

P_BEGIN_DECLS

void ce_tws_configureFiatIAQ_P8(ce_tw *s);       /* TT_FIAT_IAW_P8 */
void ce_tws_configureDaihatsu3cyl(ce_tw *s);     /* TT_DAIHATSU_3_CYL */
void ce_tws_configureDaihatsu4cyl(ce_tw *s);     /* TT_DAIHATSU_4_CYL */
/* TT_TRI_TACH; rusEFI's switch no longer calls it ("too dead"): TT_TRI_TACH falls
 * through to initGmLS24_5deg */
void ce_tws_configureTriTach(ce_tw *s);
void ce_tws_configureBarra3plus1cam(ce_tw *s);   /* TT_VVT_BARRA_3_PLUS_1 */
void ce_tws_configureBenelli(ce_tw *s);          /* TT_BENELLI_TRE */

/* TT_60DEG_TOOTH: configure trigger as Sovek or Saruman ignition */
void ce_tws_configure60degSingleTooth(ce_tw *s);
void ce_tws_configureArcticCat(ce_tw *s);        /* TT_ARCTIC_CAT */

P_END_DECLS

#endif /* CE_TWS_MISC_H */
