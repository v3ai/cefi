/* ce_tws_mitsubishi.h - Mitsubishi trigger shapes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_mitsubishi.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Names are rusEFI's, prefixed ce_tws_. */
#ifndef CE_TWS_MITSUBISHI_H
#define CE_TWS_MITSUBISHI_H

#include "ce_tw.h"

P_BEGIN_DECLS

/* also 4G92/93/94 */
void ce_tws_initializeMitsubishi4g63Cam(ce_tw *s);              /* TT_MITSU_4G63_CAM */
void ce_tws_initializeMitsubishi4gSymmetricalCrank(ce_tw *s);   /* TT_MITSU_4G63_CRANK */

void ce_tws_configureFordAspireTriggerWaveform(ce_tw *s);       /* TT_FORD_ASPIRE */

void ce_tws_initialize36_2_1_1(ce_tw *s);                       /* TT_36_2_1_1 */
void ce_tws_initialize36_2_1(ce_tw *s);                         /* TT_36_2_1 */

void ce_tws_initializeVvt6G72(ce_tw *s);                        /* TT_VVT_MITSU_6G72 */
void ce_tws_initializeVvt3A92(ce_tw *s);                        /* TT_VVT_MITSUBISHI_3A92 */
void ce_tws_initializeMitsubishi4G69Cam(ce_tw *s);              /* TT_VVT_MITSUBISHI_4G69 */
void ce_tws_initializeMitsubishi6G75Cam(ce_tw *s);              /* TT_VVT_MITSUBISHI_6G75 */

P_END_DECLS

#endif /* CE_TWS_MITSUBISHI_H */
