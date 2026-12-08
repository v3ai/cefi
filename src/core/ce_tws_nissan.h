/* ce_tws_nissan.h - Nissan trigger shapes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_nissan.h at 4185dc5,
 * (C) rusEFI contributors, GPL v3. Names are rusEFI's, prefixed ce_tws_. */
#ifndef CE_TWS_NISSAN_H
#define CE_TWS_NISSAN_H

#include "ce_tw.h"

P_BEGIN_DECLS

void ce_tws_initializeNissanSR20VE_4(ce_tw *s);      /* TT_NISSAN_SR20VE */

void ce_tws_initializeNissanVQvvt(ce_tw *s);         /* TT_VVT_NISSAN_VQ35 */
void ce_tws_initializeNissanMRvvt(ce_tw *s);         /* TT_NISSAN_MR18_CAM_VVT */
void ce_tws_initializeNissanVQ35crank(ce_tw *s);     /* TT_NISSAN_VQ35 */
void ce_tws_initializeNissanMR18crank(ce_tw *s);     /* TT_NISSAN_MR18_CRANK */
void ce_tws_initializeNissanQR25crank(ce_tw *s);     /* TT_NISSAN_QR25 */
void ce_tws_initializeNissanVK56DEcrank(ce_tw *s);   /* TT_NISSAN_VK56DE */
void ce_tws_initializeNissanVK56DEcam(ce_tw *s);     /* TT_NISSAN_VK56DE_CAM */

void ce_tws_initializeNissanK11(ce_tw *s);           /* TT_NISSAN_K11 */

void ce_tws_initializeNissanVQ30cam(ce_tw *s);       /* TT_NISSAN_VQ30 */

/* not vq35hr but https://en.wikipedia.org/wiki/Nissan_HR_engine */
void ce_tws_initializeNissanHRcrank(ce_tw *s);       /* TT_NISSAN_HR */
void ce_tws_initializeNissanHRvvtIn(ce_tw *s);       /* TT_NISSAN_HR_CAM_IN */

P_END_DECLS

#endif /* CE_TWS_NISSAN_H */
