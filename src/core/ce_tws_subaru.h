/* ce_tws_subaru.h - Subaru trigger shapes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_subaru.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3. */
#ifndef CE_TWS_SUBARU_H
#define CE_TWS_SUBARU_H

#include "ce_tw.h"

P_BEGIN_DECLS

/* This trigger is also used by Nissan and Mazda */
void ce_tws_initialize36_2_2_2(ce_tw *s);              /* TT_36_2_2_2 */
void ce_tws_initializeSubaru7_6(ce_tw *s);             /* TT_SUBARU_7_6 */
void ce_tws_initializeSubaruOnly7(ce_tw *s);           /* TT_VVT_SUBARU_7_WITHOUT_6 */
/* TT_SUBARU_7_6_CRANK, TT_VIPER_V10_CRANK */
void ce_tws_initializeSubaru7_6_crankOnly(ce_tw *s);
/* TT_SUBARU_SVX, TT_SUBARU_SVX_CRANK_1, TT_SUBARU_SVX_CAM_VVT */
void ce_tws_initializeSubaru_SVX(ce_tw *s);
void ce_tws_initializeSubaruEZ30(ce_tw *s);            /* TT_SUBARU_EZ30 */

/* the 36-2-2-2 family: used by TT_36_2_2_2 (12, 15) and TT_SUBARU_EZ30 (18, 9) */
void ce_tws_initialize_one_of_36_2_2_2(ce_tw *s, int firstCount, int secondCount);
/* 7 cam teeth without the crank wheel, for TT_VVT_SUBARU_7_WITHOUT_6 (through
 * ce_tws_initializeSubaruOnly7). Not in rusEFI's header, but not static there either. */
void ce_tws_initializeSubaru7_6_camOnly(ce_tw *s);

P_END_DECLS

#endif /* CE_TWS_SUBARU_H */
