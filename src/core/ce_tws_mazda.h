/* ce_tws_mazda.h - Mazda trigger shapes (universal C).
 * Translated from rusEFI firmware/controllers/trigger/decoders/trigger_mazda.h at 4185dc5,
 * (C) rusEFI contributors, GPL v3. Names are rusEFI's, prefixed ce_tws_. */
#ifndef CE_TWS_MAZDA_H
#define CE_TWS_MAZDA_H

#include "ce_tw.h"

P_BEGIN_DECLS

void ce_tws_initializeMazdaMiataNaShape(ce_tw *s);        /* TT_MAZDA_MIATA_NA */
void ce_tws_initializeMazdaMiataNb2Crank(ce_tw *s);       /* TT_MIATA_VVT */
void ce_tws_initializeMazdaMiataVVtTestShape(ce_tw *s);   /* TT_MAZDA_MIATA_VVT_TEST */
void ce_tws_configureMazdaProtegeSOHC(ce_tw *s);          /* TT_MAZDA_SOHC_4 */
void ce_tws_configureMazdaProtegeLx(ce_tw *s);            /* TT_MAZDA_DOHC_1_4 */
/* TT_VVT_MIATA_NB (rusEFI's header comment says TT_VVT_MIATA_NB2)
 * if you unplug crank sensor you can start & run your engine on just this cam decoder
 * trigger offset "-90" seems to be doing the job
 * same decoder is used for VVT processing */
void ce_tws_initializeMazdaMiataVVtCamShape(ce_tw *s);
void ce_tws_initializeMazdaSkyactivCam(ce_tw *s);         /* TT_VVT_MAZDA_SKYACTIV */
void ce_tws_initializeMazdaLCam(ce_tw *s);                /* TT_VVT_MAZDA_L */

P_END_DECLS

#endif /* CE_TWS_MAZDA_H */
