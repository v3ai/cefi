/* ce_hbid.h - Hellen board-ID decoding (universal C).
 *
 * Hellen boards carry two resistors and a capacitor on two MCU pins. The platform
 * charges the capacitor through one resistor, times how long the other pin takes to
 * read high, discharges for the same time and charges again (see
 * src/plat/stm32f7/hellen_id.c); this file turns the two time pairs into the board ID,
 * as rusEFI's HellenBoardIdSolver / HellenBoardIdFinderBase do. */
#ifndef CE_HBID_H
#define CE_HBID_H

#include "ce_math.h"

P_BEGIN_DECLS

#define CE_HB_NMAJOR 16
#define CE_HB_NMINOR 13
#define CE_HB_CAP    1.0f                   /* uF, HELLEN_BOARD_ID_CAPACITOR */

/* HellenBoardIdSolver::solve: Newton's method on X^Td - X^(Tc1+Td) + X^(Tc2-Tc1) - 1 = 0
   with X = exp(-1/(RC)), for R (y = C) or C (y = R). *ok is 0 when it did not converge in
   20 iterations (rusEFI: criticalError("hellen boardID is broken")), the result is then 0. */
float ce_hb_solve(float tc1, float tc2, float x0, float y, float delta_x, int *ok);

/* findClosestResistor: the nearest series value by ratio; *idx is its index (0..15 in the
   major series, up to 28 in the full one), -1 and 0 for NaN */
float ce_hb_closest(float r, int major_only, int *idx);

/* calcEstimatedResistance: R from the first charge time, 1.6 V threshold on 3.2 V */
float ce_hb_est_resistance(float tc1_us, float c);

/* HellenBoardIdFinderBase::calc: the resistor value (closest series member); *r_measured
   is the solved value, *new_c the capacitance solved with that resistor (clamped to +-10%);
   returns 0 if a solver failed */
float ce_hb_calc(float tc1_us, float tc2_us, float r_est, float c, int major_only,
                 float *r_measured, float *new_c, int *idx);

/* detectHellenBoardId without the pins: tc1[i], tc2[i] are the (averaged) charge times in
   microseconds measured with resistor i driving. Returns the board ID
   (HELLEN_GET_BOARD_ID = idx1 * 100 + idx2) or -1 (rusEFI's "not detected"). r[] and idx[]
   (optional, may be 0) get the two resistor values and series indices. */
int ce_hb_board_id(const float tc1_us[2], const float tc2_us[2], float *r, int *idx);

P_END_DECLS

#endif
