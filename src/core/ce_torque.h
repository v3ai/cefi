/* ce_torque.h - indicated torque table and its estimate from the VE model (universal C).
 *
 * Translated from rusEFI firmware/controllers/math/torque_estimator.{h,cpp} and
 * torque_model.h at 4185dc5. A 6 x 6 table of engine torque (Nm) over MAP (kPa, rows) and
 * rpm (columns) lives on the tune's page 4 (torqueTable, torqueLoadBins, torqueRpmBins), read
 * in place; getIndicatedTorque() interpolates it bilinearly (edges clamp). estimateTorqueTable()
 * fills it from the VE table and a reference point (page 2, the misc area):
 * torque = refTorque * VE / refVE * MAP / refMAP.
 * The torque request sources of torque_model.h (an empty class in rusEFI) are the enum.
 */
#ifndef CE_TORQUE_H
#define CE_TORQUE_H

#include "ce_tune.h"

P_BEGIN_DECLS

#define CE_TORQUE_SIZE      6      /* TORQUE_CURVE_SIZE (load rows) */
#define CE_TORQUE_RPM_SIZE  6      /* TORQUE_CURVE_RPM_SIZE (rpm columns) */

/* rusEFI TorqueRequestSource, highest priority first */
#define CE_TQ_DRIVER             0
#define CE_TQ_IDLE               1
#define CE_TQ_TRACTION_CONTROL   2
#define CE_TQ_LAUNCH_CONTROL     3
#define CE_TQ_TRANSMISSION       4
#define CE_TQ_SPEED_LIMITER      5
#define CE_TQ_ENGINE_PROTECTION  6
#define CE_TQ_FUEL_CUT           7

/* getIndicatedTorque, Nm */
float ce_torque_indicated(const ce_cfg *c, float map_kpa, float rpm);
/* estimateTorqueTable: fill torqueTable through ce_tune_set (an edit like TunerStudio's, so a
   burn keeps it and TunerStudio must read the page again). Returns the estimate at the first
   table point (the one rusEFI prints). A reference of 0 counts as rusEFI's default for it
   (250 Nm, 100 kPa, 75 %), as its validateConfigOnStartUpOrBurn sets. Deviation: an estimate
   above the field's limit is stored as the limit. */
float ce_torque_estimate(ce_tune *t, p_u32 ms);

P_END_DECLS

#endif /* CE_TORQUE_H */
