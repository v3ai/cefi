/* ce_torque.h - indicated torque table and its estimate from the VE model (universal C).
 *
 * Translated from rusEFI firmware/controllers/math/torque_estimator.{h,cpp} and
 * torque_model.h at 4185dc5. A 6 x 6 table of engine torque (Nm) over MAP (kPa, rows) and
 * rpm (columns) lives on rusEFI's config page 4; getIndicatedTorque() reads it with
 * bilinear interpolation (edges clamp). estimateTorqueTable() fills it from the VE table
 * and a reference point: torque = refTorque * VE / refVE * MAP / refMAP.
 * The torque request sources of torque_model.h (an empty class in rusEFI) are the enum.
 */
#ifndef CE_TORQUE_H
#define CE_TORQUE_H

#include "port.h"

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

/* page 4 of rusEFI: torqueTable (Nm), torqueLoadBins (MAP kPa), torqueRpmBins (rpm); plain floats here */
typedef struct ce_torque {
    float table[CE_TORQUE_SIZE][CE_TORQUE_RPM_SIZE];     /* [load][rpm], Nm */
    float load_bins[CE_TORQUE_SIZE];                     /* kPa */
    float rpm_bins[CE_TORQUE_RPM_SIZE];
} ce_torque;

/* referenceTorqueForGenerator (Nm), referenceMapForGenerator (kPa), referenceVeForGenerator (%) */
typedef struct ce_torque_ref {
    float torque_nm, map_kpa, ve_percent;
} ce_torque_ref;

/* the VE table lookup (rusEFI: interpolate3d(config->veTable, veLoadBins, map, veRpmBins, rpm)) */
typedef float (*ce_torque_ve_fn)(void *ctx, float map_kpa, float rpm);

/* getIndicatedTorque */
float ce_torque_indicated(const ce_torque *t, float map_kpa, float rpm);
/* estimateTorqueTable; returns the estimate at the first table point (the one rusEFI prints) */
float ce_torque_estimate(ce_torque *t, const ce_torque_ref *ref, ce_torque_ve_fn ve, void *ctx);

P_END_DECLS

#endif /* CE_TORQUE_H */
