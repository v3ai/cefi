/* ce_torque.c - indicated torque table and its estimate from the VE model (universal C).
 * Translated from rusEFI firmware/controllers/math/torque_estimator.cpp and
 * firmware/libfirmware/util/include/rusefi/interpolation.h (getBin, interpolate3d) at
 * 4185dc5, (C) rusEFI contributors, GPL v3.
 * Changes: the tables are the tune's (ce_tab.h follows getBin and interpolate3d); a cell is
 * written through ce_tune_set; the efiPrintf of the first estimate is the return value. */
#include "ce_torque.h"
#include "ce_tab.h"
#include "ce_cfg_gen.h"

float ce_torque_indicated(const ce_cfg *c, float map_kpa, float rpm)
{
    return ce_tab2_u08_u16_u16(c->torqueTable, 10.0f, c->torqueRpmBins, 1.0f, CE_TORQUE_RPM_SIZE,
                               c->torqueLoadBins, 1.0f, CE_TORQUE_SIZE, rpm, map_kpa);
}

static float or_default(float v, float d)
{
    return v > 0.0f ? v : d;
}

float ce_torque_estimate(ce_tune *t, p_u32 ms)
{
    const ce_cfg *c = t->c;
    const int field = ce_tune_find("torqueTable");
    const float ref_torque = or_default(c->referenceTorqueForGenerator, 250.0f);
    const float ref_map = or_default(c->referenceMapForGenerator, 100.0f);
    const float ref_ve = or_default(c->referenceVeForGenerator, 75.0f);
    const float most = 10.0f * (float)CE_HI_torqueTable;
    int rpm_index, load_index;
    float first = 0.0f;

    for (rpm_index = 0; rpm_index < CE_TORQUE_RPM_SIZE; rpm_index++) {
        for (load_index = 0; load_index < CE_TORQUE_SIZE; load_index++) {
            float rpm_value = (float)c->torqueRpmBins[rpm_index];
            /* speed density: the load is MAP */
            float map_value = (float)c->torqueLoadBins[load_index];
            float ve = ce_tab2_s16_s16_s16(c->ve, 0.1f, c->ve_rpm, 1.0f, 16, c->ve_map, 10.0f, 16,
                                           rpm_value, map_value);
            float estimated = ref_torque * ve / ref_ve * map_value / ref_map;

            if (load_index == 0 && rpm_index == 0)
                first = estimated;
            if (estimated > most)
                estimated = most;
            (void)ce_tune_set(t, field, load_index * CE_TORQUE_RPM_SIZE + rpm_index, estimated, ms);
        }
    }
    return first;
}
