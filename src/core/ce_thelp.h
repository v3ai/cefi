/* ce_thelp.h - rusEFI's default-axis builders (universal C): setLinearCurve, setRpmBin, setRpmTableBin.
 * Translated from rusEFI firmware/util/containers/table_helper.h at 4185dc5, (C) rusEFI contributors, GPL v3. The page-2
 * defaults (ce_p2_<area>_defaults) build small float axes with them and store them in the tune's types. */
#ifndef CE_THELP_H
#define CE_THELP_H

#include "port.h"

P_BEGIN_DECLS

/* setLinearCurve(array, from, to, precision) and setRpmBin / setRpmTableBin (800 .. 7000): a 2-entry rpm axis is
   {idle - 150, top} (rusEFI divides by zero there). */
void  ce_set_linear(float *a, int n, float from, float to, float precision);
void  ce_set_rpm_bin(float *a, int n, float idle_rpm, float top_rpm);
void  ce_set_rpm_table_bin(float *a, int n);

P_END_DECLS

#endif
