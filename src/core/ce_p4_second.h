/* ce_p4_second.h - tune page 4: the second tables, rusEFI's page4_s byte for byte.
 *
 * TunerStudio page 0x0300 (internal index CE_PG_SECOND), 1268 bytes as rusEFI's tunerstudio.h
 * TS_PAGE_SECOND_TABLES and rusefi_mre_f4.ini "page = 4": a second VE table and a second ignition table
 * with their axes, the pin and mode that switch them, a blend curve each, and the torque table. The
 * flash record (CEF4) is 4 bytes longer: tune4_layout and tune4_rev after the TunerStudio page, the
 * analogue of rusEFI's ExtraPageContainer version header; they are not on the TunerStudio page, not in
 * the .ini, and read-only.
 *
 * The fields are members of ce_cfg like every other page's; the lists are the same X-macros
 * (ce_cfg.h). The table and bin names are rusEFI's, so msq2cefi carries a rusEFI tune's second tables
 * over by name. Defaults copy the primary tables, as rusEFI's secondTablesSetDefaults (ce_p4_second.c).
 */
#ifndef CE_P4_SECOND_H
#define CE_P4_SECOND_H

#include "port.h"
#include "ce_p2_blend.h"

P_BEGIN_DECLS

#define CE_P4_SIZE         1268   /* the TunerStudio page: sizeof(page4_s) */
#define CE_P4_RECORD_SIZE  1272   /* the stored record: the page, tune4_layout, tune4_rev */
#define CE_P4_DECLARED     1272   /* the bytes ce_cfg declares for it */
#define CE_P4_LAYOUT       1      /* bump when a page-4 field moves or changes meaning */
#define CE_TUNE4_LAYOUT_OFF 1268
#define CE_TUNE4_REV_OFF    1270

#define CE_PIN_INPUT_MODES "\"DEFAULT\", \"PULLUP\", \"PULLDOWN\", \"INVALID\", \"INVERTED DEFAULT\", \"INVERTED PULLUP\", \"INVERTED PULLDOWN\""

/* page 4's offsets are those of rusEFI's page4_s */
#define CE_P4_SCALARS(X) \
 X(secondVeTableInput, U16, 576, "", "1", "0", "511", 0, "") \
 X(secondVeTableInputMode, U08, 578, "", "", "", "", 0, CE_PIN_INPUT_MODES) \
 X(secondVeBlendParameter, U08, 579, "", "", "", "", 0, CE_GPPWM_OPTS) \
 X(secondIgnitionTableInput, U16, 1180, "", "1", "0", "511", 0, "") \
 X(secondIgnitionTableInputMode, U08, 1182, "", "", "", "", 0, CE_PIN_INPUT_MODES) \
 X(secondIgnitionBlendParameter, U08, 1183, "", "", "", "", 0, CE_GPPWM_OPTS) \
 X(tune4_layout, U16, 1268, "", "1", "0", "65535", 0, "") \
 X(tune4_rev, U16, 1270, "", "1", "0", "65535", 0, "")
#define CE_P4_ARRAYS(X) \
 X(secondVeTable, U16, 0, 16, 16, "%", "0.1", "0", "999", 1) \
 X(secondVeLoadBins, U16, 512, 16, 1, "kPa", "1", "0", "650", 0) \
 X(secondVeRpmBins, U16, 544, 16, 1, "RPM", "1", "0", "18000", 0) \
 X(secondVeBlendBins, S16, 580, 8, 1, "", "0.1", "-3200", "3200", 1) \
 X(secondVeBlendValues, U08, 596, 8, 1, "%", "0.5", "0", "100", 1) \
 X(secondIgnitionTable, S16, 604, 16, 16, "deg", "0.1", "-20", "90", 1) \
 X(secondIgnitionLoadBins, U16, 1116, 16, 1, "kPa", "1", "0", "650", 0) \
 X(secondIgnitionRpmBins, U16, 1148, 16, 1, "RPM", "1", "0", "18000", 0) \
 X(secondIgnitionBlendBins, S16, 1184, 8, 1, "", "0.1", "-3200", "3200", 1) \
 X(secondIgnitionBlendValues, U08, 1200, 8, 1, "%", "0.5", "0", "100", 1) \
 X(torqueTable, U08, 1208, 6, 6, "Nm", "10.0", "0", "255", 0) \
 X(torqueRpmBins, U16, 1244, 6, 1, "RPM", "1", "0", "65000", 0) \
 X(torqueLoadBins, U16, 1256, 6, 1, "Load", "1", "0", "65000", 0)
#define CE_P4_BITS(X)
#define CE_P4_RESTART_BITS(X)   /* X(name): bits that are restart fields (their byte holds only restart bits) */
/* the switch inputs change which pins the engine listens to: applied with the engine stopped */
#define CE_P4_RESTART(X) X(secondVeTableInput) X(secondIgnitionTableInput)
#define CE_P4_SINCE(X) \
 X(secondVeTable, 1) X(secondVeLoadBins, 1) X(secondVeRpmBins, 1) X(secondVeTableInput, 1) \
 X(secondVeTableInputMode, 1) X(secondVeBlendParameter, 1) X(secondVeBlendBins, 1) \
 X(secondVeBlendValues, 1) X(secondIgnitionTable, 1) X(secondIgnitionLoadBins, 1) \
 X(secondIgnitionRpmBins, 1) X(secondIgnitionTableInput, 1) X(secondIgnitionTableInputMode, 1) \
 X(secondIgnitionBlendParameter, 1) X(secondIgnitionBlendBins, 1) X(secondIgnitionBlendValues, 1) \
 X(torqueTable, 1) X(torqueRpmBins, 1) X(torqueLoadBins, 1) X(tune4_layout, 1) X(tune4_rev, 1)
#define CE_P4_F(X)

struct ce_cfg;
/* page 4's factory settings, from the primary tables now in c (rusEFI secondTablesSetDefaults):
   the tables and axes of page 1, a linear blend curve 0..100, the torque table zero */
void ce_p4_defaults(struct ce_cfg *c);
/* NULL if page 4's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p4_check(const struct ce_cfg *c);

P_END_DECLS

#endif /* CE_P4_SECOND_H */
