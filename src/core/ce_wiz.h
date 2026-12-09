/* ce_wiz.h - configuration wizard: the VIN strategy (universal C).
 *
 * Translated from rusEFI firmware/controllers/modules/configuration_wizard/ at 4185dc5.
 * When the vehicle's VIN is still empty, the ECU asks TunerStudio to open the "Vehicle
 * Information" dialog by setting wizardPanelToShow to the dialog name's hash; once the VIN
 * is filled the request is withdrawn. Nothing else touches the panel (a panel set by
 * another wizard is never overridden).
 */
#ifndef CE_WIZ_H
#define CE_WIZ_H

#include "port.h"

P_BEGIN_DECLS

#define CE_WIZ_VIN_SIZE 17                       /* VIN_NUMBER_SIZE */
#define CE_WIZ_NO_PANEL (-1L)
#define CE_WIZ_DIALOG_VEHICLE_INFORMATION "Vehicle Information"  /* DIALOG_NAME_VEHICLE_INFORMATION */

/* djb2lowerCase: the dialog hash TunerStudio compares (an int32) */
p_s32 ce_djb2_lower(const char *str);

/* ConfigurationWizard::onConfigOnStartUpOrBurn / vinStrategy. vin is the tune's
   vinNumber string (17 bytes), *panel its wizardPanelToShow (int32, -1 = none).
   Nothing happens while running on burn. Returns P_TRUE when the panel changed: the
   caller then asks TunerStudio to reload (rusEFI onApplyPreset() / TS refresh). */
p_bool ce_wiz_on_config(const char *vin, p_s32 *panel, p_bool running_on_burn);

P_END_DECLS

#endif /* CE_WIZ_H */
