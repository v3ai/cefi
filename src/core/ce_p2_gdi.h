/* ce_p2_gdi.h - tune page 2, area "gdi": declarations.
 * GDI / HPFP tables and settings (tune revision 16): the high pressure fuel pump (ce_hpfp.h), the MC33816 driver and the
 * external GDI module (ce_gdi.h, ce_pt2001.h), and the HPFP mass compensation of the injector model. The injector deadtime
 * and flow linearization tables, the reference pressure and the pressure and compensation modes are the fuel2 area's, the
 * high pressure sensor (highPressureFuel_*, FuelHighPressureSent*) the sens area's.
 *
 * Page-2 bytes [15104, 15104 + 768) and output-channel bytes [880, 880 + 48) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Fields carry rusEFI's names, storage types, scales and limits (rusefi_config.txt at 4185dc5, the
 * limits of its generated ini).
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_GDI_H
#define CE_P2_GDI_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_GDI_OFF      15104
#define CE_P2_GDI_SIZE     768
#define CE_P2_GDI_BUDGET   640   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_GDI_OCH_OFF  880
#define CE_P2_GDI_OCH_SIZE 48
#define CE_P2_GDI_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_GDI_OCH2_SIZE 0

/* hpfpValvePinMode is the valve output's pin mode, a restart bit (a byte of its own, after the pins); externalRusEfiGdiModule
   is live */
#define CE_P2_GDI_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(hpfpValvePinMode, 15145, 0, "default", "open drain", 16) \
 X(externalRusEfiGdiModule, 15573, 0, "no", "yes", 16)
#define CE_P2_GDI_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */ \
 X(hpfpValvePinMode)
#define CE_P2_GDI_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(mc33_t_hold_tot, 10) \
 X(hpfpPeakPos, 16) X(hpfpPumpVolume, 16) X(hpfpPidP, 16) X(hpfpPidI, 16) X(hpfpTargetDecay, 16) \
 X(mc33_i_boost, 16) X(mc33_i_peak, 16) X(mc33_i_hold, 16) X(mc33_t_min_boost, 16) X(mc33_t_max_boost, 16) \
 X(mc33_t_peak_off, 16) X(mc33_t_peak_tot, 16) X(mc33_t_bypass, 16) X(mc33_t_hold_off, 16) \
 X(hpfpValvePin, 16) X(mc33816_cs, 16) X(mc33816_rstb, 16) X(mc33816_driven, 16) X(mc33816_flag0, 16) \
 X(mc33816spiDevice, 16) X(hpfpCamLobes, 16) X(hpfpCam, 16) X(hpfpMinAngle, 16) X(hpfpActivationAngle, 16) \
 X(mc33_hvolt, 16) X(mc33_hpfp_i_peak, 16) X(mc33_hpfp_i_hold, 16) X(mc33_hpfp_i_hold_off, 16) \
 X(mc33_hpfp_max_hold, 16) X(hpfpTargetLoadBins, 16) X(hpfpCompensationLoadBins, 16) X(hpfpDeadtimeMS, 16) \
 X(hpfpFuelMassCompensation, 16) X(hpfpFuelMassCompensationFuelMass, 16) X(hpfpFuelMassCompensationFuelPressure, 16) \
 X(hpfpTarget, 16) X(hpfpLobeProfileQuantityBins, 16) X(hpfpLobeProfileAngle, 16) X(hpfpDeadtimeVoltsBins, 16) \
 X(hpfpTargetRpmBins, 16) X(hpfpCompensationRpmBins, 16) X(hpfpCompensation, 16)
#define CE_P2_GDI_SCALARS(X) \
 X(mc33_t_hold_tot, U16, 15104, "us", "1", "0", "10000", 0, "") \
 X(hpfpPeakPos, S16, 15106, "deg", "1", "-719", "719", 0, "") \
 X(hpfpPumpVolume, U16, 15108, "cc", "0.001", "0", "65", 3, "") \
 X(hpfpPidP, U16, 15110, "%/kPa", "0.001", "0", "65", 3, "") \
 X(hpfpPidI, U16, 15112, "%/kPa/lobe", "0.00001", "0", "0.65", 5, "") \
 X(hpfpTargetDecay, U16, 15114, "kPa/s", "1", "0", "65000", 0, "") \
 X(mc33_i_boost, U16, 15116, "mA", "1", "1000", "25000", 0, "") \
 X(mc33_i_peak, U16, 15118, "mA", "1", "1000", "20000", 0, "") \
 X(mc33_i_hold, U16, 15120, "mA", "1", "1000", "20000", 0, "") \
 X(mc33_t_min_boost, U16, 15122, "us", "1", "0", "10000", 0, "") \
 X(mc33_t_max_boost, U16, 15124, "us", "1", "0", "10000", 0, "") \
 X(mc33_t_peak_off, U16, 15126, "us", "1", "0", "10000", 0, "") \
 X(mc33_t_peak_tot, U16, 15128, "us", "1", "0", "10000", 0, "") \
 X(mc33_t_bypass, U16, 15130, "us", "1", "0", "10000", 0, "") \
 X(mc33_t_hold_off, U16, 15132, "us", "1", "0", "10000", 0, "") \
 X(hpfpValvePin, U16, 15134, "", "1", "0", "32", 0, "") \
 X(mc33816_cs, U16, 15136, "", "1", "0", "32", 0, "") \
 X(mc33816_rstb, U16, 15138, "", "1", "0", "32", 0, "") \
 X(mc33816_driven, U16, 15140, "", "1", "0", "32", 0, "") \
 X(mc33816_flag0, U16, 15142, "", "1", "0", "32", 0, "") \
 X(mc33816spiDevice, U08, 15144, "", "1", "0", "4", 0, "\"None\", \"SPI1\", \"SPI2\", \"SPI3\", \"SPI4\"") \
 X(hpfpCamLobes, U08, 15564, "lobes/cam", "1", "0", "255", 0, "") \
 X(hpfpCam, U08, 15565, "", "1", "0", "4", 0, "\"NONE\", \"Intake 1\", \"Exhaust 1\", \"Intake 2\", \"Exhaust 2\"") \
 X(hpfpMinAngle, U08, 15566, "deg", "1", "0", "255", 0, "") \
 X(hpfpActivationAngle, U08, 15567, "deg", "1", "0", "255", 0, "") \
 X(mc33_hvolt, U08, 15568, "v", "1", "40", "70", 0, "") \
 X(mc33_hpfp_i_peak, U08, 15569, "A", "0.1", "0", "25", 1, "") \
 X(mc33_hpfp_i_hold, U08, 15570, "A", "0.1", "0", "25", 1, "") \
 X(mc33_hpfp_i_hold_off, U08, 15571, "us", "1", "0", "255", 0, "") \
 X(mc33_hpfp_max_hold, U08, 15572, "ms", "1", "0", "255", 0, "")
/* the valve output, the chip's pins and its SPI device are hardware: they take effect with the engine stopped (one range) */
#define CE_P2_GDI_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \
 X(hpfpValvePin) X(mc33816_cs) X(mc33816_rstb) X(mc33816_driven) X(mc33816_flag0) X(mc33816spiDevice)
#define CE_P2_GDI_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(hpfpPumpVolume, 0.001f) X(hpfpPidP, 0.001f) X(hpfpPidI, 0.00001f) X(mc33_hpfp_i_peak, (1.0f / 10.0f)) \
 X(mc33_hpfp_i_hold, (1.0f / 10.0f))
#define CE_P2_GDI_ARRAYS(X) \
 X(hpfpTargetLoadBins, U16, 15148, 10, 1, "load", "0.1", "0", "6500", 1) \
 X(hpfpCompensationLoadBins, U16, 15168, 10, 1, "cc/lobe", "0.001", "0", "65", 3) \
 X(hpfpDeadtimeMS, U16, 15188, 8, 1, "ms", "0.001", "0", "65", 3) \
 X(hpfpFuelMassCompensation, U16, 15204, 8, 8, "%", "0.01", "1", "10", 2) \
 X(hpfpFuelMassCompensationFuelMass, U16, 15332, 8, 1, "fuel mass/mg", "0.01", "0", "650", 2) \
 X(hpfpFuelMassCompensationFuelPressure, U16, 15348, 8, 1, "bar", "0.1", "0", "300", 1) \
 X(hpfpTarget, U16, 15364, 10, 10, "kPa", "1", "0", "65000", 0) \
 X(hpfpLobeProfileQuantityBins, U08, 15574, 16, 1, "%", "0.5", "0", "100", 1) \
 X(hpfpLobeProfileAngle, U08, 15590, 16, 1, "deg", "0.5", "0", "125", 1) \
 X(hpfpDeadtimeVoltsBins, U08, 15606, 8, 1, "volts", "1", "0", "255", 0) \
 X(hpfpTargetRpmBins, U08, 15614, 10, 1, "RPM", "50", "0", "12500", 0) \
 X(hpfpCompensationRpmBins, U08, 15624, 10, 1, "RPM", "50", "0", "12500", 0) \
 X(hpfpCompensation, S08, 15634, 10, 10, "%", "1", "-100", "100", 0)
/* rusEFI's scaled_channel reads (ce_tab.h): a scalar is raw * (float(div) / mul) (CE_F_), a table or curve value likewise
   (CE_S_), a bin is compared as value * (float(mul) / div) (CE_BM_) */
#define CE_F_hpfpPumpVolume(c) ((float)(c)->hpfpPumpVolume * 0.001f)
#define CE_F_hpfpPidP(c) ((float)(c)->hpfpPidP * 0.001f)
#define CE_F_hpfpPidI(c) ((float)(c)->hpfpPidI * 0.00001f)
#define CE_F_mc33_hpfp_i_peak(c) ((float)(c)->mc33_hpfp_i_peak * (1.0f / 10.0f))
#define CE_F_mc33_hpfp_i_hold(c) ((float)(c)->mc33_hpfp_i_hold * (1.0f / 10.0f))
#define CE_S_hpfpTargetLoadBins (1.0f / 10.0f)
#define CE_BM_hpfpTargetLoadBins 10.0f
#define CE_S_hpfpCompensationLoadBins (1.0f / 1000.0f)
#define CE_BM_hpfpCompensationLoadBins 1000.0f
#define CE_S_hpfpDeadtimeMS (1.0f / 1000.0f)
#define CE_S_hpfpFuelMassCompensation (1.0f / 100.0f)
#define CE_S_hpfpFuelMassCompensationFuelMass (1.0f / 100.0f)
#define CE_BM_hpfpFuelMassCompensationFuelMass 100.0f
#define CE_S_hpfpFuelMassCompensationFuelPressure (1.0f / 10.0f)
#define CE_BM_hpfpFuelMassCompensationFuelPressure 10.0f
#define CE_S_hpfpLobeProfileQuantityBins (1.0f / 2.0f)
#define CE_BM_hpfpLobeProfileQuantityBins 2.0f
#define CE_S_hpfpLobeProfileAngle (1.0f / 2.0f)
#define CE_S_hpfpTargetRpmBins 50.0f
#define CE_BM_hpfpTargetRpmBins (1.0f / 50.0f)
#define CE_S_hpfpCompensationRpmBins 50.0f
#define CE_BM_hpfpCompensationRpmBins (1.0f / 50.0f)

/* high_pressure_fuel_pump_s (rusEFI's "GDI" prefix) and the high pressure sensor's channels (output_channels.txt), published from
   the ce_gdi_out the platform points ce_engine.gdi at (ce_gdi.h), zero without one; GDIflags: noValve 1, angleAboveMin 2,
   isHpfpActive 4, HpfpValveState 8 (rusEFI's bits); gdiStatusFlags is cefi's (the driver's and the module's state) */
#define CE_P2_GDI_OCH(X) \
 X(GDIm_requested_pump, F32, 880, "deg", "1", 2) \
 X(GDIfuel_requested_percent, F32, 884, "%", "1", 2) \
 X(GDIfuel_requested_percent_pi, F32, 888, "%", "1", 2) \
 X(GDIm_pressureTarget_kPa, F32, 892, "kPa", "1", 1) \
 X(GDIhpfp_p_control_percent, F32, 896, "%", "1", 2) \
 X(GDIhpfp_i_control_percent, F32, 900, "%", "1", 2) \
 X(GDInextLobe, F32, 904, "", "1", 0) \
 X(GDIdi_nextStart, F32, 908, "deg", "1", 1) \
 X(GDIHpfdActivationPhase, F32, 912, "deg", "1", 1) \
 X(GDIHpfdDeactivationPhase, F32, 916, "deg", "1", 1) \
 X(GDIflags, U08, 920, "", "1", 0) \
 X(highFuelPressure, S16, 922, "kPa", "0.1", 1) \
 X(rawHighFuelPressure, S16, 924, "V", "0.001", 3) \
 X(gdiStatusFlags, U16, 926, "", "1", 0)
#define CE_GDIF_NO_VALVE   0x01u
#define CE_GDIF_ANGLE_MIN  0x02u
#define CE_GDIF_ACTIVE     0x04u
#define CE_GDIF_VALVE_ON   0x08u

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_gdi_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_gdi_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_gdi_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_GDI_H */
