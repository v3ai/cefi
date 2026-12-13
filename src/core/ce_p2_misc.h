/* ce_p2_misc.h - tune page 2, area "instant rpm and miscellaneous": declarations.
 *
 * Page-2 bytes [7808, 7808 + 256) and output-channel bytes [496, 496 + 16) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_misc.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_MISC_H
#define CE_P2_MISC_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_MISC_OFF      7808
#define CE_P2_MISC_SIZE     256
#define CE_P2_MISC_BUDGET   224   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_MISC_OCH_OFF  496
#define CE_P2_MISC_OCH_SIZE 16
#define CE_P2_MISC_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_MISC_OCH2_SIZE 0

/* DynoView and the torque table generator (console, tune revision 23): rusEFI's names, types and limits
   (its dyno* fields are in the same page; referenceVeForGenerator has none there, 0 .. 200 is cefi's VE
   range). ce_dyno and ce_torque read them in place. */
/* The engine tests' settings (enginetests, tune revision 6): rusEFI's names, types and limits
   (rusefi_config.txt at 4185dc5). kickStartCranking, useNoiselessTriggerDecoder and overrideTriggerGaps
   are read by the trigger interrupt (copied into the engine when it starts: restart bits, each in a
   byte of its own), and so are the gap override's length and ratios, which rebuild the trigger shape.
   gapTrackingLengthOverride's lower limit is 0 here, not rusEFI's 1: 0 is "none" and the
   tune's zero bytes must decode. primingDelay is read each pass of the main loop. */
#define CE_P2_MISC_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(kickStartCranking, 7826, 0, "no", "yes", 6) \
 X(useNoiselessTriggerDecoder, 7827, 0, "no", "yes", 6) \
 X(overrideTriggerGaps, 7828, 0, "no", "yes", 6)
#define CE_P2_MISC_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */ \
 X(kickStartCranking) X(useNoiselessTriggerDecoder) X(overrideTriggerGaps)
#define CE_P2_MISC_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(vinNumber, 2) X(gapTrackingLengthOverride, 6) X(primingDelay, 6) X(triggerGapOverrideFrom, 6) \
 X(triggerGapOverrideTo, 6) \
 X(dynoSaeBaro, 23) X(dynoCarGearPrimaryReduction, 23) X(dynoCarGearRatio, 23) X(dynoCarGearFinalDrive, 23) \
 X(dynoCarCoeffOfDrag, 23) X(dynoCarFrontalAreaM2, 23) X(referenceTorqueForGenerator, 23) \
 X(referenceMapForGenerator, 23) X(referenceVeForGenerator, 23) X(dynoCarWheelTireWidthMm, 23) \
 X(dynoCarCarMassKg, 23) X(dynoCarCargoMassKg, 23) X(dynoRpmStep, 23) X(dynoSaeTemperatureC, 23) \
 X(dynoSaeRelativeHumidity, 23) X(dynoCarWheelDiaInch, 23) X(dynoCarWheelAspectRatio, 23)
#define CE_P2_MISC_SCALARS(X) \
 X(gapTrackingLengthOverride, S08, 7829, "count", "1", "0", "18", 0, "") \
 X(primingDelay, U08, 7830, "sec", "0.01", "0", "1", 2, "") \
 X(dynoSaeBaro, F32, 7976, "KPa", "1", "30", "110", 3, "") \
 X(dynoCarGearPrimaryReduction, F32, 7980, "Units", "1", "0", "10", 3, "") \
 X(dynoCarGearRatio, F32, 7984, "Units", "1", "0", "10", 3, "") \
 X(dynoCarGearFinalDrive, F32, 7988, "Units", "1", "0", "10", 3, "") \
 X(dynoCarCoeffOfDrag, F32, 7992, "Coeff", "1", "0", "1", 3, "") \
 X(dynoCarFrontalAreaM2, F32, 7996, "m2", "1", "0", "100", 2, "") \
 X(referenceTorqueForGenerator, F32, 8000, "Nm", "1", "0", "1000", 0, "") \
 X(referenceMapForGenerator, F32, 8004, "kPa", "1", "0", "650", 0, "") \
 X(referenceVeForGenerator, F32, 8008, "%", "1", "0", "200", 0, "") \
 X(dynoCarWheelTireWidthMm, S16, 8012, "mm", "1", "0", "400", 0, "") \
 X(dynoCarCarMassKg, S16, 8014, "Kg", "1", "0", "5000", 0, "") \
 X(dynoCarCargoMassKg, S16, 8016, "Kg", "1", "0", "1000", 0, "") \
 X(dynoRpmStep, U08, 8018, "Rpm", "1", "1", "250", 0, "") \
 X(dynoSaeTemperatureC, S08, 8019, "C", "1", "-80", "80", 0, "") \
 X(dynoSaeRelativeHumidity, U08, 8020, "%", "1", "0", "100", 0, "") \
 X(dynoCarWheelDiaInch, S08, 8021, "Inch", "1", "0", "24", 0, "") \
 X(dynoCarWheelAspectRatio, S08, 8022, "%", "1", "0", "100", 0, "")
#define CE_P2_MISC_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \
 X(gapTrackingLengthOverride) X(triggerGapOverrideFrom) X(triggerGapOverrideTo)
#define CE_P2_MISC_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(primingDelay, 0.01f)
/* vinNumber: rusEFI vin_number_t, 17 characters, getVin() of a script; declared here by the Lua port, the
   CAN and console ports reuse it (one VIN field, rusEFI's) */
#define CE_P2_MISC_ARRAYS(X) \
 X(vinNumber, U08, 7808, 1, 17, "ASCII", "1", "0", "255", 0) \
 X(triggerGapOverrideFrom, F32, 7832, 18, 1, "ratio", "1", "0", "20", 3) \
 X(triggerGapOverrideTo, F32, 7904, 18, 1, "ratio", "1", "0", "20", 3)
/* the instant rpm (rusEFI's instantRpm and instantRpmRange, U16): ce_irpm, run by the trigger decoder;
   DynoView's power and torque (hp, torque: ce_dyno, 0 without it) */
#define CE_P2_MISC_OCH(X) \
 X(instantRpm, U16, 496, "rpm", "1", 0) \
 X(instantRpmRange, U16, 498, "rpm", "1", 0) \
 X(hp, S16, 500, "hp", "1", 0) \
 X(torque, S16, 502, "Nm", "1", 0)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_misc_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_misc_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_misc_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_MISC_H */
