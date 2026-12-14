/* ce_p2_chips.h - tune page 2, area "chips": declarations.
 * Smart driver chips: TLE8888 / TLE9104 / MC33810 / L9779 / TLE6240 settings and pins.
 *
 * Page-2 bytes [11520, 11520 + 768) and output-channel bytes [736, 736 + 64) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_chips.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_CHIPS_H
#define CE_P2_CHIPS_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_CHIPS_OFF      11520
#define CE_P2_CHIPS_SIZE     768
#define CE_P2_CHIPS_BUDGET   40   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_CHIPS_OCH_OFF  736
#define CE_P2_CHIPS_OCH_SIZE 64
#define CE_P2_CHIPS_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_CHIPS_OCH2_SIZE 0

/* The smart driver chips' tune fields (tune revision 20), rusEFI's names, storage types, limits and defaults (rusefi_config.txt
   at 4185dc5): the TLE8888 mode and its three flags, the MC33810 dwell timer, coil currents, gate driver modes and recovery bit,
   and the chip select pins, pin modes and SPI devices of the TLE8888, MC33810, L9779 and TLE6240 (19 of the area's 40 bytes; the
   rest is drv-io's: MC33972 and the I/O chips). The TLE9104 has no tune field in rusEFI: its pins are the board's
   (ce_chips.h). The pins are cefi's plain numbers (0: none, as the other pins of page 2). Restart fields: the chip selects, their
   pin modes, the SPI devices and the TLE8888's trigger input mode (the hardware the chips sit on). The other settings (the
   dwell timer, the currents, the flags) are read when a chip is initialised, whenever that is (a chip retries a failed init,
   rusEFI's dialogs have a Reinitialize button): they are live, every value in range is safe, and one edited with the chip
   running takes effect at its next init. A bit that is a restart field needs a byte of its own (lint L-BIT2) and none of these is
   one. */
#define CE_P2_CHIPS_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(useTLE8888_cranking_hack, 11538, 0, "no", "yes", 20) \
 X(verboseTLE8888, 11538, 1, "no", "yes", 20) \
 X(useTLE8888_stepper, 11538, 2, "no", "yes", 20) \
 X(mc33810Gpgd0Mode, 11538, 3, "no", "yes", 20) \
 X(mc33810Gpgd1Mode, 11538, 4, "no", "yes", 20) \
 X(mc33810Gpgd2Mode, 11538, 5, "no", "yes", 20) \
 X(mc33810Gpgd3Mode, 11538, 6, "no", "yes", 20) \
 X(mc33810DisableRecoveryMode, 11538, 7, "no", "yes", 20) \
 X(pca96851_inverted, 11554, 0, "Normal", "Inverted", 23) \
 X(pca96851_od, 11554, 1, "Push-Pull", "Open Drain", 23)
#define CE_P2_CHIPS_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */ \
 X(pca96851_inverted) X(pca96851_od)
#define CE_P2_CHIPS_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(tle8888mode, 20) X(mc33810maxDwellTimer, 20) X(mc33810Nomi, 20) X(mc33810Maxi, 20) \
 X(tle8888_cs, 20) X(mc33810_cs, 20) X(l9779_cs, 20) X(tle6240_cs, 20) \
 X(tle8888_csPinMode, 20) X(mc33810_csPinMode, 20) X(tle6240_csPinMode, 20) \
 X(tle8888spiDevice, 20) X(l9779spiDevice, 20) X(tle6240spiDevice, 20) \
 X(mc33972_cs, 23) X(drv8860_cs, 23) X(drv8860_miso, 23) X(pca96851_pwm_freq, 23) \
 X(mc33972_csPinMode, 23) X(mc33972spiDevice, 23) X(drv8860_csPinMode, 23) X(drv8860spiDevice, 23) \
 X(pca96851_i2c_bus, 23) X(pca96851_i2c_addr, 23)
#define CE_P2_CHIPS_SCALARS(X) \
 X(tle8888mode, U08, 11520, "", "1", "0", "3", 0, "\"Auto\", \"SemiAuto\", \"Manual\", \"Hall\"") \
 X(mc33810maxDwellTimer, U08, 11521, "", "1", "0", "5", 0, "\"2 mS\", \"4 mS\", \"8 mS\", \"16 mS\", \"32 mS\", \"64 mS\"") \
 X(mc33810Nomi, U08, 11522, "A", "0.25", "3", "10.75", 2, "") \
 X(mc33810Maxi, U08, 11523, "A", "1", "6", "21", 0, "") \
 X(tle8888_cs, U16, 11524, "", "1", "0", "32", 0, "") \
 X(mc33810_cs, U16, 11526, "", "1", "0", "32", 0, "") \
 X(l9779_cs, U16, 11528, "", "1", "0", "32", 0, "") \
 X(tle6240_cs, U16, 11530, "", "1", "0", "32", 0, "") \
 X(tle8888_csPinMode, U08, 11532, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(mc33810_csPinMode, U08, 11533, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(tle6240_csPinMode, U08, 11534, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(tle8888spiDevice, U08, 11535, "", "1", "0", "6", 0, "\"Off\", \"SPI1\", \"SPI2\", \"SPI3\", \"SPI4\", \"SPI5\", \"SPI6\"") \
 X(l9779spiDevice, U08, 11536, "", "1", "0", "6", 0, "\"Off\", \"SPI1\", \"SPI2\", \"SPI3\", \"SPI4\", \"SPI5\", \"SPI6\"") \
 X(tle6240spiDevice, U08, 11537, "", "1", "0", "6", 0, "\"Off\", \"SPI1\", \"SPI2\", \"SPI3\", \"SPI4\", \"SPI5\", \"SPI6\"") \
 X(mc33972_cs, U16, 11540, "", "1", "0", "32", 0, "") \
 X(drv8860_cs, U16, 11542, "", "1", "0", "32", 0, "") \
 X(drv8860_miso, U16, 11544, "", "1", "0", "32", 0, "") \
 X(pca96851_pwm_freq, U16, 11546, "Hz", "1", "0", "1526", 0, "") \
 X(mc33972_csPinMode, U08, 11548, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(mc33972spiDevice, U08, 11549, "", "1", "0", "6", 0, "\"Off\", \"SPI1\", \"SPI2\", \"SPI3\", \"SPI4\", \"SPI5\", \"SPI6\"") \
 X(drv8860_csPinMode, U08, 11550, "", "1", "0", "3", 0, "\"default\", \"default inverted\", \"open collector\", \"open collector inverted\"") \
 X(drv8860spiDevice, U08, 11551, "", "1", "0", "6", 0, "\"Off\", \"SPI1\", \"SPI2\", \"SPI3\", \"SPI4\", \"SPI5\", \"SPI6\"") \
 X(pca96851_i2c_bus, U08, 11552, "", "1", "0", "4", 0, "\"None\", \"I2C 1\", \"I2C 2\", \"I2C 3\", \"I2C 4\"") \
 X(pca96851_i2c_addr, U08, 11553, "", "1", "0", "119", 0, "")
#define CE_P2_CHIPS_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \
 X(tle8888mode) X(tle8888_cs) X(mc33810_cs) X(l9779_cs) X(tle6240_cs) \
 X(tle8888_csPinMode) X(mc33810_csPinMode) X(tle6240_csPinMode) X(tle8888spiDevice) X(l9779spiDevice) X(tle6240spiDevice) \
 X(mc33972_cs) X(drv8860_cs) X(drv8860_miso) X(pca96851_pwm_freq) \
 X(mc33972_csPinMode) X(mc33972spiDevice) X(drv8860_csPinMode) X(drv8860spiDevice) \
 X(pca96851_i2c_bus) X(pca96851_i2c_addr)
#define CE_P2_CHIPS_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(mc33810Nomi, 0.25f)
#define CE_P2_CHIPS_ARRAYS(X)
#define CE_F_mc33810Nomi(c) ((float)(c)->mc33810Nomi * 0.25f)

/* The channels: smartChipRestartCounter and smartChipAliveCounter (engine_state.txt, int8_t: the init and alive counts of the
   MC33810, the only chip whose thread publishes them in rusEFI; zero without an MC33810), mc33810spiErrorCounter
   (output_channels.txt) and sparkDuration1..4 (mc33810_state_s, ms) are rusEFI's. The rest is cefi's: a per-chip state and error
   counters for the TLE8888, TLE9104 (the resets and the errors are summed over the added chips; the state is the first one's), MC33810, L9779 and TLE6240, with the chip's driver state (CE_CHIP_*), and
   each chip's pin diagnostics as a mask, published from the ce_chips the platform points ce_engine.chips at (zero without one) */
#define CE_P2_CHIPS_OCH(X) \
 X(smartChipRestartCounter, S08, 736, "", "1", 0) \
 X(smartChipAliveCounter, S08, 737, "", "1", 0) \
 X(mc33810spiErrorCounter, U16, 738, "", "1", 0) \
 X(sparkDuration1, F32, 740, "ms", "1", 3) \
 X(sparkDuration2, F32, 744, "ms", "1", 3) \
 X(sparkDuration3, F32, 748, "ms", "1", 3) \
 X(sparkDuration4, F32, 752, "ms", "1", 3) \
 X(chipState, U16, 756, "", "1", 0) \
 X(tle8888Resets, U16, 758, "", "1", 0) \
 X(tle8888Errors, U16, 760, "", "1", 0) \
 X(tle9104Resets, U16, 762, "", "1", 0) \
 X(tle9104Errors, U16, 764, "", "1", 0) \
 X(mc33810Faults, U16, 766, "", "1", 0) \
 X(l9779Errors, U16, 768, "", "1", 0) \
 X(l9779WdaFail, U16, 770, "", "1", 0) \
 X(tle6240Updates, U16, 772, "", "1", 0) \
 X(pca9685Errors, U16, 774, "", "1", 0) \
 X(mc33972Inputs, U32, 776, "", "1", 0) \
 X(idleStepperPosition, S16, 780, "", "1", 0) \
 X(kLineBytes, U16, 782, "", "1", 0) \
 X(egtChipStates, U32, 784, "", "1", 0) \
 X(extPinErrors, U16, 788, "", "1", 0)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_chips_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_chips_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_chips_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_CHIPS_H */
