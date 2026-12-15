/* ce_p2_candash.h - tune page 2, area "candash": declarations.
 * CAN dashes and devices: protocol selectors, AEM / MS io box, IMU.
 *
 * Page-2 bytes [11008, 11008 + 512) and output-channel bytes [672, 672 + 64) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_candash.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_CANDASH_H
#define CE_P2_CANDASH_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_CANDASH_OFF      11008
#define CE_P2_CANDASH_SIZE     512
#define CE_P2_CANDASH_BUDGET   16   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_CANDASH_OCH_OFF  672
#define CE_P2_CANDASH_OCH_SIZE 64
#define CE_P2_CANDASH_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_CANDASH_OCH2_SIZE 0

/* The CAN dashes and devices (tune revision 19), rusEFI's fields: canNbcType (can_nbc_e, the dash protocol), canBroadcastUseChannel (the
   bus of the AiM frames), the two wideband entries canWbo1_* and canWbo2_* (wbo_s: type, reId, aemId; reHwidx and enableRemap are the
   wideband controller's remap, not used here), imuType, the MS I/O box (msIoBox0_id, msIoBox0_vss) and the bits enableAemXSeriesEgt,
   useSpiImu and widebandOnSecondBus. canBaudRate is the can area's (the Haltech dash needs 1 Mbit/s), the smoothing of the AEM lambda
   the sens area's afrExpAverageAlpha. The MS simplified broadcast id (1512) and the I/O box's period (20 ms) and bus (0) are constants
   in rusEFI. All fields are live: ce_canio_configure applies them whenever the checked tune changes. */
#define CE_P2_CANDASH_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(enableAemXSeriesEgt, 11019, 0, "no", "yes", 19) \
 X(useSpiImu, 11019, 1, "no", "yes", 19) \
 X(widebandOnSecondBus, 11019, 2, "CAN1", "CAN2", 19)
#define CE_P2_CANDASH_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_CANDASH_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(canNbcType, 19) X(canBroadcastUseChannel, 19) X(canWbo1_type, 19) X(canWbo1_reId, 19) X(canWbo1_aemId, 19) \
 X(canWbo2_type, 19) X(canWbo2_reId, 19) X(canWbo2_aemId, 19) X(imuType, 19) X(msIoBox0_id, 19) X(msIoBox0_vss, 19)
#define CE_P2_CANDASH_SCALARS(X) \
 X(canNbcType, U08, 11008, "", "1", "0", "13", 0, "\"None\", \"FIAT\", \"VAG\", \"MAZDA RX8\", \"BMW E46\", \"W202\", \"BMW E90\", \"Haltech\", \"VAG MQB\", \"Nissan VQ35\", \"Genesis Coupe\", \"Honda K\", \"AiM\", \"MS Simplified Broadcast\"") \
 X(canBroadcastUseChannel, U08, 11009, "", "1", "0", "2", 0, "\"Primary CAN\", \"Secondary CAN\", \"Third CAN\"") \
 X(canWbo1_type, U08, 11010, "", "1", "0", "2", 0, "\"RusEFI\", \"AEM X-series\", \"Disabled/Analog\"") \
 X(canWbo1_reId, U08, 11011, "", "1", "0", "15", 0, "\"ID1 0x190/191\", \"ID2 0x192/193\", \"ID3 0x194/195\", \"ID4 0x196/197\", \"ID5 0x198/199\", \"ID6 0x19A/19B\", \"ID7 0x19C/19D\", \"ID8 0x19E/19F\", \"ID9 0x1A0/1A1\", \"ID10 0x1A2/1A3\", \"ID11 0x1A4/1A5\", \"ID12 0x1A6/1A7\", \"ID13 0x1A8/1A9\", \"ID14 0x1AA/1AB\", \"ID15 0x1AC/1AD\", \"ID16 0x1AE/1AF\"") \
 X(canWbo1_aemId, U08, 11012, "", "1", "0", "15", 0, "\"ID1 0x0000180\", \"ID2 0x0000181\", \"ID3 0x0000182\", \"ID4 0x0000183\", \"ID5 0x0000184\", \"ID6 0x0000185\", \"ID7 0x0000186\", \"ID8 0x0000187\", \"ID9 0x0000188\", \"ID10 0x0000189\", \"ID11 0x000018A\", \"ID12 0x000018B\", \"ID13 0x000018C\", \"ID14 0x000018D\", \"ID15 0x000018E\", \"ID16 0x000018F\"") \
 X(canWbo2_type, U08, 11013, "", "1", "0", "2", 0, "\"RusEFI\", \"AEM X-series\", \"Disabled/Analog\"") \
 X(canWbo2_reId, U08, 11014, "", "1", "0", "15", 0, "\"ID1 0x190/191\", \"ID2 0x192/193\", \"ID3 0x194/195\", \"ID4 0x196/197\", \"ID5 0x198/199\", \"ID6 0x19A/19B\", \"ID7 0x19C/19D\", \"ID8 0x19E/19F\", \"ID9 0x1A0/1A1\", \"ID10 0x1A2/1A3\", \"ID11 0x1A4/1A5\", \"ID12 0x1A6/1A7\", \"ID13 0x1A8/1A9\", \"ID14 0x1AA/1AB\", \"ID15 0x1AC/1AD\", \"ID16 0x1AE/1AF\"") \
 X(canWbo2_aemId, U08, 11015, "", "1", "0", "15", 0, "\"ID1 0x0000180\", \"ID2 0x0000181\", \"ID3 0x0000182\", \"ID4 0x0000183\", \"ID5 0x0000184\", \"ID6 0x0000185\", \"ID7 0x0000186\", \"ID8 0x0000187\", \"ID9 0x0000188\", \"ID10 0x0000189\", \"ID11 0x000018A\", \"ID12 0x000018B\", \"ID13 0x000018C\", \"ID14 0x000018D\", \"ID15 0x000018E\", \"ID16 0x000018F\"") \
 X(imuType, U08, 11016, "", "1", "0", "5", 0, "\"None\", \"VAG\", \"MM5.10\", \"INVALID\", \"INVALID\", \"Mercedes A0065422618\"") \
 X(msIoBox0_id, U08, 11017, "", "1", "0", "3", 0, "\"Off\", \"ID1 (0x200)\", \"ID2 (0x220)\", \"ID3 (0x240)\"") \
 X(msIoBox0_vss, U08, 11018, "", "1", "0", "3", 0, "\"Off\", \"VR speed in (1, 2)\", \"Hall speed in (3, 4)\", \"All (1, 2, 3, 4)\"")
#define CE_P2_CANDASH_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */
#define CE_P2_CANDASH_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */
#define CE_P2_CANDASH_ARRAYS(X)
/* The channels (cefi's names, except egt and the four acceleration channels, which are rusEFI's output_channels.txt names): the AEM
   X-series wideband entries (lambda, smoothed lambda x0.0001 and the state code of wbo::Status), the six AEM EGT channels (x0.25 deg C,
   rusEFI's PACK_MULT_EGTEMPERATURE 4), the CAN IMU (x0.001 G and deg/s) and the MS I/O box (the state, its seven ADC inputs and the
   tooth counts of the four tach inputs), published from the ce_canio the platform points the engine at (zero without one) */
#define CE_P2_CANDASH_OCH(X) \
 X(aemLambda1, U16, 672, "", "0.0001", 4) \
 X(aemLambda2, U16, 674, "", "0.0001", 4) \
 X(aemSmoothedLambda1, U16, 676, "", "0.0001", 4) \
 X(aemSmoothedLambda2, U16, 678, "", "0.0001", 4) \
 X(aemState1, U08, 680, "", "1", 0) \
 X(aemState2, U08, 681, "", "1", 0) \
 X(egt1, S16, 682, "deg C", "0.25", 2) \
 X(egt2, S16, 684, "deg C", "0.25", 2) \
 X(egt3, S16, 686, "deg C", "0.25", 2) \
 X(egt4, S16, 688, "deg C", "0.25", 2) \
 X(egt5, S16, 690, "deg C", "0.25", 2) \
 X(egt6, S16, 692, "deg C", "0.25", 2) \
 X(accelerationLat, S16, 694, "G", "0.001", 3) \
 X(accelerationLon, S16, 696, "G", "0.001", 3) \
 X(accelerationVert, S16, 698, "G", "0.001", 3) \
 X(gyroYaw, S16, 700, "deg/sec", "0.001", 3) \
 X(ioBoxState, U08, 702, "", "1", 0) \
 X(ioBoxAdc1, U16, 704, "", "1", 0) \
 X(ioBoxAdc2, U16, 706, "", "1", 0) \
 X(ioBoxAdc3, U16, 708, "", "1", 0) \
 X(ioBoxAdc4, U16, 710, "", "1", 0) \
 X(ioBoxAdc5, U16, 712, "", "1", 0) \
 X(ioBoxAdc6, U16, 714, "", "1", 0) \
 X(ioBoxAdc7, U16, 716, "", "1", 0) \
 X(ioBoxTach1, U16, 718, "", "1", 0) \
 X(ioBoxTach2, U16, 720, "", "1", 0) \
 X(ioBoxTach3, U16, 722, "", "1", 0) \
 X(ioBoxTach4, U16, 724, "", "1", 0)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_candash_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_candash_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_candash_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_CANDASH_H */
