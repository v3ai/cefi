/* ce_p2_can.h - tune page 2, area "can": declarations.
 * CAN core: buses and bit rates, OBD, CAN sensors, CAN VSS.
 *
 * Page-2 bytes [10240, 10240 + 768) and output-channel bytes [608, 608 + 64) are reserved for this
 * area (docs/TUNE_LAYOUT.md). Add fields to the lists below in the same X-macro form as
 * ce_cfg.h (offsets are relative to the start of page 2, and must stay inside the range);
 * add the checks and defaults in ce_p2_can.c.
 *
 * Scalar:  X(name, type, offset, "units", "scale", "lo", "hi", digits, "bit options")
 * Array:   X(name, type, offset, rows, cols, "units", "scale", "lo", "hi", digits)
 * Output channel: X(name, type, offset, "units", "scale", digits)
 */
#ifndef CE_P2_CAN_H
#define CE_P2_CAN_H

#include "port.h"

P_BEGIN_DECLS

#define CE_P2_CAN_OFF      10240
#define CE_P2_CAN_SIZE     768
#define CE_P2_CAN_BUDGET   56   /* declared bytes the area may use (with page 1: CE_CFG_RAM_MAX) */
#define CE_P2_CAN_OCH_OFF  608
#define CE_P2_CAN_OCH_SIZE 64
#define CE_P2_CAN_OCH2_OFF  0      /* the channel block extension past 1024 (0, 0: none) */
#define CE_P2_CAN_OCH2_SIZE 0

/* The CAN sniffer (SLCAN, tune revision 18: canSniffer1..3_read / _listenOurs / _handleInjected, canSnifferIncludeBus,
   canSnifferTxBus) follows the CAN core's fields, bytes 10247 - 10249. canSniffer3 is for boards with a third controller (rusEFI's
   array has EFI_CAN_BUS_COUNT elements).
   The CAN core (tune revision 17): bit rates, listen modes, read and write enables, the OEM vehicle speed and the OBD-II sensors,
   at the start of the area; the two Lua CAN settings are at its end. canBaudRate, can2BaudRate, can3BaudRate (can3: boards with a
   third controller) are rusEFI's can_baudrate_e (0 33.33 kbps ... 8 1 Mbps). Every field is live: ce_canio_configure applies them
   whenever the checked tune changes (the platform restarts a controller whose rate or listen mode changed), so none takes a range
   of the tune's hold table (CE_HOLD_RANGES). The calibration id of OBD mode 09 is the firmware's version string (ce_version.h,
   not a tune field), the VIN is the misc area's vinNumber. */
#define CE_P2_CAN_BITS(X)         /* X(name, byte, bit, "off", "on", since): one bit of a byte, see ce_cfg.h */ \
 X(can1ListenMode, 10246, 0, "no", "yes", 17) \
 X(can2ListenMode, 10246, 1, "no", "yes", 17) \
 X(can3ListenMode, 10246, 2, "no", "yes", 17) \
 X(enableCanVss, 10246, 3, "no", "yes", 17) \
 X(canInputBCM, 10246, 4, "disabled", "enabled", 17) \
 X(consumeObdSensors, 10246, 5, "no", "yes", 17) \
 X(canReadEnabled, 10246, 6, "disable", "enable", 17) \
 X(canWriteEnabled, 10246, 7, "disable", "enable", 17) \
 X(canSniffer1_read, 10247, 0, "No", "Yes", 18) \
 X(canSniffer1_listenOurs, 10247, 1, "No", "Yes", 18) \
 X(canSniffer1_handleInjected, 10247, 2, "No", "Yes", 18) \
 X(canSniffer2_read, 10247, 3, "No", "Yes", 18) \
 X(canSniffer2_listenOurs, 10247, 4, "No", "Yes", 18) \
 X(canSniffer2_handleInjected, 10247, 5, "No", "Yes", 18) \
 X(canSniffer3_read, 10247, 6, "No", "Yes", 18) \
 X(canSniffer3_listenOurs, 10247, 7, "No", "Yes", 18) \
 X(canSniffer3_handleInjected, 10248, 0, "No", "Yes", 18) \
 X(canSnifferIncludeBus, 10248, 1, "No", "Yes", 18) \
 X(luaCanRxWorkaround, 11006, 0, "disable", "enable", 2) \
 X(enableExtendedCanBroadcast, 11007, 0, "no", "yes", 2)
#define CE_P2_CAN_RESTART_BITS(X) /* X(name): bits that are restart fields (their byte holds only restart bits) */
#define CE_P2_CAN_SINCE(X)        /* X(name, rev): fields added after tune revision 0 (CE_TUNE_REV) */ \
 X(canBaudRate, 17) X(can2BaudRate, 17) X(can3BaudRate, 17) X(canVssNbcType, 17) X(canVssScaling, 17) X(canSnifferTxBus, 18)
#define CE_P2_CAN_SCALARS(X) \
 X(canBaudRate, U08, 10240, "", "1", "0", "8", 0, "\"33.33kbps\", \"50kbps\", \"83.33kbps\", \"100kbps\", \"125kbps\", \"250kbps\", \"500kbps\", \"666kbps\", \"1Mbps\"") \
 X(can2BaudRate, U08, 10241, "", "1", "0", "8", 0, "\"33.33kbps\", \"50kbps\", \"83.33kbps\", \"100kbps\", \"125kbps\", \"250kbps\", \"500kbps\", \"666kbps\", \"1Mbps\"") \
 X(can3BaudRate, U08, 10242, "", "1", "0", "8", 0, "\"33.33kbps\", \"50kbps\", \"83.33kbps\", \"100kbps\", \"125kbps\", \"250kbps\", \"500kbps\", \"666kbps\", \"1Mbps\"") \
 X(canVssNbcType, U08, 10243, "", "1", "0", "5", 0, "\"BMW_e46\", \"W202\", \"BMW E8x/E9x MK60e5\", \"Nissan 350\", \"Hyundai PB\", \"Honda Civic9\"") \
 X(canVssScaling, U16, 10244, "ratio", "0.0001", "0.5", "1.5", 4, "") \
 X(canSnifferTxBus, U08, 10249, "", "1", "0", "3", 0, "\"None\", \"Primary CAN\", \"Secondary CAN\", \"Third CAN\"")
#define CE_P2_CAN_RESTART(X)   /* X(name): fields that change the engine layout or hardware, applied with the engine stopped */ \

#define CE_P2_CAN_F(X)   /* X(name, factor): an accessor CE_F_<name>(c) ((float)(c)->name * factor) for a scaled field; the factor is the field's scale */ \
 X(canVssScaling, 0.0001f)
#define CE_F_canVssScaling(c) ((float)(c)->canVssScaling * 0.0001f)
#define CE_P2_CAN_ARRAYS(X)
/* canReadCounter, canWriteOk and canWriteNotOk are rusEFI's output channels (the frames the bus layer took and sent or lost, summed
   over the buses, 16 bits as rusEFI's); canTxDrops is cefi's (frames dropped because a queue was full) */
#define CE_P2_CAN_OCH(X) \
 X(canReadCounter, U16, 608, "", "1", 0) \
 X(canWriteOk, U16, 610, "", "1", 0) \
 X(canWriteNotOk, U16, 612, "", "1", 0) \
 X(canTxDrops, U16, 614, "", "1", 0)

struct ce_cfg;
struct ce_engine;
/* set this area's fields in a factory tune (called by ce_cfg_defaults) */
void ce_p2_can_defaults(struct ce_cfg *c);
/* NULL if this area's settings are usable, else a short reason (ce_cfg_check) */
const char *ce_p2_can_check(const struct ce_cfg *c);
/* write this area's output channels into the block (ce_engine_och) */
void ce_p2_can_och(const struct ce_engine *e, unsigned char *b);

P_END_DECLS

#endif /* CE_P2_CAN_H */
