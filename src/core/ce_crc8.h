/* ce_crc8.h - CRC-8 of the Honda K-line (universal C).
 * Translated from rusEFI firmware/util/crc8hondak.{h,cpp} at 4185dc5, (C) rusEFI contributors, GPL v3. The one
 * implementation for the actuators' CAN and the sensors' K-line frames (the merge playbook, section 4).
 * Polynomial 0x1d reflected (0xb8), init 0xff, xorout 0xff; the CRC of "123456789" is 0x68. */
#ifndef CE_CRC8_H
#define CE_CRC8_H

#include "port.h"

P_BEGIN_DECLS

p_u8 ce_crc8_hondak(const p_u8 *data, unsigned long len);

P_END_DECLS

#endif /* CE_CRC8_H */
