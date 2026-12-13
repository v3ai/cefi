/* ce_crc8.c - CRC-8 of the Honda K-line (universal C). See ce_crc8.h.
 * Translated from rusEFI firmware/util/crc8hondak.cpp at 4185dc5, (C) rusEFI contributors, GPL v3. */
#include "ce_crc8.h"

p_u8 ce_crc8_hondak(const p_u8 *data, unsigned long len)
{
    unsigned crc = 0xffu;
    unsigned long n;
    unsigned i;

    for (n = 0; n < len; n++) {
        crc ^= data[n];
        for (i = 0; i < 8u; i++)
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xb8u) : (crc >> 1);
    }
    return (p_u8)(~crc & 0xffu);
}
