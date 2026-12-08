/* ce_cdash_i.h - helpers shared by the ce_cdash*.c files (not an API). */
#ifndef CE_CDASH_I_H
#define CE_CDASH_I_H

#include "ce_cdash.h"
#include "ce_fmath.h"

#define CD_STD_ATMOSPHERE 101.32500411216164f
#define CD_C_K_OFFSET 273.15f
#define CD_STOICH 14.7f
#define CD_VBAT_FALLBACK 12.0f

/* a new frame at out[n] (all data zero, as CanTxMessage); returns it */
ce_can_frame *cd_new(ce_cdash_out *out, int n, p_u32 id, int len, int cat, int bus);
/* static_cast<uint16_t>(float): an out-of-range float to integer conversion is undefined
 * in C and C++, so the translation saturates (documented deviation) */
p_u32 cd_u16f(float v);
/* uint16_t / uint8_t taken from an int: modular, as the C++ conversion */
p_u32 cd_wrap16(p_s32 v);
unsigned char cd_wrap8(p_s32 v);
/* a float truncated to int, then taken modulo 2^8 / 2^16 (the "(int)x" into a byte case) */
unsigned char cd_i8f(float v);
unsigned char cd_u8f(float v);   /* static_cast<uint8_t>(float), saturating */
p_u32 cd_i16f(float v);
/* CanTxMessage::setShortValue (little-endian) and setShortValueMsb (big-endian) */
void cd_le16(ce_can_frame *f, p_u32 v, int off);
void cd_be16(ce_can_frame *f, p_u32 v, int off);
/* scaled_channel stores: round(v * mul), saturated to the storage type */
p_u32 cd_sc_u16(float v, float mul);
p_s32 cd_sc_s16(float v, float mul);
p_u32 cd_sc_u8(float v, float mul);

#endif
