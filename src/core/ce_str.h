/* ce_str.h - string helpers of the text console (universal C).
 * Translated from rusEFI firmware/libfirmware/util/{include/rusefi/efistringutil.h,
 * src/efistringutil.cpp} at 4185dc5. ce_snprintf is new: C89 has no snprintf. */
#ifndef CE_STR_H
#define CE_STR_H

#include <stdarg.h>
#include "port.h"

P_BEGIN_DECLS

/* rusEFI: DEFAULT_MAX_EXPECTED_STRING_LENGTH */
#define CE_STR_MAXLEN 100

/* ce_atoi error codes, rusEFI's tests::ATOI_ERROR_CODE_* values. 0 means success. */
#define CE_ATOI_OK                   0L
#define CE_ATOI_ERR                  10000000L
#define CE_ATOI_BAD_STRING           (CE_ATOI_ERR + 1)
#define CE_ATOI_TOO_MUCH_WS          (CE_ATOI_ERR + 2)
#define CE_ATOI_NO_DIGIT_AFTER_SIGN  (CE_ATOI_ERR + 3)
#define CE_ATOI_NO_DIGITS            (CE_ATOI_ERR + 4)
#define CE_ATOI_TOO_MUCH_DIGITS      (CE_ATOI_ERR + 5)
#define CE_ATOI_OVERFLOW_RANK        (CE_ATOI_ERR + 6)
#define CE_ATOI_OVERFLOW_DIGIT       (CE_ATOI_ERR + 7)
#define CE_ATOI_NO_DATA              (CE_ATOI_ERR + 8)
#define CE_ATOI_TRAILING_NON_WS      (CE_ATOI_ERR + 9)
#define CE_ATOI_TRAILING             (CE_ATOI_ERR + 10)

/* trailing character policy, rusEFI's SafeAtoiTrailingCharCheckMode */
#define CE_ATOI_ALLOW_ALL   0
#define CE_ATOI_ALLOW_WS    1
#define CE_ATOI_ALLOW_NULL  2

/* length up to `max`; NULL gives 0 */
size_t ce_strnlen(const char *s, size_t max);
/* index of ch within the first `max` characters, or -1 (rusEFI indexOf) */
int    ce_index_of(const char *s, char ch, size_t max);
p_bool ce_str_equal(const char *a, const char *b);        /* strEqual */
p_bool ce_str_equal_ci(const char *a, const char *b);     /* strEqualCaseInsensitive */
char   ce_tolower(char c);

/* rusEFI safe_atoi: up to 5 leading blanks, optional sign, digits, int32 range checked.
   Returns CE_ATOI_OK and sets *out, or an error code. `trailing` is CE_ATOI_ALLOW_*. */
long   ce_atoi_mode(const char *s, p_s32 *out, int trailing);
long   ce_atoi(const char *s, p_s32 *out);                /* ALLOW_ALL */

/* rusEFI atoff: "12", "1.25", "-3.5"; any 'n' or 'N' means NaN. Returns P_FALSE for
   an invalid string or NaN (then *out is 0 and *is_nan tells NaN, which C89 cannot
   return as a value portably). is_nan may be NULL. */
p_bool ce_atof(const char *s, float *out, p_bool *is_nan);

/* snprintf subset: %d %i %u %x %X %c %s %% with flags '-' '0', a width, and the 'l'
   modifier (then the argument is long / unsigned long, else int / unsigned int).
   Always terminates when size > 0. Returns the length the whole output would have
   (as chvsnprintf), so a result >= size means truncated. */
int ce_vsnprintf(char *buf, size_t size, const char *fmt, va_list ap);
int ce_snprintf(char *buf, size_t size, const char *fmt, ...);
/* v with `dec` decimals (0..6) as fixed point text, rounded to nearest: no printf of floats */
int ce_fmt_fixed(char *buf, size_t size, float v, int dec);

P_END_DECLS

#endif /* CE_STR_H */
