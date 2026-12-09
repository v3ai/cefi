/* t.h - minimal test helpers (universal C; no variadic macros). */
#ifndef T_H
#define T_H

#include <stdio.h>
#include "port.h"

extern int t_fail, t_pass;
extern p_u32 t_digest;           /* CRC of everything the tests feed to t_mix */

void t_check(int ok, const char *what, const char *file, int line);
void t_eq(long got, long want, const char *what, const char *file, int line);
void t_near(long got, long want, long tol, const char *what, const char *file, int line);
void t_mix(const unsigned char *p, size_t n);
void t_mix_u32(p_u32 v);

#define CHECK(c)            t_check((c) ? 1 : 0, #c, __FILE__, __LINE__)
#define EQ(got, want)       t_eq((long)(got), (long)(want), #got, __FILE__, __LINE__)
#define NEAR(got, want, tol) t_near((long)(got), (long)(want), (long)(tol), #got, __FILE__, __LINE__)

void test_math(void);
void test_fmath(void);
void test_tws(void);
void test_tcam(void);
void test_trigrf(void);
void test_cfg(void);
void test_fuel(void);
void test_trig(void);
void test_engine(void);
void test_ts(void);
void test_feat(void);
void test_rfuel(void);
void test_log(void);
void test_wbf(void);
void test_stim(void);
void test_board_miata(void);
void test_board_proteus(void);
void test_f7(void);
void test_hbid(void);
void test_board_alphax_4kgdi(void);
void test_board_alphax_gold(void);
void test_board_alphax_4chan_f7(void);
void test_board_alphax_8chan_f7(void);
void test_board_super_uaefi(void);
void test_board_uaefi_pro(void);
void test_board_hellen154hyundai_f7(void);
void test_board_microrusefi_f7(void);
void test_board_subaru_eg33(void);
void test_board_nucleo_f767(void);
void test_board_proteus_f7_tcu(void);

#endif
