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
void test_board_proteus_vr(void);
void test_etype(void);
void test_board_frankenso_na6(void);
void test_board_hellen_small_can_board(void);
void test_board_hellen_miata_nb2(void);
void test_board_hellen_miata_nb1(void);
void test_board_hellen_miata_na96(void);
void test_board_hellen_miata_na6(void);
void test_board_hellen_gm_e67(void);
void test_board_hellen88bmw(void);
void test_board_hellen81(void);
void test_board_hellen154hyundai(void);
void test_board_hellen128(void);
void test_board_hellen121vag(void);
void test_board_hellen121nissan(void);
void test_board_hellen_honda_k(void);
void test_board_hellen_112_17(void);
void test_board_hellen_alphax_8chan_reva(void);
void test_board_hellen_alphax_8chan(void);
void test_board_hellen_alphax_4chan(void);
void test_board_hellen_alphax_2chan(void);
void test_board_microrusefi_f4(void);
void test_board_microrusefi_legacy_f4(void);
void test_board_alphax_silver(void);
void test_board_alphax_silver_reva(void);
void test_board_uaefi121(void);
void test_board_uaefi(void);

#endif
