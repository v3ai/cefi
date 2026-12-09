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

/* the load helpers of the tests (test_page2.c): the tune as it was loaded from stored pages
   (the pages are given as records, T_HAVE_* say which exist), then both pages encoded back
   into the buffers, as the firmware's old load did */
#define T_HAVE_P1 1
#define T_HAVE_P2 2
struct ce_cfg;
int t_load(struct ce_cfg *c, unsigned char *page, unsigned char *page2, int have,
           void (*board)(struct ce_cfg *));

#define CHECK(c)            t_check((c) ? 1 : 0, #c, __FILE__, __LINE__)
#define EQ(got, want)       t_eq((long)(got), (long)(want), #got, __FILE__, __LINE__)
#define NEAR(got, want, tol) t_near((long)(got), (long)(want), (long)(tol), #got, __FILE__, __LINE__)

void test_math(void);
void test_fmath(void);
void test_tws(void);
void test_tcam(void);
void test_trigrf(void);
void test_cfg(void);
void test_page2(void);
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
void test_sens(void);
void test_sensw(void);
void test_tune(void);

#endif
