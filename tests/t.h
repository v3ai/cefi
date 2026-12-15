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
/* ce_tune_load of the two records (page 1, page 2), by length; a NULL record is none */
int t_tune_load(struct ce_cfg *c, const unsigned char *r1, size_t n1, const unsigned char *r2, size_t n2,
                void (*board)(struct ce_cfg *));
int t_load(struct ce_cfg *c, unsigned char *page, unsigned char *page2, int have,
           void (*board)(struct ce_cfg *));

/* Building a tune in a test (t_util.c): set the scalar field `name` to v in user units. It fails
   the test (and sets nothing) if v is out of the field's range or not exact at its scale, so a
   ported rusEFI test cannot silently run on a rounded value. t_setf_try is the same without
   the failure: 1 if set, else 0 with the reason in *why. */
void ce_test_setf(struct ce_cfg *c, const char *name, float v);
int  t_setf_try(struct ce_cfg *c, const char *name, float v, const char **why);
/* a tune whose every element is random within its limits (an F32 random and finite within
   its limits); seed is advanced */
void t_random_tune(struct ce_cfg *c, p_u32 *seed);

#define CHECK(c)            t_check((c) ? 1 : 0, #c, __FILE__, __LINE__)
#define EQ(got, want)       t_eq((long)(got), (long)(want), #got, __FILE__, __LINE__)
#define NEAR(got, want, tol) t_near((long)(got), (long)(want), (long)(tol), #got, __FILE__, __LINE__)

void test_math(void);
void test_fmath(void);
void test_tws(void);
void test_tcam(void);
void test_trigrf(void);
void test_twostroke(void);
void test_irpm(void);
void test_spinup(void);
void test_trigio(void);
void test_irpm(void);
void test_dtc(void);
void test_misfire(void);
void test_dspk(void);
void test_knockc(void);
void test_cfg(void);
void test_page2(void);
void test_fuel(void);
void test_trig(void);
void test_engine(void);
void test_ts(void);
void test_feat(void);
void test_rfuel(void);
void test_prot(void);
void test_fuel2(void);
void test_accel(void);
void test_log(void);
void test_tslog(void);
void test_wbf(void);
void test_sdcard(void);
void test_hpfp(void);
void test_gdi(void);
void test_pt2001(void);
void test_cancore(void);
void test_slcan(void);
void test_canio(void);
void test_cdash(void);
void test_cdev(void);
void test_cdash_engine(void);
void test_sent(void);
void test_drv_a(void);
void test_drv_b(void);
void test_accel2(void);
void test_sflash_wspi(void);
void test_stim(void);
void test_tle6240(void);
void test_mc33810(void);
void test_l9779(void);
void test_tcu(void);
void test_blt(void);
void test_bltmcu(void);
void test_board_miata(void);
void test_board_proteus(void);
void test_sens(void);
void test_sensw(void);
void test_mapavg(void);
void test_gear(void);
void test_tune(void);
void test_bit(void);
void test_rev(void);
void test_p4(void);
void test_store2(void);
void test_upgrade(void);
void test_f32(void);
void test_tab(void);
void test_gen(void);
void test_tune_fuzz(void);
void test_lua(void);
void test_lua_rf(void);
void test_engtest(void);
void test_fpid(void);
void test_boostx(void);
void test_vvtx(void);
void test_idlex(void);
void test_igx(void);
void test_fxdef(void);
void test_fxdef_prot(void);
void test_fxdef_f2(void);

/* float checks like googletest's (tests/t_f.c): FLT_EQ = EXPECT_FLOAT_EQ (4 ulps),
   FLT_NEAR = EXPECT_NEAR; both mix the value into the digest */
void tf_mix(float f);
void tf_eq(float got, float want, const char *what, const char *file, int line);
void tf_near(float got, float want, float tol, const char *what, const char *file, int line);
#define FLT_EQ(got, want)        tf_eq((got), (want), #got, __FILE__, __LINE__)
#define FLT_NEAR(got, want, tol) tf_near((got), (want), (tol), #got, __FILE__, __LINE__)
void test_cyl(void);
void test_etb(void);
void test_thrm(void);
void test_tle8888(void);
void test_tle9104(void);
void test_chips(void);
void test_act(void);
void test_tinymt(void);
void test_gpio(void);
void test_spichips(void);
void test_i2c(void);
void test_stepper(void);
void test_extdev(void);
void test_drvmisc(void);
void test_con(void);
void test_condiag(void);
void test_msc(void);
void test_bt(void);
void test_net(void);
void test_tsch(void);
void test_winc(void);
void test_board_proteus_vr(void);
void test_etype(void);
void test_etype_p2(void);
void test_board_frankenso_na6(void);
void test_board_hellen_small_can_board(void);
void test_board_hellen_miata_nb2(void);
void test_board_hellen_miata_nb1(void);
void test_board_hellen_miata_na96(void);
void test_board_hellen_miata_na6(void);
void test_board_hellen_gm_e67(void);
void test_board_hellen88bmw(void);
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
void test_board_proteus_h7(void);
void test_board_atlas(void);
void test_board_uaefi_h7(void);
void test_board_hellen81(void);
void test_h7(void);
void test_at32(void);
void test_board_f407(void);
void test_board_nucleo(void);
void test_board_f429d(void);
void test_board_at32(void);
void test_board_m74(void);
void test_adc(void);
void test_hwmisc(void);
void test_sensx(void);

#endif
