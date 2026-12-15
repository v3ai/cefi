/* main.c - test runner. Prints a digest of the engine outputs, so a host run and a
 * run on the target CPU (QEMU) can be compared byte for byte. */
#include "t.h"
#include "ce_math.h"

int t_fail = 0, t_pass = 0;
p_u32 t_digest = 0;

void t_check(int ok, const char *what, const char *file, int line)
{
    if (ok) {
        t_pass++;
        return;
    }
    t_fail++;
    printf("FAIL %s:%d: %s\n", file, line, what);
}

void t_eq(long got, long want, const char *what, const char *file, int line)
{
    if (got == want) {
        t_pass++;
        return;
    }
    t_fail++;
    printf("FAIL %s:%d: %s = %ld, want %ld\n", file, line, what, got, want);
}

void t_near(long got, long want, long tol, const char *what, const char *file, int line)
{
    long d = got > want ? got - want : want - got;
    if (d <= tol) {
        t_pass++;
        return;
    }
    t_fail++;
    printf("FAIL %s:%d: %s = %ld, want %ld +- %ld\n", file, line, what, got, want, tol);
}

void t_mix(const unsigned char *p, size_t n)
{
    t_digest = ce_crc32(t_digest, p, n);
}

void t_mix_u32(p_u32 v)
{
    unsigned char b[4];
    b[0] = (unsigned char)(v & 0xFFu);
    b[1] = (unsigned char)((v >> 8) & 0xFFu);
    b[2] = (unsigned char)((v >> 16) & 0xFFu);
    b[3] = (unsigned char)((v >> 24) & 0xFFu);
    t_mix(b, 4);
}

int main(void)
{
    test_math();
    test_fmath();
    test_tws();
    test_tcam();
    test_cfg();
    test_page2();
    test_tune();
    test_bit();
    test_rev();
    test_p4();
    test_store2();
    test_upgrade();
    test_f32();
    test_tab();
    test_gen();
    test_fuel();
    test_trig();
    test_engine();
    test_trigrf();
    test_twostroke();
    test_irpm();
    test_spinup();
    test_trigio();
    test_irpm();
    test_dtc();
    test_misfire();
    test_dspk();
    test_knockc();
    test_ts();
    test_feat();
    test_rfuel();
    test_prot();
    test_fuel2();
    test_accel();
    test_log();
    test_tslog();
    test_wbf();
    test_sdcard();
    test_hpfp();
    test_gdi();
    test_pt2001();
    test_cancore();
    test_slcan();
    test_canio();
    test_cdash();
    test_cdev();
    test_cdash_engine();
    test_sent();
    test_drv_a();
    test_drv_b();
    test_accel2();
    test_sflash_wspi();
    test_stim();
    test_tle6240();
    test_mc33810();
    test_l9779();
    test_tcu();
    test_blt();
    test_bltmcu();
    test_board_miata();
    test_board_proteus();
    test_sens();
    test_sensw();
    test_mapavg();
    test_gear();
    test_tune_fuzz();
    test_lua();
    test_lua_rf();
    test_engtest();
    test_fpid();
    test_boostx();
    test_vvtx();
    test_idlex();
    test_igx();
    test_fxdef();
    test_fxdef_prot();
    test_fxdef_f2();
    test_cyl();
    test_etb();
    test_thrm();
    test_tle8888();
    test_tle9104();
    test_chips();
    test_act();
    test_tinymt();
    test_gpio();
    test_spichips();
    test_i2c();
    test_stepper();
    test_extdev();
    test_drvmisc();
    test_con();
    test_condiag();
    test_msc();
    test_bt();
    test_net();
    test_tsch();
    test_winc();
    test_board_proteus_vr();
    test_etype();
    test_etype_p2();
    test_board_frankenso_na6();
    test_board_hellen_small_can_board();
    test_board_hellen_miata_nb2();
    test_board_hellen_miata_nb1();
    test_board_hellen_miata_na96();
    test_board_hellen_miata_na6();
    test_board_hellen_gm_e67();
    test_board_hellen88bmw();
    test_board_hellen154hyundai();
    test_board_hellen128();
    test_board_hellen121vag();
    test_board_hellen121nissan();
    test_board_hellen_honda_k();
    test_board_hellen_112_17();
    test_board_hellen_alphax_8chan_reva();
    test_board_hellen_alphax_8chan();
    test_board_hellen_alphax_4chan();
    test_board_hellen_alphax_2chan();
    test_board_microrusefi_f4();
    test_board_microrusefi_legacy_f4();
    test_board_alphax_silver();
    test_board_alphax_silver_reva();
    test_board_uaefi121();
    test_board_uaefi();
    test_f7();
    test_hbid();
    test_board_alphax_4kgdi();
    test_board_alphax_gold();
    test_board_alphax_4chan_f7();
    test_board_alphax_8chan_f7();
    test_board_super_uaefi();
    test_board_uaefi_pro();
    test_board_hellen154hyundai_f7();
    test_board_microrusefi_f7();
    test_board_subaru_eg33();
    test_board_nucleo_f767();
    test_board_proteus_f7_tcu();
    test_board_proteus_h7();
    test_board_atlas();
    test_board_uaefi_h7();
    test_board_hellen81();
    test_h7();
    test_at32();
    test_board_f407();
    test_board_nucleo();
    test_board_f429d();
    test_board_at32();
    test_board_m74();
    test_adc();
    test_hwmisc();
    test_sensx();
    printf("digest %08lx\n", (unsigned long)t_digest);
    printf("%d passed, %d failed\n", t_pass, t_fail);
    return t_fail ? 1 : 0;
}
