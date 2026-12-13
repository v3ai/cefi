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
    test_math(); printf("T test_math %08lx\n", (unsigned long)t_digest);
    test_fmath(); printf("T test_fmath %08lx\n", (unsigned long)t_digest);
    test_tws(); printf("T test_tws %08lx\n", (unsigned long)t_digest);
    test_tcam(); printf("T test_tcam %08lx\n", (unsigned long)t_digest);
    test_cfg(); printf("T test_cfg %08lx\n", (unsigned long)t_digest);
    test_page2(); printf("T test_page2 %08lx\n", (unsigned long)t_digest);
    test_tune(); printf("T test_tune %08lx\n", (unsigned long)t_digest);
    test_bit(); printf("T test_bit %08lx\n", (unsigned long)t_digest);
    test_rev(); printf("T test_rev %08lx\n", (unsigned long)t_digest);
    test_p4(); printf("T test_p4 %08lx\n", (unsigned long)t_digest);
    test_store2(); printf("T test_store2 %08lx\n", (unsigned long)t_digest);
    test_f32(); printf("T test_f32 %08lx\n", (unsigned long)t_digest);
    test_tab(); printf("T test_tab %08lx\n", (unsigned long)t_digest);
    test_gen(); printf("T test_gen %08lx\n", (unsigned long)t_digest);
    test_fuel(); printf("T test_fuel %08lx\n", (unsigned long)t_digest);
    test_trig(); printf("T test_trig %08lx\n", (unsigned long)t_digest);
    test_engine(); printf("T test_engine %08lx\n", (unsigned long)t_digest);
    test_trigrf(); printf("T test_trigrf %08lx\n", (unsigned long)t_digest);
    test_twostroke(); printf("T test_twostroke %08lx\n", (unsigned long)t_digest);
    test_trigio(); printf("T test_trigio %08lx\n", (unsigned long)t_digest);
    test_irpm(); printf("T test_irpm %08lx\n", (unsigned long)t_digest);
    test_dtc(); printf("T test_dtc %08lx\n", (unsigned long)t_digest);
    test_misfire(); printf("T test_misfire %08lx\n", (unsigned long)t_digest);
    test_dspk(); printf("T test_dspk %08lx\n", (unsigned long)t_digest);
    test_knockc(); printf("T test_knockc %08lx\n", (unsigned long)t_digest);
    test_ts(); printf("T test_ts %08lx\n", (unsigned long)t_digest);
    test_feat(); printf("T test_feat %08lx\n", (unsigned long)t_digest);
    test_rfuel(); printf("T test_rfuel %08lx\n", (unsigned long)t_digest);
    test_prot(); printf("T test_prot %08lx\n", (unsigned long)t_digest);
    test_fuel2(); printf("T test_fuel2 %08lx\n", (unsigned long)t_digest);
    test_accel(); printf("T test_accel %08lx\n", (unsigned long)t_digest);
    test_log(); printf("T test_log %08lx\n", (unsigned long)t_digest);
    test_tslog(); printf("T test_tslog %08lx\n", (unsigned long)t_digest);
    test_wbf(); printf("T test_wbf %08lx\n", (unsigned long)t_digest);
    test_sdcard(); printf("T test_sdcard %08lx\n", (unsigned long)t_digest);
    test_hpfp(); printf("T test_hpfp %08lx\n", (unsigned long)t_digest);
    test_gdi(); printf("T test_gdi %08lx\n", (unsigned long)t_digest);
    test_pt2001(); printf("T test_pt2001 %08lx\n", (unsigned long)t_digest);
    test_cancore(); printf("T test_cancore %08lx\n", (unsigned long)t_digest);
    test_slcan(); printf("T test_slcan %08lx\n", (unsigned long)t_digest);
    test_canio(); printf("T test_canio %08lx\n", (unsigned long)t_digest);
    test_cdash(); printf("T test_cdash %08lx\n", (unsigned long)t_digest);
    test_cdev(); printf("T test_cdev %08lx\n", (unsigned long)t_digest);
    test_cdash_engine(); printf("T test_cdash_engine %08lx\n", (unsigned long)t_digest);
    test_stim(); printf("T test_stim %08lx\n", (unsigned long)t_digest);
    test_tle6240(); printf("T test_tle6240 %08lx\n", (unsigned long)t_digest);
    test_mc33810(); printf("T test_mc33810 %08lx\n", (unsigned long)t_digest);
    test_l9779(); printf("T test_l9779 %08lx\n", (unsigned long)t_digest);
    test_tcu(); printf("T test_tcu %08lx\n", (unsigned long)t_digest);
    test_board_miata(); printf("T test_board_miata %08lx\n", (unsigned long)t_digest);
    test_board_proteus(); printf("T test_board_proteus %08lx\n", (unsigned long)t_digest);
    test_sens(); printf("T test_sens %08lx\n", (unsigned long)t_digest);
    test_sensw(); printf("T test_sensw %08lx\n", (unsigned long)t_digest);
    test_mapavg(); printf("T test_mapavg %08lx\n", (unsigned long)t_digest);
    test_gear(); printf("T test_gear %08lx\n", (unsigned long)t_digest);
    test_tune_fuzz(); printf("T test_tune_fuzz %08lx\n", (unsigned long)t_digest);
    test_lua(); printf("T test_lua %08lx\n", (unsigned long)t_digest);
    test_lua_rf(); printf("T test_lua_rf %08lx\n", (unsigned long)t_digest);
    test_engtest(); printf("T test_engtest %08lx\n", (unsigned long)t_digest);
    test_fpid(); printf("T test_fpid %08lx\n", (unsigned long)t_digest);
    test_boostx(); printf("T test_boostx %08lx\n", (unsigned long)t_digest);
    test_vvtx(); printf("T test_vvtx %08lx\n", (unsigned long)t_digest);
    test_idlex(); printf("T test_idlex %08lx\n", (unsigned long)t_digest);
    test_igx(); printf("T test_igx %08lx\n", (unsigned long)t_digest);
    test_fxdef(); printf("T test_fxdef %08lx\n", (unsigned long)t_digest);
    test_fxdef_prot(); printf("T test_fxdef_prot %08lx\n", (unsigned long)t_digest);
    test_fxdef_f2(); printf("T test_fxdef_f2 %08lx\n", (unsigned long)t_digest);
    test_cyl(); printf("T test_cyl %08lx\n", (unsigned long)t_digest);
    test_etb(); printf("T test_etb %08lx\n", (unsigned long)t_digest);
    test_thrm(); printf("T test_thrm %08lx\n", (unsigned long)t_digest);
    test_tle8888(); printf("T test_tle8888 %08lx\n", (unsigned long)t_digest);
    test_tle9104(); printf("T test_tle9104 %08lx\n", (unsigned long)t_digest);
    test_chips(); printf("T test_chips %08lx\n", (unsigned long)t_digest);
    test_act(); printf("T test_act %08lx\n", (unsigned long)t_digest);
    test_tinymt(); printf("T test_tinymt %08lx\n", (unsigned long)t_digest);
    printf("digest %08lx\n", (unsigned long)t_digest);
    printf("%d passed, %d failed\n", t_pass, t_fail);
    return t_fail ? 1 : 0;
}
