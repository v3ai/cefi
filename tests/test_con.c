/* test_con.c - the text console: string helpers, command registry, set/get, the text
 * logging central. Numbers and cases are rusEFI's own (4185dc5):
 *   unit_tests/tests/test_util.cpp        misc.testConsoleLogic, testMisc (atoff)
 *   libfirmware util efistringutil.h      the safe_atoi static_asserts
 *   unit_tests/tests/test_logging_central.cpp, test_log_buffer.cpp
 * rusEFI's tests were run on the rusEFI tree (unit_tests/build/rusefi_test) and pass there. */
#include <string.h>
#include "t.h"
#include "ce_con.h"
#include "ce_str.h"
#include "ce_logc.h"
#include "ce_fmath.h"
#include "ce_version.h"

#define PFX CE_LOGC_PROTOCOL_MSG CE_LOGC_DELIMITER

/* ---- strings ---- */
static long atoi_t(const char *s, int mode, p_s32 *v)
{
    return ce_atoi_mode(s, v, mode);
}

static void test_strings(void)
{
    p_s32 v = 0;
    float f = 0.0f;
    p_bool nan = P_FALSE;
    char buf[80];
    int n;

    /* efistringutil.h static_asserts (the error codes are the Test-mode values) */
    EQ(atoi_t(NULL, CE_ATOI_ALLOW_NULL, &v), CE_ATOI_BAD_STRING);
    EQ(atoi_t("", CE_ATOI_ALLOW_NULL, &v), CE_ATOI_BAD_STRING);
    EQ(atoi_t("a123", CE_ATOI_ALLOW_NULL, &v), CE_ATOI_NO_DIGITS);
    EQ(atoi_t("-a123", CE_ATOI_ALLOW_NULL, &v), CE_ATOI_NO_DIGIT_AFTER_SIGN);
    EQ(atoi_t("- 123", CE_ATOI_ALLOW_NULL, &v), CE_ATOI_NO_DIGIT_AFTER_SIGN);
    EQ(atoi_t(" + 123", CE_ATOI_ALLOW_NULL, &v), CE_ATOI_NO_DIGIT_AFTER_SIGN);
    EQ(atoi_t("1234567", CE_ATOI_ALLOW_NULL, &v), CE_ATOI_OK);
    EQ(v, 1234567L);
    EQ(atoi_t("  -1234567890", CE_ATOI_ALLOW_NULL, &v), CE_ATOI_OK);
    EQ(v, -1234567890L);
    EQ(atoi_t("  +1234567890", CE_ATOI_ALLOW_NULL, &v), CE_ATOI_OK);
    EQ(v, 1234567890L);
    EQ(atoi_t("  -1234567890 ", CE_ATOI_ALLOW_NULL, &v), CE_ATOI_TRAILING);
    EQ(atoi_t("  -1234567890 ", CE_ATOI_ALLOW_WS, &v), CE_ATOI_OK);
    EQ(v, -1234567890L);
    EQ(atoi_t("+ 42", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_NO_DIGIT_AFTER_SIGN);
    EQ(atoi_t("       ", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_TOO_MUCH_WS);
    EQ(atoi_t("       123", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_TOO_MUCH_WS);
    EQ(atoi_t("     ", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_NO_DATA);
    EQ(atoi_t("+", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_NO_DIGIT_AFTER_SIGN);
    EQ(atoi_t("-", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_NO_DIGIT_AFTER_SIGN);
    EQ(atoi_t("12345678901", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_TOO_MUCH_DIGITS);
    EQ(atoi_t("111111111111111", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_TOO_MUCH_DIGITS);
    EQ(atoi_t("2147483647", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OK);
    EQ(v, 2147483647L);
    EQ(atoi_t("00000000000000000002147483647", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OK);
    EQ(v, 2147483647L);
    EQ(atoi_t("+00000000000000000002147483647", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OK);
    EQ(v, 2147483647L);
    EQ(atoi_t("2147483648", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OVERFLOW_DIGIT);
    EQ(atoi_t("2147483657", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OVERFLOW_RANK);
    EQ(atoi_t("99999999999999999", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OVERFLOW_RANK);
    EQ(atoi_t("-2147483648", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OK);
    CHECK(v == -2147483647L - 1L);
    EQ(atoi_t("-00000000000000000002147483648", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OK);
    CHECK(v == -2147483647L - 1L);
    EQ(atoi_t("-2147483649", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OVERFLOW_DIGIT);
    EQ(atoi_t("-2147483658", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OVERFLOW_RANK);
    EQ(atoi_t("-99999999999999999", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OVERFLOW_RANK);
    EQ(atoi_t("+0", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OK);
    EQ(v, 0);
    EQ(atoi_t("-0", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OK);
    EQ(atoi_t(" 0 ", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OK);
    EQ(atoi_t("0 ", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OK);
    EQ(atoi_t("123abc", CE_ATOI_ALLOW_WS, &v), CE_ATOI_TRAILING_NON_WS);
    EQ(atoi_t("123abc", CE_ATOI_ALLOW_NULL, &v), CE_ATOI_TRAILING);
    EQ(atoi_t("123abc", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OK);
    EQ(v, 123);
    EQ(atoi_t("     42", CE_ATOI_ALLOW_ALL, &v), CE_ATOI_OK);      /* 5 blanks are allowed */
    EQ(v, 42);

    /* test_util.cpp testMisc: atoff */
    CHECK(ce_atof("1.0", &f, &nan));
    NEAR((long)(f * 10000.0f + 0.5f), 10000L, 0);
    CHECK(!ce_atof("nan", &f, &nan) && nan);
    CHECK(!ce_atof("N", &f, &nan) && nan);
    CHECK(ce_atof("-1.5", &f, NULL));
    CHECK(f < -1.49f && f > -1.51f);              /* rusEFI gives -0.5 here */
    CHECK(ce_atof("-0.25", &f, NULL));
    CHECK(f < -0.24f && f > -0.26f);
    CHECK(!ce_atof("abc", &f, &nan) && !nan);

    CHECK(ce_str_equal("echo", "echo"));
    CHECK(!ce_str_equal("echo", "Echo"));
    CHECK(ce_str_equal_ci("echo", "ECHO"));
    EQ(ce_index_of("he ha", ' ', 100), 2);
    EQ(ce_index_of("hello", 'x', 100), -1);

    /* snprintf */
    n = ce_snprintf(buf, sizeof(buf), "%d|%5d|%-5d|%05d|%u|%x|%08lx|%X|%c|%s|%%", -42, 42, 42, 42,
                    4000000000u, 255u, 3735928559ul, 255u, 'z', "str");
    CHECK(strcmp(buf, "-42|   42|42   |00042|4000000000|ff|deadbeef|FF|z|str|%") == 0);
    EQ(n, (long)strlen(buf));
    n = ce_snprintf(buf, 8, "%s", "0123456789");
    EQ(n, 10);                                    /* the length it would have had */
    CHECK(strcmp(buf, "0123456") == 0);
    n = ce_snprintf(buf, sizeof(buf), "%ld %lu", -2147483647L - 1L, 4294967295ul);
    CHECK(strcmp(buf, "-2147483648 4294967295") == 0);
    (void)ce_fmt_fixed(buf, sizeof(buf), 12.345f, 2);
    CHECK(strcmp(buf, "12.35") == 0 || strcmp(buf, "12.34") == 0);
    (void)ce_fmt_fixed(buf, sizeof(buf), -0.5f, 1);
    CHECK(strcmp(buf, "-0.5") == 0);
    (void)ce_fmt_fixed(buf, sizeof(buf), 7.0f, 0);
    CHECK(strcmp(buf, "7") == 0);
    (void)ce_fmt_fixed(buf, sizeof(buf), 0.004f, 2);
    CHECK(strcmp(buf, "0.00") == 0);
    (void)ce_fmt_fixed(buf, sizeof(buf), 3000.0f, 6);
    CHECK(strcmp(buf, "3000.000000") == 0);
    (void)ce_fmt_fixed(buf, sizeof(buf), 1999999.0f, 6);
    CHECK(strcmp(buf, "1999999.000000") == 0);
    (void)ce_fmt_fixed(buf, sizeof(buf), 0.9999999f, 6);
    CHECK(strcmp(buf, "1.000000") == 0);                    /* the fraction carries into the integer part */
    (void)ce_fmt_fixed(buf, sizeof(buf), -0.0000001f, 6);
    CHECK(strcmp(buf, "0.000000") == 0);                    /* no minus sign on a zero */
    (void)ce_fmt_fixed(buf, sizeof(buf), 2500000.0f, 2);
    CHECK(strcmp(buf, "big") == 0);
}

/* ---- the console ---- */
static char lines[40][CE_LOGC_LINE];
static int nlines;
static p_s32 last_i, last_i2;
static float f1, f2, f3;
static char s1[24], s3[24];
static int called;

static void sink(void *ctx, const char *line)
{
    (void)ctx;
    if (nlines < 40)
        (void)ce_snprintf(lines[nlines++], CE_LOGC_LINE, "%s", line);
}

static int has_line(const char *text)
{
    int i;
    for (i = 0; i < nlines; i++)
        if (strcmp(lines[i], text) == 0)
            return 1;
    return 0;
}

static void on_i(ce_con *c, p_s32 v)
{
    (void)c;
    last_i = v;
}

static void on_ii(ce_con *c, p_s32 a, p_s32 b)
{
    (void)c;
    last_i = a;
    last_i2 = b;
}

static void on_fff(ce_con *c, float a, float b, float d)
{
    (void)c;
    f1 = a;
    f2 = b;
    f3 = d;
}

static void on_sss(ce_con *c, const char *a, const char *b, const char *d)
{
    (void)c;
    (void)b;
    (void)ce_snprintf(s1, sizeof(s1), "%s", a);
    (void)ce_snprintf(s3, sizeof(s3), "%s", d);
}

static void on_0(ce_con *c)
{
    (void)c;
    called++;
}

static void on_nan(ce_con *c, float v)
{
    called = c->nan_arg ? 100 : 1;
    f1 = v;
}

static void on_if(ce_con *c, p_s32 a, float b)
{
    (void)c;
    last_i = a;
    f1 = b;
}

static ce_con con;
static ce_logc lg;

static void test_registry(void)
{
    char buffer[300];
    nlines = 0;
    ce_logc_init(&lg);
    ce_con_init(&con, &lg, sink, NULL);
    ce_con_reset(&con);

    /* testConsoleLogic */
    ce_con_help(&con);
    EQ(ce_con_find_end_of_token("he ha"), 2);
    EQ(ce_con_find_end_of_token("\"hee\" ha"), 5);
    EQ(ce_con_find_end_of_token("\"h e\" ha"), 5);
    strcpy(buffer, "echo");
    CHECK(ce_str_equal("echo", ce_con_unquote(buffer)));
    strcpy(buffer, "\"echo\"");
    CHECK(ce_str_equal("echo", ce_con_unquote(buffer)));
    EQ(ce_con_token_length("sdasdafas asd"), 9);
    EQ(ce_con_token_length("1234567890 x"), 10);

    nlines = 0;
    EQ(ce_con_line(&con, "sdasdafasd asd"), -1);       /* an unknown command is handled */
    CHECK(has_line("unknown command [sdasdafasd asd]"));
    CHECK(has_line("failed to handle command [sdasdafasd asd]"));

    CHECK(ce_con_add_i(&con, "echoi", on_i));
    EQ(ce_con_line(&con, "echoi 239"), 0);
    EQ(last_i, 239);
    EQ(ce_con_line(&con, "echoi  240"), 0);              /* two spaces */
    EQ(last_i, 240);
    CHECK(has_line("confirmation_echoi  240:10"));
    EQ(ce_con_line(&con, "echoi"), -1);                  /* argument count */
    CHECK(has_line("Incorrect argument count 0, expected 1"));
    EQ(ce_con_line(&con, "echoi abc"), -1);
    CHECK(has_line("not an integer [abc]"));
    EQ(last_i, 240);

    CHECK(ce_con_add_ii(&con, "echoii", on_ii));
    EQ(ce_con_line(&con, "echoii 22 239"), 0);
    EQ(last_i, 22);
    EQ(last_i2, 239);
    EQ(ce_con_line(&con, "echoii   21   220"), 0);       /* three spaces */
    EQ(last_i, 21);
    EQ(last_i2, 220);

    CHECK(ce_con_add_sss(&con, "echosss", on_sss));
    EQ(ce_con_line(&con, "echosss 111 222 333"), 0);
    CHECK(strcmp(s1, "111") == 0 && strcmp(s3, "333") == 0);
    EQ(ce_con_line(&con, "echosss \" 1\" 222 333"), 0);
    CHECK(strcmp(s1, "\" 1\"") == 0);                    /* the quotes stay on the argument */
    EQ(ce_con_line(&con, "echosss \" 1 222 333"), -1);   /* an open quote */

    CHECK(ce_con_add_fff(&con, "echofff", on_fff));
    EQ(ce_con_line(&con, "echofff 1.0 2 00003.0"), 0);
    NEAR((long)(f1 * 1000.0f), 1000, 0);
    NEAR((long)(f2 * 1000.0f), 2000, 0);
    NEAR((long)(f3 * 1000.0f), 3000, 0);
    EQ(ce_con_line(&con, "echofff 1.0 nan 3"), -1);
    CHECK(has_line("invalid float [nan]"));

    CHECK(ce_con_add_nanf(&con, "echonan", on_nan));
    EQ(ce_con_line(&con, "echonan nan"), 0);
    EQ(called, 100);
    EQ(ce_con_line(&con, "echonan 2.5"), 0);
    EQ(called, 1);
    CHECK(ce_con_add_if(&con, "echoif", on_if));
    EQ(ce_con_line(&con, "echoif 7 -2.5"), 0);
    EQ(last_i, 7);
    CHECK(f1 < -2.49f && f1 > -2.51f);

    /* registry errors: upper case, duplicate */
    CHECK(!ce_con_add(&con, "Echo", on_0));
    CHECK(!ce_con_add_i(&con, "echoi", on_i));
    EQ(con.add_errors, 2);
    CHECK(ce_con_add(&con, "zero", on_0));
    EQ(ce_con_line(&con, "zero extra"), -1);
    EQ(ce_con_line(&con, "   "), -1);
    CHECK(has_line("invalid input"));
    {
        char longline[CE_CON_MAX_LINE + 20];
        memset(longline, 'a', sizeof(longline));
        longline[sizeof(longline) - 1] = '\0';
        EQ(ce_con_line(&con, longline), -1);
        CHECK(has_line("Long line?"));
    }
    EQ(ce_con_line(&con, NULL), -1);
    ce_con_help(&con);
    CHECK(has_line("  echoi: 1 parameters"));
    CHECK(has_line("  echofff: 3 parameters"));
    ce_con_reset(&con);
    EQ(con.nactions, 0);
    t_mix_u32((p_u32)nlines);
}

static ce_cfg cfg;
static ce_tune tune;
static int burns, resets;

static int h_burn(void *ctx)
{
    (void)ctx;
    return ++burns > 2 ? -1 : 0;
}

static void h_reset(void *ctx)
{
    (void)ctx;
    resets++;
}

/* the byte TunerStudio reads back for a field of page 1: a held value included */
static int page1_byte(int off)
{
    unsigned char b[1];
    ce_tune_read(&tune, CE_PG_SET1, (size_t)off, b, 1);
    return (int)b[0];
}

static void test_settings(void)
{
    ce_con_hooks h;
    float v = 0.0f;
    const ce_field *fld;
    char want[CE_LOGC_LINE];
    int i, k;
    p_u32 live;

    nlines = 0;
    ce_cfg_defaults(&cfg);
    ce_tune_init(&tune, &cfg);
    ce_logc_init(&lg);
    ce_con_init(&con, &lg, sink, NULL);
    memset(&h, 0, sizeof(h));
    h.burn = h_burn;
    h.reset = h_reset;
    ce_con_set_hooks(&con, &h);
    CHECK(!ce_con_get_value(&con, "displacement_cc", &v));      /* no tune yet */
    EQ(ce_con_set_value(&con, "displacement_cc", 1.0f), CE_TUNE_REFUSED);
    EQ(ce_con_line(&con, "unknown"), -1);
    ce_con_set_tune(&con, &tune);
    ce_con_add_standard(&con);
    EQ(con.add_errors, 0);

    /* get/set by name, in the field's units; clamped to the field's limits */
    con.ms = 100u;
    CHECK(ce_con_get_value(&con, "displacement_cc", &v));
    CHECK(v > 1000.0f);
    live = tune.live_ver;
    EQ(ce_con_line(&con, "set displacement_cc 1840"), 0);
    CHECK(ce_con_get_value(&con, "DISPLACEMENT_CC", &v));     /* case insensitive */
    NEAR((long)v, 1840, 0);
    EQ(tune.live_ver, live + 1u);                             /* the engine runs on it, as on a TunerStudio write */
    EQ(cfg.displacement_cc, 1840);
    EQ(ce_con_line(&con, "get displacement_cc"), 0);
    CHECK(has_line("displacement_cc value: 1840.00"));
    CHECK(has_line("Settings: applying [displacement_cc][1840.00]"));
    EQ(ce_con_line(&con, "set trigger_offset -12.5"), 0);     /* scale 0.1, S16 */
    CHECK(ce_con_get_value(&con, "trigger_offset", &v));
    CHECK(v < -12.4f && v > -12.6f);
    EQ(cfg.trigger_offset, -125);
    EQ(ce_con_line(&con, "set warningPeriod 300"), 0);        /* page 2: the field's limit 0..60 */
    CHECK(ce_con_get_value(&con, "warningperiod", &v));       /* rusEFI's names in any case */
    NEAR((long)v, 60, 0);
    EQ(ce_con_line(&con, "set warningPeriod -4"), 0);
    EQ(cfg.warningPeriod, 0);

    /* a restart field: clamped (1..12), held until the engine is stopped, and the burn with it */
    k = cfg.cylinders;
    EQ(k, 4);
    EQ(ce_con_line(&con, "set cylinders 300"), 0);
    CHECK(has_line("cylinders: held, applied when the engine is stopped"));
    EQ(page1_byte(2), 12);
    EQ(cfg.cylinders, k);
    CHECK(ce_tune_burn_check(&tune) != NULL);
    EQ(ce_con_line(&con, "set cylinders -4"), 0);
    EQ(page1_byte(2), 1);
    EQ(ce_tune_tick(&tune, 200u, 0), CE_TUNE_IDLE);           /* running: still held */
    EQ(cfg.cylinders, k);
    EQ(ce_con_line(&con, "set cylinders 4"), 0);              /* what it was: nothing to hold any more */
    EQ(page1_byte(2), 4);
    CHECK(ce_tune_burn_check(&tune) == NULL);

    nlines = 0;
    EQ(ce_con_line(&con, "get no_such_field"), 0);
    CHECK(has_line("Invalid Parameter: no_such_field"));
    EQ(ce_con_line(&con, "set no_such_field 3"), 0);
    EQ(ce_con_line(&con, "set cylinders x"), 0);
    CHECK(has_line("invalid float [x]"));
    EQ(ce_con_line(&con, "set tune2_rev 1"), 0);              /* the stamps are nobody's to write */
    CHECK(has_line("Invalid Parameter: tune2_rev"));

    /* the other stored types: F32, BIT, U32, S08 */
    EQ(ce_con_line(&con, "set dynoCarGearRatio 1.16"), 0);
    CHECK(cfg.dynoCarGearRatio > 1.1599f && cfg.dynoCarGearRatio < 1.1601f);
    EQ(ce_con_line(&con, "set dynoCarGearRatio 11"), 0);      /* 0..10 */
    CHECK(cfg.dynoCarGearRatio > 9.999f && cfg.dynoCarGearRatio < 10.001f);
    EQ(ce_con_line(&con, "get dynoCarGearRatio"), 0);
    CHECK(has_line("dynoCarGearRatio value: 10.000"));        /* the field's 3 decimals */
    EQ(ce_con_line(&con, "set rethrowHardFault 1"), 0);
    CHECK(CE_B(&cfg, rethrowHardFault));
    EQ(ce_con_line(&con, "set rethrowHardFault 0"), 0);
    CHECK(!CE_B(&cfg, rethrowHardFault));
    EQ(ce_con_line(&con, "set engineChartSize 239"), 0);
    EQ(cfg.engineChartSize, 239);
    EQ(ce_con_line(&con, "set dynoSaeTemperatureC -100"), 0); /* -80..80 */
    EQ(cfg.dynoSaeTemperatureC, -80);

    /* arrays: one element, then the whole table */
    k = ce_tune_find("ve");
    CHECK(k >= 0);
    fld = &ce_cfg_fields[k];
    (void)ce_snprintf(want, sizeof(want), "set %s[3] 5", fld->name);
    EQ(ce_con_line(&con, want), 0);
    EQ(cfg.ve[3], 50);
    (void)ce_snprintf(want, sizeof(want), "%s[3]", fld->name);
    CHECK(ce_con_get_value(&con, want, &v));
    NEAR((long)(v + 0.5f), 5, 0);
    (void)ce_snprintf(want, sizeof(want), "%s[%d]", fld->name, fld->rows * fld->cols);
    CHECK(!ce_con_get_value(&con, want, &v));               /* past the end */
    CHECK(!ce_con_get_value(&con, "ve", &v));               /* a table needs an index */
    CHECK(!ce_con_get_value(&con, "displacement_cc[0]", &v));
    (void)ce_snprintf(want, sizeof(want), "set_table %s 4", fld->name);
    EQ(ce_con_line(&con, want), 0);
    CHECK(has_line("Settings: applying [ve] to 256 values"));
    for (i = 0; i < fld->rows * fld->cols; i++)
        EQ(cfg.ve[i], 40);
    EQ(ce_con_line(&con, "set_table displacement_cc 4"), 0);
    CHECK(has_line("Invalid Parameter: displacement_cc"));

    /* showconfig lists the scalars: what the log has room for, and on as it is read */
    ce_logc_init(&lg);
    nlines = 0;
    EQ(ce_con_line(&con, "showconfig"), 0);
    CHECK(nlines >= 30);                                    /* the sink keeps the first 40 lines */
    CHECK(has_line("displacement_cc=1840 cc"));
    CHECK(con.show_at > 0);
    for (i = 0; i < 200 && con.show_at >= 0; i++) {
        while (ce_logc_pending(&lg) > 0u)
            (void)ce_logc_drain(&lg, (unsigned char *)want, sizeof(want), sizeof(want));
        ce_con_poll(&con);
    }
    EQ(con.show_at, -1);                                    /* all of it came out */
    EQ(lg.dropped, 0);
    ce_logc_init(&lg);

    /* the other standard commands */
    nlines = 0;
    EQ(ce_con_line(&con, "hello"), 0);
    CHECK(has_line("*** " "cefi " CE_VERSION));
    EQ(ce_con_line(&con, "echo 42"), 0);
    CHECK(has_line("got value: 42"));
    EQ(ce_con_line(&con, "test"), 0);
    EQ(ce_con_line(&con, "reset"), 0);
    EQ(resets, 1);
    EQ(ce_con_line(&con, "writeconfig"), 0);
    CHECK(has_line("writeconfig done"));
    EQ(ce_con_line(&con, "writeconfig"), 0);
    EQ(ce_con_line(&con, "writeconfig"), 0);
    CHECK(has_line("writeconfig failed"));
    EQ(ce_con_line(&con, "hard_fault"), 0);
    CHECK(has_line("hard_fault: not available"));
    EQ(ce_con_line(&con, "bootloader"), 0);
    CHECK(has_line("bootloader: not available"));
    t_mix_u32((p_u32)burns);
    EQ(burns, 3);
}

/* ---- logging central (test_logging_central.cpp, test_log_buffer.cpp) ---- */
static unsigned char pkt[2048];

static size_t send_all(char *out, size_t cap, size_t threshold)
{
    size_t n = ce_logc_drain(&lg, pkt, sizeof(pkt), threshold);
    if (n >= cap)
        n = cap - 1;
    memcpy(out, pkt, n);
    out[n] = '\0';
    return n;
}

typedef struct owned {
    ce_logc_buf b;
    char text[600];
    int free_count;
} owned;

static void owned_release(void *owner, ce_logc_buf *b)
{
    (void)b;
    ((owned *)owner)->free_count++;
}

static void owned_fill(owned *o, const char *text)
{
    o->b.data = o->text;
    o->b.len = strlen(text);
    o->b.release = owned_release;
    o->b.owner = o;
    memcpy(o->text, text, o->b.len);
    o->free_count = 0;
}

static void test_logcentral(void)
{
    static char out[2048];
    char longtext[600];
    char buffer[16];
    size_t n, total = 0;
    int i, round;
    owned o1, o2, o3;

    /* terminateLogLine */
    memset(buffer, 'A', 15);
    buffer[15] = '\0';
    EQ(ce_logc_terminate(buffer, sizeof(buffer), 100), 15);
    CHECK(buffer[14] == '`' && buffer[15] == '\0');
    EQ(strlen(buffer), 15);
    strcpy(buffer, "abc`");
    EQ(ce_logc_terminate(buffer, sizeof(buffer), 4), 4);
    CHECK(strcmp(buffer, "abc`") == 0);
    memset(buffer, 'A', 14);
    buffer[14] = '`';
    buffer[15] = '\0';
    EQ(ce_logc_terminate(buffer, sizeof(buffer), 15), 15);
    CHECK(buffer[14] == '`' && buffer[13] == 'A' && buffer[15] == '\0');

    ce_logc_init(&lg);
    EQ(send_all(out, sizeof(out), 1000), 0);                   /* emptyQueueSendsEmptyPacket */

    ce_logc_printf(&lg, "hello %d %s", 42, "world");            /* efiPrintfAddsFraming */
    send_all(out, sizeof(out), 1000);
    CHECK(strcmp(out, PFX "hello 42 world" CE_LOGC_DELIMITER) == 0);
    EQ(send_all(out, sizeof(out), 1000), 0);                   /* the line was consumed */

    ce_logc_raw(&lg, "raw%c%u", '-', 7u);                       /* efiPrintfInternalRawFormat */
    send_all(out, sizeof(out), 1000);
    CHECK(strcmp(out, "raw-7") == 0);

    ce_logc_printf(&lg, "first");                               /* linesAreConsolidatedInOrder */
    ce_logc_printf(&lg, "second");
    ce_logc_printf(&lg, "third");
    send_all(out, sizeof(out), 1000);
    CHECK(strcmp(out, PFX "first`" PFX "second`" PFX "third`") == 0);

    ce_logc_raw(&lg, "a\tb\r\nc\x01" "d");                      /* nonPrintableCharsReplacedWithSpace */
    send_all(out, sizeof(out), 1000);
    CHECK(strcmp(out, "a b  c d") == 0);

    memset(longtext, 'x', 500);                                /* longLineTruncatedKeepsDelimiter */
    longtext[500] = '\0';
    ce_logc_printf(&lg, "%s", longtext);
    n = send_all(out, sizeof(out), 1000);
    EQ(n, CE_LOGC_LINE - 1);
    CHECK(strncmp(out, PFX "xxx", 7) == 0);
    CHECK(out[n - 1] == '`' && out[n - 2] == 'x');

    for (i = 0; i < CE_LOGC_PACKET + 4; i++)                    /* atMostSixteenBuffersPerPacket */
        ce_logc_raw(&lg, "%c", 'a' + i);
    send_all(out, sizeof(out), 1000);
    CHECK(strcmp(out, "abcdefghijklmnop") == 0);
    send_all(out, sizeof(out), 1000);
    CHECK(strcmp(out, "qrst") == 0);
    EQ(send_all(out, sizeof(out), 1000), 0);

    /* packetSizeThreshold / Exact: scratchBuffer_SIZE is the threshold; here 500 */
    memset(longtext, 'y', 499);
    longtext[499] = '\0';
    owned_fill(&o1, longtext);
    owned_fill(&o2, "zz");
    owned_fill(&o3, "later");
    CHECK(ce_logc_post(&lg, &o1.b));
    CHECK(ce_logc_post(&lg, &o2.b));
    CHECK(ce_logc_post(&lg, &o3.b));
    send_all(out, sizeof(out), 500);
    CHECK(strlen(out) == 501 && strcmp(out + 499, "zz") == 0);
    EQ(o1.free_count, 1);
    EQ(o2.free_count, 1);
    EQ(o3.free_count, 0);
    send_all(out, sizeof(out), 500);
    CHECK(strcmp(out, "later") == 0);
    EQ(o3.free_count, 1);
    EQ(send_all(out, sizeof(out), 500), 0);
    owned_fill(&o2, "z");                                      /* the exact threshold */
    owned_fill(&o3, "later");
    CHECK(ce_logc_post(&lg, &o1.b));
    CHECK(ce_logc_post(&lg, &o2.b));
    CHECK(ce_logc_post(&lg, &o3.b));
    send_all(out, sizeof(out), 500);
    CHECK(strlen(out) == 500);
    EQ(o3.free_count, 0);
    send_all(out, sizeof(out), 500);
    EQ(o3.free_count, 1);

    /* linesDroppedWhenPoolExhausted */
    ce_logc_init(&lg);
    for (i = 0; i < CE_LOGC_LINES + 10; i++)
        ce_logc_raw(&lg, "%c", 'A' + (i % 26));
    EQ(lg.dropped, 10);
    for (i = 0; i < 10; i++)
        total += ce_logc_drain(&lg, pkt, sizeof(pkt), 1000);
    EQ(total, CE_LOGC_LINES);

    /* sentBuffersAreReleased: several times the pool size */
    ce_logc_init(&lg);
    for (round = 0; round < 5; round++) {
        total = 0;
        for (i = 0; i < CE_LOGC_LINES; i++)
            ce_logc_raw(&lg, "z");
        for (i = 0; i < CE_LOGC_LINES / CE_LOGC_PACKET; i++)
            total += ce_logc_drain(&lg, pkt, sizeof(pkt), 1000);
        EQ(total, CE_LOGC_LINES);
        EQ(ce_logc_drain(&lg, pkt, sizeof(pkt), 1000), 0);
    }

    /* externalBufferSentAndFreed, externalBufferSendsUsedBytesOnly */
    ce_logc_init(&lg);
    owned_fill(&o1, "sniffer data");
    ce_logc_printf(&lg, "before");
    CHECK(ce_logc_post(&lg, &o1.b));
    ce_logc_printf(&lg, "after");
    EQ(o1.free_count, 0);
    send_all(out, sizeof(out), 1000);
    CHECK(strcmp(out, PFX "before`" "sniffer data" PFX "after`") == 0);
    EQ(o1.free_count, 1);
    EQ(send_all(out, sizeof(out), 1000), 0);
    EQ(o1.free_count, 1);
    memset(o1.text, 'Q', sizeof(o1.text));
    o1.b.len = 3;
    CHECK(ce_logc_post(&lg, &o1.b));
    send_all(out, sizeof(out), 1000);
    CHECK(strcmp(out, "QQQ") == 0);
    EQ(o1.free_count, 2);

    /* a lone buffer bigger than the caller's room is cut, not stuck */
    memset(o1.text, 'R', sizeof(o1.text));
    o1.b.len = 600;
    CHECK(ce_logc_post(&lg, &o1.b));
    EQ(ce_logc_drain(&lg, pkt, 100, 1000), 100);
    EQ(ce_logc_pending(&lg), 0);
    t_mix_u32((p_u32)lg.max_printf);
}

void test_con(void)
{
    test_strings();
    test_registry();
    test_settings();
    test_logcentral();
}
