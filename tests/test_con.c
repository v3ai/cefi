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
#include "ce_log.h"
#include "ce_fmath.h"
#include "ce_version.h"

#define PFX CE_LOG_PROTOCOL_MSG CE_LOG_DELIMITER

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
static char lines[40][CE_LOG_LINE];
static int nlines;
static p_s32 last_i, last_i2;
static float f1, f2, f3;
static char s1[24], s3[24];
static int called;

static void sink(void *ctx, const char *line)
{
    (void)ctx;
    if (nlines < 40)
        (void)ce_snprintf(lines[nlines++], CE_LOG_LINE, "%s", line);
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
static ce_log lg;

static void test_registry(void)
{
    char buffer[300];
    nlines = 0;
    ce_log_init(&lg);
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

static ce_cfg tune;
static unsigned char page[CE_PAGE_SIZE];
static int burns, changes, resets;
static size_t last_off;

static int h_burn(void *ctx)
{
    (void)ctx;
    return ++burns > 2 ? -1 : 0;
}

static void h_changed(void *ctx, size_t off, size_t n)
{
    (void)ctx;
    (void)n;
    last_off = off;
    changes++;
}

static void h_reset(void *ctx)
{
    (void)ctx;
    resets++;
}

static void test_settings(void)
{
    ce_con_hooks h;
    float v = 0.0f;
    const ce_field *fld;
    char want[CE_LOG_LINE];
    int i;

    nlines = 0;
    ce_cfg_defaults(&tune);
    memset(page, 0, sizeof(page));
    ce_cfg_encode(&tune, page);
    ce_log_init(&lg);
    ce_con_init(&con, &lg, sink, NULL);
    memset(&h, 0, sizeof(h));
    h.burn = h_burn;
    h.changed = h_changed;
    h.reset = h_reset;
    ce_con_set_hooks(&con, &h);
    CHECK(ce_con_add_page(&con, "page1", ce_cfg_fields, page, sizeof(page)));
    ce_con_add_standard(&con);
    EQ(con.add_errors, 0);

    /* get/set by name, in the field's units; clamped to the stored type */
    CHECK(ce_con_get_value(&con, "displacement_cc", &v));
    CHECK(v > 1000.0f);
    EQ(ce_con_line(&con, "set displacement_cc 1840"), 0);
    CHECK(ce_con_get_value(&con, "DISPLACEMENT_CC", &v));     /* case insensitive */
    NEAR((long)v, 1840, 0);
    EQ(changes, 1);
    EQ(last_off, 0);
    EQ(ce_con_line(&con, "get displacement_cc"), 0);
    CHECK(has_line("displacement_cc value: 1840.00"));
    EQ(ce_con_line(&con, "set trigger_offset -12.5"), 0);   /* scale 0.1, S16 */
    CHECK(ce_con_get_value(&con, "trigger_offset", &v));
    CHECK(v < -12.4f && v > -12.6f);
    EQ(ce_con_line(&con, "set cylinders 300"), 0);          /* the field's limit 1..12 */
    CHECK(ce_con_get_value(&con, "cylinders", &v));
    NEAR((long)v, 12, 0);
    EQ(ce_con_line(&con, "set cylinders -4"), 0);
    CHECK(ce_con_get_value(&con, "cylinders", &v));
    NEAR((long)v, 1, 0);
    nlines = 0;
    EQ(ce_con_line(&con, "get no_such_field"), 0);
    CHECK(has_line("Invalid Parameter: no_such_field"));
    EQ(ce_con_line(&con, "set cylinders x"), 0);
    CHECK(has_line("invalid float [x]"));

    /* the page really holds it: decode gives it back */
    ce_cfg_decode(&tune, page);
    EQ(tune.displacement_cc, 1840);
    EQ(tune.trigger_offset, -125);

    /* arrays: one element, then the whole table */
    for (fld = ce_cfg_fields; fld->name != NULL; fld++)
        if (fld->rows * fld->cols > 0)
            break;
    CHECK(fld->name != NULL);
    (void)ce_snprintf(want, sizeof(want), "set %s[3] 5", fld->name);
    EQ(ce_con_line(&con, want), 0);
    (void)ce_snprintf(want, sizeof(want), "%s[3]", fld->name);
    CHECK(ce_con_get_value(&con, want, &v));
    NEAR((long)v, 5, 0);
    (void)ce_snprintf(want, sizeof(want), "%s[%d]", fld->name, fld->rows * fld->cols);
    CHECK(!ce_con_get_value(&con, want, &v));               /* past the end */
    (void)ce_snprintf(want, sizeof(want), "set_table %s 4", fld->name);
    EQ(ce_con_line(&con, want), 0);
    for (i = 0; i < fld->rows * fld->cols; i++) {
        (void)ce_snprintf(want, sizeof(want), "%s[%d]", fld->name, i);
        CHECK(ce_con_get_value(&con, want, &v));
        NEAR((long)v, 4, 0);
    }

    /* showconfig lists the scalars */
    nlines = 0;
    EQ(ce_con_line(&con, "showconfig"), 0);
    CHECK(nlines >= 30);                                    /* the sink keeps the first 40 lines */

    /* a table with types the console does not decode, a zero scale and a U32 */
    {
        static const ce_field fake[] = {
            { "s32f", "S32", 0, 0, 0, "", "1", "-100", "100", 0, "" },
            { "f32f", "F32", 4, 0, 0, "", "1", "0", "100", 0, "" },
            { "zerosc", "U08", 8, 0, 0, "", "0", "0", "200", 0, "" },
            { "big32", "U32", 12, 0, 0, "", "1", "0", "4000000000", 0, "" },
            { NULL, NULL, 0, 0, 0, NULL, NULL, NULL, NULL, 0, NULL }
        };
        static unsigned char fp[16];
        ce_con c2;
        memset(fp, 0xFF, sizeof(fp));
        ce_con_init(&c2, &lg, sink, NULL);
        CHECK(ce_con_add_page(&c2, "fake", fake, fp, sizeof(fp)));
        CHECK(!ce_con_get_value(&c2, "s32f", &v));
        CHECK(!ce_con_get_value(&c2, "f32f", &v));
        CHECK(!ce_con_set_value(&c2, "s32f", 5.0f));
        CHECK(!ce_con_set_value(&c2, "f32f", 5.0f));
        EQ(fp[0], 0xFF);                                    /* nothing was written */
        CHECK(ce_con_set_value(&c2, "zerosc", 7.0f));       /* scale 0 counts as 1 */
        EQ(fp[8], 7);
        CHECK(ce_con_get_value(&c2, "big32", &v));          /* 0xFFFFFFFF, read unsigned */
        CHECK(v > 4.0e9f);
        CHECK(ce_con_set_value(&c2, "big32", 3000000000.0f));   /* documented cap: 2^31-1 */
        EQ(fp[12], 0xFF); EQ(fp[13], 0xFF); EQ(fp[14], 0xFF); EQ(fp[15], 0x7F);
    }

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
    t_mix(page, 64);
}

/* ---- logging central (test_logging_central.cpp, test_log_buffer.cpp) ---- */
static unsigned char pkt[2048];

static size_t send_all(char *out, size_t cap, size_t threshold)
{
    size_t n = ce_log_drain(&lg, pkt, sizeof(pkt), threshold);
    if (n >= cap)
        n = cap - 1;
    memcpy(out, pkt, n);
    out[n] = '\0';
    return n;
}

typedef struct owned {
    ce_log_buf b;
    char text[600];
    int free_count;
} owned;

static void owned_release(void *owner, ce_log_buf *b)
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
    EQ(ce_log_terminate(buffer, sizeof(buffer), 100), 15);
    CHECK(buffer[14] == '`' && buffer[15] == '\0');
    EQ(strlen(buffer), 15);
    strcpy(buffer, "abc`");
    EQ(ce_log_terminate(buffer, sizeof(buffer), 4), 4);
    CHECK(strcmp(buffer, "abc`") == 0);
    memset(buffer, 'A', 14);
    buffer[14] = '`';
    buffer[15] = '\0';
    EQ(ce_log_terminate(buffer, sizeof(buffer), 15), 15);
    CHECK(buffer[14] == '`' && buffer[13] == 'A' && buffer[15] == '\0');

    ce_log_init(&lg);
    EQ(send_all(out, sizeof(out), 1000), 0);                   /* emptyQueueSendsEmptyPacket */

    ce_log_printf(&lg, "hello %d %s", 42, "world");            /* efiPrintfAddsFraming */
    send_all(out, sizeof(out), 1000);
    CHECK(strcmp(out, PFX "hello 42 world" CE_LOG_DELIMITER) == 0);
    EQ(send_all(out, sizeof(out), 1000), 0);                   /* the line was consumed */

    ce_log_raw(&lg, "raw%c%u", '-', 7u);                       /* efiPrintfInternalRawFormat */
    send_all(out, sizeof(out), 1000);
    CHECK(strcmp(out, "raw-7") == 0);

    ce_log_printf(&lg, "first");                               /* linesAreConsolidatedInOrder */
    ce_log_printf(&lg, "second");
    ce_log_printf(&lg, "third");
    send_all(out, sizeof(out), 1000);
    CHECK(strcmp(out, PFX "first`" PFX "second`" PFX "third`") == 0);

    ce_log_raw(&lg, "a\tb\r\nc\x01" "d");                      /* nonPrintableCharsReplacedWithSpace */
    send_all(out, sizeof(out), 1000);
    CHECK(strcmp(out, "a b  c d") == 0);

    memset(longtext, 'x', 500);                                /* longLineTruncatedKeepsDelimiter */
    longtext[500] = '\0';
    ce_log_printf(&lg, "%s", longtext);
    n = send_all(out, sizeof(out), 1000);
    EQ(n, CE_LOG_LINE - 1);
    CHECK(strncmp(out, PFX "xxx", 7) == 0);
    CHECK(out[n - 1] == '`' && out[n - 2] == 'x');

    for (i = 0; i < CE_LOG_PACKET + 4; i++)                    /* atMostSixteenBuffersPerPacket */
        ce_log_raw(&lg, "%c", 'a' + i);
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
    CHECK(ce_log_post(&lg, &o1.b));
    CHECK(ce_log_post(&lg, &o2.b));
    CHECK(ce_log_post(&lg, &o3.b));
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
    CHECK(ce_log_post(&lg, &o1.b));
    CHECK(ce_log_post(&lg, &o2.b));
    CHECK(ce_log_post(&lg, &o3.b));
    send_all(out, sizeof(out), 500);
    CHECK(strlen(out) == 500);
    EQ(o3.free_count, 0);
    send_all(out, sizeof(out), 500);
    EQ(o3.free_count, 1);

    /* linesDroppedWhenPoolExhausted */
    ce_log_init(&lg);
    for (i = 0; i < CE_LOG_LINES + 10; i++)
        ce_log_raw(&lg, "%c", 'A' + (i % 26));
    EQ(lg.dropped, 10);
    for (i = 0; i < 10; i++)
        total += ce_log_drain(&lg, pkt, sizeof(pkt), 1000);
    EQ(total, CE_LOG_LINES);

    /* sentBuffersAreReleased: several times the pool size */
    ce_log_init(&lg);
    for (round = 0; round < 5; round++) {
        total = 0;
        for (i = 0; i < CE_LOG_LINES; i++)
            ce_log_raw(&lg, "z");
        for (i = 0; i < CE_LOG_LINES / CE_LOG_PACKET; i++)
            total += ce_log_drain(&lg, pkt, sizeof(pkt), 1000);
        EQ(total, CE_LOG_LINES);
        EQ(ce_log_drain(&lg, pkt, sizeof(pkt), 1000), 0);
    }

    /* externalBufferSentAndFreed, externalBufferSendsUsedBytesOnly */
    ce_log_init(&lg);
    owned_fill(&o1, "sniffer data");
    ce_log_printf(&lg, "before");
    CHECK(ce_log_post(&lg, &o1.b));
    ce_log_printf(&lg, "after");
    EQ(o1.free_count, 0);
    send_all(out, sizeof(out), 1000);
    CHECK(strcmp(out, PFX "before`" "sniffer data" PFX "after`") == 0);
    EQ(o1.free_count, 1);
    EQ(send_all(out, sizeof(out), 1000), 0);
    EQ(o1.free_count, 1);
    memset(o1.text, 'Q', sizeof(o1.text));
    o1.b.len = 3;
    CHECK(ce_log_post(&lg, &o1.b));
    send_all(out, sizeof(out), 1000);
    CHECK(strcmp(out, "QQQ") == 0);
    EQ(o1.free_count, 2);

    /* a lone buffer bigger than the caller's room is cut, not stuck */
    memset(o1.text, 'R', sizeof(o1.text));
    o1.b.len = 600;
    CHECK(ce_log_post(&lg, &o1.b));
    EQ(ce_log_drain(&lg, pkt, 100, 1000), 100);
    EQ(ce_log_pending(&lg), 0);
    t_mix_u32((p_u32)lg.max_printf);
}

void test_con(void)
{
    test_strings();
    test_registry();
    test_settings();
    test_logcentral();
}
