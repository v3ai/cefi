/* test_bt.c - Bluetooth module setup (ce_bt) against a simulated module. rusEFI has no unit
 * test for bluetooth.cpp (it needs a UART and a module); the expected command lines are the
 * ones bluetooth.cpp builds, checked here as a transcript. */
#include <string.h>
#include "t.h"
#include "ce_bt.h"

typedef struct fake {
    p_u32 module_baud;          /* the speed the module listens at */
    p_u32 uart_baud;
    int refuse_name;            /* answer "ERROR" to the name command */
    int jdy31;
    int noise;                  /* the replies start with a byte of 128..255 */
    char log[1024];             /* what was written, one command per line, with the speed */
    char rx[256];               /* the module's reply, not yet read */
    size_t rx_n, rx_off;
    char line[64];
    size_t line_n;
    char bauds[256];            /* the speeds the UART was set to, in order */
    int cmds;
} fake;

static void f_append(char *dst, size_t cap, const char *s)
{
    size_t l = strlen(dst);

    if (l + strlen(s) + 1u < cap)
        strcpy(dst + l, s);
}

static void f_reply(fake *f, const char *s)
{
    size_t n = strlen(s);

    if (f->rx_off >= f->rx_n)
        f->rx_n = f->rx_off = 0;
    if (f->rx_n + n < sizeof(f->rx)) {
        memcpy(f->rx + f->rx_n, s, n);
        f->rx_n += n;
    }
}

static void f_write(void *ctx, const char *s, size_t n)
{
    fake *f = (fake *)ctx;
    size_t i;

    for (i = 0; i < n; i++) {
        if (f->line_n < sizeof(f->line) - 1u)
            f->line[f->line_n++] = s[i];
        if (s[i] != '\n')
            continue;
        f->line[f->line_n] = '\0';
        f->cmds++;
        f_append(f->log, sizeof(f->log), f->line);
        if (f->uart_baud == f->module_baud) {
            if (strncmp(f->line, "AT+VERSION", 10) == 0)
                f_reply(f, "+VERSION=JDY-33-V2.3\r\n");
            else if (strcmp(f->line, "AT+BAUD\r\n") == 0)
                f_reply(f, f->jdy31 ? "+BAUD=4\r\n" : "+BAUD=8\r\n");   /* 9 and 9 */
            else if (strncmp(f->line, "AT+NAME", 7) == 0 && f->refuse_name)
                f_reply(f, "ERROR\r\n");
            else if (strcmp(f->line, "AT+TYPE\r\n") == 0 || strcmp(f->line, "AT+PIN\r\n") == 0 ||
                     strcmp(f->line, "AT+LADDR\r\n") == 0 || strcmp(f->line, "AT+STAT\r\n") == 0)
                f_reply(f, "+X=1\r\n");
            else if (f->jdy31 && strcmp(f->line, "AT\r\n") == 0)
                ;                                  /* this one only answers the baud query */
            else
                f_reply(f, f->noise ? "\xABOK\r\n" : "+OK\r\n");
        }
        f->line_n = 0;
    }
}

static int f_getc(void *ctx)
{
    fake *f = (fake *)ctx;

    if (f->rx_off < f->rx_n)
        return (unsigned char)f->rx[f->rx_off++];
    return -1;
}

static void f_set_baud(void *ctx, p_u32 baud)
{
    fake *f = (fake *)ctx;
    char t[16];
    size_t n = 0, i;
    p_u32 v = baud;

    f->uart_baud = baud;
    do {
        t[n++] = (char)('0' + (int)(v % 10u));
        v /= 10u;
    } while (v);
    for (i = 0; i < n; i++) {
        char c[2];

        c[0] = t[n - 1 - i];
        c[1] = '\0';
        f_append(f->bauds, sizeof(f->bauds), c);
    }
    f_append(f->bauds, sizeof(f->bauds), " ");
}

static void setup(ce_bt *b, fake *f, p_u32 module_baud)
{
    ce_bt_io io;
    ce_bt_cfg cfg;

    memset(f, 0, sizeof(*f));
    f->module_baud = module_baud;
    f->uart_baud = 115200UL;
    io.ctx = f;
    io.write = f_write;
    io.getc = f_getc;
    io.set_baud = f_set_baud;
    io.log = 0;
    ce_bt_cfg_defaults(&cfg);
    ce_bt_init(b, &io, &cfg);
}

/* run until done; returns the milliseconds it took (0 if it never finished) */
static p_u32 run(ce_bt *b, p_u32 start, p_u32 limit)
{
    p_u32 ms;

    ce_bt_disconnect_notify(b, start);
    for (ms = start; ms < start + limit; ms++)
        if (!ce_bt_poll(b, ms))
            return ms - start;
    return 0;
}

/* the console's words: rusEFI's five commands and its messages */
static void test_console(void)
{
    EQ(ce_bt_command_module("bluetooth_hc05"), CE_BT_HC05);
    EQ(ce_bt_command_module("bluetooth_hc06"), CE_BT_HC06);
    EQ(ce_bt_command_module("bluetooth_bk"), CE_BT_BK3231);
    EQ(ce_bt_command_module("bluetooth_jdy"), CE_BT_JDY3X);
    EQ(ce_bt_command_module("bluetooth_jdy31"), CE_BT_JDY31);
    EQ(ce_bt_command_module("bluetooth"), -1);
    EQ(ce_bt_parse_baud("38400"), 38400UL);
    EQ(ce_bt_parse_baud("115200"), 115200UL);
    EQ(ce_bt_parse_baud(""), 0);
    EQ(ce_bt_parse_baud("9600x"), 0);
    EQ(ce_bt_parse_baud("-1"), 0);
    EQ(ce_bt_parse_baud("99999999999999999999"), 0);
    CHECK(strcmp(ce_bt_req_text(CE_BT_REQ_OK), "") == 0);
    CHECK(strcmp(ce_bt_req_text(CE_BT_REQ_BUSY), "The Bluetooth module init procedure is already started!") == 0);
    CHECK(strncmp(ce_bt_req_text(CE_BT_REQ_BAUD), "Wrong <baud> parameter", 22) == 0);
    CHECK(strncmp(ce_bt_req_text(CE_BT_REQ_NAME), "Wrong <name> parameter! Up to 20 characters", 43) == 0);
    CHECK(strncmp(ce_bt_req_text(CE_BT_REQ_PIN), "Wrong <pincode> parameter! 4 digits", 35) == 0);
    CHECK(strcmp(ce_bt_req_text(-5), "This firmware does not support bluetooth") == 0);
}

void test_bt(void)
{
    static ce_bt b;
    static fake f;
    p_u32 t;

    test_console();
    /* the argument checks of bluetoothStart */
    setup(&b, &f, 9600);
    EQ(ce_bt_request(&b, CE_BT_HC05, 1200, "cefi", "1234"), CE_BT_REQ_BAUD);
    EQ(ce_bt_request(&b, CE_BT_HC05, 9600, "", "1234"), CE_BT_REQ_NAME);
    EQ(ce_bt_request(&b, CE_BT_HC05, 9600, "123456789012345678901", "1234"), CE_BT_REQ_NAME);
    EQ(ce_bt_request(&b, CE_BT_HC05, 9600, "012345678901234567890", "1234") , CE_BT_REQ_NAME);
    EQ(ce_bt_request(&b, CE_BT_HC05, 9600, "cefi", "123"), CE_BT_REQ_PIN);
    EQ(ce_bt_request(&b, CE_BT_HC05, 9600, "cefi", "12a4"), CE_BT_REQ_PIN);
    EQ(ce_bt_request(&b, CE_BT_HC05, 9600, "cefi", "12345"), CE_BT_REQ_PIN);
    CHECK(!ce_bt_busy(&b));
    EQ(ce_bt_request(&b, CE_BT_HC05, 9600, "12345678901234567890", "1234"), CE_BT_REQ_OK);
    EQ(ce_bt_request(&b, CE_BT_HC05, 9600, "cefi", "1234"), CE_BT_REQ_BUSY);
    EQ(ce_bt_baud_count(), 7);
    EQ(ce_bt_baud(0), 115200);
    EQ(ce_bt_baud_code(0), 8);
    EQ(ce_bt_baud_code(3), 2);

    /* HC-05 that listens at 9600: 115200 is tried first and times out */
    setup(&b, &f, 9600);
    EQ(ce_bt_request(&b, CE_BT_HC05, 115200, "cefi", "1234"), CE_BT_REQ_OK);
    t = run(&b, 1000, 60000);
    CHECK(t > 3000u + 2500u);
    EQ(b.result, CE_BT_OK);
    CHECK(strcmp(f.log, "AT\r\nAT\r\nAT+NAME=cefi\r\nAT+PSWD=1234\r\nAT+UART=115200,0,0\r\n") == 0);
    CHECK(strcmp(f.bauds, "115200 9600 9600 ") == 0);
    t_mix((const unsigned char *)f.log, strlen(f.log));

    /* the link was not silent */
    setup(&b, &f, 9600);
    EQ(ce_bt_request(&b, CE_BT_HC06, 9600, "cefi", "0000"), CE_BT_REQ_OK);
    ce_bt_disconnect_notify(&b, 0);
    f_reply(&f, "x");
    CHECK(!ce_bt_poll(&b, 1));
    EQ(b.result, CE_BT_CANCELLED);
    EQ(f.cmds, 0);

    /* HC-06 / BK3231 syntax, module already at the wanted speed */
    setup(&b, &f, 115200);
    EQ(ce_bt_request(&b, CE_BT_BK3231, 9600, "x", "0042"), CE_BT_REQ_OK);
    t = run(&b, 0, 20000);
    CHECK(t > 0u);
    EQ(b.result, CE_BT_OK);
    CHECK(strcmp(f.log, "AT\r\nAT+NAMEx\r\nAT+PIN0042\r\nAT+BAUD4\r\n") == 0);

    /* JDY-33: debug queries, reset to defaults, SPP without password, names, reset */
    setup(&b, &f, 115200);
    EQ(ce_bt_request(&b, CE_BT_JDY3X, 38400, "cefi", "1234"), CE_BT_REQ_OK);
    t = run(&b, 0, 30000);
    CHECK(t > 0u);
    EQ(b.result, CE_BT_OK);
    CHECK(strcmp(f.log, "AT\r\nAT+VERSION\r\nAT+BAUD\r\nAT+TYPE\r\nAT+PIN\r\nAT+LADDR\r\nAT+STAT\r\n"
                         "AT+DEFAULT\r\nAT+ENLOG0\r\nAT+TYPE0\r\nAT+NAMEcefi\r\nAT+NAMBcefi-BLE\r\n"
                         "AT+PIN1234\r\nAT+BAUD6\r\nAT+RESET\r\n") == 0);
    t_mix((const unsigned char *)f.log, strlen(f.log));

    /* JDY-31: it answers only the baud query; no TYPE commands, no BLE name */
    setup(&b, &f, 9600);
    f.jdy31 = 1;
    EQ(ce_bt_request(&b, CE_BT_JDY31, 9600, "cefi", "1234"), CE_BT_REQ_OK);
    t = run(&b, 0, 60000);
    CHECK(t > 0u);
    EQ(b.result, CE_BT_OK);
    CHECK(strstr(f.log, "AT+VERSION\r\nAT+BAUD\r\nAT+PIN\r\nAT+LADDR\r\nAT+DEFAULT\r\nAT+ENLOG0\r\nAT+NAMEcefi\r\n") != 0);
    CHECK(strstr(f.log, "TYPE") == 0);
    CHECK(strstr(f.log, "NAMB") == 0);
    CHECK(strstr(f.log, "AT+RESET\r\n") != 0);

    /* the module refuses the name: the rest is not sent */
    setup(&b, &f, 115200);
    f.refuse_name = 1;
    EQ(ce_bt_request(&b, CE_BT_HC05, 115200, "cefi", "1234"), CE_BT_REQ_OK);
    t = run(&b, 0, 30000);
    CHECK(t > 0u);
    EQ(b.result, CE_BT_FAILED);
    CHECK(strstr(f.log, "PSWD") == 0);

    /* no module at all: every speed is tried, then the UART goes back to 115200 */
    setup(&b, &f, 1);
    b.cfg.ts_speed = 57600UL;
    EQ(ce_bt_request(&b, CE_BT_HC05, 115200, "cefi", "1234"), CE_BT_REQ_OK);
    t = run(&b, 0, 60000);
    CHECK(t >= 7u * 2500u);
    EQ(b.result, CE_BT_NOBAUD);
    CHECK(strcmp(f.bauds, "115200 9600 38400 2400 4800 19200 57600 57600 ") == 0);
    CHECK(!ce_bt_busy(&b));
    /* and a new request is accepted */
    EQ(ce_bt_request(&b, CE_BT_HC05, 115200, "cefi", "1234"), CE_BT_REQ_OK);

    /* a module that sends bytes of 128..255 (noise, a wrong speed): the reply is wrong, the
       setup fails cleanly */
    setup(&b, &f, 115200);
    f.noise = 1;
    EQ(ce_bt_request(&b, CE_BT_JDY3X, 115200, "cefi", "1234"), CE_BT_REQ_OK);
    t = run(&b, 0, 90000);
    CHECK(t > 0u);
    CHECK(b.result != CE_BT_OK);
    CHECK(strstr(f.log, "AT+NAME") == 0);

    /* a reply that is too long is a failure, not a hang */
    setup(&b, &f, 115200);
    EQ(ce_bt_request(&b, CE_BT_HC05, 115200, "cefi", "1234"), CE_BT_REQ_OK);
    ce_bt_disconnect_notify(&b, 0);
    {
        p_u32 ms;
        int guard = 0;

        for (ms = 0; ms < 40000u && ce_bt_poll(&b, ms); ms++) {
            if (b.state == 4 && guard == 0) {      /* waiting for the first reply */
                f_reply(&f, "THIS REPLY IS MUCH TOO LONG FOR THE BUFFER\r\n");
                guard = 1;
            }
        }
    }
    CHECK(!ce_bt_busy(&b));
    t_mix_u32((p_u32)b.result);
}
