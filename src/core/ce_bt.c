/* ce_bt.c - Bluetooth module setup with AT commands (universal C).
 * Translated from rusEFI firmware/console/binary/bluetooth.cpp and bluetooth.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3. The AT commands, their order, the table of
 * module speeds, the 2.5 s reply timeout, the 3 s wait for a silent link and the checks
 * of the arguments are rusEFI's. Deviations: a state machine stepped every millisecond
 * instead of a thread that sleeps and blocks on the UART; bytes left over from an
 * earlier reply are dropped before each command is sent (rusEFI would read them as the
 * start of the next reply); the console output (efiPrintf) goes through an optional
 * callback with fixed messages; the debug queries of the JDY modules (rusEFI's
 * EFI_BLUETOOTH_SETUP_DEBUG, on by default) are always sent. */
#include <string.h>
#include "ce_bt.h"
#include "p_util.h"

#define BT_TIMEOUT_MS  2500u    /* btModuleTimeout */
#define BT_SILENT_MS   3000u    /* BLUETOOTH_SILENT_TIMEOUT */
#define BT_SAFETY_MS   20u      /* two chThdSleepMilliseconds(10) around a UART restart */

enum { S_IDLE, S_ARMED, S_SILENT, S_SLEEP, S_WAIT };
enum { A_PROBE, A_STEP };
enum { E_OK, E_BAUD9, E_ANY };
enum { K_OK, K_ANY, K_BAUD };

/* JDY-33 has 9: 128000 which we do not (rusEFI's comment); most popular first */
static const struct { p_u32 rate; unsigned char code; } rates[] = {
    { 115200UL, 8 }, { 9600UL, 4 }, { 38400UL, 6 }, { 2400UL, 2 },
    { 4800UL, 3 }, { 19200UL, 5 }, { 57600UL, 7 }
};
#define NRATES ((int)(sizeof(rates) / sizeof(rates[0])))

p_u32 ce_bt_baud(int i)
{
    return i >= 0 && i < NRATES ? rates[i].rate : 0u;
}

int ce_bt_baud_count(void)
{
    return NRATES;
}

int ce_bt_baud_code(int i)
{
    return i >= 0 && i < NRATES ? rates[i].code : 0;
}

void ce_bt_cfg_defaults(ce_bt_cfg *c)
{
    c->ts_speed = 38400UL;        /* TS_DEFAULT_SPEED, tunerStudioSerialSpeed's default */
}

void ce_bt_init(ce_bt *b, const ce_bt_io *io, const ce_bt_cfg *c)
{
    memset(b, 0, sizeof(*b));
    b->io = *io;
    b->cfg = *c;
    b->state = S_IDLE;
}

static void say(ce_bt *b, const char *msg)
{
    if (b->io.log)
        b->io.log(b->io.ctx, msg);
}

static void put(ce_bt *b, const char *s)
{
    while (b->io.getc(b->io.ctx) >= 0)
        ;
    b->io.write(b->io.ctx, s, strlen(s));
}

int ce_bt_busy(const ce_bt *b)
{
    return b->state != S_IDLE;
}

int ce_bt_running(const ce_bt *b)
{
    return b->state != S_IDLE && b->state != S_ARMED;
}

int ce_bt_request(ce_bt *b, ce_bt_module type, p_u32 baud, const char *name, const char *pin)
{
    int i, idx = -1;
    size_t n;

    if (b->state != S_IDLE)
        return CE_BT_REQ_BUSY;
    for (i = 0; i < NRATES; i++)
        if (rates[i].rate == baud)
            idx = i;
    if (idx < 0)
        return CE_BT_REQ_BAUD;
    n = name ? strlen(name) : 0u;
    if (n < 1u || n > CE_BT_NAME_MAX)
        return CE_BT_REQ_NAME;
    if (!pin || strlen(pin) != 4u)
        return CE_BT_REQ_PIN;
    for (i = 0; i < 4; i++)
        if (pin[i] < '0' || pin[i] > '9')
            return CE_BT_REQ_PIN;
    memcpy(b->name, name, n + 1u);
    memcpy(b->pin, pin, 5);
    b->type = type;
    b->baud_set = idx;
    b->result = CE_BT_NONE;
    b->state = S_ARMED;
    return CE_BT_REQ_OK;
}

p_u32 ce_bt_parse_baud(const char *s)
{
    p_u32 v = 0;

    if (*s == '\0')
        return 0;
    for (; *s != '\0'; s++) {
        if (*s < '0' || *s > '9' || v > 100000u)
            return 0;
        v = v * 10u + (p_u32)(*s - '0');
    }
    return v;
}

const char *ce_bt_req_text(int result)
{
    switch (result) {
    case CE_BT_REQ_OK:
        return "";
    case CE_BT_REQ_BUSY:
        return "The Bluetooth module init procedure is already started!";
    case CE_BT_REQ_BAUD:
        return "Wrong <baud> parameter! " CE_BT_USAGE;
    case CE_BT_REQ_NAME:
        return "Wrong <name> parameter! Up to 20 characters expected! " CE_BT_USAGE;
    case CE_BT_REQ_PIN:
        return "Wrong <pincode> parameter! 4 digits expected! " CE_BT_USAGE;
    default:
        return "This firmware does not support bluetooth";
    }
}

int ce_bt_command_module(const char *command)
{
    static const struct { const char *name; ce_bt_module type; } cmds[5] = {
        { "bluetooth_hc05", CE_BT_HC05 }, { "bluetooth_hc06", CE_BT_HC06 },
        { "bluetooth_bk", CE_BT_BK3231 }, { "bluetooth_jdy", CE_BT_JDY3X },
        { "bluetooth_jdy31", CE_BT_JDY31 }
    };
    int i;

    for (i = 0; i < 5; i++)
        if (strcmp(command, cmds[i].name) == 0)
            return (int)cmds[i].type;
    return -1;
}

void ce_bt_disconnect_notify(ce_bt *b, p_u32 ms)
{
    if (b->state != S_ARMED)
        return;
    say(b, "*** Bluetooth module setup procedure ***");
    if (b->type != CE_BT_JDY3X && b->type != CE_BT_JDY31) {
        say(b, "!Warning! Please make sure you're not currently using the BT module for communication (not paired)!");
        say(b, "TO START THE PROCEDURE: PLEASE DISCONNECT YOUR PC COM-PORT FROM THE BOARD NOW!");
        say(b, "After that please don't turn off the board power and wait for ~15 seconds to complete. Then reconnect to the board!");
    }
    b->silent_t0 = ms;
    b->state = S_SILENT;
}

/* The script is not kept: make_step runs through it and leaves step b->step in b->cur (the
   commands are made from the type, the speed, the name and the PIN, which stay), so the state
   holds one command, not twenty. */

/* ---- script ---------------------------------------------------------------------- */

static void add(ce_bt *b, const char *a, const char *mid, const char *c, int kind, int fatal)
{
    ce_bt_step *s;

    if (b->nsteps++ != b->step)
        return;
    s = &b->cur;
    s->cmd[0] = '\0';
    (void)p_strlcpy(s->cmd, a, sizeof(s->cmd));
    if (mid) {
        size_t l = strlen(s->cmd);
        (void)p_strlcpy(s->cmd + l, mid, sizeof(s->cmd) - l);
    }
    if (c) {
        size_t l = strlen(s->cmd);
        (void)p_strlcpy(s->cmd + l, c, sizeof(s->cmd) - l);
    }
    s->kind = (unsigned char)kind;
    s->fatal = (unsigned char)fatal;
}

static void dec(char *out, p_u32 v)
{
    char t[12];
    int n = 0, i;

    do {
        t[n++] = (char)('0' + (int)(v % 10u));
        v /= 10u;
    } while (v != 0u);
    for (i = 0; i < n; i++)
        out[i] = t[n - 1 - i];
    out[n] = '\0';
}

static void make_step(ce_bt *b)
{
    int jdy = b->type == CE_BT_JDY3X || b->type == CE_BT_JDY31;
    int jdy3 = b->type == CE_BT_JDY3X;
    int hc05 = b->type == CE_BT_HC05;
    char num[12];

    b->nsteps = 0;
    if (jdy) {
        /* debug: version and current settings, answers not looked at */
        add(b, "AT+VERSION\r\n", 0, 0, K_ANY, 0);
        add(b, "AT+BAUD\r\n", 0, 0, K_ANY, 0);
        if (jdy3)
            add(b, "AT+TYPE\r\n", 0, 0, K_ANY, 0);
        add(b, "AT+PIN\r\n", 0, 0, K_ANY, 0);
        add(b, "AT+LADDR\r\n", 0, 0, K_ANY, 0);
        if (jdy3)
            add(b, "AT+STAT\r\n", 0, 0, K_ANY, 0);
        add(b, "AT+DEFAULT\r\n", 0, 0, K_OK, 0);     /* reset to defaults */
        add(b, "AT+ENLOG0\r\n", 0, 0, K_OK, 0);      /* no serial port status output */
        if (jdy3)
            add(b, "AT+TYPE0\r\n", 0, 0, K_OK, 0);   /* SPP connection with no password */
    }
    add(b, "", 0, 0, K_BAUD, 0);           /* restart with the working speed */
    add(b, hc05 ? "AT+NAME=" : "AT+NAME", b->name, "\r\n", K_OK, 1);
    if (jdy3) {
        add(b, "AT+NAMB", b->name, "-BLE\r\n", K_OK, 1);   /* BLE broadcast name */
    }
    add(b, hc05 ? "AT+PSWD=" : "AT+PIN", b->pin, "\r\n", K_OK, 1);
    if (hc05) {
        dec(num, rates[b->baud_set].rate);
        add(b, "AT+UART=", num, ",0,0\r\n", K_OK, 1);   /* baud, 1 stop bit, no parity */
    } else {
        dec(num, (p_u32)rates[b->baud_set].code);
        add(b, "AT+BAUD", num, "\r\n", K_OK, 1);
    }
    if (jdy)
        add(b, "AT+RESET\r\n", 0, 0, K_OK, 0);       /* apply the new settings */
}

/* ---- state machine --------------------------------------------------------------- */

static void finish(ce_bt *b, int result)
{
    b->result = result;
    b->state = S_IDLE;
}

static void sleep_then(ce_bt *b, p_u32 ms, int after)
{
    b->t0 = ms;
    b->after = after;
    b->state = S_SLEEP;
}

static void wait_reply(ce_bt *b, p_u32 ms, int expect)
{
    b->expect = expect;
    b->line_n = 0;
    b->t0 = ms;
    b->state = S_WAIT;
}

static void send_probe(ce_bt *b, p_u32 ms)
{
    if (b->probe == 0) {
        say(b, "sending AT");
        put(b, "AT\r\n");
        wait_reply(b, ms, E_OK);
    } else if (b->type == CE_BT_JDY3X) {
        /* try to disconnect in case the device is already configured and in silent mode */
        put(b, "AT+DISC\r\n");
        wait_reply(b, ms, E_OK);
    } else {
        put(b, "AT+BAUD\r\n");
        wait_reply(b, ms, E_BAUD9);
    }
}

static void run_step(ce_bt *b, p_u32 ms)
{
    const ce_bt_step *s = &b->cur;

    make_step(b);
    if (b->step >= b->nsteps) {
        say(b, "SUCCESS! All commands passed to the Bluetooth module!");
        finish(b, CE_BT_OK);
        return;
    }
    if (s->kind == K_BAUD) {
        b->io.set_baud(b->io.ctx, rates[b->baud_i].rate);
        b->step++;
        sleep_then(b, ms, A_STEP);
        return;
    }
    put(b, s->cmd);
    wait_reply(b, ms, s->kind == K_ANY ? E_ANY : E_OK);
}

/* the answer to the command in flight is in, or did not come (ok = 0) */
static void answered(ce_bt *b, p_u32 ms, int ok)
{
    if (b->after == A_PROBE) {                    /* still looking for the module's speed */
        if (ok) {
            b->after = A_STEP;
            b->step = 0;
            run_step(b, ms);
            return;
        }
        if (b->probe == 0 && (b->type == CE_BT_JDY3X || b->type == CE_BT_JDY31)) {
            b->probe = 1;
            send_probe(b, ms);
            return;
        }
        b->baud_i++;
        b->probe = 0;
        if (b->baud_i >= NRATES) {
            /* none answered: put the UART back to the TunerStudio speed */
            say(b, "Failed to find current BT module baudrate");
            b->io.set_baud(b->io.ctx, b->cfg.ts_speed);
            finish(b, CE_BT_NOBAUD);
            return;
        }
        b->io.set_baud(b->io.ctx, rates[b->baud_i].rate);
        sleep_then(b, ms, A_PROBE);
        return;
    }
    if (!ok && b->cur.fatal) {
        say(b, "FAIL! Command failed");
        finish(b, CE_BT_FAILED);
        return;
    }
    if (!ok && b->cur.kind == K_OK && b->type != CE_BT_HC05 &&
        strncmp(b->cur.cmd, "AT+RESET", 8) == 0)
        say(b, "JDY3x failed to reset");
    b->step++;
    run_step(b, ms);
}

static int line_ok(const ce_bt *b)
{
    if (b->expect == E_ANY)
        return 1;
    if (b->expect == E_OK)
        return b->line_n == 5u && memcmp(b->line, "+OK", 3) == 0;
    return b->line_n == 9u;
}

int ce_bt_poll(ce_bt *b, p_u32 ms)
{
    int c;
    size_t max;

    switch (b->state) {
    case S_SILENT:
        if (b->io.getc(b->io.ctx) >= 0) {
            say(b, "The Bluetooth module init procedure is cancelled (wait for silent timeout)!");
            finish(b, CE_BT_CANCELLED);
        } else if (ms - b->silent_t0 >= BT_SILENT_MS) {
            say(b, "*** Bluetooth module setup procedure ***");
            b->baud_i = 0;
            b->probe = 0;
            b->io.set_baud(b->io.ctx, rates[0].rate);
            sleep_then(b, ms, A_PROBE);
        }
        break;
    case S_SLEEP:
        if (ms - b->t0 >= BT_SAFETY_MS) {
            if (b->after == A_PROBE)
                send_probe(b, ms);
            else
                run_step(b, ms);
        }
        break;
    case S_WAIT:
        max = b->expect == E_ANY ? sizeof(b->line) : 16u;   /* tmp[16], tmp[64] in rusEFI */
        while ((c = b->io.getc(b->io.ctx)) >= 0) {
            b->t0 = ms;                        /* the timeout is per byte */
            if (b->line_n >= max) {
                say(b, "BT reply is unexpectedly long");
                answered(b, ms, 0);
                return b->state != S_IDLE;
            }
            b->line[b->line_n++] = (unsigned char)c;
            if (c == '\n') {
                answered(b, ms, line_ok(b));
                return b->state != S_IDLE;
            }
        }
        if (ms - b->t0 >= BT_TIMEOUT_MS) {
            say(b, "Timeout waiting for BT reply");
            answered(b, ms, 0);
        }
        break;
    default:
        break;
    }
    return b->state != S_IDLE;
}
