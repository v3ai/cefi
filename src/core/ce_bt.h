/* ce_bt.h - Bluetooth module setup over the TunerStudio UART (universal C): rename a
 * HC-05, HC-06, BK3231 or JDY-3x/31 module, set its PIN and its serial speed with AT
 * commands. rusEFI's console/binary/bluetooth.cpp as a non-blocking state machine.
 *
 * Use: ce_bt_request() when the user asks (rusEFI: the console command bluetooth_hc05 ...),
 * ce_bt_disconnect_notify() when the TunerStudio link has been silent for a second (rusEFI:
 * bluetoothSoftwareDisconnectNotify), then ce_bt_poll() every millisecond until it returns
 * 0. The caller owns the UART: ce_bt_io gives the machine the bytes, the writes and the
 * baud rate switch. While the machine runs the TunerStudio channel must not use the UART.
 */
#ifndef CE_BT_H
#define CE_BT_H

#include "ce_math.h"

P_BEGIN_DECLS

typedef enum {
    CE_BT_HC05,
    CE_BT_HC06,
    CE_BT_BK3231,
    CE_BT_JDY3X,
    CE_BT_JDY31
} ce_bt_module;

/* the settings rusEFI keeps in engineConfiguration */
typedef struct ce_bt_cfg {
    p_u32 ts_speed;         /* tunerStudioSerialSpeed: the UART speed to go back to when no
                               module answers at any speed (default 38400, TS_DEFAULT_SPEED) */
} ce_bt_cfg;

typedef struct ce_bt_io {
    void *ctx;
    void (*write)(void *ctx, const char *s, size_t n);
    int  (*getc)(void *ctx);                    /* next received byte, -1 when none */
    void (*set_baud)(void *ctx, p_u32 baud);    /* stop and restart the UART at this speed */
    void (*log)(void *ctx, const char *msg);    /* optional: rusEFI's efiPrintf lines */
} ce_bt_io;

#define CE_BT_NAME_MAX 20
#define CE_BT_SCRIPT   20

/* ce_bt_request results */
#define CE_BT_REQ_OK         0
#define CE_BT_REQ_BUSY      -1   /* "already started" */
#define CE_BT_REQ_BAUD      -2   /* not one of 2400 4800 9600 19200 38400 57600 115200 */
#define CE_BT_REQ_NAME      -3   /* 1 to 20 characters */
#define CE_BT_REQ_PIN       -4   /* exactly four digits */

/* final results */
#define CE_BT_NONE      0
#define CE_BT_OK        1
#define CE_BT_CANCELLED 2   /* the link was not silent */
#define CE_BT_NOBAUD    3   /* no module answered at any speed */
#define CE_BT_FAILED    4   /* a setting command was refused */

typedef struct ce_bt_step {
    char cmd[40];
    unsigned char kind;
    unsigned char fatal;
} ce_bt_step;

typedef struct ce_bt {
    ce_bt_io io;
    ce_bt_cfg cfg;
    ce_bt_module type;
    int baud_set;           /* index of the speed to configure */
    char name[CE_BT_NAME_MAX + 1];
    char pin[5];
    int state;
    int result;
    int baud_i;             /* speed being probed / found */
    int probe;              /* 0: "AT", 1: the module-specific second probe */
    int step, nsteps;
    ce_bt_step script[CE_BT_SCRIPT];
    int expect;             /* what the answer to the command in flight must be */
    int after;              /* what to do when the short pause ends */
    unsigned char line[64];     /* bytes as received: a plain char could not hold 128..255 portably */
    size_t line_n;
    p_u32 t0;               /* start of the wait in ms */
    p_u32 silent_t0;
} ce_bt;

void ce_bt_cfg_defaults(ce_bt_cfg *c);
void ce_bt_init(ce_bt *b, const ce_bt_io *io, const ce_bt_cfg *c);
/* rusEFI bluetoothStart: check the arguments and arm the setup. */
int  ce_bt_request(ce_bt *b, ce_bt_module type, p_u32 baud, const char *name, const char *pin);
/* The console's side of bluetoothStart: the <baud> word as a number (0, which no module has, when
   it is not one), and the answer to print for a ce_bt_request result (rusEFI's lines; "" for
   CE_BT_REQ_OK, which rusEFI says nothing to) */
#define CE_BT_USAGE "Usage: bluetooth_<hc05/hc06/bk/jdy> <baud> <name> <pincode>"
p_u32 ce_bt_parse_baud(const char *s);
const char *ce_bt_req_text(int result);
/* the module a console command is for ("bluetooth_hc05", ..._hc06, _bk, _jdy, _jdy31); -1 none */
int  ce_bt_command_module(const char *command);
/* the TunerStudio link has been quiet: start (needs a request) */
void ce_bt_disconnect_notify(ce_bt *b, p_u32 ms);
/* 1 while the setup runs or is armed, 0 otherwise (b->result says how it ended) */
int  ce_bt_poll(ce_bt *b, p_u32 ms);
int  ce_bt_busy(const ce_bt *b);
/* 1 once the setup has taken the UART (armed and waiting for a quiet link is busy, not running) */
int  ce_bt_running(const ce_bt *b);
/* rusEFI's table of the module speeds; code is the AT+BAUD value of BK3231 and JDY */
p_u32 ce_bt_baud(int index);
int   ce_bt_baud_count(void);
int   ce_bt_baud_code(int index);

P_END_DECLS

#endif /* CE_BT_H */
