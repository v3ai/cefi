/* ce_slcan.c - the CAN sniffer, SLCAN protocol (universal C). See ce_slcan.h.
 * Translated from rusEFI firmware/controllers/can/can_sniffer.cpp, can_sniffer.h,
 * can_sniffer.txt and slcan_frame.h at 4185dc5, (C) rusEFI contributors, GPL v3.
 * Deviations from rusEFI:
 *  - no thread, no USB: the characters come in through ce_slcan_putc, the answer and the
 *    frame to transmit go back to the caller (rusEFI writes to the channel and builds a
 *    CanTxMessage itself);
 *  - read_hex_number reads whatever follows, past the end of a short line into stale buffer
 *    bytes, and counts a character that is not a hex digit as 0; a transmit command that is
 *    too short or has a non-hex character in its id, length or data is answered with a
 *    BELL here (a line is NUL terminated and nothing after it is read);
 *  - the transmit bus must be 1 .. nbuses; rusEFI's test is "channel > EFI_CAN_BUS_COUNT + 1",
 *    which lets CAN3 through on a two bus ECU and ends in a criticalError (its own test
 *    CurrentlyRaisesCriticalErrorForUnavailableThirdBus documents it as a bug to fix);
 *  - the printfs of can_init are dropped (nothing is configured by a sniffer open/close);
 *  - a line that overflows (62 characters without CR) is dropped as rusEFI's readLine does,
 *    and what follows starts a new line;
 *  - a byte outside 1..127 (not ASCII; storing it in a plain char would be implementation
 *    defined) is stored as DEL (127). A DEL is rejected only where a command parses it (the
 *    command character, the S/Z argument, transmit id/dlc/data: BELL or no answer); commands
 *    that ignore trailing bytes (V, N, ...) answer normally, as in rusEFI, which stores the raw byte;
 *  - rusEFI's readLine drops a partial line after 100 ms without a character (chnGetTimeout);
 *    cefi has no clock: the platform calls ce_slcan_idle() after 100 ms of silence;
 *  - ce_slcan_line keeps up to 63 characters (snprintf into line[64] in rusEFI's test
 *    helper); ce_slcan_putc takes at most 61 characters plus the CR, as readLine does
 *    (the 62nd character without a CR drops the line). */
#include "ce_slcan.h"
#include "ce_cfg.h"

#define BELL '\a'


void ce_slcan_init(ce_slcan *s, int nbuses)
{
    s->nbuses = (unsigned char)(nbuses < 1 ? 1 : nbuses > CE_CB_BUSES ? CE_CB_BUSES : nbuses);
    s->len = 0;
    s->terminal_open = 0;
    s->transmit_enabled = 0;
    s->baudrate_configured = 0;
    s->ts = 0;
    s->include_bus = 0;
    s->baud = 0;
    s->line[0] = '\0';
}

static const char hexd[] = "0123456789ABCDEF";

static char *put_hex(char *out, p_u32 value, int digits)
{
    int shift;
    for (shift = (digits - 1) * 4; shift >= 0; shift -= 4)
        *out++ = hexd[(value >> shift) & 0xfu];
    return out;
}

int ce_slcan_format(char *buf, int bus, int include_bus, p_u32 id, int ext, int rtr, int dlc,
                    const unsigned char *data, int timestamp, unsigned ts)
{
    char *out = buf;
    int i;

    buf[0] = '\0';
    if (dlc < 0 || dlc > 8 || (include_bus && (bus < 0 || bus > 2)))
        return 0;
    if (include_bus && bus != 0)
        *out++ = (bus == 1) ? '&' : '$';
    *out++ = ext ? (rtr ? 'R' : 'T') : (rtr ? 'r' : 't');
    out = put_hex(out, id, ext ? 8 : 3);
    out = put_hex(out, (p_u32)dlc, 1);
    if (!rtr) {
        for (i = 0; i < dlc; i++)
            out = put_hex(out, data[i], 2);
    }
    if (timestamp)
        out = put_hex(out, ts & 0xffffu, 4);
    *out++ = '\r';
    *out = '\0';
    return (int)(out - buf);
}

int ce_slcan_frame(const ce_slcan *s, int bus, const ce_can_frame *f, int rtr, p_u32 us, char *buf)
{
    if (!s->terminal_open) {
        buf[0] = '\0';
        return 0;
    }
    return ce_slcan_format(buf, bus, s->include_bus, f->id, f->ext, rtr, f->len, f->d,
                           s->ts, (unsigned)(us & 0xffffu));
}

/* the per-bus bits of canSniffer1..3 */
static int sniffer_bit(const ce_cfg *c, int bus, int what)
{
    switch (bus * 3 + what) {
    case 0: return CE_B(c, canSniffer1_read);
    case 1: return CE_B(c, canSniffer1_listenOurs);
    case 2: return CE_B(c, canSniffer1_handleInjected);
    case 3: return CE_B(c, canSniffer2_read);
    case 4: return CE_B(c, canSniffer2_listenOurs);
    case 5: return CE_B(c, canSniffer2_handleInjected);
    case 6: return CE_B(c, canSniffer3_read);
    case 7: return CE_B(c, canSniffer3_listenOurs);
    case 8: return CE_B(c, canSniffer3_handleInjected);
    default: return 0;
    }
}

int ce_slcan_wants(const ce_slcan *s, const ce_cfg *c, int bus, int tx)
{
    if (bus < 0 || bus >= CE_CB_BUSES || bus >= (int)s->nbuses)
        return 0;
    return tx ? sniffer_bit(c, bus, 1) != 0 : sniffer_bit(c, bus, 0) != 0;
}

/* n hex digits at str into *v; 0 if a character is not one (or the string ends) */
static int read_hex(const char *str, int n, p_u32 *v)
{
    p_u32 d = 0;
    int i;
    for (i = 0; i < n; i++) {
        char c = str[i];
        p_u32 x;
        if (c >= '0' && c <= '9')
            x = (p_u32)(c - '0');
        else if (c >= 'A' && c <= 'F')
            x = (p_u32)(c - 'A' + 10);
        else if (c >= 'a' && c <= 'f')
            x = (p_u32)(c - 'a' + 10);
        else
            return 0;
        d = (d << 4) | x;
    }
    *v = d;
    return 1;
}

/* send_can_message_from_string: 1 if a frame was made */
static int tx_from_string(const ce_slcan *s, const ce_cfg *c, const char *str, int channel, ce_slcan_tx *tx)
{
    char cmd;
    int ide, rtr, i;
    p_u32 id = 0, dlc = 0, b = 0;

    if (channel == 0)
        channel = (int)c->canSnifferTxBus;
    if (channel == 0 || channel > (int)s->nbuses || channel > CE_CB_BUSES)
        return 0;
    cmd = *str++;
    ide = (cmd == 'T' || cmd == 'R');
    rtr = (cmd == 'r' || cmd == 'R');
    if (rtr)                          /* "TODO: support RTR" in rusEFI too */
        return 0;
    if (!ide) {
        if (!read_hex(str, 3, &id) || id > 0x7ffu)
            return 0;
        str += 3;
    } else {
        if (!read_hex(str, 8, &id) || id > 0x1fffffffu)
            return 0;
        str += 8;
    }
    if (!read_hex(str, 1, &dlc) || dlc > 8)
        return 0;
    str += 1;
    tx->f.id = id;
    tx->f.ext = ide;
    tx->f.len = (int)dlc;
    for (i = 0; i < 8; i++)
        tx->f.d[i] = 0;
    for (i = 0; i < (int)dlc; i++) {
        if (!read_hex(str, 2, &b))
            return 0;
        tx->f.d[i] = (unsigned char)b;
        str += 2;
    }
    tx->bus = channel - 1;
    tx->pending = 1;
    return 1;
}

static int answer(char *resp, const char *s)
{
    int n = 0;
    while (s[n] != '\0') {
        resp[n] = s[n];
        n++;
    }
    return n;
}

static int bell(char *resp)
{
    resp[0] = BELL;
    return 1;
}

static int open_term(ce_slcan *s, const ce_cfg *c, int tx_enabled, char *resp)
{
    if (s->baudrate_configured && !s->terminal_open) {
        s->include_bus = (unsigned char)CE_B(c, canSnifferIncludeBus);     /* fixed for the session */
        s->terminal_open = 1;
        s->transmit_enabled = (unsigned char)tx_enabled;
        resp[0] = '\r';
        return 1;
    }
    return bell(resp);
}

/* executeCommand; the line is NUL terminated */
static int execute(ce_slcan *s, const ce_cfg *c, const char *str, char *resp, ce_slcan_tx *tx)
{
    int channel = 0;

    switch (str[0]) {
    case '*': channel = 1; str++; break;
    case '&': channel = 2; str++; break;
    case '$': channel = 3; str++; break;
    default: break;
    }

    switch (str[0]) {
    case 't':
    case 'r':
        if (s->transmit_enabled && tx_from_string(s, c, str, channel, tx))
            return answer(resp, "z\r");
        return bell(resp);
    case 'T':
    case 'R':
        if (s->transmit_enabled && tx_from_string(s, c, str, channel, tx))
            return answer(resp, "Z\r");
        return bell(resp);
    case 'O':
        return open_term(s, c, 1, resp);
    case 'L':
        return open_term(s, c, 0, resp);
    case 'l':                        /* loopback (non standard) */
        return open_term(s, c, 1, resp);
    case 'C':
        if (s->terminal_open) {
            s->terminal_open = 0;
            s->transmit_enabled = 0;
            s->baud = 0;
            s->ts = 0;
            s->baudrate_configured = 0;
            resp[0] = '\r';
            return 1;
        }
        return bell(resp);
    case 'I':
        return answer(resp, (s->terminal_open ? s->include_bus : CE_B(c, canSnifferIncludeBus)) ? "I1\r" : "I0\r");
    case 'F':
        return answer(resp, "F00\r");        /* slcan_get_status() is always 0 */
    case 'S':
        if (s->terminal_open || str[1] < '0' || str[1] > '8')
            return bell(resp);
        s->baudrate_configured = 1;
        s->baud = (unsigned char)(str[1] - '0');
        resp[0] = '\r';
        return 1;
    case 'U':
    case 'X':
        resp[0] = '\r';
        return 1;
    case 'P':
    case 'A':
    case 'W':
        return bell(resp);
    case 'Z':
        if (s->terminal_open || (str[1] != '0' && str[1] != '1'))
            return bell(resp);
        s->ts = (unsigned char)(str[1] - '0');
        resp[0] = '\r';
        return 1;
    case 'v':
    case 'V':
        return answer(resp, "V1220\r");
    case 'N':
        return answer(resp, "N1234\r");
    default:
        return 0;
    }
}

int ce_slcan_line(ce_slcan *s, const ce_cfg *c, const char *cmd, char *resp, ce_slcan_tx *tx)
{
    int n = 0;
    tx->pending = 0;
    while (cmd[n] != '\0' && n < CE_SLCAN_LINE - 1) {
        s->line[n] = cmd[n];
        n++;
    }
    s->line[n] = '\0';
    s->len = 0;
    return execute(s, c, s->line, resp, tx);
}

int ce_slcan_putc(ce_slcan *s, const ce_cfg *c, int ch, char *resp, ce_slcan_tx *tx)
{
    tx->pending = 0;
    /* ch is a byte: only 1..127 is stored as is, anything else becomes DEL (see the header) */
    s->line[s->len] = (ch >= 1 && ch <= 127) ? (char)ch : (char)127;
    if (ch == '\r') {
        int n = s->len;
        s->line[s->len + 1] = '\0';
        s->len = 0;
        if (n == 0)                      /* readLine returns 0 for an empty line: nothing runs */
            return 0;
        return execute(s, c, s->line, resp, tx);
    }
    s->len++;
    if (s->len >= CE_SLCAN_LINE - 2)     /* no space left for "\r\0": overflow, dropped */
        s->len = 0;
    return 0;
}

void ce_slcan_idle(ce_slcan *s)
{
    s->len = 0;                          /* readLine: no character for 100 ms, start over */
}
