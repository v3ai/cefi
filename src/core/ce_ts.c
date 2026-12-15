/* ce_ts.c - TunerStudio protocol (universal C).
 * The command set, the error codes, the in-sync rule and the logger commands are
 * translated from rusEFI firmware/console/binary/tunerstudio.cpp (tsProcessOne,
 * handleCrcCommand, handlePlainCommand, handleTestCommand, handleScatteredReadCommand,
 * handleWriteChunkFrame, handleCrc32Check, handlePageReadCommand), tunerstudio_commands.cpp
 * (cmdOutputChannels) and tunerstudio_io.cpp (writeCrcPacket) at 4185dc5, (C) rusEFI
 * contributors, GPL v3.
 *
 * Deviations from rusEFI:
 * - no threads: bytes are fed in and one response at a time is built in tx. A long one goes out
 *   in pieces, header, data and CRC, as writeCrcPacketLarge writes it, and like there the data is
 *   read as it is sent. A tune read that changes meanwhile ends with a wrong CRC, as in rusEFI, and the
 *   host asks again. Output channels change all the time: pieces of one read can be from different
 *   passes of the main loop (a value is never cut in two) and the CRC is of what was sent. rusEFI
 *   sends what fits its 1 KB scratch buffer, and the scattered read, from one copy;
 * - 'Q' and 'F' are also answered framed, and 'A', 'T', 't' framed (rusEFI's
 *   isKnownCommand lacks them); 'Q' and 'S' answer the signature without the terminating NUL that
 *   rusEFI's handleQueryCommand sends (strlen + 1), in the plain and the framed mode alike;
 * - 'V' and the test text carry cefi's version and signature, not rusEFI's hash;
 * - the logger stop command stops whichever mode is running (rusEFI's DisableToothLogger()
 *   only stops the full composite mode, so the primary tooth logger could not be stopped);
 * - burn is immediate (rusEFI waits for the client's CRC check of the page, then validates
 *   and queues the write: settingsBurnPending), there is no tune lock, no preset-refresh
 *   timer;
 * - not translated: '_' and 'b' (perf trace), '>' (simulated CAN), the board command 'j' is
 *   a hook, '4' and 'z' are in rusEFI's list of constants but answered "unknown" there too.
 */
#include <string.h>
#include "ce_ts.h"
#include "ce_cfg.h"
#include "ce_engine.h"      /* ce_och_fields */
#include "p_util.h"

void ce_ts_init(ce_ts *s, const ce_ts_hooks *h)
{
    memset(s, 0, sizeof(*s));
    s->h = *h;
    if (s->h.scatter)
        s->h.page_size[CE_TS_SCATTER_PAGE >> 8] = sizeof(s->scatter);
}

/* --- response builders --- */
static void tx_begin(ce_ts *s, int status)
{
    s->txn = 2;
    s->tx[s->txn++] = (unsigned char)status;
}

static void tx_bytes(ce_ts *s, const unsigned char *p, size_t n)
{
    if (n > CE_TS_TXMAX - 4 - s->txn)
        n = CE_TS_TXMAX - 4 - s->txn;
    memcpy(s->tx + s->txn, p, n);
    s->txn += n;
}

static void tx_end(ce_ts *s)
{
    size_t len = s->txn - 2;
    ce_wr16be(s->tx, (p_u32)len);
    p_store_u32be(s->tx + s->txn, ce_crc32(0, s->tx + 2, len));
    s->txn += 4;
}

/* sendErrorCode: the counters, then the one-byte frame */
static void tx_status(ce_ts *s, int status)
{
    switch (status) {
    case CE_TS_UNDERRUN: s->st.err_underrun++; break;
    case CE_TS_OVERRUN:  s->st.err_overrun++; break;
    case CE_TS_CRC_ERR:  s->st.err_crc++; break;
    case CE_TS_UNKNOWN:  s->st.err_unknown++; break;
    case CE_TS_RANGE:    s->st.err_range++; break;
    case CE_TS_OK:
    case CE_TS_BURN_OK:
        break;
    default:             s->st.err_other++; break;
    }
    tx_begin(s, status);
    tx_end(s);
}

/* sendResponse(TS_CRC, data, n) */
static void tx_data(ce_ts *s, const unsigned char *p, size_t n)
{
    tx_begin(s, CE_TS_OK);
    tx_bytes(s, p, n);
    tx_end(s);
}

static void tx_raw(ce_ts *s, const char *str)
{
    size_t n = strlen(str);
    if (n > CE_TS_TXMAX)
        n = CE_TS_TXMAX;
    memcpy(s->tx, str, n);
    s->txn = n;
}

/* --- long responses --- */
#define CE_TS_M_OCH     1
#define CE_TS_M_PAGE    2
#define CE_TS_M_SCATTER 3       /* m_off, m_end: entries of the offset page, not bytes */
#define CE_TS_M_TOOTH   4

static void pg_read(ce_ts *s, int pg, size_t off, unsigned char *out, size_t n);
static size_t scatter_fill(ce_ts *s, unsigned char *out, size_t cap);

static void more_end(ce_ts *s)
{
    if (s->m_tb) {
        ce_tlog_lent_back(s->h.tlog, s->m_tb, s->m_stamp);
        s->m_tb = 0;
    }
    s->m_src = 0;
}

static size_t type_size(const char *t)
{
    return t[1] == '0' ? 1u : (t[1] == '1' ? 2u : 4u);       /* "U08", "S16", "F32" */
}

/* the last place at or before `at` in the output channels where no value is cut in two (not every
   value is aligned to its size) */
static size_t och_cut(size_t at)
{
    int i;
    size_t f;

    for (i = 0; i < ce_och_nfields; i++) {
        f = (size_t)ce_och_fields[i].offset;
        if (f < at && f + type_size(ce_och_fields[i].type) > at) {
            at = f;
            i = -1;                         /* look again: another one may lie across that */
        }
    }
    return at;
}

/* the next piece, behind what is in tx already (the header, in the first): up to CE_TS_BLOCK bytes
   of the data, and the CRC behind the last */
static void more_step(ce_ts *s)
{
    unsigned char *o = s->tx + s->txn;
    size_t n = s->m_end - s->m_off, cut;

    s->m_stall = 0;
    if (s->m_tb && !ce_tlog_lent(s->h.tlog, s->m_stamp)) {
        more_end(s);                /* the log was stopped: that memory is somebody else's now */
        s->st.err_other++;
        return;                     /* the host times out on the rest and asks again */
    }
    if (s->m_src == CE_TS_M_SCATTER) {
        n = scatter_fill(s, o, CE_TS_BLOCK);
    } else {
        if (n > CE_TS_BLOCK) {
            n = CE_TS_BLOCK;
            if (s->m_src == CE_TS_M_OCH) {
                cut = och_cut(s->m_off + n);
                if (cut > s->m_off)
                    n = cut - s->m_off;
            }
        }
        if (n != 0) {
            if (s->m_src == CE_TS_M_OCH)
                s->h.och(s->h.ctx, o, s->m_off, n);
            else if (s->m_src == CE_TS_M_PAGE)
                pg_read(s, s->m_pg, s->m_off, o, n);
            else
                memcpy(o, s->m_tb->ent + s->m_off, n);
        }
        s->m_off += n;
    }
    if (!s->m_crcd)
        s->m_crc = ce_crc32(s->m_crc, o, n);
    s->txn += n;
    if (s->m_off >= s->m_end) {
        p_store_u32be(s->tx + s->txn, s->m_crc);
        s->txn += 4;
        more_end(s);
    }
}

/* a response of cnt bytes of data from src; its first piece */
static void more_begin(ce_ts *s, int src, size_t off, size_t end, size_t cnt)
{
    size_t at, n;

    ce_wr16be(s->tx, (p_u32)cnt + 1u);
    s->tx[2] = CE_TS_OK;
    s->txn = 3;
    s->m_crc = ce_crc32(0, s->tx + 2, 1);
    s->m_crcd = 0;
    if (src == CE_TS_M_PAGE && cnt > CE_TS_BLOCK) {
        /* the CRC first, then the data, as writeCrcPacketLarge: a tune that changes between the
           pieces gives an answer the host refuses, not a mix of two tunes */
        for (at = off; at < end; at += n) {
            n = end - at > CE_TS_BLOCK ? (size_t)CE_TS_BLOCK : end - at;
            pg_read(s, s->m_pg, at, s->tx + 3, n);
            s->m_crc = ce_crc32(s->m_crc, s->tx + 3, n);
        }
        s->m_crcd = 1;
    }
    s->m_src = (unsigned char)src;
    s->m_off = off;
    s->m_end = end;
    more_step(s);
}

int ce_ts_more(const ce_ts *s)
{
    return s->m_src != 0;
}

void ce_ts_drop(ce_ts *s)
{
    more_end(s);
    s->k_on = 0;
    s->txn = 0;
    s->rxn = 0;
    s->in_sync = 0;
}

void ce_ts_alive(ce_ts *s)
{
    s->m_stall = 0;
}

/* a response is pending or being worked on: no command is looked at */
static p_bool busy(const ce_ts *s)
{
    return (p_bool)(s->txn != 0 || s->k_on || s->m_src != 0);
}

static size_t put_str(char *o, size_t at, size_t cap, const char *str)
{
    while (*str && at + 1u < cap)
        o[at++] = *str++;
    o[at] = 0;
    return at;
}

static size_t put_udec(char *o, size_t at, size_t cap, p_u32 u)
{
    char t[24];
    size_t n = 0;

    do {
        t[n++] = (char)('0' + (int)(u % 10u));
        u /= 10u;
    } while (u != 0u && n < sizeof(t) - 1u);
    while (n > 0u && at + 1u < cap)
        o[at++] = t[--n];
    o[at] = 0;
    return at;
}

static size_t put_dec(char *o, size_t at, size_t cap, long v)
{
    if (v < 0) {
        at = put_str(o, at, cap, "-");
        return put_udec(o, at, cap, (p_u32)(-(v + 1)) + 1u);
    }
    return put_udec(o, at, cap, (p_u32)v);
}

/* ---------------------------------------------------------------- pages */

/* the wire page number (identifier >> 8) to the internal page index, and back (the same
   permutation): see ce_ts.h */
const unsigned char ce_ts_pg_of_id[CE_TS_NPAGES] = { 0, 5, 4, 3, 2, 1 };

/* validateOffsetCount, true if the range fits */
static p_bool in_range(size_t size, p_u32 off, p_u32 cnt)
{
    return (p_bool)((size_t)off <= size && (size_t)cnt <= size - (size_t)off);
}

/* the wire page number of the identifier, -1 if there is no such page in this firmware (the
   identifiers are 0x0000, 0x0100, ... as rusEFI's) */
static int get_wire(const ce_ts *s, p_u32 id)
{
    p_u32 w;

    if ((id & 0xFFu) != 0u)
        return -1;
    w = id >> 8;
    if (w >= (p_u32)CE_TS_NPAGES || s->h.page_size[w] == 0)
        return -1;
    return (int)w;
}

/* the internal page index and the checked range: P_FALSE if there is no such page or the
   range is outside it */
static p_bool get_range(const ce_ts *s, p_u32 id, p_u32 off, p_u32 cnt, int *pg)
{
    int w = get_wire(s, id);

    if (w < 0 || !in_range(s->h.page_size[w], off, cnt))
        return P_FALSE;
    *pg = (int)ce_ts_pg_of_id[w];
    return P_TRUE;
}

/* the page bytes: the scatter offsets are ce_ts's own, the others come from the hooks */
static void pg_read(ce_ts *s, int pg, size_t off, unsigned char *out, size_t n)
{
    if (pg == CE_PG_SCATTER)
        memcpy(out, s->scatter + off, n);
    else
        s->h.page_read(s->h.ctx, pg, off, out, n);
}

/* page, offset, count with 16-bit arguments from p[1..6] (n bytes in all) */
static p_bool args16(const unsigned char *p, size_t n, p_u32 *page, p_u32 *off, p_u32 *cnt)
{
    if (n < 7)
        return P_FALSE;
    *page = ce_rd16le(p + 1);
    *off = ce_rd16le(p + 3);
    *cnt = ce_rd16le(p + 5);
    return P_TRUE;
}

/* the same with 32-bit arguments (the '(' and 'K' commands) */
static p_bool args32(const unsigned char *p, size_t n, p_u32 *page, p_u32 *off, p_u32 *cnt)
{
    if (n < 13)
        return P_FALSE;
    *page = p_load_u32le(p + 1);
    *off = p_load_u32le(p + 5);
    *cnt = p_load_u32le(p + 9);
    return P_TRUE;
}

/* handlePageReadCommand */
static void do_read(ce_ts *s, p_u32 page, p_u32 off, p_u32 cnt)
{
    int pg;

    s->st.read_page++;
    if (!get_range(s, page, off, cnt, &pg) || cnt > CE_TS_READ_MAX) {
        tx_status(s, CE_TS_RANGE);
        return;
    }
    s->m_pg = (unsigned char)pg;
    more_begin(s, CE_TS_M_PAGE, (size_t)off, (size_t)off + (size_t)cnt, (size_t)cnt);
}

/* handleCrc32Check: the range is worked on CE_TS_KCHUNK bytes per ce_ts_tick, the reply follows
   when it is done (ce_ts_tick) */
static void do_crc(ce_ts *s, p_u32 page, p_u32 off, p_u32 cnt)
{
    int pg;

    s->st.crc32_check++;
    if (!get_range(s, page, off, cnt, &pg)) {
        tx_status(s, CE_TS_RANGE);
        return;
    }
    s->k_on = 1;
    s->k_pg = (unsigned char)pg;
    s->k_off = (size_t)off;
    s->k_end = (size_t)off + (size_t)cnt;
    s->k_crc = 0;
}

/* handleWriteChunkFrame */
static void do_write(ce_ts *s, const unsigned char *p, size_t n)
{
    p_u32 page, off, cnt;
    int pg;

    s->st.write_chunk++;
    if (!args16(p, n, &page, &off, &cnt)) {
        tx_status(s, CE_TS_UNDERRUN);
        return;
    }
    /* [tag:ts_chunk_write_payload_bound]: count must fit in what was received */
    if (cnt > n - 7) {
        tx_status(s, CE_TS_UNDERRUN);
        return;
    }
    if (!get_range(s, page, off, cnt, &pg)) {
        tx_status(s, CE_TS_RANGE);
        return;
    }
    if (pg == CE_PG_SCATTER) {
        memcpy(s->scatter + off, p + 7, cnt);
        tx_status(s, CE_TS_OK);
        return;
    }
    tx_status(s, s->h.page_write(s->h.ctx, pg, off, p + 7, cnt));
}

/* cmdOutputChannels. rusEFI has no size limit here; without an och_size to check against, cefi
   refuses what one tune read may not have either. */
static void do_och(ce_ts *s, size_t off, size_t cnt)
{
    if (s->h.och_size ? (off > s->h.och_size || cnt > s->h.och_size - off) : cnt > CE_TS_READ_MAX) {
        tx_status(s, CE_TS_RANGE);
        return;
    }
    s->st.output++;
    more_begin(s, CE_TS_M_OCH, off, off + cnt, cnt);
}

/* handleScatteredReadCommand: page 2 holds up to 128 entries, a 3-bit type (0 unused,
   1..4 = 1/2/4/8 bytes) in the top bits and a 13-bit output channel offset */
static void do_scatter(ce_ts *s)
{
    size_t i, cnt = 0;
    unsigned type;

    s->st.scatter++;
    for (i = 0; i < CE_TS_SCATTER_COUNT; i++) {
        type = (unsigned)(ce_rd16le(s->scatter + 2u * i) >> 13);
        if (type > 4u) {            /* #10155: reject before any part goes out */
            tx_status(s, CE_TS_RANGE);
            return;
        }
        if (type != 0u)
            cnt += (size_t)1 << (type - 1u);
    }
    more_begin(s, CE_TS_M_SCATTER, 0u, CE_TS_SCATTER_COUNT, cnt);
}

/* the values of the next entries, as many as fit in cap whole; returns their bytes */
static size_t scatter_fill(ce_ts *s, unsigned char *out, size_t cap)
{
    size_t size, off, n = 0;
    unsigned type;
    p_u32 packed;

    for (; s->m_off < s->m_end; s->m_off++) {
        packed = ce_rd16le(s->scatter + 2u * s->m_off);
        type = (unsigned)(packed >> 13);
        off = (size_t)(packed & 0x1FFFu);
        if (type == 0u)
            continue;
        size = (size_t)1 << (type - 1u);
        if (n + size > cap)
            break;
        /* rusEFI copyRange() reads whatever the live data has there; outside it: zeros */
        if (s->h.och_size && off + size > s->h.och_size)
            memset(out + n, 0, size);
        else
            s->h.och(s->h.ctx, out + n, off, size);
        n += size;
    }
    return n;
}

/* handleTestCommand: a text line, unframed */
static void do_test(ce_ts *s)
{
    char *o = (char *)s->tx;
    size_t at = 0, cap = 256;
    int code = 0;
    const char *err = s->h.error ? s->h.error(s->h.ctx, &code) : 0;

    s->st.test++;
    /* deviation: rusEFI's reply also carries the signature's terminating NUL
       (sizeof(QUOTE(SIGNATURE_HASH))); cefi leaves it out, TunerStudio reads up to the tag */
    o[0] = 0;
    at = put_str(o, at, cap, s->h.signature);
    at = put_str(o, at, cap, " ");
    at = put_dec(o, at, cap, code);
    at = put_str(o, at, cap, " ");
    at = put_udec(o, at, cap, s->st.test);
    at = put_str(o, at, cap, " uptime=");
    at = put_udec(o, at, cap, s->h.uptime ? s->h.uptime(s->h.ctx) : 0u);
    at = put_str(o, at, cap, "s ");
    at = put_str(o, at, cap, s->h.build ? s->h.build : "");
    at = put_str(o, at, cap, " ts_p_alive\r\n");     /* PROTOCOL_TEST_RESPONSE_TAG */
    if (err && err[0]) {
        at = put_str(o, at, cap, "error=");
        at = put_str(o, at, cap, err);
        at = put_str(o, at, cap, "\r\n");
    }
    s->txn = at;
}

static p_bool known(int c)
{
    switch (c) {
    case 'Q': case 'S': case 'F': case 'O': case 'A': case 'R': case '(': case 'C':
    case 'B': case 'k': case 'K': case 'Z': case 'V': case 'e': case 'G': case 'E':
    case 'T': case 't': case 'L': case 'j': case 'l': case '8': case '9':
        return P_TRUE;
    default:
        return P_FALSE;
    }
}

/* the composite logger buffer, as a long response (writeCrcPacket with allowLongPackets) */
static void send_tooth_buffer(ce_ts *s)
{
    ce_tl_buf *b = ce_tlog_lend(s->h.tlog, &s->m_stamp);

    if (!b) {                       /* TS asked for a buffer and there is none */
        tx_status(s, CE_TS_RANGE);
        return;
    }
    s->m_tb = b;
    more_begin(s, CE_TS_M_TOOTH, 0u, (size_t)b->n * CE_TL_PACKET, (size_t)b->n * CE_TL_PACKET);
}

/* handleCrcCommand: p[0] is the command, n the payload length */
static void command(ce_ts *s, const unsigned char *p, size_t n)
{
    p_u32 page, off, cnt;
    size_t i;
    unsigned char buf[CE_TS_BLOCK];
    char line[CE_TS_RXMAX];
    int r, w;

    s->st.total++;
    switch (p[0]) {
    case 'Q':
    case 'S':
        s->st.query++;
        tx_data(s, (const unsigned char *)s->h.signature, strlen(s->h.signature));
        return;
    case 'F':
        tx_data(s, (const unsigned char *)"001", 3);
        return;
    case 'V':
        /* handleGetVersion: "name vNN@hash" with its NUL */
        tx_data(s, (const unsigned char *)(s->h.version ? s->h.version : s->h.signature),
                strlen(s->h.version ? s->h.version : s->h.signature) + 1u);
        return;
    case 'e': {
        int code = 0;
        const char *err = s->h.error ? s->h.error(s->h.ctx, &code) : 0;
        if (!err)
            err = "";
        tx_data(s, (const unsigned char *)err, strlen(err));
        return;
    }
    case 'O':
        if (n == 1) {               /* no offset and size: the whole of it */
            if (s->h.och_size == 0)
                tx_status(s, CE_TS_RANGE);
            else
                do_och(s, 0, s->h.och_size);
            return;
        }
        if (n < 5) {
            tx_status(s, CE_TS_RANGE);
            return;
        }
        do_och(s, (size_t)ce_rd16le(p + 1), (size_t)ce_rd16le(p + 3));
        return;
    case 'A':
        if (s->h.och_size == 0)
            tx_status(s, CE_TS_RANGE);
        else
            do_och(s, 0, s->h.och_size);
        return;
    case '9':
        if (!s->h.scatter)
            tx_status(s, CE_TS_UNKNOWN);
        else
            do_scatter(s);
        return;
    case 'R':
        if (!args16(p, n, &page, &off, &cnt)) {
            tx_status(s, CE_TS_RANGE);
            return;
        }
        do_read(s, page, off, cnt);
        return;
    case '(':
        if (args32(p, n, &page, &off, &cnt))
            do_read(s, page, off, cnt);
        return;                     /* a short one is ignored, as in rusEFI */
    case 'C':
        do_write(s, p, n);
        return;
    case 'B':
        if (n < 3) {
            tx_status(s, CE_TS_RANGE);
            return;
        }
        s->st.burn++;
        w = get_wire(s, ce_rd16le(p + 1));
        if (w < 0)
            tx_status(s, CE_TS_RANGE);
        else if (ce_ts_pg_of_id[w] == CE_PG_SCATTER)
            tx_status(s, CE_TS_BURN_OK);        /* TS_PAGE_SCATTER_OFFSETS: nothing to do */
        else
            tx_status(s, s->h.burn ? s->h.burn(s->h.ctx, (int)ce_ts_pg_of_id[w]) : CE_TS_BUSY);
        return;
    case 'k':
        if (!args16(p, n, &page, &off, &cnt)) {
            tx_status(s, CE_TS_RANGE);
            return;
        }
        do_crc(s, page, off, cnt);
        return;
    case 'K':
        if (args32(p, n, &page, &off, &cnt))
            do_crc(s, page, off, cnt);
        return;
    case 'Z':
        if (n < 5 || !s->h.command) {
            tx_status(s, n < 5 ? CE_TS_RANGE : CE_TS_UNKNOWN);
            return;
        }
        tx_status(s, s->h.command(s->h.ctx, (unsigned)ce_rd16be(p + 1), (unsigned)ce_rd16be(p + 3)));
        return;
    case 'G':
        s->st.text++;
        if (!s->h.text) {
            tx_status(s, CE_TS_UNKNOWN);
            return;
        }
        tx_begin(s, CE_TS_OK);
        i = s->h.text(s->h.ctx, buf, sizeof(buf));
        tx_bytes(s, buf, i);
        tx_end(s);
        return;
    case 'E':
        if (!s->h.exec) {
            tx_status(s, CE_TS_UNKNOWN);
            return;
        }
        /* handleExecuteCommand: terminate, trim, run */
        memcpy(line, p + 1, n - 1);
        line[n - 1] = 0;
        {
            char *t = line;
            size_t len;
            while (*t == ' ')
                t++;
            len = strlen(t);
            while (len > 0 && t[len - 1] == ' ')
                t[--len] = 0;
            s->h.exec(s->h.ctx, t);
        }
        tx_status(s, CE_TS_OK);
        return;
    case 'T':
    case 't':
        do_test(s);
        return;
    case 'L':
        buf[0] = (unsigned char)(s->h.bootloader ? s->h.bootloader(s->h.ctx) : 0);
        tx_data(s, buf, 1);
        return;
    case 'j':
        r = s->h.board ? s->h.board(s->h.ctx, p + 1, n - 1, buf, sizeof(buf)) : -1;
        if (r < 0)
            tx_status(s, CE_TS_UNKNOWN);
        else
            tx_data(s, buf, (size_t)r);
        return;
    case 'l':
        if (!s->h.tlog) {
            tx_status(s, CE_TS_UNKNOWN);
            return;
        }
        if (n < 2)
            return;                 /* dunno what that was: rusEFI sends nothing */
        switch (p[1]) {
        case CE_TL_ENABLE:
            ce_tlog_enable(s->h.tlog, CE_TLM_FULL);
            tx_status(s, CE_TS_OK);
            return;
        case CE_TL_PRI_ENABLE:
            ce_tlog_enable(s->h.tlog, CE_TLM_PRIMARY);
            tx_status(s, CE_TS_OK);
            return;
        case CE_TL_DISABLE:
            /* deviation: rusEFI's DisableToothLogger() = Full mode only */
            ce_tlog_disable(s->h.tlog, s->h.tlog->mode);
            tx_status(s, CE_TS_OK);
            return;
        case CE_TL_READ:
            send_tooth_buffer(s);
            return;
        default:
            return;
        }
    case '8':                       /* TS_GET_COMPOSITE_BUFFER_DONE_DIFFERENTLY */
        if (!s->h.tlog || !ce_tlog_enable_if_not(s->h.tlog, CE_TLM_FULL))
            tx_status(s, CE_TS_RANGE);          /* the logger is busy in another mode */
        else
            send_tooth_buffer(s);
        return;
    default:
        tx_status(s, CE_TS_UNKNOWN);
        return;
    }
}

static void drop(ce_ts *s, size_t k)
{
    memmove(s->rx, s->rx + k, s->rxn - k);
    s->rxn -= k;
}

/* handlePlainCommand: single bytes outside a frame */
static void plain(ce_ts *s, int c)
{
    switch (c) {
    case 'Q':
    case 'S':
        s->st.query++;
        tx_raw(s, s->h.signature);
        break;
    case 'F':
        tx_raw(s, "001");
        break;
    case 'T':
    case 't':
        do_test(s);
        break;
    default:
        break;
    }
}

/* handle at most one command at the start of rx */
static p_bool parse(ce_ts *s)
{
    size_t len;

    if (s->rxn == 0 || busy(s))
        return P_FALSE;
    /* frame lengths are < 0x0200, so a first byte of 'Q' (0x51) etc. is a plain probe */
    if (s->rx[0] >= 2u) {
        plain(s, s->rx[0]);
        drop(s, 1);
        return P_TRUE;
    }
    if (s->rxn < 2)
        return P_FALSE;
    len = (size_t)ce_rd16be(s->rx);
    if (len == 0 || len + 6 > CE_TS_RXMAX) {
        if (s->in_sync) {           /* send an error only if we were in sync */
            s->in_sync = 0;
            tx_status(s, CE_TS_RANGE);
        }
        drop(s, 1);
        return P_TRUE;
    }
    /* out of sync: look at the command byte before waiting for the rest */
    if (!s->in_sync && s->rxn >= 3 && !known(s->rx[2])) {
        drop(s, 1);
        return P_TRUE;
    }
    if (s->rxn < len + 6)
        return P_FALSE;
    if (s->in_sync && !known(s->rx[2])) {
        s->in_sync = 0;
        tx_status(s, CE_TS_UNKNOWN);
    } else if (p_load_u32be(s->rx + 2 + len) != ce_crc32(0, s->rx + 2, len)) {
        s->crc_errors++;
        if (s->in_sync) {
            s->in_sync = 0;
            tx_status(s, CE_TS_CRC_ERR);
        }
    } else {
        s->in_sync = 1;             /* a known command with a good CRC and size */
        s->frames++;
        command(s, s->rx + 2, len);
    }
    drop(s, len + 6);
    return P_TRUE;
}

size_t ce_ts_rx(ce_ts *s, const unsigned char *data, size_t n, p_u32 ms)
{
    size_t used = 0, k;

    if (s->m_src != 0 && s->txn == 0) {
        more_step(s);
        s->rx_ms = ms;                  /* what came in meanwhile is not a stalled frame */
    }
    while (!busy(s) && parse(s))        /* a command still buffered from before */
        ;
    while (used < n && !busy(s)) {
        k = CE_TS_RXMAX - s->rxn;
        if (k > n - used)
            k = n - used;
        if (k == 0) {          /* cannot happen (a full buffer always parses); be safe */
            s->rxn = 0;
            continue;
        }
        memcpy(s->rx + s->rxn, data + used, k);
        s->rxn += k;
        used += k;
        s->rx_ms = ms;
        while (!busy(s) && parse(s))
            ;
    }
    return used;
}

/* a pending 'k': the next CE_TS_KCHUNK bytes of the range into the CRC; the reply when done */
static void k_step(ce_ts *s)
{
    unsigned char buf[CE_TS_KCHUNK];
    size_t n = s->k_end - s->k_off;

    if (n > CE_TS_KCHUNK)
        n = CE_TS_KCHUNK;
    if (n > 0) {
        pg_read(s, s->k_pg, s->k_off, buf, n);
        s->k_crc = ce_crc32(s->k_crc, buf, n);
        s->k_off += n;
    }
    if (s->k_off >= s->k_end) {
        s->k_on = 0;
        tx_begin(s, CE_TS_OK);
        p_store_u32be(buf, s->k_crc);
        tx_bytes(s, buf, 4);
        tx_end(s);
    }
}

#define CE_TS_STALL_STEP 20u        /* the most one ce_ts_tick adds to the wait, ms */

void ce_ts_tick(ce_ts *s, p_u32 ms)
{
    p_u32 late;

    if (s->k_on && s->txn == 0)
        k_step(s);
    if (s->m_src != 0 && s->txn == 0) {
        more_step(s);
        s->rx_ms = ms;
    } else if (s->m_src != 0) {
        /* The host does not take the piece in tx. Only time in which the main loop ran counts: after
           a flash erase the link has had no chance to send either. */
        late = ce_time_since(ms, s->m_ms);
        s->m_stall = (p_u16)(s->m_stall + (late > CE_TS_STALL_STEP ? CE_TS_STALL_STEP : late));
        if (s->m_stall >= CE_TS_STALL_MS) {
            more_end(s);
            s->rx_ms = ms;
            s->st.err_other++;
        }
    }
    s->m_ms = ms;
    if (s->rxn != 0 && !s->k_on && s->m_src == 0 && ce_time_since(ms, s->rx_ms) > 200u) {
        /* "not enough bytes in stream": an underrun, but only if we were in sync */
        if (s->in_sync && s->rx[0] < 2u && s->txn == 0) {
            s->in_sync = 0;
            tx_status(s, CE_TS_UNDERRUN);
        }
        s->rxn = 0;
    }
    while (!busy(s) && parse(s))
        ;
}
