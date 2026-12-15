/* ce_blt.c - OpenBLT target protocol, image check, shared parameters (universal C).
 * Translated from rusEFI firmware/hw_layer/openblt/{hooks.c,shared_params.c,blt_conf.h,
 * efi_blt_ids.h}, firmware/bootloader/bootloader_main.cpp and
 * firmware/bootloader/openblt_chibios/{openblt_flash.cpp,nvm.c,openblt_usb.cpp},
 * firmware/controllers/can/can_rx.cpp at 4185dc5, and OpenBLT Target/Source/xcp.c
 * (1.16.0, (C) Feaser), (C) rusEFI contributors, GPL v3. Changes: no globals (one
 * ce_blt object), the hardware behind function pointers, the XCP response is returned to
 * the caller instead of being sent from inside (so no "cto pending" state: the caller
 * sends before it feeds the next packet), the shared parameters work on a plain byte
 * buffer with explicit little-endian layout (same bytes as rusEFI's packed struct on a
 * little-endian CPU), every address computation is checked for 32-bit overflow.
 * See ce_blt.h. */
#include <string.h>
#include "ce_blt.h"
#include "ce_math.h"

/* ================================================================ configuration */

void ce_blt_cfg_defaults(ce_blt_cfg *c)
{
    memset(c, 0, sizeof(*c));
    c->cto[CE_BLT_IF_CAN] = CE_BLT_CAN_PKT;            /* BOOT_COM_CAN_RX_MAX_DATA */
    c->dto[CE_BLT_IF_CAN] = CE_BLT_CAN_PKT;
    c->cto[CE_BLT_IF_SERIAL] = CE_BLT_PKT_MAX;         /* BOOT_COM_RS232_RX_MAX_DATA */
    c->dto[CE_BLT_IF_SERIAL] = CE_BLT_PKT_MAX;
    c->upload = 0;                                     /* BOOT_XCP_UPLOAD_ENABLE */
    c->station = "cefi";
    c->v_main = 1u;                                    /* OpenBLT 1.16.0 */
    c->v_minor = 16u;
    c->v_patch = 0u;
    c->timeout_ms = 200u;                              /* BOOT_BACKDOOR_ENTRY_TIMEOUT_MS */
    c->app_base = 0x08008000UL;                        /* 32 KB bootloader */
    c->app_end = 0x080C0000UL;                         /* sectors 10 and 11 are the tune */
    c->unit = 4u;
}

void ce_blt_init(ce_blt *b, const ce_blt_cfg *c, const ce_blt_hw *hw)
{
    memset(b, 0, sizeof(*b));
    b->cfg = *c;
    b->hw = *hw;
    if (b->cfg.unit == 0u || b->cfg.unit > sizeof(b->wbuf))
        b->cfg.unit = 4u;
}

int ce_blt_connected(const ce_blt *b)
{
    return b->connected;
}

/* ================================================================ NVM */

/* FlashGetUserProgBaseAddress() .. app_end, overflow safe */
static int in_app(const ce_blt *b, p_u32 addr, p_u32 len)
{
    if (addr < b->cfg.app_base || addr > b->cfg.app_end)
        return 0;
    return len <= b->cfg.app_end - addr;
}

void ce_blt_nvm_reinit(ce_blt *b)
{
    b->wn = 0;
    b->wfail = 0;
}

static int wflush(ce_blt *b)
{
    unsigned i;

    if (b->wfail)
        return 0;
    if (b->wn == 0)
        return 1;
    for (i = b->wn; i < b->cfg.unit; i++)
        b->wbuf[i] = 0xFFu;                 /* rusEFI: the rest of the word stays erased */
    b->wn = 0;
    if (!b->hw.write(b->hw.ctx, b->wbase, b->wbuf, b->cfg.unit))
        b->wfail = 1;                       /* latched until the next session */
    return !b->wfail;
}

/* FlashWrite: don't overwrite the bootloader (nor the tune: cefi); cut the data into
   whole programming units in order; a failure stays latched */
int ce_blt_nvm_write(ce_blt *b, p_u32 addr, const unsigned char *data, p_u32 len)
{
    unsigned u = b->cfg.unit;

    if (!in_app(b, addr, len))
        return 0;
    if (b->wfail)
        return 0;
    while (len) {
        p_u32 base = addr - addr % u;
        unsigned off = (unsigned)(addr - base), k;

        if (b->wn != 0 && base != b->wbase) {     /* crossing into another unit */
            if (!wflush(b))
                return 0;
        }
        if (b->wn == 0) {
            b->wbase = base;
            memset(b->wbuf, 0xFF, sizeof(b->wbuf));
        }
        k = u - off;
        if ((p_u32)k > len)
            k = (unsigned)len;
        memcpy(b->wbuf + off, data, k);
        b->wn = off + k > b->wn ? off + k : b->wn;
        addr += k;
        data += k;
        len -= k;
        if (b->wn == u && !wflush(b))             /* a complete unit goes out at once */
            return 0;
    }
    return 1;
}

int ce_blt_nvm_erase(ce_blt *b, p_u32 addr, p_u32 len)
{
    if (!in_app(b, addr, len))
        return 0;
    if (len == 0u)
        return 1;
    if (b->hw.is_erased && b->hw.is_erased(b->hw.ctx, addr, len))
        return 1;                       /* blank already: no erase */
    return b->hw.erase(b->hw.ctx, addr, len) ? 1 : 0;
}

int ce_blt_nvm_done(ce_blt *b)
{
    int ok = wflush(b);                 /* FlashWriteChecksum is a no-op: see the image */

    return ok;
}

/* ================================================================ image check */

p_u32 ce_blt_image_crc(const unsigned char *img, p_u32 size)
{
    p_u32 crc;

    if (size < CE_BLT_IMG_MIN)
        return 0;
    crc = ce_crc32(0, img, CE_BLT_IMG_CRC);                 /* before the CRC word; the size word is covered, as in FlashVerifyChecksum */
    return ce_crc32(crc, img + CE_BLT_IMG_CRC + 4u, size - (CE_BLT_IMG_CRC + 4u));
}

p_u32 ce_blt_image_sign(unsigned char *img, p_u32 len)
{
    p_u32 crc;

    if (len < CE_BLT_IMG_MIN || (len & 3u) != 0u)
        return 0;
    img[CE_BLT_IMG_SIZE] = (unsigned char)(len & 0xFFu);
    img[CE_BLT_IMG_SIZE + 1u] = (unsigned char)((len >> 8) & 0xFFu);
    img[CE_BLT_IMG_SIZE + 2u] = (unsigned char)((len >> 16) & 0xFFu);
    img[CE_BLT_IMG_SIZE + 3u] = (unsigned char)((len >> 24) & 0xFFu);
    crc = ce_blt_image_crc(img, len);
    img[CE_BLT_IMG_CRC] = (unsigned char)(crc & 0xFFu);
    img[CE_BLT_IMG_CRC + 1u] = (unsigned char)((crc >> 8) & 0xFFu);
    img[CE_BLT_IMG_CRC + 2u] = (unsigned char)((crc >> 16) & 0xFFu);
    img[CE_BLT_IMG_CRC + 3u] = (unsigned char)((crc >> 24) & 0xFFu);
    return crc;
}

static p_u32 le32(const unsigned char *p)
{
    return (p_u32)p[0] | ((p_u32)p[1] << 8) | ((p_u32)p[2] << 16) | ((p_u32)p[3] << 24);
}

int ce_blt_image_ok(const ce_blt *b)
{
    unsigned char hdr[CE_BLT_IMG_MIN], chunk[64];
    p_u32 size, stored, crc, pos;
    p_u32 base = b->cfg.app_base;

    if (!b->hw.read || !b->hw.read(b->hw.ctx, base, hdr, sizeof(hdr)))
        return 0;
    /* "if the first block is blank, there's no code there" */
    if (le32(hdr) == 0xFFFFFFFFUL)
        return 0;
    size = le32(hdr + CE_BLT_IMG_SIZE);
    stored = le32(hdr + CE_BLT_IMG_CRC);
    /* impossibly large (or small: rusEFI's size_t arithmetic would wrap) size is invalid */
    if (size < CE_BLT_IMG_MIN || size > b->cfg.app_end - base)
        return 0;
    crc = ce_crc32(0, hdr, CE_BLT_IMG_CRC);
    pos = CE_BLT_IMG_CRC + 4u;
    /* the rest of the header read above, then the image in chunks */
    crc = ce_crc32(crc, hdr + pos, sizeof(hdr) - pos);
    pos = (p_u32)sizeof(hdr);
    while (pos < size) {
        p_u32 n = size - pos;

        if (n > sizeof(chunk))
            n = (p_u32)sizeof(chunk);
        if (!b->hw.read(b->hw.ctx, base + pos, chunk, n))
            return 0;
        crc = ce_crc32(crc, chunk, n);
        pos += n;
    }
    return crc == stored;
}

/* ================================================================ XCP */

static void set_error(unsigned char *r, unsigned *rn, unsigned code)
{
    r[0] = (unsigned char)CE_XCP_PID_ERR;
    r[1] = (unsigned char)code;
    *rn = 2u;
}

static void put_u32(unsigned char *p, p_u32 v)       /* XcpSetOrderedLong, Intel order */
{
    p[0] = (unsigned char)(v & 0xFFu);
    p[1] = (unsigned char)((v >> 8) & 0xFFu);
    p[2] = (unsigned char)((v >> 16) & 0xFFu);
    p[3] = (unsigned char)((v >> 24) & 0xFFu);
}

static unsigned append_uint(unsigned char *buf, unsigned pos, unsigned v)   /* BltAppendUInt */
{
    unsigned char tmp[10];
    unsigned n = 0;

    do {
        tmp[n++] = (unsigned char)('0' + v % 10u);
        v /= 10u;
    } while (v != 0u);
    while (n > 0u)
        buf[pos++] = tmp[--n];
    return pos;
}

/* upload: the bytes at the MTA into dst (zeros if uploading is off, as OpenBLT) */
static int fetch(ce_blt *b, unsigned char *dst, unsigned n)
{
    if (b->mta_id) {                      /* GET_ID's string (see GET_ID) */
        unsigned i, sl = (unsigned)strlen(b->cfg.station);

        for (i = 0; i < n; i++)
            dst[i] = b->mta + i < sl ? (unsigned char)b->cfg.station[b->mta + i] : 0u;
        return 1;
    }
    if (!b->cfg.upload) {
        memset(dst, 0, n);
        return 1;
    }
    if (!b->hw.read)
        return 0;
    return b->hw.read(b->hw.ctx, b->mta, dst, n);
}

/* BUILD_CHECKSUM: the byte sum over [mta, mta + len), type ADD11 (XcpComputeChecksum).
   OpenBLT adds up whatever is in memory; here it reads through the read hook. */
static int checksum(ce_blt *b, p_u32 len, p_u32 *sum)
{
    unsigned char chunk[64];
    unsigned char cs = 0;
    p_u32 a = b->mta;

    while (len) {
        p_u32 n = len > sizeof(chunk) ? (p_u32)sizeof(chunk) : len;
        p_u32 i;

        if (!b->hw.read || !b->hw.read(b->hw.ctx, a, chunk, n))
            return 0;
        for (i = 0; i < n; i++)
            cs = (unsigned char)(cs + chunk[i]);
        a += n;
        len -= n;
    }
    *sum = cs;
    return 1;
}

unsigned ce_blt_rx(ce_blt *b, int iface, const unsigned char *d, unsigned len,
                   unsigned char *r)
{
    unsigned cto, dto, rn = 0, n;
    p_u32 v;

    if (iface < 0 || iface >= CE_BLT_NIF || len == 0u)
        return 0;
    b->nrx++;
    cto = b->cfg.cto[iface];
    dto = b->cfg.dto[iface];

    /* rusEFI's XcpPacketReceivedHook: one-byte commands, answered at any time */
    if (len == 1u && d[0] == CE_BLT_CMD_VERSION) {
        const char *t = "blt ";
        unsigned pos = 0;

        while (*t)
            r[pos++] = (unsigned char)*t++;
        pos = append_uint(r, pos, b->cfg.v_main);
        r[pos++] = '.';
        pos = append_uint(r, pos, b->cfg.v_minor);
        r[pos++] = '.';
        pos = append_uint(r, pos, b->cfg.v_patch);
        r[pos++] = '\r';
        r[pos++] = '\n';
        b->ntx++;
        return pos;
    }
    if (len == 1u && d[0] == CE_BLT_CMD_SIGNATURE) {
        unsigned pos = 1;

        r[0] = (unsigned char)CE_XCP_PID_RES;
        while (pos < dto && pos < CE_BLT_PKT_MAX && b->cfg.station[pos - 1u] != '\0') {
            r[pos] = (unsigned char)b->cfg.station[pos - 1u];
            pos++;
        }
        b->ntx++;
        return pos;
    }

    if (d[0] == CE_XCP_CONNECT) {
        r[0] = (unsigned char)CE_XCP_PID_RES;
        r[1] = (unsigned char)CE_XCP_RES_PGM;           /* programming only */
        r[2] = 0u;                                      /* Intel byte order */
        r[3] = (unsigned char)cto;
        r[4] = (unsigned char)(dto & 0xFFu);
        r[5] = (unsigned char)((dto >> 8) & 0xFFu);
        r[6] = 1u;                                      /* protocol layer 1.0 */
        r[7] = 1u;                                      /* transport layer 1.0 */
        rn = 8u;
        b->connected = 1;
        b->mta = 0;
        b->mta_id = 0;
        ce_blt_nvm_reinit(b);                           /* NvmInit */
        b->ntx++;
        return rn;
    }
    if (!b->connected)
        return 0;                                       /* ignored until CONNECT */

    switch (d[0]) {
    case CE_XCP_UPLOAD:
        if (len < 2u || d[1] > cto - 1u) {
            set_error(r, &rn, CE_XCP_ERR_RANGE);
            break;
        }
        if (!fetch(b, r + 1, d[1])) {
            set_error(r, &rn, CE_XCP_ERR_RANGE);
            break;
        }
        r[0] = (unsigned char)CE_XCP_PID_RES;
        b->mta += d[1];
        rn = (unsigned)d[1] + 1u;
        break;
    case CE_XCP_SHORT_UPLOAD:
        if (len < 8u || d[1] > cto - 1u) {
            set_error(r, &rn, CE_XCP_ERR_RANGE);
            break;
        }
        b->mta = le32(d + 4);
        b->mta_id = 0;
        if (!fetch(b, r + 1, d[1])) {
            set_error(r, &rn, CE_XCP_ERR_RANGE);
            break;
        }
        r[0] = (unsigned char)CE_XCP_PID_RES;
        b->mta += d[1];
        rn = (unsigned)d[1] + 1u;
        break;
    case CE_XCP_SET_MTA:
        if (len < 8u) {
            set_error(r, &rn, CE_XCP_ERR_RANGE);
            break;
        }
        b->mta = le32(d + 4);
        b->mta_id = 0;
        r[0] = (unsigned char)CE_XCP_PID_RES;
        rn = 1u;
        break;
    case CE_XCP_BUILD_CHECKSUM:
        if (len < 8u || !checksum(b, le32(d + 4), &v)) {
            set_error(r, &rn, CE_XCP_ERR_RANGE);
            break;
        }
        r[0] = (unsigned char)CE_XCP_PID_RES;
        r[1] = (unsigned char)CE_XCP_CS_ADD11;
        r[2] = 0u;
        r[3] = 0u;
        put_u32(r + 4, v);
        rn = 8u;
        break;
    case CE_XCP_GET_ID:
        /* OpenBLT points the MTA at its station id string; the read hook cannot reach
           that, so the MTA is flagged and UPLOAD serves the string (even with uploading
           off, so the id can always be read) */
        r[0] = (unsigned char)CE_XCP_PID_RES;
        r[1] = 0u;
        r[2] = 0u;
        r[3] = 0u;
        put_u32(r + 4, (p_u32)strlen(b->cfg.station));
        rn = 8u;
        b->mta = 0;
        b->mta_id = 1;
        break;
    case CE_XCP_SYNCH:
        set_error(r, &rn, CE_XCP_ERR_SYNCH);
        break;
    case CE_XCP_GET_STATUS:
        r[0] = (unsigned char)CE_XCP_PID_RES;
        r[1] = 0u;
        r[2] = 0u;                                      /* no resource is protected */
        r[3] = 0u;
        r[4] = 0u;
        r[5] = 0u;
        rn = 6u;
        break;
    case CE_XCP_DISCONNECT:
        b->connected = 0;
        r[0] = (unsigned char)CE_XCP_PID_RES;
        rn = 1u;
        break;
    case CE_XCP_PROGRAM_START:
        r[0] = (unsigned char)CE_XCP_PID_RES;
        r[1] = 0u;
        r[2] = 0u;
        r[3] = (unsigned char)cto;
        r[4] = 0u;
        r[5] = 0u;
        r[6] = 0u;
        rn = 7u;
        break;
    case CE_XCP_PROGRAM_MAX:
        n = cto - 1u;
        if (len < 1u + n || !ce_blt_nvm_write(b, b->mta, d + 1, n)) {
            set_error(r, &rn, CE_XCP_ERR_GENERIC);
            break;
        }
        r[0] = (unsigned char)CE_XCP_PID_RES;
        b->mta += n;
        rn = 1u;
        break;
    case CE_XCP_PROGRAM:
        if (len < 2u || d[1] > cto - 2u) {
            set_error(r, &rn, CE_XCP_ERR_RANGE);
            break;
        }
        r[0] = (unsigned char)CE_XCP_PID_RES;
        rn = 1u;
        if (d[1] == 0u) {                               /* end of the programming sequence */
            if (!ce_blt_nvm_done(b))
                set_error(r, &rn, CE_XCP_ERR_GENERIC);
            break;
        }
        if (len < 2u + (unsigned)d[1] || !ce_blt_nvm_write(b, b->mta, d + 2, d[1])) {
            set_error(r, &rn, CE_XCP_ERR_GENERIC);
            break;
        }
        b->mta += d[1];
        break;
    case CE_XCP_PROGRAM_CLEAR:
        if (len < 8u || !ce_blt_nvm_erase(b, b->mta, le32(d + 4))) {
            set_error(r, &rn, CE_XCP_ERR_GENERIC);
            break;
        }
        r[0] = (unsigned char)CE_XCP_PID_RES;
        rn = 1u;
        break;
    case CE_XCP_PROGRAM_RESET:
        /* a host that skips the closing PROGRAM of length 0 still gets its last bytes
           written (OpenBLT's F4 flash driver writes each packet at once; this one buffers) */
        (void)ce_blt_nvm_done(b);
        /* CpuStartUserProgram: checks the image and jumps; returns only if it cannot */
        if (b->hw.start_app)
            b->hw.start_app(b->hw.ctx);
        r[0] = (unsigned char)CE_XCP_PID_RES;
        rn = 1u;
        break;
    case CE_XCP_PROGRAM_PREP:
        set_error(r, &rn, CE_XCP_ERR_GENERIC);          /* no kernel programming */
        break;
    default:
        set_error(r, &rn, CE_XCP_ERR_UNKNOWN);
        break;
    }
    if (rn)
        b->ntx++;
    return rn;
}

/* ================================================================ CAN */

int ce_blt_can_is_ours(const ce_can_frame *f)
{
    return f->ext && f->id == CE_BLT_CAN_RX_ID;
}

int ce_blt_can_is_connect(const ce_can_frame *f)
{
    return ce_blt_can_is_ours(f) && f->len == 2 && f->d[0] == 0xFFu && f->d[1] == 0x00u;
}

int ce_blt_can_rx(ce_blt *b, const ce_can_frame *f, ce_can_frame *reply)
{
    unsigned char r[CE_BLT_PKT_MAX + 1];
    unsigned n;

    if (!ce_blt_can_is_ours(f) || f->len < 1 || f->len > 8)
        return 0;
    n = ce_blt_rx(b, CE_BLT_IF_CAN, f->d, (unsigned)f->len, r);
    if (n == 0u)
        return 0;
    if (n > 8u)
        n = 8u;     /* deviation: the '?' reply "blt 1.16.0\r\n" is 12 bytes; rusEFI would send a
                       CAN frame with DLC 12, here it is cut to the 8 a frame can carry */
    reply->id = CE_BLT_CAN_TX_ID;
    reply->ext = 1;
    reply->len = (int)n;
    memset(reply->d, 0, sizeof(reply->d));
    memcpy(reply->d, r, n);
    return 1;
}

/* ================================================================ serial */

void ce_blt_ser_init(ce_blt_ser *s)
{
    memset(s, 0, sizeof(*s));
}

/* Rs232ReceivePacket, one byte at a time. A partial packet older than the timeout is
   dropped (OpenBLT checks that only when no byte is waiting; checking when the late
   byte arrives is the same for the host). */
unsigned ce_blt_ser_byte(ce_blt_ser *s, unsigned char byte, p_u32 ms, unsigned rx_max)
{
    if (s->want != 0u && ce_time_since(ms, s->start_ms) > CE_BLT_SER_TIMEOUT_MS)
        s->want = 0u;
    if (s->want == 0u) {
        if (byte > 0u && byte <= rx_max && byte <= CE_BLT_PKT_MAX) {
            s->want = byte;
            s->got = 0u;
            s->start_ms = ms;
        } else {
            s->ignored++;                 /* openBltUnexpectedByte */
        }
        return 0u;
    }
    s->pkt[s->got++] = byte;
    if (s->got == s->want) {
        unsigned n = s->want;

        s->want = 0u;
        return n;
    }
    return 0u;
}

unsigned ce_blt_ser_frame(unsigned char *out, const unsigned char *data, unsigned len)
{
    out[0] = (unsigned char)len;
    memcpy(out + 1, data, len);
    return len + 1u;
}

/* ================================================================ boot decision */

int ce_blt_boot_poll(ce_blt_boot *s, const ce_blt_cfg *c, int connected, p_u32 ms)
{
    if (connected) {
        s->was_connected = 1;                           /* a connection attempt was seen */
        return CE_BLT_WAIT;
    }
    if (s->stay || s->was_connected)
        return CE_BLT_WAIT;
    if (c->timeout_ms == 0u || ms >= c->timeout_ms) {
        s->waited = 1;
        return CE_BLT_START;
    }
    return CE_BLT_WAIT;
}

/* ================================================================ shared parameters */

static unsigned sp_sum(const unsigned char *sp)
{
    unsigned i, s = 0;

    for (i = 0; i < 4u + CE_BLT_SP_DATA_LEN; i++)
        s = (s + sp[i]) & 0xFFFFu;
    return s;
}

static void sp_write_sum(unsigned char *sp)
{
    unsigned c = ((~sp_sum(sp)) + 1u) & 0xFFFFu;     /* two's complement */

    sp[14] = (unsigned char)(c & 0xFFu);
    sp[15] = (unsigned char)(c >> 8);
}

int ce_blt_sp_valid(const unsigned char *sp)
{
    unsigned c = ((~sp_sum(sp)) + 1u) & 0xFFFFu;

    return le32(sp) == CE_BLT_SP_ID && sp[14] == (unsigned char)(c & 0xFFu) &&
           sp[15] == (unsigned char)(c >> 8);
}

void ce_blt_sp_init(unsigned char *sp)
{
    unsigned i;

    if (ce_blt_sp_valid(sp))
        return;                           /* a running program set it up */
    put_u32(sp, CE_BLT_SP_ID);
    for (i = 0; i < CE_BLT_SP_DATA_LEN; i++)
        sp[4u + i] = 0u;
    sp_write_sum(sp);
}

int ce_blt_sp_read(const unsigned char *sp, unsigned idx, unsigned char *v)
{
    if (!ce_blt_sp_valid(sp) || idx >= CE_BLT_SP_DATA_LEN || !v)
        return 0;
    *v = sp[4u + idx];
    return 1;
}

int ce_blt_sp_write(unsigned char *sp, unsigned idx, unsigned char v)
{
    if (!ce_blt_sp_valid(sp) || idx >= CE_BLT_SP_DATA_LEN)
        return 0;
    sp[4u + idx] = v;
    sp_write_sum(sp);
    return 1;
}

int ce_blt_reset_loop(unsigned char *sp, int cause, int *wd_reset)
{
    unsigned char wd = 0, sw = 0;

    (void)ce_blt_sp_read(sp, CE_BLT_SP_WD, &wd);
    (void)ce_blt_sp_read(sp, CE_BLT_SP_SW, &sw);
    if (wd_reset)
        *wd_reset = 0;
    if (cause == CE_BLT_RST_WDG) {
        if (wd < 255u)
            wd++;                         /* rusEFI's uint8_t would wrap; a loop stays one */
        if (wd_reset)
            *wd_reset = 1;
    } else if (cause == CE_BLT_RST_SOFT) {
        if (sw < 255u)
            sw++;
    } else {                              /* power on, NRST pin, ...: start counting again */
        wd = 0;
        sw = 0;
    }
    (void)ce_blt_sp_write(sp, CE_BLT_SP_WD, wd);
    (void)ce_blt_sp_write(sp, CE_BLT_SP_SW, sw);
    return wd > CE_BLT_MAX_WD_RESETS || sw > CE_BLT_MAX_SW_RESETS;
}

int ce_blt_boot_requested(unsigned char *sp)
{
    unsigned char v = 0;

    if (ce_blt_sp_read(sp, CE_BLT_SP_BOOT, &v) && v == 1u) {
        (void)ce_blt_sp_write(sp, CE_BLT_SP_BOOT, 0u);
        return 1;
    }
    return 0;
}

void ce_blt_request_boot(unsigned char *sp)
{
    ce_blt_sp_init(sp);                   /* safe on an already set-up area */
    (void)ce_blt_sp_write(sp, CE_BLT_SP_BOOT, 1u);
}

void ce_blt_reset_counters(unsigned char *sp)
{
    (void)ce_blt_sp_write(sp, CE_BLT_SP_WD, 0u);
    (void)ce_blt_sp_write(sp, CE_BLT_SP_SW, 0u);
}
