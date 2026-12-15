/* ce_msc.c - USB mass storage: bulk-only transport and SCSI block commands (universal C).
 * Translated from rusEFI firmware/hw_layer/mass_storage/mass_storage_device.cpp (the
 * bulk-only transport: CBW checks, CSW, residue, the zero-length packet for a command that
 * produces no data, Bulk-Only Reset, Get Max LUN) at 4185dc5, (C) rusEFI contributors,
 * GPL v3. The SCSI command set (INQUIRY, REQUEST SENSE, MODE SENSE, READ CAPACITY,
 * READ/WRITE(10), ...) is not a translation: rusEFI gets it from ChibiOS-Contrib's
 * lib_scsi, which is not in the reference tree, so it was written from SPC-2 and SBC-2 to
 * answer what lib_scsi answers.
 * Deviations: a request to the card that answered "busy" is remembered and finished even
 * when its command is abandoned (reset, detach), where rusEFI's attachLun waits for the
 * running command; a polled state machine instead of a thread that blocks in USB transfers
 * (so there are no data-phase timeouts: the host's own timeout and Bulk-Only Reset
 * recover); block callbacks may answer "busy"; the INQUIRY serial number and a few
 * rarely used commands (VERIFY, SYNCHRONIZE CACHE, START STOP) just succeed; direction
 * mismatches end in a stall and a phase error CSW as the BOT specification's "13 cases"
 * say, where rusEFI's code lets lib_scsi run into them. */
#include <string.h>
#include "ce_msc.h"
#include "p_util.h"

enum { S_CBW, S_IN, S_OUT, S_CSW };

#define CBW_SIG 0x43425355UL
#define CSW_SIG 0x53425355UL
#define ST_PASSED 0
#define ST_FAILED 1
#define ST_PHASE  2

/* sense keys */
#define SK_NOT_READY 2
#define SK_MEDIUM    3
#define SK_ILLEGAL   5
#define SK_UNIT_ATT  6
#define SK_DATA_PROT 7

static void sense(ce_msc_lun *l, unsigned char sk, unsigned char asc, unsigned char ascq)
{
    l->sk = sk;
    l->asc = asc;
    l->ascq = ascq;
}

static void copy_pad(char *dst, size_t width, const char *src)
{
    size_t i = 0;

    if (src)
        for (; i < width && src[i] != '\0'; i++)
            dst[i] = src[i];
    for (; i < width; i++)
        dst[i] = ' ';
    dst[width] = '\0';
}

void ce_msc_set_lun(ce_msc *m, int i, const char *vendor, const char *product, const char *serial)
{
    ce_msc_lun *l;

    if (i < 0 || i >= m->nluns)
        return;
    l = &m->lun[i];
    copy_pad(l->vendor, 8, vendor);
    copy_pad(l->product, 16, product);
    copy_pad(l->revision, 4, "0001");
    copy_pad(l->serial, 8, serial);
}

void ce_msc_init(ce_msc *m, int nluns)
{
    int i;

    memset(m, 0, sizeof(*m));
    m->nluns = nluns < 1 ? 1 : (nluns > CE_MSC_LUNS ? CE_MSC_LUNS : nluns);
    for (i = 0; i < m->nluns; i++)
        ce_msc_set_lun(m, i, "cefi", "Mass Storage", "0000000");
    m->state = S_CBW;
}

static void make_csw(ce_msc *m);

void ce_msc_attach(ce_msc *m, int i, ce_blk_rd rd, ce_blk_wr wr, void *ctx, p_u32 nblocks)
{
    ce_msc_lun *l;

    if (i < 0 || i >= m->nluns)
        return;
    l = &m->lun[i];
    l->rd = rd;
    l->wr = wr;
    l->ctx = ctx;
    l->nblocks = rd ? nblocks : 0u;
    l->unit_attention = 1;
    /* a command of this unit that is running cannot continue on the old medium */
    if (m->cur == i && (m->state == S_IN || m->state == S_OUT)) {
        if (m->pend)
            m->pend_abandoned = 1;      /* the old medium's request still runs to its end */
        m->blocks_left = 0;
        m->status = ST_FAILED;
        sense(l, SK_NOT_READY, 0x3Au, 0);
        m->buf_off = m->buf_n = 0;
        if (m->state == S_OUT) {
            m->stall |= CE_MSC_STALL_OUT;
            make_csw(m);                /* failed, the rest of the data refused */
        } else {
            m->limit = m->moved;
        }
    }
}

void ce_msc_reset(ce_msc *m)
{
    if (m->pend)
        m->pend_abandoned = 1;          /* the card still owes an answer: ce_msc_poll takes it */
    m->state = S_CBW;
    m->stall = 0;
    m->cbw_n = 0;
    m->buf_n = m->buf_off = 0;
    m->blocks_left = 0;
    m->zlp = 0;
}

int ce_msc_max_lun(const ce_msc *m)
{
    return m->nluns - 1;
}

int ce_msc_idle(const ce_msc *m)
{
    return m->state == S_CBW && !m->pend;
}

int ce_msc_lun_quiet(const ce_msc *m, int lun)
{
    return !m->pend || m->pend_lun != lun;
}

unsigned ce_msc_stall(const ce_msc *m)
{
    return m->stall;
}

void ce_msc_unstall(ce_msc *m, unsigned bits)
{
    m->stall &= ~bits;
}

static void be32(unsigned char *p, p_u32 v)
{
    p_store_u32be(p, v);
}

/* ---- the commands ------------------------------------------------------------------ */

/* the command's answer is in buf[0..n): set up the data-in phase */
static void answer(ce_msc *m, size_t n, p_u32 alloc)
{
    m->buf_n = n;
    m->buf_off = 0;
    m->limit = (p_u32)n < alloc ? (p_u32)n : alloc;
}

static p_u32 cdb_len10(const unsigned char *cb)
{
    return ((p_u32)cb[7] << 8) | cb[8];
}

/* run the SCSI command of the CBW. Sets m->status, the unit's sense, and one of: no data,
   a data-in answer in buf, a block read (blocks_left/lba), a block write. Returns the data
   direction the command needs: 0 none, 1 in, 2 out. */
static int run_cmd(ce_msc *m)
{
    ce_msc_lun *l = &m->lun[m->cur];
    const unsigned char *cb = m->cb;
    p_u32 lba, n;
    size_t i;

    m->status = ST_PASSED;
    m->limit = 0;
    m->buf_n = m->buf_off = 0;
    m->blocks_left = 0;

    /* a medium change is reported once, to every command but these */
    if (cb[0] != 0x12u && cb[0] != 0x03u && l->unit_attention) {
        l->unit_attention = 0;
        sense(l, SK_UNIT_ATT, 0x28u, 0);
        m->status = ST_FAILED;
        return 0;
    }
    switch (cb[0]) {
    case 0x00:                                   /* TEST UNIT READY */
        if (l->nblocks == 0u) {
            sense(l, SK_NOT_READY, 0x3Au, 0);
            m->status = ST_FAILED;
        }
        return 0;
    case 0x03:                                   /* REQUEST SENSE */
        memset(m->buf, 0, 18);
        m->buf[0] = 0x70u;
        if (l->unit_attention) {
            m->buf[2] = SK_UNIT_ATT;
            m->buf[12] = 0x28u;
            l->unit_attention = 0;
        } else {
            m->buf[2] = l->sk;
            m->buf[12] = l->asc;
            m->buf[13] = l->ascq;
        }
        m->buf[7] = 10u;
        sense(l, 0, 0, 0);
        answer(m, 18, cb[4]);
        return 1;
    case 0x12:                                   /* INQUIRY */
        if (cb[1] & 1u) {                        /* vital product data */
            memset(m->buf, 0, 16);
            if (cb[2] == 0x00u) {
                m->buf[3] = 2u;
                m->buf[5] = 0x80u;
                answer(m, 6, ((p_u32)cb[3] << 8) | cb[4]);
                return 1;
            }
            if (cb[2] == 0x80u) {
                m->buf[1] = 0x80u;
                m->buf[3] = 8u;
                for (i = 0; i < 8u; i++)
                    m->buf[4 + i] = (unsigned char)l->serial[i];
                answer(m, 12, ((p_u32)cb[3] << 8) | cb[4]);
                return 1;
            }
            sense(l, SK_ILLEGAL, 0x24u, 0);
            m->status = ST_FAILED;
            return 0;
        }
        memset(m->buf, 0, 36);
        m->buf[1] = 0x80u;                       /* removable */
        m->buf[2] = 0x04u;                       /* SPC-2 */
        m->buf[3] = 0x02u;
        m->buf[4] = 31u;
        for (i = 0; i < 8u; i++)
            m->buf[8 + i] = (unsigned char)l->vendor[i];
        for (i = 0; i < 16u; i++)
            m->buf[16 + i] = (unsigned char)l->product[i];
        for (i = 0; i < 4u; i++)
            m->buf[32 + i] = (unsigned char)l->revision[i];
        answer(m, 36, ((p_u32)cb[3] << 8) | cb[4]);
        return 1;
    case 0x1A:                                   /* MODE SENSE(6): header only */
        memset(m->buf, 0, 4);
        m->buf[0] = 3u;
        m->buf[2] = l->wr ? 0u : 0x80u;
        answer(m, 4, cb[4]);
        return 1;
    case 0x5A:                                   /* MODE SENSE(10) */
        memset(m->buf, 0, 8);
        m->buf[1] = 6u;
        m->buf[3] = l->wr ? 0u : 0x80u;
        answer(m, 8, cdb_len10(cb));
        return 1;
    case 0x1E:                                   /* PREVENT ALLOW MEDIUM REMOVAL */
    case 0x1B:                                   /* START STOP UNIT */
    case 0x35:                                   /* SYNCHRONIZE CACHE(10) */
        return 0;
    case 0x23:                                   /* READ FORMAT CAPACITIES */
        memset(m->buf, 0, 12);
        m->buf[3] = 8u;
        be32(m->buf + 4, l->nblocks);
        m->buf[8] = l->nblocks ? 2u : 3u;        /* formatted / no medium */
        m->buf[10] = (unsigned char)(CE_MSC_BLOCK >> 8);
        m->buf[11] = (unsigned char)(CE_MSC_BLOCK & 0xFFu);
        answer(m, 12, cdb_len10(cb));
        return 1;
    case 0x25:                                   /* READ CAPACITY(10) */
        if (l->nblocks == 0u) {
            sense(l, SK_NOT_READY, 0x3Au, 0);
            m->status = ST_FAILED;
            return 0;
        }
        be32(m->buf, l->nblocks - 1u);
        be32(m->buf + 4, CE_MSC_BLOCK);
        answer(m, 8, 8);
        return 1;
    case 0x28:                                   /* READ(10) */
    case 0x2A:                                   /* WRITE(10) */
    case 0x2F:                                   /* VERIFY(10) */
        lba = p_load_u32be(cb + 2);
        n = cdb_len10(cb);
        if (l->nblocks == 0u) {
            sense(l, SK_NOT_READY, 0x3Au, 0);
            m->status = ST_FAILED;
            return 0;
        }
        if (cb[0] == 0x2Au && !l->wr) {
            sense(l, SK_DATA_PROT, 0x27u, 0);
            m->status = ST_FAILED;
            return 0;
        }
        if (n != 0u && (lba >= l->nblocks || n > l->nblocks - lba)) {
            sense(l, SK_ILLEGAL, 0x21u, 0);
            m->status = ST_FAILED;
            return 0;
        }
        if (cb[0] == 0x2Fu || n == 0u)
            return 0;
        m->lba = lba;
        m->blocks_left = n;
        if (cb[0] == 0x28u) {
            m->limit = n > 0x7FFFFFu ? 0xFFFFFFFFu : n * CE_MSC_BLOCK;
            return 1;
        }
        m->limit = n > 0x7FFFFFu ? 0xFFFFFFFFu : n * CE_MSC_BLOCK;
        return 2;
    default:
        sense(l, SK_ILLEGAL, 0x20u, 0);
        m->status = ST_FAILED;
        return 0;
    }
}

/* ---- the transport ----------------------------------------------------------------- */

static void make_csw(ce_msc *m)
{
    p_u32 res = m->data_len > m->moved ? m->data_len - m->moved : 0u;

    p_store_u32le(m->csw, CSW_SIG);
    p_store_u32le(m->csw + 4, m->tag);
    p_store_u32le(m->csw + 8, res);
    m->csw[12] = (unsigned char)m->status;
    m->csw_off = 0;
    m->state = S_CSW;
    if (m->status == ST_FAILED)
        m->failed++;
}

static void start_cbw(ce_msc *m)
{
    int dir_in, need;

    m->tag = p_load_u32le(m->cbw + 4);
    m->data_len = p_load_u32le(m->cbw + 8);
    m->flags = m->cbw[12];
    m->cur = m->cbw[13] & 0x0F;
    memcpy(m->cb, m->cbw + 15, 16);
    m->moved = 0;
    m->zlp = 0;
    m->cmds++;
    dir_in = (m->flags & 0x80u) != 0;
    need = run_cmd(m);

    if (m->data_len == 0u) {                    /* the host expects no data */
        if (need != 0 && m->status == ST_PASSED) {
            m->status = ST_PHASE;               /* case 2 / 3 */
            m->blocks_left = 0;
        }
        m->limit = 0;
        m->buf_n = 0;
        make_csw(m);
        return;
    }
    if (need == 0) {
        /* the command moves nothing but the host expects data (case 4 / 9): close the
           data phase, in as rusEFI does with a zero-length packet, out with a stall */
        if (dir_in) {
            m->zlp = 1;
            m->state = S_IN;
            m->limit = 0;
        } else {
            m->stall |= CE_MSC_STALL_OUT;
            make_csw(m);
        }
        return;
    }
    if ((need == 1) != dir_in) {                /* case 8 / 10: wrong direction */
        m->status = ST_PHASE;
        m->blocks_left = 0;
        m->stall |= dir_in ? CE_MSC_STALL_IN : CE_MSC_STALL_OUT;
        m->limit = 0;
        make_csw(m);
        return;
    }
    if (need == 1) {
        if (m->limit > m->data_len)
            m->limit = m->data_len;
        m->state = S_IN;
        return;
    }
    /* write: fewer bytes than the blocks are a phase error (case 13); more are taken up to
       the blocks, the rest refused with a stall, and the command passes with a residue
       (case 11; rusEFI/ChibiOS do not look at it) */
    if (m->data_len < m->limit) {
        m->status = ST_PHASE;
        m->blocks_left = 0;
        m->stall |= CE_MSC_STALL_OUT;
        make_csw(m);
        return;
    }
    m->buf_n = 0;
    m->state = S_OUT;
}

int ce_msc_out_ready(const ce_msc *m)
{
    if (m->state == S_CBW)
        return !m->pend;            /* not before the card is done with the last request */
    if (m->state == S_OUT)
        return m->buf_n < CE_MSC_BLOCK;
    return 0;
}

/* a full block of a write is in buf: write it. Returns 1 while the card is busy. */
static int flush_block(ce_msc *m)
{
    ce_msc_lun *l = &m->lun[m->cur];
    int r;

    r = l->wr ? l->wr(l->ctx, m->lba, m->buf) : -1;
    if (r == CE_FAT_BUSY) {
        m->pend = 2;
        m->pend_lun = m->cur;
        m->pend_abandoned = 0;
        m->pend_lba = m->lba;
        m->pend_wr = l->wr;
        m->pend_ctx = l->ctx;
        return 1;
    }
    m->pend = 0;
    m->buf_n = 0;
    if (r < 0) {
        sense(l, SK_MEDIUM, 0x03u, 0);          /* peripheral device write fault */
        m->status = ST_FAILED;
        m->blocks_left = 0;
        m->stall |= CE_MSC_STALL_OUT;           /* refuse the rest of the data */
        make_csw(m);
        return 0;
    }
    m->lba++;
    m->blocks_left--;
    if (m->blocks_left == 0u) {
        if (m->data_len > m->moved)
            m->stall |= CE_MSC_STALL_OUT;       /* case 11: the surplus is refused */
        make_csw(m);
    }
    return 0;
}

void ce_msc_out(ce_msc *m, const unsigned char *p, size_t n)
{
    size_t k;

    if (m->state == S_CBW) {
        /* not before the card is done with the request of an abandoned command: it owns buf
           (the caller should have asked ce_msc_out_ready) */
        if (m->pend) {
            m->invalid_cbw++;
            return;
        }
        /* a CBW is exactly 31 bytes in one packet with the right signature, no reserved
           bits set and a LUN that exists; anything else is ignored, as rusEFI does */
        if (n == 31u && p_load_u32le(p) == CBW_SIG && (p[12] & 0x7Fu) == 0u &&
            (p[13] & 0xF0u) == 0u && (int)(p[13] & 0x0Fu) < m->nluns &&
            (p[14] & 0xC0u) == 0u && (p[14] & 0x3Fu) != 0u && (p[14] & 0x3Fu) <= 16u) {
            memcpy(m->cbw, p, 31);
            start_cbw(m);
        } else {
            m->invalid_cbw++;
        }
        return;
    }
    if (m->state != S_OUT)
        return;
    while (n > 0u && m->buf_n < CE_MSC_BLOCK) {
        k = CE_MSC_BLOCK - m->buf_n;
        if (k > n)
            k = n;
        memcpy(m->buf + m->buf_n, p, k);
        m->buf_n += k;
        m->moved += (p_u32)k;
        p += k;
        n -= k;
    }
    if (m->buf_n == CE_MSC_BLOCK)
        (void)flush_block(m);
}

/* the next block of a read into buf, unless one is there */
static void fetch(ce_msc *m)
{
    ce_msc_lun *l = &m->lun[m->cur];
    int r;

    if (m->state != S_IN || m->buf_off < m->buf_n || m->blocks_left == 0u)
        return;
    if (m->moved >= m->limit)
        return;
    r = l->rd ? l->rd(l->ctx, m->lba, m->buf) : -1;
    if (r == CE_FAT_BUSY) {
        m->pend = 1;
        m->pend_lun = m->cur;
        m->pend_abandoned = 0;
        m->pend_lba = m->lba;
        m->pend_rd = l->rd;
        m->pend_ctx = l->ctx;
        return;
    }
    m->pend = 0;
    if (r < 0) {
        sense(l, SK_MEDIUM, 0x11u, 0);          /* unrecovered read error */
        m->status = ST_FAILED;
        m->blocks_left = 0;
        m->limit = m->moved;
        return;
    }
    m->lba++;
    m->blocks_left--;
    m->buf_n = CE_MSC_BLOCK;
    m->buf_off = 0;
}

void ce_msc_poll(ce_msc *m)
{
    int r;

    if (m->pend && m->pend_abandoned) {
        /* finish the request nobody waits for, same arguments, same buffer (nothing else
           touches buf meanwhile: no CBW is taken). Its result is dropped. */
        if (m->pend == 1)
            r = m->pend_rd ? m->pend_rd(m->pend_ctx, m->pend_lba, m->buf) : -1;
        else
            r = m->pend_wr ? m->pend_wr(m->pend_ctx, m->pend_lba, m->buf) : -1;
        if (r != CE_FAT_BUSY) {
            m->pend = 0;
            m->pend_abandoned = 0;
            m->buf_n = m->buf_off = 0;
        }
        return;
    }
    if (m->state == S_OUT && m->buf_n == CE_MSC_BLOCK)
        (void)flush_block(m);
    fetch(m);
}

int ce_msc_in(ce_msc *m, unsigned char *p, size_t max)
{
    size_t n, i;

    if (m->stall & CE_MSC_STALL_IN)
        return -1;
    if (m->state == S_CSW) {
        n = 13u - m->csw_off;
        if (n > max)
            n = max;
        for (i = 0; i < n; i++)
            p[i] = m->csw[m->csw_off + i];
        m->csw_off += n;
        if (m->csw_off >= 13u) {
            m->state = S_CBW;
            m->cbw_n = 0;
        }
        return (int)n;
    }
    if (m->state != S_IN)
        return -1;
    fetch(m);
    if (m->moved < m->limit) {
        if (m->buf_off >= m->buf_n)
            return -1;                           /* the card is not done with the block */
        n = m->buf_n - m->buf_off;
        if (n > max)
            n = max;
        if ((p_u32)n > m->limit - m->moved)
            n = (size_t)(m->limit - m->moved);
        for (i = 0; i < n; i++)
            p[i] = m->buf[m->buf_off + i];
        m->buf_off += n;
        m->moved += (p_u32)n;
        if (m->moved >= m->limit) {
            /* a short data phase that ends on a packet boundary needs a zero-length
               packet to be seen as ended */
            m->zlp = m->moved < m->data_len && (m->moved % CE_MSC_PKT) == 0u;
            if (!m->zlp)
                make_csw(m);
        }
        return (int)n;
    }
    /* nothing (more) to send */
    if (m->zlp || m->moved < m->data_len) {
        m->zlp = 0;
        make_csw(m);
        return 0;
    }
    make_csw(m);
    return -1;
}

p_u32 ce_msc_card_blocks(const unsigned char *s)
{
    p_u32 best = 0, end;
    int i;

    if (s[510] != 0x55u || s[511] != 0xAAu)
        return 0;
    if ((s[0] == 0xEBu || s[0] == 0xE9u) && ce_rd16le(s + 11) == 512u) {
        end = ce_rd16le(s + 19);
        return end ? end : p_load_u32le(s + 32);
    }
    for (i = 0; i < 4; i++) {
        const unsigned char *e = s + 446 + 16 * i;
        p_u32 st = p_load_u32le(e + 8), sz = p_load_u32le(e + 12);

        if (e[4] == 0u || sz == 0u || st > 0xFFFFFFFFu - sz)
            continue;
        end = st + sz;
        if (end > best)
            best = end;
    }
    return best;
}

p_u32 ce_msc_csd_blocks(const unsigned char *c)
{
    p_u32 cs;
    unsigned shift, bl = c[5] & 0x0Fu;

    if ((c[0] >> 6) == 1u) {
        cs = ((p_u32)(c[7] & 0x3Fu) << 16) | ((p_u32)c[8] << 8) | c[9];
        return cs == 0x3FFFFFUL ? 0xFFFFFFFFUL : (cs + 1u) * 1024u;
    }
    if ((c[0] >> 6) != 0u || bl < 9u || bl > 11u)
        return 0u;
    cs = ((p_u32)(c[6] & 3u) << 10) | ((p_u32)c[7] << 2) | (p_u32)(c[8] >> 6);
    shift = (((c[9] & 3u) << 1) | ((unsigned)c[10] >> 7)) + 2u + bl - 9u;
    return (cs + 1u) << shift;
}
