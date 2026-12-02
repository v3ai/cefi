/* ce_mlg.c - MLG v2 log format and the SD logger (universal C). See ce_mlg.h. */
#include "ce_mlg.h"
#include "p_util.h"

p_u32 ce_float_bits(const char *s)
{
    p_u64 num = 0, den = 1;
    p_u32 sign = 0, q;
    int frac = -1, e2 = 0, digits = 0;

    if (*s == '-') {
        sign = 0x80000000UL;
        s++;
    }
    for (; *s; s++) {
        if (*s == '.') {
            frac = 0;
            continue;
        }
        if (*s < '0' || *s > '9' || digits >= 9)
            break;
        num = num * 10u + (p_u64)(*s - '0');
        digits++;
        if (frac >= 0) {
            frac++;
            den *= 10u;
        }
    }
    if (num == 0u)
        return sign;
    /* scale num/den into [2^23, 2^24) */
    while (num < (den << 23)) {
        num <<= 1;
        e2--;
    }
    while (num >= (den << 24)) {
        den <<= 1;
        e2++;
    }
    q = ce_udiv_round(num, den);
    if (q >= 0x1000000UL) {
        q >>= 1;
        e2++;
    }
    return sign | ((p_u32)(e2 + 23 + 127) << 23) | (q & 0x7FFFFFUL);
}

static int type_code(const char *t, int *size)
{
    int sz = t[1] == '0' ? 1 : (t[1] == '1' ? 2 : 4);
    *size = sz;
    if (t[0] == 'U')
        return sz == 1 ? 0 : (sz == 2 ? 2 : 4);
    return sz == 1 ? 1 : (sz == 2 ? 3 : 5);
}

int ce_mlg_rec_len(void)
{
    int i, n = 0, sz;
    for (i = 0; i < ce_och_nfields; i++) {
        (void)type_code(ce_och_fields[i].type, &sz);
        n += sz;
    }
    return n;
}

static void put_str(unsigned char *p, const char *s, int n)
{
    int i;
    for (i = 0; i < n; i++)
        p[i] = 0;
    for (i = 0; i < n - 1 && s[i]; i++)
        p[i] = (unsigned char)s[i];
}

int ce_mlg_hdr(int i, unsigned char *out)
{
    int k, sz;
    const ce_och_field *f;

    if (i < 0) {
        for (k = 0; k < CE_MLG_HDR; k++)
            out[k] = 0;
        put_str(out, "MLVLG", 6);
        ce_wr16be(out + 6, 2u);
        p_store_u32be(out + 16, (p_u32)(CE_MLG_HDR + CE_MLG_FIELD * ce_och_nfields));
        ce_wr16be(out + 20, (p_u32)ce_mlg_rec_len());
        ce_wr16be(out + 22, (p_u32)ce_och_nfields);
        return CE_MLG_HDR;
    }
    if (i >= ce_och_nfields)
        return 0;
    f = &ce_och_fields[i];
    for (k = 0; k < CE_MLG_FIELD; k++)
        out[k] = 0;
    out[0] = (unsigned char)type_code(f->type, &sz);
    put_str(out + 1, f->name, 34);
    put_str(out + 35, f->units, 10);
    out[45] = 0;                                 /* display style: float */
    p_store_u32be(out + 46, ce_float_bits(f->scale));
    p_store_u32be(out + 50, 0u);                 /* offset 0.0 */
    out[54] = (unsigned char)(f->digits & 0x7F);
    put_str(out + 55, "cefi", 34);
    return CE_MLG_FIELD;
}

int ce_mlg_record(unsigned char *out, const unsigned char *och, unsigned counter, p_u32 t_us)
{
    int i, k, sz, n = 4;
    unsigned sum = 0;
    const ce_och_field *f;

    out[0] = 0;
    out[1] = (unsigned char)(counter & 0xFFu);
    ce_wr16be(out + 2, (t_us / 10u) & 0xFFFFu);
    for (i = 0; i < ce_och_nfields; i++) {
        f = &ce_och_fields[i];
        (void)type_code(f->type, &sz);
        /* the channel block is little-endian; the log big-endian */
        for (k = 0; k < sz; k++) {
            unsigned char v = och[f->offset + sz - 1 - k];
            out[n++] = v;
            sum += v;
        }
    }
    out[n++] = (unsigned char)(sum & 0xFFu);
    return n;
}

/* ---------------------------------------------------------------- logger */

static int fat_state(int r)
{
    if (r == CE_FAT_ENOFS)
        return CE_LOG_NOFS;
    if (r == CE_FAT_EFULL)
        return CE_LOG_FULL;
    return CE_LOG_IOERR;
}

static void set_state(ce_log *l, ce_engine *e, int st)
{
    l->state = st;
    e->log_status = (unsigned char)st;
    if (st == CE_LOG_ON)
        e->ext_status |= CE_ST_LOGGING;
    else
        e->ext_status &= ~(p_u32)CE_ST_LOGGING;
}

int ce_log_start(ce_log *l, ce_engine *e, ce_blk_rd rd, ce_blk_wr wr, void *ctx)
{
    unsigned char b[CE_MLG_FIELD];
    int r, i, n;

    l->counter = 0;
    l->next_ms = 0;
    l->sync_ms = 0;
    if (!e->cfg->sd_log) {
        set_state(l, e, CE_LOG_OFF);
        return 0;
    }
    r = ce_fat_mount(&l->fat, rd, wr, ctx);
    if (r == CE_FAT_OK)
        r = ce_fat_create(&l->fat);
    for (i = -1; r == CE_FAT_OK && i < ce_och_nfields; i++) {
        n = ce_mlg_hdr(i, b);
        r = ce_fat_write(&l->fat, b, (p_u32)n);
    }
    if (r == CE_FAT_OK)
        r = ce_fat_sync(&l->fat);
    if (r != CE_FAT_OK) {
        set_state(l, e, r == CE_FAT_EIO && !l->fat.mounted ? CE_LOG_NOCARD : fat_state(r));
        return 0;
    }
    set_state(l, e, CE_LOG_ON);
    return 1;
}

void ce_log_poll(ce_log *l, ce_engine *e, p_u32 ms, p_u32 now_us)
{
    unsigned char och[CE_OCH_SIZE], rec[CE_OCH_SIZE + 8];
    int r, n;

    if (l->state != CE_LOG_ON || ce_time_before(ms, l->next_ms))
        return;
    l->next_ms = ms + 50u;
    ce_engine_och(e, och);
    n = ce_mlg_record(rec, och, l->counter++, now_us);
    r = ce_fat_write(&l->fat, rec, (p_u32)n);
    if (r == CE_FAT_OK && !ce_time_before(ms, l->sync_ms)) {
        l->sync_ms = ms + 1000u;
        r = ce_fat_sync(&l->fat);
    }
    if (r != CE_FAT_OK)
        set_state(l, e, fat_state(r));
}

void ce_log_stop(ce_log *l, ce_engine *e)
{
    if (l->state == CE_LOG_ON)
        (void)ce_fat_sync(&l->fat);
    set_state(l, e, CE_LOG_OFF);
}
