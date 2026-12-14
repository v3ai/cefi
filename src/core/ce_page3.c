/* ce_page3.c - page 3 of the tuner, resident or without a RAM copy, see ce_page3.h (universal C). */
#include <string.h>
#include "ce_page3.h"
#include "ce_bigbuf.h"
#include "ce_cfg.h"
#include "ce_ts.h"

void ce_p3_init(ce_p3 *p)
{
    memset(p, 0, sizeof(*p));
}

void ce_p3_resident(ce_p3 *p, char *ram)
{
    const unsigned char *rec;
    size_t len = 0;

    memset(ram, 0, CE_PAGE3_SIZE);
    rec = ce_store2_index_find(&p->idx, 2, &len);
    if (rec != 0)
        memcpy(ram, rec, len < (size_t)CE_PAGE3_SIZE ? len : (size_t)CE_PAGE3_SIZE - 1u);
    ram[CE_PAGE3_SIZE - 1] = 0;
    p->ram = ram;
    p->edit = 0;
    p->cleared = 0;
    p->dirty = 0;
}

int ce_p3_pending(const ce_p3 *p)
{
    return p->edit != 0 || p->cleared || p->dirty;
}

void ce_p3_read(const ce_p3 *p, size_t off, unsigned char *out, size_t n)
{
    const unsigned char *rec;
    size_t len = 0, i;

    if (p->ram != 0 || p->edit != 0) {
        memcpy(out, (p->ram != 0 ? p->ram : p->edit) + off, n);
        return;
    }
    rec = p->cleared ? 0 : ce_store2_index_find(&p->idx, 2, &len);
    for (i = 0; i < n; i++)
        out[i] = (rec != 0 && off + i < len) ? rec[off + i] : 0u;
}

const char *ce_p3_text(const ce_p3 *p, size_t *len)
{
    const unsigned char *rec;
    size_t n = 0;

    if (p->ram != 0 || p->edit != 0) {
        rec = (const unsigned char *)(p->ram != 0 ? p->ram : p->edit);
        n = CE_PAGE3_SIZE;
    } else if (p->cleared) {
        rec = 0;
    } else {
        rec = ce_store2_index_find(&p->idx, 2, &n);
    }
    if (rec == 0) {
        *len = 0;
        return 0;
    }
    if (n > (size_t)CE_PAGE3_SIZE - 1u)
        n = (size_t)CE_PAGE3_SIZE - 1u;
    for (*len = 0; *len < n && rec[*len] != 0u; (*len)++)
        ;
    return (const char *)rec;
}

int ce_p3_defaults(ce_p3 *p)
{
    const unsigned char *rec;
    size_t len = 0, i;

    if (p->ram != 0) {
        for (i = 0; i < (size_t)CE_PAGE3_SIZE; i++)
            if (p->ram[i] != 0) {
                p->ram[i] = 0;
                p->dirty = 1;
            }
        return CE_TS_OK;
    }
    if (p->edit != 0) {
        memset(p->edit, 0, CE_PAGE3_SIZE);
        return CE_TS_OK;
    }
    if (p->cleared)
        return CE_TS_OK;
    rec = ce_store2_index_find(&p->idx, 2, &len);
    for (i = 0; rec != 0 && i < len; i++) {
        if (rec[i] != 0u) {
            p->cleared = 1;               /* worth a burn; the buffer is not held for it */
            break;
        }
    }
    return CE_TS_OK;
}

int ce_p3_write(ce_p3 *p, size_t off, const unsigned char *in, size_t n)
{
    ce_bigbuf *bb;
    const unsigned char *rec;
    size_t len = 0;

    if (p->ram != 0) {
        memcpy(p->ram + off, in, n);
        p->ram[CE_PAGE3_SIZE - 1] = 0;        /* terminated, as below */
        p->dirty = 1;
        return CE_TS_OK;
    }
    if (p->edit == 0) {
        bb = ce_bigbuf_take(CE_BB_LUA_EDIT);
        if (bb == 0)
            return CE_TS_BUSY;
        memset(bb->lua, 0, sizeof(bb->lua));
        rec = p->cleared ? 0 : ce_store2_index_find(&p->idx, 2, &len);
        if (rec != 0 && len <= (size_t)CE_PAGE3_SIZE)
            memcpy(bb->lua, rec, len);
        p->edit = bb->lua;
        p->cleared = 0;
    }
    memcpy(p->edit + off, in, n);
    /* page 3 (the Lua script) is not a ce_cfg page. The .ini string is one byte shorter than
       the page, but a raw write from another client can reach the last byte: keep the text
       terminated (the Lua port also reads at most CE_PAGE3_SIZE - 1 bytes) */
    p->edit[CE_PAGE3_SIZE - 1] = 0;
    return CE_TS_OK;
}

int ce_p3_burn(ce_p3 *p, const ce_tune *t, ce_p3_save_fn save, void *ctx)
{
    ce_tune_src src;

    if (!ce_p3_pending(p))
        return 1;
    ce_tune_src_init(&src, t, (const unsigned char *)(p->ram != 0 ? p->ram : p->edit));
    src.empty3 = p->ram == 0 && p->edit == 0;        /* no edit: the shortest record, no script */
    if (!save(ctx, 2, &src.src))
        return 0;
    p->dirty = 0;
    p->cleared = 0;
    if (p->edit != 0) {
        p->edit = 0;
        ce_bigbuf_give(CE_BB_LUA_EDIT);
    }
    return 1;
}
