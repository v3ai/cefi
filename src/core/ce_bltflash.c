/* ce_bltflash.c - flash operations of the bootloader (universal C). See ce_bltflash.h
 * for the rusEFI files and the deviations. */
#include <string.h>
#include "ce_bltflash.h"

int ce_bltf_init(ce_bltf *f, const ce_bltgeom *g, const ce_bltf_ops *ops)
{
    memset(f, 0, sizeof(*f));
    if (!ce_bltg_valid(g) || ops->erase == 0 || ops->program == 0 || ops->read == 0)
        return -1;
    f->g = *g;
    f->ops = *ops;
    return 0;
}

void ce_bltf_cfg(const ce_bltf *f, ce_blt_cfg *c)
{
    c->app_base = f->g.app_base;
    c->app_end = f->g.app_end;
    c->unit = f->g.unit;
}

/* [addr, addr + len) is inside [lo, hi), without overflowing 32 bits */
static int within(p_u32 addr, p_u32 len, p_u32 lo, p_u32 hi)
{
    return addr >= lo && addr <= hi && len <= hi - addr;
}

static void feed(ce_bltf *f)
{
    if (f->ops.feed)
        f->ops.feed(f->ops.ctx);
}

int ce_bltf_blank(ce_bltf *f, p_u32 addr, p_u32 len)
{
    unsigned char buf[64];
    p_u32 i, n;
    unsigned k;

    if (!within(addr, len, f->g.base, f->g.base + f->g.size))
        return 0;
    for (i = 0; i < len; i += n) {
        n = len - i < (p_u32)sizeof(buf) ? len - i : (p_u32)sizeof(buf);
        if ((i & 0xFFFu) == 0u)
            feed(f);
        if (!f->ops.read(f->ops.ctx, addr + i, buf, n))
            return 0;
        for (k = 0; k < n; k++)
            if (buf[k] != 0xFFu)
                return 0;
    }
    return 1;
}

int ce_bltf_write(ce_bltf *f, p_u32 addr, const unsigned char *data, p_u32 len)
{
    unsigned char buf[64];
    p_u32 i, n;

    /* a write may not touch the bootloader or the tune (rusEFI: only the lower bound) */
    if (len == 0u || !within(addr, len, f->g.app_base, f->g.app_end) ||
        addr % f->g.unit != 0u || len % f->g.unit != 0u) {
        f->failed++;
        return 0;
    }
    if (!f->ops.program(f->ops.ctx, addr, data, len)) {
        f->failed++;
        return 0;
    }
    for (i = 0; i < len; i += n) {                      /* read back */
        n = len - i < (p_u32)sizeof(buf) ? len - i : (p_u32)sizeof(buf);
        if (!f->ops.read(f->ops.ctx, addr + i, buf, n) || memcmp(buf, data + i, n) != 0) {
            f->failed++;
            return 0;
        }
    }
    return 1;
}

int ce_bltf_erase(ce_bltf *f, p_u32 addr, p_u32 len)
{
    p_u32 lo, hi, a;
    ce_bltg_sector s;

    if (len == 0u)
        return 1;
    if (!within(addr, len, f->g.app_base, f->g.app_end) ||
        ce_bltg_span(&f->g, addr, len, &lo, &hi) != 0 ||
        lo < f->g.app_base || hi > f->g.app_end) {
        f->failed++;
        return 0;
    }
    /* rusEFI: "if (!intFlashIsErased(addr, len)) erase" */
    if (ce_bltf_blank(f, addr, len))
        return 1;
    for (a = lo; a < hi; a += s.size) {
        if (ce_bltg_locate(&f->g, a, &s) != 0 || !f->ops.erase(f->ops.ctx, &s)) {
            f->failed++;
            return 0;
        }
        feed(f);
    }
    if (!ce_bltf_blank(f, lo, hi - lo)) {               /* read back: every sector blank */
        f->failed++;
        return 0;
    }
    return 1;
}

void ce_bltf_start(ce_bltf *f)
{
    unsigned char w[8];
    p_u32 sp, pc;

    if (f->blt == 0 || !ce_blt_image_ok(f->blt))
        return;
    if (!f->ops.read(f->ops.ctx, f->g.app_base, w, 8u) || f->ops.jump == 0)
        return;
    sp = (p_u32)w[0] | ((p_u32)w[1] << 8) | ((p_u32)w[2] << 16) | ((p_u32)w[3] << 24);
    pc = (p_u32)w[4] | ((p_u32)w[5] << 8) | ((p_u32)w[6] << 16) | ((p_u32)w[7] << 24);
    if (!ce_bltg_vt_ok(&f->g, sp, pc))
        return;
    f->ops.jump(f->ops.ctx, f->g.app_base, sp, pc);
}

/* ---- the hooks of ce_blt_hw ---- */

static int h_write(void *ctx, p_u32 addr, const unsigned char *d, p_u32 len)
{
    return ce_bltf_write((ce_bltf *)ctx, addr, d, len);
}

static int h_erase(void *ctx, p_u32 addr, p_u32 len)
{
    return ce_bltf_erase((ce_bltf *)ctx, addr, len);
}

static int h_blank(void *ctx, p_u32 addr, p_u32 len)
{
    return ce_bltf_blank((ce_bltf *)ctx, addr, len);
}

static int h_read(void *ctx, p_u32 addr, unsigned char *dst, p_u32 len)
{
    ce_bltf *f = (ce_bltf *)ctx;

    /* only flash: nothing else of the chip is for the host to read */
    if (!within(addr, len, f->g.base, f->g.base + f->g.size))
        return 0;
    return f->ops.read(f->ops.ctx, addr, dst, len);
}

static void h_start(void *ctx)
{
    ce_bltf_start((ce_bltf *)ctx);
}

void ce_bltf_hw(ce_bltf *f, ce_blt *b, ce_blt_hw *hw)
{
    f->blt = b;
    hw->ctx = f;
    hw->write = h_write;
    hw->erase = h_erase;
    hw->is_erased = h_blank;
    hw->read = h_read;
    hw->start_app = h_start;
}
