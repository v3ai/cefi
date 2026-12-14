/* ce_i2c.c - I2C abstraction, bit-banged master, bus manager (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/i2c/i2c.cpp and i2c_bb.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3. See ce_i2c.h.
 * Deviations: the pin and delay access are function pointers (ce_i2c_bb_hw) instead of
 * ChibiOS palSetPad/nop loops; a read of zero bytes returns CE_I2C_RESET (rusEFI would
 * index readData[readSize - 1] with readSize 0, out of bounds); writeRead with an empty
 * read is the plain write. */
#include "ce_i2c.h"

/* ---- i2cBus wrappers ---- */

static int bus_lock(ce_i2c_bus *b)
{
    return b->lock ? b->lock(b->ctx) : CE_I2C_OK;
}

static void bus_unlock(ce_i2c_bus *b)
{
    if (b->unlock) {
        (void)b->unlock(b->ctx);
    }
}

int ce_i2c_write(ce_i2c_bus *b, p_u8 addr, const p_u8 *data, size_t size)
{
    int ret = bus_lock(b);

    if (ret == CE_I2C_OK) {
        ret = b->op_write(b->ctx, addr, data, size);
        bus_unlock(b);
    }
    return ret;
}

int ce_i2c_read(ce_i2c_bus *b, p_u8 addr, p_u8 *data, size_t size)
{
    int ret = bus_lock(b);

    if (ret == CE_I2C_OK) {
        ret = b->op_read(b->ctx, addr, data, size);
        bus_unlock(b);
    }
    return ret;
}

int ce_i2c_write_read(ce_i2c_bus *b, p_u8 addr, const p_u8 *wr, size_t wsize, p_u8 *rd,
                      size_t rsize)
{
    int ret = bus_lock(b);

    if (ret == CE_I2C_OK) {
        if (b->op_write_read) {
            ret = b->op_write_read(b->ctx, addr, wr, wsize, rd, rsize);
        } else {
            /* a bus without a combined transfer: write, then read */
            ret = b->op_write(b->ctx, addr, wr, wsize);
            if (ret == CE_I2C_OK) {
                ret = b->op_read(b->ctx, addr, rd, rsize);
            }
        }
        bus_unlock(b);
    }
    return ret;
}

/* ---- bit-banged master ---- */

static void sda_high(ce_i2c_bb *b) { b->hw.sda_set(b->hw.ctx, 1); }
static void sda_low(ce_i2c_bb *b) { b->hw.sda_set(b->hw.ctx, 0); }
static int sda_get(ce_i2c_bb *b) { return b->hw.sda_get(b->hw.ctx); }
static void scl_high(ce_i2c_bb *b) { b->hw.scl_set(b->hw.ctx, 1); }
static void scl_low(ce_i2c_bb *b) { b->hw.scl_set(b->hw.ctx, 0); }
static void wait_q(ce_i2c_bb *b) { b->hw.wait_quarter(b->hw.ctx); }

static void bb_start(ce_i2c_bb *b)
{
    /* Start with both lines high (bus idle) */
    sda_high(b);
    wait_q(b);
    scl_high(b);
    wait_q(b);

    /* SDA goes low while SCL is high */
    sda_low(b);
    wait_q(b);
    scl_low(b);
    wait_q(b);
}

static void bb_stop(ce_i2c_bb *b)
{
    scl_low(b);
    wait_q(b);
    sda_low(b);
    wait_q(b);
    scl_high(b);
    wait_q(b);
    /* SDA goes high while SCL is high */
    sda_high(b);
}

static void bb_send_bit(ce_i2c_bb *b, int val)
{
    wait_q(b);

    /* Write the bit (write while SCL is low) */
    if (val) {
        sda_high(b);
    } else {
        sda_low(b);
    }

    /* Data setup time (~100ns min) */
    wait_q(b);

    /* Strobe the clock */
    scl_high(b);
    wait_q(b);
    scl_low(b);
    wait_q(b);
}

static int bb_read_bit(ce_i2c_bb *b)
{
    int val;

    wait_q(b);
    scl_high(b);
    wait_q(b);
    wait_q(b);

    /* Read just before we set the clock low (ie, as late as possible) */
    val = sda_get(b) ? 1 : 0;

    scl_low(b);
    wait_q(b);
    return val;
}

/* returns 1 if the remote device acknowledged */
static int bb_write_byte(ce_i2c_bb *b, p_u8 data)
{
    int i, ack;

    for (i = 0; i < 8; i++) {
        bb_send_bit(b, (data & 0x80u) != 0);    /* the MSB first */
        data = (p_u8)(data << 1);
    }
    /* Force a release of the data line so the slave can ACK */
    sda_high(b);
    ack = bb_read_bit(b);
    /* 0 -> ack, 1 -> nack */
    return !ack;
}

static p_u8 bb_read_byte(ce_i2c_bb *b, int ack)
{
    unsigned result = 0;
    int i;

    for (i = 0; i < 8; i++) {
        result = (result << 1) | (unsigned)bb_read_bit(b);
    }
    /* 0 -> ack, 1 -> nack */
    bb_send_bit(b, !ack);
    /* release SDA */
    sda_high(b);
    return (p_u8)(result & 0xFFu);
}

static int bb_write(void *ctx, p_u8 addr, const p_u8 *data, size_t size)
{
    ce_i2c_bb *b = (ce_i2c_bb *)ctx;
    size_t i;

    bb_start(b);
    /* Address + write */
    if (!bb_write_byte(b, (p_u8)(((unsigned)addr << 1) | 0u))) {
        bb_stop(b);
        return CE_I2C_RESET;
    }
    for (i = 0; i < size; i++) {
        if (!bb_write_byte(b, data[i])) {
            bb_stop(b);
            return CE_I2C_RESET;
        }
    }
    bb_stop(b);
    return CE_I2C_OK;
}

static int bb_read(void *ctx, p_u8 addr, p_u8 *data, size_t size)
{
    ce_i2c_bb *b = (ce_i2c_bb *)ctx;
    size_t i;

    if (size == 0) {
        return CE_I2C_RESET;
    }
    bb_start(b);
    /* Address + read */
    if (!bb_write_byte(b, (p_u8)(((unsigned)addr << 1) | 1u))) {
        bb_stop(b);
        return CE_I2C_RESET;
    }
    for (i = 0; i + 1 < size; i++) {
        /* All but the last byte send ACK to indicate we're still reading */
        data[i] = bb_read_byte(b, 1);
    }
    /* last byte sends NAK to indicate we're done reading */
    data[size - 1] = bb_read_byte(b, 0);
    bb_stop(b);
    return CE_I2C_OK;
}

static int bb_write_read(void *ctx, p_u8 addr, const p_u8 *wr, size_t wsize, p_u8 *rd,
                         size_t rsize)
{
    int res = bb_write(ctx, addr, wr, wsize);

    if (res != CE_I2C_OK) {
        return res;
    }
    if (rsize == 0) {
        return CE_I2C_OK;
    }
    return bb_read(ctx, addr, rd, rsize);
}

static int bb_lock(void *ctx)
{
    ce_i2c_bb *b = (ce_i2c_bb *)ctx;
    return b->hw.lock ? b->hw.lock(b->hw.ctx) : CE_I2C_OK;
}

static int bb_unlock(void *ctx)
{
    ce_i2c_bb *b = (ce_i2c_bb *)ctx;
    return b->hw.unlock ? b->hw.unlock(b->hw.ctx) : CE_I2C_OK;
}

static void bb_deinit_cb(void *ctx)
{
    ce_i2c_bb_deinit((ce_i2c_bb *)ctx);
}

int ce_i2c_bb_init(ce_i2c_bb *bb, const ce_i2c_bb_hw *hw, ce_pinrepo *repo, p_u16 scl,
                   p_u16 sda, int speed)
{
    (void)speed;        /* TODO in rusEFI too */
    if (bb->active) {
        return -1;
    }
    if (repo) {
        if (!ce_pin_valid(repo, scl) || !ce_pin_valid(repo, sda)) {
            return -1;
        }
        ce_pin_set_pad_mode(repo, "i2c", scl, CE_PAD_OUTPUT_OPENDRAIN);
        ce_pin_set_pad_mode(repo, "i2c", sda, CE_PAD_OUTPUT_OPENDRAIN);
    }
    bb->hw = *hw;
    bb->repo = repo;
    bb->bus.ctx = bb;
    bb->bus.op_write = bb_write;
    bb->bus.op_read = bb_read;
    bb->bus.op_write_read = bb_write_read;
    bb->bus.lock = bb_lock;
    bb->bus.unlock = bb_unlock;
    bb->bus.deinit = bb_deinit_cb;
    bb->bus.scl = scl;
    bb->bus.sda = sda;
    bb->active = 1;
    /* Both lines idle high */
    scl_high(bb);
    sda_high(bb);
    return 0;
}

void ce_i2c_bb_deinit(ce_i2c_bb *bb)
{
    if (!bb->active) {
        return;
    }
    if (bb->repo) {
        ce_pin_mark_unused(bb->repo, bb->bus.scl);
        ce_pin_mark_unused(bb->repo, bb->bus.sda);
    }
    bb->active = 0;
}

ce_i2c_bus *ce_i2c_bb_bus(ce_i2c_bb *bb)
{
    return &bb->bus;
}

/* ---- bus manager ---- */

void ce_i2c_mgr_init(ce_i2c_mgr *m, ce_pinrepo *repo)
{
    int i;

    for (i = 0; i < 1 + CE_I2C_BUS_COUNT + CE_I2C_LEGACY_COUNT; i++) {
        m->buses[i] = 0;
    }
    for (i = 0; i < CE_I2C_BUS_COUNT + CE_I2C_LEGACY_COUNT; i++) {
        m->bb[i].active = 0;
        m->bb[i].repo = 0;
    }
    for (i = 0; i < 1 + CE_I2C_BUS_COUNT; i++) {
        ce_i2c_cfg_defaults(&m->cfg[i]);
    }
    m->repo = repo;
    m->hw_start = 0;
    m->bb_hw = 0;
    m->ctx = 0;
}

static int start_bb(ce_i2c_mgr *m, int idx, p_u16 scl, p_u16 sda, int speed)
{
    ce_i2c_bb_hw hw;

    if (!m->bb_hw || !m->bb_hw(m->ctx, idx, scl, sda, &hw)) {
        return -1;
    }
    return ce_i2c_bb_init(&m->bb[idx], &hw, m->repo, scl, sda, speed);
}

void ce_i2c_turn_on(ce_i2c_mgr *m, int n)
{
    const ce_i2c_cfg *c;
    ce_i2c_bus *bus = 0;

    if (n < CE_I2C_BUS_1 || n > CE_I2C_BUS_COUNT) {
        return;                         /* also validates n */
    }
    c = &m->cfg[n];
    if (m->buses[n]) {
        return;                         /* already inited */
    }
    if (m->repo && (!ce_pin_valid(m->repo, c->scl) || !ce_pin_valid(m->repo, c->sda))) {
        return;                         /* maybe it's not configured */
    }
    if (c->scl == CE_PIN_UNASSIGNED || c->sda == CE_PIN_UNASSIGNED) {
        return;
    }
    if (m->hw_start) {
        bus = m->hw_start(m->ctx, c->scl, c->sda, c->speed);
        if (bus) {
            m->buses[n] = bus;
        }
    }
    if (!bus) {
        /* fallback to bitbang */
        if (start_bb(m, n - CE_I2C_BUS_1, c->scl, c->sda, c->speed) == 0) {
            m->buses[n] = ce_i2c_bb_bus(&m->bb[n - CE_I2C_BUS_1]);
        }
    }
}

void ce_i2c_stop(ce_i2c_mgr *m, int n)
{
    if (n == CE_I2C_NONE || n > CE_I2C_BUS_COUNT || n < 0) {
        return;
    }
    if (!m->buses[n]) {
        return;                         /* not turned on */
    }
    if (m->buses[n]->deinit) {
        m->buses[n]->deinit(m->buses[n]->ctx);
    }
    m->buses[n] = 0;
}

void ce_i2c_init_modules(ce_i2c_mgr *m)
{
    int i;

    for (i = 0; i < CE_I2C_BUS_COUNT; i++) {
        if (m->cfg[CE_I2C_BUS_1 + i].enabled) {
            ce_i2c_turn_on(m, CE_I2C_BUS_1 + i);
        }
    }
}

void ce_i2c_stop_modules(ce_i2c_mgr *m, const int *changed)
{
    int i;

    for (i = 0; i < CE_I2C_BUS_COUNT; i++) {
        if (changed[i]) {
            ce_i2c_stop(m, CE_I2C_BUS_1 + i);
        }
    }
}

ce_i2c_bus *ce_i2c_get_bus(ce_i2c_mgr *m, int n)
{
    if (n == CE_I2C_NONE || n > CE_I2C_BUS_COUNT || n < 0) {
        return 0;
    }
    return m->buses[n];
}

ce_i2c_bus *ce_i2c_get_bus_pins(ce_i2c_mgr *m, p_u16 scl, p_u16 sda)
{
    int idx;

    if (m->repo && (!ce_pin_valid(m->repo, scl) || !ce_pin_valid(m->repo, sda))) {
        return 0;
    }
    /* Check if a bus is started on these pins */
    for (idx = 0; idx < CE_I2C_BUS_COUNT + CE_I2C_LEGACY_COUNT; idx++) {
        ce_i2c_bus *bus = m->buses[CE_I2C_BUS_1 + idx];
        if (bus && bus->scl == scl && bus->sda == sda) {
            return bus;
        }
    }
    /* Try starting bitbang on the given pins (legacy mode) */
    for (idx = CE_I2C_BUS_COUNT; idx < CE_I2C_BUS_COUNT + CE_I2C_LEGACY_COUNT; idx++) {
        if (m->buses[CE_I2C_BUS_1 + idx] == 0) {
            if (start_bb(m, idx, scl, sda, CE_I2C_SPEED_400K) == 0) {
                m->buses[CE_I2C_BUS_1 + idx] = ce_i2c_bb_bus(&m->bb[idx]);
                return m->buses[CE_I2C_BUS_1 + idx];
            }
            return 0;           /* failed to init, do not try more */
        }
    }
    return 0;
}

void ce_i2c_cfg_defaults(ce_i2c_cfg *c)
{
    c->enabled = 0;
    c->scl = CE_PIN_UNASSIGNED;
    c->sda = CE_PIN_UNASSIGNED;
    c->speed = CE_I2C_SPEED_100K;
}
