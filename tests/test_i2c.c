/* test_i2c.c - the bit-banged I2C master against a bit-level emulated I2C slave (it watches
 * SDA and SCL, so START/STOP, the address byte, ACK/NACK and every data bit are checked as
 * a real device would see them), the bus manager, and the PCA9685 driver's exact frames.
 * Translated from rusEFI unit_tests/tests/test_i2c_bb.cpp (I2cBitbang.TestWriteNack, run
 * with rusEFI's numbers); the rest is cefi's own, written from hw_layer/drivers/i2c/
 * i2c_bb.cpp and gpio/pca9685.cpp at 4185dc5. */
#include <string.h>
#include "t.h"
#include "ce_i2c.h"
#include "ce_pca9685.h"

/* ---- the emulated bus: one master, one slave ---- */

#define MAX_TX 32
#define MAX_B  16

typedef struct i2c_tx {
    int rw;                     /* 0 write, 1 read */
    int addr;                   /* 7 bit */
    int n;
    p_u8 b[MAX_B];
    int acked;
    int stopped;
} i2c_tx;

typedef struct emu_i2c {
    /* lines */
    int m_sda, m_scl, pull;
    int prev_sda, prev_scl;
    /* slave */
    int dev_addr;               /* the slave answers at this 7 bit address, -1 = absent */
    int phase;                  /* 0 idle, 1 addr, 2 wr, 3 rd, 4 ignore */
    int bitn;
    unsigned cur;
    int master_ack;
    int wr_count;
    int nack_byte;              /* the slave NACKs the n-th data byte of a write, -1 = never */
    p_u8 rd_data[MAX_B];        /* the bytes a read returns */
    int rd_n, rd_pos;
    p_u8 tx_byte;
    /* log */
    i2c_tx tx[MAX_TX];
    int ntx;
    long waits, locks, unlocks;
    int bad_edges;
} emu_i2c;

static int line_sda(const emu_i2c *e)
{
    return e->m_sda && !e->pull;
}

static i2c_tx *cur_tx(emu_i2c *e)
{
    return e->ntx > 0 ? &e->tx[e->ntx - 1] : 0;
}

static void present_bit(emu_i2c *e)
{
    /* bitn = number of clock rises so far in this byte (0 before the first) */
    e->pull = !((e->tx_byte >> (7 - e->bitn)) & 1u);
}

static void load_tx_byte(emu_i2c *e)
{
    e->tx_byte = e->rd_pos < e->rd_n ? e->rd_data[e->rd_pos] : 0xFF;
    e->rd_pos++;
    if (cur_tx(e) && cur_tx(e)->n < MAX_B) {
        cur_tx(e)->b[cur_tx(e)->n++] = e->tx_byte;
    }
}

static void bus_edge(emu_i2c *e)
{
    int sda = line_sda(e);
    int scl = e->m_scl;

    if (scl && e->prev_scl && sda != e->prev_sda) {
        if (!sda) {                         /* START */
            e->phase = 1;
            e->bitn = 0;
            e->cur = 0;
            e->pull = 0;
            if (e->ntx < MAX_TX) {
                memset(&e->tx[e->ntx], 0, sizeof(i2c_tx));
                e->ntx++;
            }
        } else {                            /* STOP */
            if (cur_tx(e)) {
                cur_tx(e)->stopped = 1;
            }
            e->phase = 0;
            e->pull = 0;
        }
    } else if (scl && !e->prev_scl) {       /* SCL rises: sample */
        e->bitn++;
        if ((e->phase == 1 || e->phase == 2) && e->bitn <= 8) {
            e->cur = (e->cur << 1) | (unsigned)sda;
        } else if (e->phase == 3 && e->bitn == 9) {
            e->master_ack = !sda;
        }
    } else if (!scl && e->prev_scl) {       /* SCL falls: the slave drives */
        if (e->phase == 1 && e->bitn == 8) {
            i2c_tx *t = cur_tx(e);
            t->rw = (int)(e->cur & 1u);
            t->addr = (int)(e->cur >> 1);
            if (t->addr == e->dev_addr) {
                e->pull = 1;                /* ACK */
                t->acked = 1;
            } else {
                e->phase = 4;
            }
        } else if (e->phase == 2 && e->bitn == 8) {
            i2c_tx *t = cur_tx(e);
            if (t->n < MAX_B) {
                t->b[t->n++] = (p_u8)e->cur;
            }
            e->wr_count++;
            e->pull = (e->nack_byte >= 0 && e->wr_count - 1 == e->nack_byte) ? 0 : 1;
        } else if (e->bitn == 9 && e->phase == 1) {
            e->pull = 0;
            e->bitn = 0;
            e->cur = 0;
            e->wr_count = 0;
            if (cur_tx(e)->rw) {
                e->phase = 3;
                load_tx_byte(e);
                present_bit(e);
            } else {
                e->phase = 2;
            }
        } else if (e->bitn == 9 && e->phase == 2) {
            e->pull = 0;
            e->bitn = 0;
            e->cur = 0;
        } else if (e->phase == 3) {
            if (e->bitn >= 1 && e->bitn <= 7) {
                present_bit(e);
            } else if (e->bitn == 8) {
                e->pull = 0;                /* release for the master's ACK */
            } else if (e->bitn == 9) {
                e->bitn = 0;
                if (e->master_ack) {
                    load_tx_byte(e);
                    present_bit(e);
                } else {
                    e->phase = 0;
                }
            }
        }
    }
    e->prev_sda = sda;
    e->prev_scl = scl;
}

static void hw_sda_set(void *ctx, int level)
{
    emu_i2c *e = (emu_i2c *)ctx;
    e->m_sda = level;
    bus_edge(e);
}

static int hw_sda_get(void *ctx)
{
    return line_sda((emu_i2c *)ctx);
}

static void hw_scl_set(void *ctx, int level)
{
    emu_i2c *e = (emu_i2c *)ctx;
    e->m_scl = level;
    bus_edge(e);
}

static void hw_wait(void *ctx)
{
    ((emu_i2c *)ctx)->waits++;
}

static int hw_lock(void *ctx)
{
    ((emu_i2c *)ctx)->locks++;
    return CE_I2C_OK;
}

static int hw_unlock(void *ctx)
{
    ((emu_i2c *)ctx)->unlocks++;
    return CE_I2C_OK;
}

static void emu_reset(emu_i2c *e, int dev_addr)
{
    memset(e, 0, sizeof(*e));
    e->m_sda = 1;
    e->m_scl = 1;
    e->prev_sda = 1;
    e->prev_scl = 1;
    e->dev_addr = dev_addr;
    e->nack_byte = -1;
}

static void emu_hw(emu_i2c *e, ce_i2c_bb_hw *hw)
{
    hw->ctx = e;
    hw->sda_set = hw_sda_set;
    hw->sda_get = hw_sda_get;
    hw->scl_set = hw_scl_set;
    hw->wait_quarter = hw_wait;
    hw->lock = hw_lock;
    hw->unlock = hw_unlock;
}

/* ---- I2cBitbang.TestWriteNack: the line is read as high, so there is never an ACK ---- */

static int nack_sda_get(void *ctx)
{
    (void)ctx;
    return 1;
}

static void nop_set(void *ctx, int level)
{
    (void)ctx;
    (void)level;
}

static void nop_wait(void *ctx)
{
    (void)ctx;
}

static void test_write_nack(void)
{
    ce_i2c_bb bb;
    ce_i2c_bb_hw hw;
    ce_pinrepo repo;
    p_u8 data[2];
    int res;

    memset(&bb, 0, sizeof(bb));
    hw.ctx = 0;
    hw.sda_set = nop_set;
    hw.sda_get = nack_sda_get;      /* always NACK */
    hw.scl_set = nop_set;
    hw.wait_quarter = nop_wait;
    hw.lock = 0;
    hw.unlock = 0;
    ce_pinrepo_init(&repo, 0, 0);
    EQ(ce_i2c_bb_init(&bb, &hw, &repo, CE_PIN_ONCHIP_FIRST + 0, CE_PIN_ONCHIP_FIRST + 1,
                      CE_I2C_SPEED_100K), 0);
    data[0] = 0x01;
    data[1] = 0x02;
    res = ce_i2c_write(ce_i2c_bb_bus(&bb), 0x10, data, sizeof(data));
    /* rusEFI: MSG_RESET because palReadPad returns true (NACK) */
    EQ(res, CE_I2C_RESET);
    /* a read is NACKed at the address too, and a read of 0 bytes is refused */
    EQ(ce_i2c_read(ce_i2c_bb_bus(&bb), 0x10, data, 2), CE_I2C_RESET);
    EQ(ce_i2c_read(ce_i2c_bb_bus(&bb), 0x10, data, 0), CE_I2C_RESET);
    EQ(ce_i2c_write_read(ce_i2c_bb_bus(&bb), 0x10, data, 1, data, 1), CE_I2C_RESET);
}

/* ---- frames seen by the slave ---- */

static void test_bb_frames(void)
{
    emu_i2c e;
    ce_i2c_bb bb;
    ce_i2c_bb_hw hw;
    ce_pinrepo repo;
    p_u8 wr[3], rd[4];
    ce_i2c_bus *bus;
    long w1;

    emu_reset(&e, 0x40);
    emu_hw(&e, &hw);
    memset(&bb, 0, sizeof(bb));
    ce_pinrepo_init(&repo, 0, 0);
    EQ(ce_i2c_bb_init(&bb, &hw, &repo, CE_PIN_ONCHIP_FIRST + 2, CE_PIN_ONCHIP_FIRST + 3,
                      CE_I2C_SPEED_400K), 0);
    EQ(ce_i2c_bb_init(&bb, &hw, &repo, CE_PIN_ONCHIP_FIRST + 2, CE_PIN_ONCHIP_FIRST + 3,
                      CE_I2C_SPEED_400K), -1);          /* already initialised */
    bus = ce_i2c_bb_bus(&bb);
    /* both pins claimed as "i2c" */
    CHECK(ce_pin_owner(&repo, CE_PIN_ONCHIP_FIRST + 2) != 0);
    CHECK(ce_pin_owner(&repo, CE_PIN_ONCHIP_FIRST + 3) != 0);
    EQ(bus->scl, CE_PIN_ONCHIP_FIRST + 2);
    EQ(bus->sda, CE_PIN_ONCHIP_FIRST + 3);

    /* write 3 bytes */
    wr[0] = 0x06; wr[1] = 0xA5; wr[2] = 0x0F;
    EQ(ce_i2c_write(bus, 0x40, wr, 3), CE_I2C_OK);
    EQ(e.ntx, 1);
    EQ(e.tx[0].rw, 0);
    EQ(e.tx[0].addr, 0x40);
    CHECK(e.tx[0].acked);
    CHECK(e.tx[0].stopped);
    EQ(e.tx[0].n, 3);
    EQ(e.tx[0].b[0], 0x06);
    EQ(e.tx[0].b[1], 0xA5);
    EQ(e.tx[0].b[2], 0x0F);
    EQ(e.locks, 1);
    EQ(e.unlocks, 1);
    /* START 4 quarter bits, 4 bytes of 36, STOP 3 */
    EQ(e.waits, 4 + 4 * 36 + 3);
    w1 = e.waits;

    /* read 4 bytes: address, then the slave's bytes; the last one is NACKed */
    e.rd_data[0] = 0x12; e.rd_data[1] = 0x34; e.rd_data[2] = 0x56; e.rd_data[3] = 0x9A;
    e.rd_n = 4;
    memset(rd, 0, sizeof(rd));
    EQ(ce_i2c_read(bus, 0x40, rd, 4), CE_I2C_OK);
    EQ(e.ntx, 2);
    EQ(e.tx[1].rw, 1);
    EQ(e.tx[1].addr, 0x40);
    CHECK(e.tx[1].acked);
    CHECK(e.tx[1].stopped);
    EQ(rd[0], 0x12);
    EQ(rd[1], 0x34);
    EQ(rd[2], 0x56);
    EQ(rd[3], 0x9A);
    EQ(e.master_ack, 0);                /* NACK on the last byte */
    EQ(e.waits - w1, 4 + 36 + 4 * 36 + 3);

    /* writeRead: a write of the register address, then a read (rusEFI sends a STOP between) */
    e.rd_pos = 0;
    e.rd_n = 1;
    e.rd_data[0] = 0xC3;
    wr[0] = 0xFE;
    rd[0] = 0;
    EQ(ce_i2c_write_read(bus, 0x40, wr, 1, rd, 1), CE_I2C_OK);
    EQ(e.ntx, 4);
    EQ(e.tx[2].rw, 0);
    EQ(e.tx[2].n, 1);
    EQ(e.tx[2].b[0], 0xFE);
    EQ(e.tx[3].rw, 1);
    EQ(rd[0], 0xC3);
    /* an empty read in writeRead is the plain write */
    EQ(ce_i2c_write_read(bus, 0x40, wr, 1, rd, 0), CE_I2C_OK);
    EQ(e.ntx, 5);

    /* no such device: NACK at the address, STOP, RESET */
    EQ(ce_i2c_write(bus, 0x41, wr, 1), CE_I2C_RESET);
    EQ(e.ntx, 6);
    CHECK(!e.tx[5].acked);
    CHECK(e.tx[5].stopped);
    EQ(ce_i2c_read(bus, 0x41, rd, 1), CE_I2C_RESET);

    /* the slave NACKs the second data byte of a write */
    e.nack_byte = 1;
    wr[0] = 1; wr[1] = 2; wr[2] = 3;
    EQ(ce_i2c_write(bus, 0x40, wr, 3), CE_I2C_RESET);
    EQ(e.tx[7].n, 2);                   /* the third byte is never sent */
    CHECK(e.tx[7].stopped);
    e.nack_byte = -1;

    /* 7 bit addresses with the top bit set */
    emu_reset(&e, 0x77);
    memset(&bb, 0, sizeof(bb));
    ce_pinrepo_init(&repo, 0, 0);
    EQ(ce_i2c_bb_init(&bb, &hw, 0, CE_PIN_ONCHIP_FIRST, CE_PIN_ONCHIP_FIRST + 1, 0), 0);
    EQ(ce_i2c_write(ce_i2c_bb_bus(&bb), 0x77, wr, 1), CE_I2C_OK);
    EQ(e.tx[0].addr, 0x77);

    /* deinit releases the pins */
    ce_pinrepo_init(&repo, 0, 0);
    memset(&bb, 0, sizeof(bb));
    EQ(ce_i2c_bb_init(&bb, &hw, &repo, CE_PIN_ONCHIP_FIRST + 4, CE_PIN_ONCHIP_FIRST + 5, 0), 0);
    ce_i2c_bb_deinit(&bb);
    CHECK(ce_pin_owner(&repo, CE_PIN_ONCHIP_FIRST + 4) == 0);
    CHECK(ce_pin_owner(&repo, CE_PIN_ONCHIP_FIRST + 5) == 0);
    /* invalid pins are refused */
    memset(&bb, 0, sizeof(bb));
    EQ(ce_i2c_bb_init(&bb, &hw, &repo, CE_PIN_UNASSIGNED, CE_PIN_ONCHIP_FIRST + 5, 0), -1);
    t_mix_u32((p_u32)e.waits);
}

/* ---- the bus manager ---- */

typedef struct mgr_env {
    emu_i2c emu[CE_I2C_BUS_COUNT + CE_I2C_LEGACY_COUNT];
    int hw_calls;
    int hw_ok;
    ce_i2c_bus fake_hw;
    int deinit_calls;
} mgr_env;

static int fake_op_w(void *ctx, p_u8 addr, const p_u8 *d, size_t n)
{
    (void)ctx; (void)addr; (void)d; (void)n;
    return CE_I2C_OK;
}

static int fake_op_r(void *ctx, p_u8 addr, p_u8 *d, size_t n)
{
    (void)ctx; (void)addr; (void)d; (void)n;
    return CE_I2C_OK;
}

static int fake_op_wr(void *ctx, p_u8 addr, const p_u8 *w, size_t wn, p_u8 *r, size_t rn)
{
    (void)ctx; (void)addr; (void)w; (void)wn; (void)r; (void)rn;
    return CE_I2C_OK;
}

static void fake_deinit(void *ctx)
{
    ((mgr_env *)ctx)->deinit_calls++;
}

static ce_i2c_bus *env_hw_start(void *ctx, p_u16 scl, p_u16 sda, int speed)
{
    mgr_env *m = (mgr_env *)ctx;

    (void)speed;
    m->hw_calls++;
    if (!m->hw_ok) {
        return 0;
    }
    m->fake_hw.ctx = m;
    m->fake_hw.op_write = fake_op_w;
    m->fake_hw.op_read = fake_op_r;
    m->fake_hw.op_write_read = fake_op_wr;
    m->fake_hw.lock = 0;
    m->fake_hw.unlock = 0;
    m->fake_hw.deinit = fake_deinit;
    m->fake_hw.scl = scl;
    m->fake_hw.sda = sda;
    return &m->fake_hw;
}

static int env_bb_hw(void *ctx, int index, p_u16 scl, p_u16 sda, ce_i2c_bb_hw *out)
{
    mgr_env *m = (mgr_env *)ctx;

    (void)scl; (void)sda;
    emu_reset(&m->emu[index], 0x40);
    emu_hw(&m->emu[index], out);
    return 1;
}

static void test_mgr(void)
{
    static mgr_env env;
    ce_pinrepo repo;
    ce_i2c_mgr m;
    ce_i2c_bus *b1, *b2, *bl;

    memset(&env, 0, sizeof(env));
    ce_pinrepo_init(&repo, 0, 0);
    ce_i2c_mgr_init(&m, &repo);
    m.ctx = &env;
    m.hw_start = env_hw_start;
    m.bb_hw = env_bb_hw;
    m.cfg[1].scl = CE_PIN_ONCHIP_FIRST + 8;      /* B8, B9: I2C1 pins */
    m.cfg[1].sda = CE_PIN_ONCHIP_FIRST + 9;
    m.cfg[1].speed = CE_I2C_SPEED_400K;
    m.cfg[2].scl = CE_PIN_ONCHIP_FIRST + 10;
    m.cfg[2].sda = CE_PIN_ONCHIP_FIRST + 11;
    /* bus 3 is not configured */

    CHECK(ce_i2c_get_bus(&m, 1) == 0);
    CHECK(ce_i2c_get_bus(&m, CE_I2C_NONE) == 0);
    CHECK(ce_i2c_get_bus(&m, 9) == 0);

    /* hardware first */
    env.hw_ok = 1;
    ce_i2c_turn_on(&m, 1);
    EQ(env.hw_calls, 1);
    b1 = ce_i2c_get_bus(&m, 1);
    CHECK(b1 == &env.fake_hw);
    ce_i2c_turn_on(&m, 1);              /* already inited */
    EQ(env.hw_calls, 1);

    /* no hardware unit on these pins: bit-banged */
    env.hw_ok = 0;
    ce_i2c_turn_on(&m, 2);
    EQ(env.hw_calls, 2);
    b2 = ce_i2c_get_bus(&m, 2);
    CHECK(b2 != 0 && b2 != b1);
    CHECK(ce_pin_owner(&repo, CE_PIN_ONCHIP_FIRST + 10) != 0);
    EQ(ce_i2c_write(b2, 0x40, (const p_u8 *)"\x01", 1), CE_I2C_OK);
    EQ(env.emu[1].ntx, 1);              /* bus 2 is bit-bang slot 1 */

    /* not configured, or invalid pins: nothing */
    ce_i2c_turn_on(&m, 3);
    CHECK(ce_i2c_get_bus(&m, 3) == 0);
    ce_i2c_turn_on(&m, 0);
    ce_i2c_turn_on(&m, 5);

    /* legacy lookup by pins: a started bus is found */
    CHECK(ce_i2c_get_bus_pins(&m, CE_PIN_ONCHIP_FIRST + 8, CE_PIN_ONCHIP_FIRST + 9) == b1);
    /* unknown pins: a bit-bang bus is started in the legacy slot, then found again */
    bl = ce_i2c_get_bus_pins(&m, CE_PIN_ONCHIP_FIRST + 20, CE_PIN_ONCHIP_FIRST + 21);
    CHECK(bl != 0 && bl != b1 && bl != b2);
    CHECK(ce_i2c_get_bus_pins(&m, CE_PIN_ONCHIP_FIRST + 20, CE_PIN_ONCHIP_FIRST + 21) == bl);
    /* only one legacy bus (I2C_BUS_LEGACY_COUNT 1): the next pair gets none */
    CHECK(ce_i2c_get_bus_pins(&m, CE_PIN_ONCHIP_FIRST + 22, CE_PIN_ONCHIP_FIRST + 23) == 0);
    CHECK(ce_i2c_get_bus_pins(&m, CE_PIN_UNASSIGNED, CE_PIN_ONCHIP_FIRST + 23) == 0);

    /* stop: deinit, the pins are free again, the bus can be turned on again */
    ce_i2c_stop(&m, 1);
    EQ(env.deinit_calls, 1);
    CHECK(ce_i2c_get_bus(&m, 1) == 0);
    ce_i2c_stop(&m, 1);                 /* not turned on */
    EQ(env.deinit_calls, 1);
    ce_i2c_stop(&m, 2);
    CHECK(ce_pin_owner(&repo, CE_PIN_ONCHIP_FIRST + 10) == 0);
    ce_i2c_stop(&m, 0);
    ce_i2c_stop(&m, 7);
}

/* initI2cModules / stopI2cModules and the config defaults */
static void test_mgr_modules(void)
{
    static mgr_env env;
    ce_pinrepo repo;
    ce_i2c_mgr m;
    ce_i2c_cfg c;
    ce_pca9685_cfg pc;
    int changed[4];
    p_u16 p1 = (p_u16)(CE_PIN_ONCHIP_FIRST + 8), p2 = (p_u16)(CE_PIN_ONCHIP_FIRST + 9);

    ce_i2c_cfg_defaults(&c);
    EQ(c.enabled, 0);
    EQ(c.scl, CE_PIN_UNASSIGNED);
    EQ(c.sda, CE_PIN_UNASSIGNED);
    EQ(c.speed, CE_I2C_SPEED_100K);
    ce_pca9685_cfg_defaults(&pc);
    EQ(pc.inverted, 0);
    EQ(pc.od, 0);
    EQ(pc.i2c_bus, CE_I2C_NONE);
    EQ(pc.i2c_addr, 0);
    EQ(pc.pwm_freq, 0);

    memset(&env, 0, sizeof(env));
    ce_pinrepo_init(&repo, 0, 0);
    ce_i2c_mgr_init(&m, &repo);
    m.ctx = &env;
    m.hw_start = env_hw_start;          /* hw_ok 0: always the bit-bang fallback */
    m.bb_hw = env_bb_hw;
    /* bus 1: enabled, valid pins; bus 2: enabled, pins unassigned; bus 3: pins, disabled */
    m.cfg[1].enabled = 1;
    m.cfg[1].scl = p1;
    m.cfg[1].sda = p2;
    m.cfg[2].enabled = 1;
    m.cfg[3].scl = (p_u16)(CE_PIN_ONCHIP_FIRST + 10);
    m.cfg[3].sda = (p_u16)(CE_PIN_ONCHIP_FIRST + 11);
    ce_i2c_init_modules(&m);
    CHECK(ce_i2c_get_bus(&m, 1) != 0);
    CHECK(ce_i2c_get_bus(&m, 2) == 0);
    CHECK(ce_i2c_get_bus(&m, 3) == 0);
    CHECK(ce_i2c_get_bus(&m, 4) == 0);
    CHECK(ce_pin_owner(&repo, p1) != 0);
    CHECK(ce_pin_owner(&repo, (p_u16)(CE_PIN_ONCHIP_FIRST + 10)) == 0);

    /* only the changed buses are stopped */
    changed[0] = 0; changed[1] = 1; changed[2] = 1; changed[3] = 0;
    ce_i2c_stop_modules(&m, changed);
    CHECK(ce_i2c_get_bus(&m, 1) != 0);
    CHECK(ce_pin_owner(&repo, p1) != 0);
    changed[0] = 1; changed[1] = 0; changed[2] = 0; changed[3] = 0;
    ce_i2c_stop_modules(&m, changed);
    CHECK(ce_i2c_get_bus(&m, 1) == 0);
    CHECK(ce_pin_owner(&repo, p1) == 0);
    CHECK(ce_pin_owner(&repo, p2) == 0);
}

/* ---- PCA9685 ---- */

/* A PCA9685 register-level model on top of a bus-op level fake: it records exactly what the
 * driver sends and answers register reads from the register file. (The bit-level path is
 * covered above; here frames are compared byte for byte.) */
typedef struct pca_bus {
    ce_i2c_bus bus;
    p_u8 regs[256];
    int ptr;
    int present;
    int writes;
    p_u8 log[256][8];
    int len[256];
    int reads;
} pca_bus;

static int pb_write(void *ctx, p_u8 addr, const p_u8 *d, size_t n)
{
    pca_bus *p = (pca_bus *)ctx;
    size_t i;

    if (!p->present || addr != 0x40) {
        return CE_I2C_RESET;
    }
    if (p->writes < 256) {
        p->len[p->writes] = (int)n;
        for (i = 0; i < n && i < 8; i++) {
            p->log[p->writes][i] = d[i];
        }
        p->writes++;
    }
    if (n >= 1) {
        p->ptr = d[0];
        for (i = 1; i < n; i++) {
            p->regs[(p->ptr + (int)i - 1) & 0xFF] = d[i];
        }
    }
    return CE_I2C_OK;
}

static int pb_read(void *ctx, p_u8 addr, p_u8 *d, size_t n)
{
    pca_bus *p = (pca_bus *)ctx;
    size_t i;

    if (!p->present || addr != 0x40) {
        return CE_I2C_RESET;
    }
    p->reads++;
    for (i = 0; i < n; i++) {
        d[i] = p->regs[(p->ptr + (int)i) & 0xFF];
    }
    return CE_I2C_OK;
}

static int pb_write_read(void *ctx, p_u8 addr, const p_u8 *w, size_t wn, p_u8 *r, size_t rn)
{
    int res = pb_write(ctx, addr, w, wn);

    /* writeRead logs the register select like any write */
    return res != CE_I2C_OK ? res : pb_read(ctx, addr, r, rn);
}

static void pb_setup(pca_bus *p)
{
    memset(p, 0, sizeof(*p));
    p->present = 1;
    p->regs[0] = 0x11;          /* MODE1 after power on: SLEEP set, no auto increment */
    p->bus.ctx = p;
    p->bus.op_write = pb_write;
    p->bus.op_read = pb_read;
    p->bus.op_write_read = pb_write_read;
}

/* one poll plus the follow-up ticks of a multi-pass output update (same time stamp) */
static void pca_poll_all(ce_pca9685 *c, p_u32 now)
{
    int guard = 0;

    ce_pca9685_poll(c, now);
    while (c->more && guard++ < 32) {
        ce_pca9685_poll(c, now);
    }
}

/* a re-init while a chunked update runs drops the update and starts over with the chip init */
static void test_pca_reinit(void)
{
    pca_bus pb;
    ce_pca9685 pc;
    ce_pca9685_cfg cfg;
    ce_gpio_hub hub;

    pb_setup(&pb);
    ce_gpio_hub_init(&hub);
    memset(&pc, 0, sizeof(pc));
    ce_pca9685_cfg_defaults(&cfg);
    cfg.i2c_bus = CE_I2C_BUS_1;
    cfg.i2c_addr = 0x40;
    cfg.pwm_freq = 200;
    EQ(ce_pca9685_add(&pc, &hub, CE_PIN_EXTIOCHIP_0_IO_1, &cfg), CE_PIN_EXTIOCHIP_0_IO_1);
    ce_pca9685_set_bus(&pc, &pb.bus);
    EQ(ce_gpio_init_all(&hub), 16);
    ce_pca9685_poll(&pc, 0);
    EQ(pc.more, 1);
    EQ(pc.chip.init(pc.chip.ctx), 0);
    EQ(pc.more, 0);
    EQ(pc.chip.need_init, 1);
    ce_pca9685_poll(&pc, 1);
    EQ(pc.chip.init_cnt, 2);            /* the chip was initialised again */
}

static void test_pca9685(void)
{
    pca_bus pb;
    ce_pca9685 pc;
    ce_pca9685_cfg cfg;
    ce_gpio_hub hub;
    p_u32 t;
    int i;

    pb_setup(&pb);
    ce_gpio_hub_init(&hub);
    memset(&pc, 0, sizeof(pc));
    cfg.inverted = 0;
    cfg.od = 0;
    cfg.i2c_bus = CE_I2C_BUS_1;
    cfg.i2c_addr = 0x40;
    cfg.pwm_freq = 200;

    /* bad configs */
    {
        ce_pca9685 bad;
        ce_pca9685_cfg c2 = cfg;
        memset(&bad, 0, sizeof(bad));
        EQ(ce_pca9685_add(&bad, &hub, CE_PIN_EXTIOCHIP_0_IO_1, 0), -1);
        c2.i2c_bus = CE_I2C_NONE;
        EQ(ce_pca9685_add(&bad, &hub, CE_PIN_EXTIOCHIP_0_IO_1, &c2), -1);
        c2 = cfg;
        c2.i2c_addr = 0;
        EQ(ce_pca9685_add(&bad, &hub, CE_PIN_EXTIOCHIP_0_IO_1, &c2), -1);
    }
    EQ(ce_pca9685_add(&pc, &hub, CE_PIN_EXTIOCHIP_0_IO_1, &cfg), CE_PIN_EXTIOCHIP_0_IO_1);
    EQ(ce_pca9685_add(&pc, &hub, CE_PIN_EXTIOCHIP_0_IO_1 + 20, &cfg), -13);
    CHECK(strcmp(ce_gpio_pin_name(&hub, CE_PIN_EXTIOCHIP_0_IO_1), "LED0") == 0);
    CHECK(strcmp(ce_gpio_pin_name(&hub, CE_PIN_EXTIOCHIP_0_IO_1 + 15), "LED15") == 0);

    /* init needs the bus */
    EQ(ce_gpio_init_all(&hub), 0);          /* -2: no bus yet; fatal_init is off, dropped */
    ce_gpio_hub_init(&hub);
    memset(&pc, 0, sizeof(pc));
    EQ(ce_pca9685_add(&pc, &hub, CE_PIN_EXTIOCHIP_0_IO_1, &cfg), CE_PIN_EXTIOCHIP_0_IO_1);
    ce_pca9685_set_bus(&pc, &pb.bus);
    EQ(ce_gpio_init_all(&hub), 16);
    EQ(pc.chip.need_init, 1);
    EQ(ce_gpio_get_diag(&hub, CE_PIN_EXTIOCHIP_0_IO_1), CE_DIAG_DRIVER_OFF);

    /* pad modes: push-pull outputs only (od = 0) */
    EQ(ce_gpio_set_pad_mode(&hub, CE_PIN_EXTIOCHIP_0_IO_1, CE_PAD_OUTPUT_PUSHPULL), 0);
    EQ(ce_gpio_set_pad_mode(&hub, CE_PIN_EXTIOCHIP_0_IO_1, CE_PAD_OUTPUT_OPENDRAIN), -1);
    EQ(ce_gpio_set_pad_mode(&hub, CE_PIN_EXTIOCHIP_0_IO_1, CE_PAD_INPUT), -1);
    EQ(ce_gpio_set_pad_mode(&hub, CE_PIN_EXTIOCHIP_0_IO_1, CE_PAD_INPUT_ANALOG), -1);

    /* first pass: ping, MODE1 = AI, MODE2 = HIZ | push-pull, prescaler 6103 / 200 - 1 = 29,
     * then every output at 0 */
    ce_pca9685_poll(&pc, 0);
    /* short steps: the init and only CE_PCA9685_PER_POLL outputs in the first call */
    EQ(pb.writes, 1 + 1 + 1 + 1 + CE_PCA9685_PER_POLL);
    EQ(pc.more, 1);
    EQ(pc.chip.need_init, 0);
    pca_poll_all(&pc, 0);               /* the remaining outputs, on the following ticks */
    EQ(pc.more, 0);
    EQ(pc.chip.need_init, 0);
    EQ(pc.chip.init_cnt, 1);
    EQ(pc.chip.alive_cnt, 1);
    EQ(ce_gpio_get_diag(&hub, CE_PIN_EXTIOCHIP_0_IO_1), CE_DIAG_OK);
    EQ(pb.writes, 1 + 1 + 1 + 1 + 16);
    EQ(pb.len[0], 1);                       /* the register select of the MODE1 read */
    EQ(pb.log[0][0], 0x00);
    EQ(pb.len[1], 2);
    EQ(pb.log[1][0], 0x00);
    EQ(pb.log[1][1], 0x20);
    EQ(pb.log[2][0], 0x01);
    EQ(pb.log[2][1], 0x02 | 0x04);
    EQ(pb.log[3][0], 0xFE);
    EQ(pb.log[3][1], 29);
    /* output n at 0: off = 4096: {0x06 + 4n, 0, 0, 0, 0x10} */
    for (i = 0; i < 16; i++) {
        EQ(pb.len[4 + i], 5);
        EQ(pb.log[4 + i][0], 0x06 + 4 * i);
        EQ(pb.log[4 + i][1], 0x00);
        EQ(pb.log[4 + i][2], 0x00);
        EQ(pb.log[4 + i][3], 0x00);
        EQ(pb.log[4 + i][4], 0x10);
    }
    for (i = 0; i < pb.writes; i++) {
        int k;
        for (k = 0; k < pb.len[i]; k++) {
            t_mix_u32(pb.log[i][k]);
        }
    }

    /* on/off outputs, then PWM: writes only the changed outputs */
    pb.writes = 0;
    EQ(ce_gpio_write_pad(&hub, CE_PIN_EXTIOCHIP_0_IO_1 + 1, 1), 0);        /* full on */
    EQ(ce_gpio_write_pad(&hub, CE_PIN_EXTIOCHIP_0_IO_1 + 2, 0), 0);        /* unchanged */
    {
        ce_gpio_pwm *pwm = ce_gpio_try_init_pwm(&hub, "boost", CE_PIN_EXTIOCHIP_0_IO_1 + 3,
                                                200.0f, 0.5f);
        CHECK(pwm != 0);
    }
    ce_pca9685_poll(&pc, 50);               /* not yet */
    EQ(pb.writes, 0);
    pca_poll_all(&pc, 100);
    /* ping is a read: it logs the register select, then 2 outputs are written */
    EQ(pb.writes, 1 + 2);
    EQ(pb.len[1], 5);
    EQ(pb.log[1][0], 0x06 + 4 * 1);
    EQ(pb.log[1][1], 0x00);
    EQ(pb.log[1][2], 0x10);                 /* ON: bit 12 of ON_H */
    EQ(pb.log[1][3], 0x00);
    EQ(pb.log[1][4], 0x00);
    /* pin 3 at 50 %: duty 2048, on = 3 * 4096 / 16 = 768 = 0x0300, off = 2816 = 0x0B00 */
    EQ(pb.log[2][0], 0x06 + 4 * 3);
    EQ(pb.log[2][1], 0x00);
    EQ(pb.log[2][2], 0x03);
    EQ(pb.log[2][3], 0x00);
    EQ(pb.log[2][4], 0x0B);
    for (i = 0; i < 3; i++) {
        int k;
        for (k = 0; k < pb.len[i]; k++) {
            t_mix_u32(pb.log[i][k]);
        }
    }

    /* duty clamping: > 1 is full on, < 0 is full off, a PWM pin is also a duty */
    pb.writes = 0;
    {
        ce_gpio_pwm *pwm = ce_gpio_try_init_pwm(&hub, "x", CE_PIN_EXTIOCHIP_0_IO_1 + 5,
                                                200.0f, 2.0f);
        CHECK(pwm != 0);
        ce_gpio_pwm_set_duty(pwm, -1.0f);
        pca_poll_all(&pc, 200);
        /* the output went 0 -> full on -> 0 before the pass: it is still flagged, so the
         * (unchanged) value is written once: ping + output */
        EQ(pb.writes, 2);
        EQ(pb.log[1][0], 0x06 + 4 * 5);
        EQ(pb.log[1][4], 0x10);             /* OFF */
        ce_gpio_pwm_set_duty(pwm, 1.0f);
        pca_poll_all(&pc, 300);
        EQ(pb.writes, 4);                   /* ping + output */
        EQ(pb.log[3][0], 0x06 + 4 * 5);
        EQ(pb.log[3][2], 0x10);
        EQ(pb.log[3][4], 0x00);
    }
    EQ(ce_gpio_write_pad(&hub, CE_PIN_EXTIOCHIP_0_IO_1 + 16, 1), -108);    /* outside */
    EQ(pc.errors, 0);

    /* the chip loses power and comes back reset (MODE1 = 0x11): the ping notices (-2),
     * the next pass re-initialises everything */
    pb.regs[0] = 0x11;
    pca_poll_all(&pc, 400);
    EQ(pc.chip.need_init, 1);
    EQ(pc.errors, 1);
    EQ(ce_gpio_get_diag(&hub, CE_PIN_EXTIOCHIP_0_IO_1), CE_DIAG_DRIVER_OFF);
    pb.writes = 0;
    pca_poll_all(&pc, 500);
    EQ(pc.chip.need_init, 0);
    EQ(pc.chip.init_cnt, 2);
    EQ(pb.writes, 1 + 1 + 1 + 1 + 16);      /* everything is written again */
    EQ(pb.log[1][1], 0x20);

    /* the chip disappears from the bus */
    pb.present = 0;
    pca_poll_all(&pc, 600);
    EQ(pc.chip.need_init, 1);
    EQ(pc.errors, 2);
    pca_poll_all(&pc, 700);
    EQ(pc.errors, 3);
    EQ(pc.chip.init_cnt, 3);

    /* inverted open drain, 24 Hz (prescaler 254 -> 253) and 1 Hz (clamped to 256 -> 255),
     * 1526 Hz (6103 / 1526 = 3 -> 2) */
    {
        static const unsigned freq[3] = { 24, 1, 1526 };
        static const int want[3] = { 253, 255, 2 };
        for (i = 0; i < 3; i++) {
            pca_bus b2;
            ce_pca9685 c2;
            ce_pca9685_cfg cf = cfg;
            ce_gpio_hub h2;

            pb_setup(&b2);
            ce_gpio_hub_init(&h2);
            memset(&c2, 0, sizeof(c2));
            cf.inverted = 1;
            cf.od = 1;
            cf.pwm_freq = (p_u16)freq[i];
            EQ(ce_pca9685_add(&c2, &h2, CE_PIN_EXTIOCHIP_0_IO_1, &cf), CE_PIN_EXTIOCHIP_0_IO_1);
            ce_pca9685_set_bus(&c2, &b2.bus);
            EQ(ce_gpio_init_all(&h2), 16);
            pca_poll_all(&c2, 0);
            EQ(b2.log[2][0], 0x01);
            EQ(b2.log[2][1], 0x02 | 0x10);      /* HIZ | INVRT, no push-pull bit */
            EQ(b2.log[3][0], 0xFE);
            EQ(b2.log[3][1], want[i]);
            EQ(ce_gpio_set_pad_mode(&h2, CE_PIN_EXTIOCHIP_0_IO_1, CE_PAD_OUTPUT_OPENDRAIN), 0);
            EQ(ce_gpio_set_pad_mode(&h2, CE_PIN_EXTIOCHIP_0_IO_1, CE_PAD_OUTPUT_PUSHPULL), -1);
        }
        /* pwm_freq 0: the chip's default frequency, no prescaler write */
        {
            pca_bus b2;
            ce_pca9685 c2;
            ce_pca9685_cfg cf = cfg;
            ce_gpio_hub h2;

            pb_setup(&b2);
            ce_gpio_hub_init(&h2);
            memset(&c2, 0, sizeof(c2));
            cf.pwm_freq = 0;
            EQ(ce_pca9685_add(&c2, &h2, CE_PIN_EXTIOCHIP_0_IO_1, &cf), CE_PIN_EXTIOCHIP_0_IO_1);
            ce_pca9685_set_bus(&c2, &b2.bus);
            EQ(ce_gpio_init_all(&h2), 16);
            pca_poll_all(&c2, 0);
            EQ(b2.writes, 1 + 1 + 1 + 16);
        }
    }
    for (t = 0; t < 2; t++) {
        t_mix_u32(t);
    }
}

void test_i2c(void)
{
    test_write_nack();
    test_bb_frames();
    test_mgr();
    test_mgr_modules();
    test_pca_reinit();
    test_pca9685();
}
