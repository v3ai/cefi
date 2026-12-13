/* ce_i2c.h - I2C bus abstraction, rusEFI's bit-banged I2C master and the bus manager
 * (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/i2c/i2c.{h,cpp}, i2c_bb.{h,cpp} at
 * 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * A bus is a ce_i2c_bus: function pointers (rusEFI's i2cBus class). The platform can
 * provide a hardware one (STM32 I2C: rusEFI's HardwareI2c, not part of the core); the
 * core has the bit-banged one, ce_i2c_bb, on top of ce_i2c_bb_hw (two open-drain lines
 * and a delay), and ce_i2c_mgr, which hands out the buses from the tune's SCL/SDA pins,
 * hardware first and bit-banged as the fallback.
 */
#ifndef CE_I2C_H
#define CE_I2C_H

#include "ce_pinrepo.h"

P_BEGIN_DECLS

/* ChibiOS msg_t results */
#define CE_I2C_OK       0
#define CE_I2C_RESET   (-1)    /* MSG_RESET: no ACK, or a bad request */
#define CE_I2C_TIMEOUT (-2)

/* i2c_speed_e */
#define CE_I2C_SPEED_100K 0
#define CE_I2C_SPEED_400K 1
#define CE_I2C_SPEED_1M   2
#define CE_I2C_SPEED_3P4M 3
#define CE_I2C_SPEED_5M   4

/* i2c_bus_e: 0 none, then 1..CE_I2C_BUS_COUNT */
#define CE_I2C_NONE       0
#define CE_I2C_BUS_1      1
#define CE_I2C_BUS_COUNT  4    /* I2C_BUS_TOTAL_COUNT */
#define CE_I2C_LEGACY_COUNT 1  /* I2C_BUS_LEGACY_COUNT: extra bit-bang buses on any pins */

typedef struct ce_i2c_bus {
    void *ctx;
    /* the raw operations, without locking; addr is the 7 bit address */
    int (*op_write)(void *ctx, p_u8 addr, const p_u8 *data, size_t size);
    int (*op_read)(void *ctx, p_u8 addr, p_u8 *data, size_t size);
    int (*op_write_read)(void *ctx, p_u8 addr, const p_u8 *wr, size_t wsize, p_u8 *rd,
                         size_t rsize);     /* NULL: a write, then a read */
    int (*lock)(void *ctx);         /* may be NULL (no locking: single context) */
    int (*unlock)(void *ctx);
    void (*deinit)(void *ctx);
    p_u16 scl, sda;                 /* m_scl, m_sda */
} ce_i2c_bus;

/* i2cBus::write / read / writeRead: lock, operation, unlock */
int ce_i2c_write(ce_i2c_bus *b, p_u8 addr, const p_u8 *data, size_t size);
int ce_i2c_read(ce_i2c_bus *b, p_u8 addr, p_u8 *data, size_t size);
int ce_i2c_write_read(ce_i2c_bus *b, p_u8 addr, const p_u8 *wr, size_t wsize, p_u8 *rd,
                      size_t rsize);

/* ---- bit-banged master ---- */
typedef struct ce_i2c_bb_hw {
    void *ctx;
    void (*sda_set)(void *ctx, int level);      /* 1 = release (open drain high) */
    int (*sda_get)(void *ctx);
    void (*scl_set)(void *ctx, int level);
    void (*wait_quarter)(void *ctx);            /* a quarter of a bit time */
    int (*lock)(void *ctx);                     /* may be NULL */
    int (*unlock)(void *ctx);
} ce_i2c_bb_hw;

typedef struct ce_i2c_bb {
    ce_i2c_bb_hw hw;
    ce_i2c_bus bus;
    ce_pinrepo *repo;               /* pins claimed in it, may be NULL */
    int active;
} ce_i2c_bb;

/* Precondition: *bb is zeroed (static, or memset) before the first init (active is read).
 * BitbangI2c::init: claims scl and sda as open drain in repo (if any), both lines idle
 * high. 0 on success; -1 if already initialised or a pin is not valid. speed is not used
 * (as in rusEFI: TODO there). */
int ce_i2c_bb_init(ce_i2c_bb *bb, const ce_i2c_bb_hw *hw, ce_pinrepo *repo, p_u16 scl,
                   p_u16 sda, int speed);
void ce_i2c_bb_deinit(ce_i2c_bb *bb);
/* the bus interface to pass to the drivers */
ce_i2c_bus *ce_i2c_bb_bus(ce_i2c_bb *bb);

/* ---- bus manager (i2c.cpp) ---- */
typedef struct ce_i2c_cfg {            /* i2c_config_s */
    int enabled;                       /* i2c[n].enabled */
    p_u16 scl, sda;
    int speed;
} ce_i2c_cfg;

/* disabled, pins unassigned; speed 400K, the rate rusEFI's bit-banged bus starts with
 * (i2c.cpp turnOnI2c, i2c_bb.h). (The tune field itself defaults to 0 = 100K in rusEFI.) */
void ce_i2c_cfg_defaults(ce_i2c_cfg *c);

typedef struct ce_i2c_mgr {
    ce_i2c_bus *buses[1 + CE_I2C_BUS_COUNT + CE_I2C_LEGACY_COUNT];  /* [0] = I2C_NONE */
    ce_i2c_bb bb[CE_I2C_BUS_COUNT + CE_I2C_LEGACY_COUNT];
    ce_i2c_cfg cfg[1 + CE_I2C_BUS_COUNT];
    ce_pinrepo *repo;
    /* Platform: try a hardware I2C unit on these pins; NULL if there is none */
    ce_i2c_bus *(*hw_start)(void *ctx, p_u16 scl, p_u16 sda, int speed);
    /* Platform: the pin access of bit-bang bus index (0 .. COUNT + LEGACY - 1); 0 = none */
    int (*bb_hw)(void *ctx, int index, p_u16 scl, p_u16 sda, ce_i2c_bb_hw *out);
    void *ctx;
} ce_i2c_mgr;

void ce_i2c_mgr_init(ce_i2c_mgr *m, ce_pinrepo *repo);
/* turnOnI2c: start bus n (1..4) from m->cfg[n], hardware first, bit-bang fallback */
void ce_i2c_turn_on(ce_i2c_mgr *m, int n);
void ce_i2c_stop(ce_i2c_mgr *m, int n);
/* initI2cModules: turn on every bus whose cfg[n].enabled is set */
void ce_i2c_init_modules(ce_i2c_mgr *m);
/* stopI2cModules: stop the buses whose enabled flag changed in a configuration change;
 * changed[i] (i = 0 .. CE_I2C_BUS_COUNT - 1, bus i + 1) is rusEFI's
 * isConfigurationChanged(i2c[i].enabled) */
void ce_i2c_stop_modules(ce_i2c_mgr *m, const int *changed);
/* getI2cBus(i2c_bus_e): NULL if none or not started */
ce_i2c_bus *ce_i2c_get_bus(ce_i2c_mgr *m, int n);
/* getI2cBus(scl, sda), the legacy lookup: the started bus on these pins, else a bit-bang
 * bus started on them in a legacy slot */
ce_i2c_bus *ce_i2c_get_bus_pins(ce_i2c_mgr *m, p_u16 scl, p_u16 sda);

P_END_DECLS

#endif /* CE_I2C_H */
