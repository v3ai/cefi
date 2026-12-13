/* ce_tle9104.c - Infineon TLE9104 4 channel gate driver (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/tle9104.cpp and tle9104.h and
 * firmware/hw_layer/ign_voltage_gatekeeper.h at 4185dc5, (C) rusEFI contributors, GPL v3.
 * The thread became the non-blocking state machine ce_tle9104_step(); registers, frame
 * format and sequences are rusEFI's. See ce_tle9104.h. */
#include "ce_tle9104.h"
#include "ce_chipdiag.h"

#define FAULT_GLOBAL    0x1000u
#define FAULT_COMM      0x2000u

#define REG_CFG                 0x01u
#define REG_DIAG_OUT_1_2_ON     0x04u
#define REG_DIAG_OUT_3_4_ON     0x05u
#define REG_DIAG_OFF            0x06u
#define REG_GLOBAL_STATUS       0x07u
#define REG_ICVID               0x08u

#define CHIP_ID                 0xb1u

#define POLL_INTERVAL_US        100000u     /* TLE9104_POLL_INTERVAL_MS */
#define NO_VOLTAGE_US           300000u     /* the gatekeeper's chThdSleepMilliseconds(300) */
#define RESN_STEP_US            1000u

enum { ST_START, ST_RESN_LOW, ST_RESN_HIGH, ST_BOOT, ST_WAIT, ST_POLL };
enum { P_BOOT, P_DIAG, P_STATUS };
enum { K_W, K_R, K_ID_CHECK, K_INIT_OK, K_STATUS_EVAL };
enum { T_NONE, T_ON12, T_ON34, T_OFF, T_STATUS, T_ID };

/* TLE9104_WR_REG / TLE9104_RD_REG; a read is a 0 in bit 15, a write a 1 */
static p_u16 wr_reg(unsigned addr, unsigned val)
{
    return (p_u16)(0x8000u | ((addr & 0x0fu) << 8) | (val & 0xffu));
}

static p_u16 rd_reg(unsigned addr)
{
    return (p_u16)((addr & 0x0fu) << 8);
}

static int due(p_u32 now, p_u32 ts)
{
    return (p_u32)(now - ts) < (p_u32)0x80000000u;
}

/* parityBit(): (1 + number of bits set) mod 2; rusEFI uses __builtin_popcount */
static unsigned parity_bit(p_u16 val)
{
    unsigned count = 1;

    while (val != 0) {
        count += (unsigned)(val & 1u);
        val = (p_u16)(val >> 1);
    }
    return count & 1u;
}

void ce_tle9104_defaults(ce_tle9104_cfg *cfg)
{
    int i;

    for (i = 0; i < CE_TLE9104_OUT_COUNT; i++) {
        cfg->direct_used[i] = 1;
    }
    cfg->resn_used = 0;
    cfg->en_used = 0;
    cfg->burst = 0;
}

/* Tle9104::spi_validate(): the parity of a received frame includes its parity bit */
static int spi_validate(ce_tle9104 *c, p_u16 rx)
{
    if (parity_bit(rx) != 0) {
        c->spi_parity_err_cnt++;
        return CE_TLE9104_ERR_PARITY;
    }
    if ((rx & FAULT_GLOBAL) != 0) {
        c->fault_cnt++;
    }
    if ((rx & FAULT_COMM) != 0) {
        c->fault_comm_cnt++;
    }
    return 0;
}

/* Tle9104::spi_rw() */
static int spi_rw(ce_tle9104 *c, p_u16 tx, p_u16 *rx)
{
    p_u16 rxd;
    int ret;

    c->spi_cnt++;
    /* set the parity bit appropriately */
    tx = (p_u16)(tx | (parity_bit(tx) << 14));
    rxd = c->hw->spi(c->hw->ctx, tx);
    ret = spi_validate(c, rxd);
    if (ret < 0) {
        return ret;
    }
    /* rusEFI: TODO check the Fault Global and Fault Communication flags */
    if (rx != 0) {
        *rx = rxd;
    }
    return 0;
}

/* ---- programs: a list of register reads and writes ---- */

static void op_add(ce_tle9104 *c, int kind, unsigned addr, unsigned val, int tgt)
{
    ce_tle9104_op *o = &c->ops[c->nops];

    o->kind = (p_u8)kind;
    o->addr = (p_u8)addr;
    o->val = (p_u8)val;
    o->tgt = (p_u8)tgt;
    c->nops++;
}

static void prog_start(ce_tle9104 *c, int prog)
{
    c->prog = (p_u8)prog;
    c->nops = 0;
    c->pc = 0;
    c->sub = 0;
    c->running = 1;
}

/* updateDiagState(): read the three diagnostic registers, then clear them */
static void add_diag_state(ce_tle9104 *c)
{
    op_add(c, K_R, REG_DIAG_OUT_1_2_ON, 0, T_ON12);
    op_add(c, K_R, REG_DIAG_OUT_3_4_ON, 0, T_ON34);
    op_add(c, K_R, REG_DIAG_OFF, 0, T_OFF);
    op_add(c, K_W, REG_DIAG_OUT_1_2_ON, 0, T_NONE);
    op_add(c, K_W, REG_DIAG_OUT_3_4_ON, 0, T_NONE);
    op_add(c, K_W, REG_DIAG_OFF, 0, T_NONE);
}

/* chip_init() */
static void add_chip_init(ce_tle9104 *c)
{
    c->init_req_cnt++;
    /* disable the comms watchdog, enable direct drive on all 4 channels
     * (rusEFI TODO: should the comms watchdog be enabled?) */
    op_add(c, K_W, REG_CFG, 0x0f, T_NONE);
    /* clear any spurious diag states from startup: the first call resets, the second
     * reads the true state */
    add_diag_state(c);
    add_diag_state(c);
    /* set output enable, clear all other flags */
    op_add(c, K_W, REG_GLOBAL_STATUS, 0x80, T_NONE);
    op_add(c, K_INIT_OK, 0, 0, T_NONE);
}

int ce_tle9104_init(ce_tle9104 *c, const ce_tle9104_cfg *cfg, const ce_tle9104_hw *hw,
                    p_u32 now_us)
{
    int i;

    if (c == 0 || cfg == 0 || hw == 0 || hw->spi == 0 || hw->gpio_out == 0 ||
        hw->gpio_set == 0) {
        return -1;
    }
    if (c->drv != CE_TLE9104_DISABLED) {
        return -1;      /* already added */
    }
    c->cfg = cfg;
    c->hw = hw;
    c->drv = CE_TLE9104_WAIT_INIT;
    c->boot = 1;

    /* disable outputs, reset the chip */
    if (cfg->en_used) {
        hw->gpio_out(hw->ctx, CE_TLE9104_GPIO_EN);
        hw->gpio_set(hw->ctx, CE_TLE9104_GPIO_EN, 0);
    }
    if (cfg->resn_used) {
        hw->gpio_out(hw->ctx, CE_TLE9104_GPIO_RESN);
        hw->gpio_set(hw->ctx, CE_TLE9104_GPIO_RESN, 0);
    }
    /* all outputs off (the inputs are active low); an unused one is skipped.
     * rusEFI TODO: support manipulating output states over SPI when one is not wired */
    for (i = 0; i < CE_TLE9104_OUT_COUNT; i++) {
        if (cfg->direct_used[i]) {
            hw->gpio_out(hw->ctx, CE_TLE9104_GPIO_DIRECT(i));
            hw->gpio_set(hw->ctx, CE_TLE9104_GPIO_DIRECT(i), 1);
        }
    }
    if (cfg->resn_used) {
        /* 1 ms in reset, then 1 ms after release (rusEFI sleeps both) */
        c->t_next = now_us + RESN_STEP_US;
        c->stage = ST_RESN_LOW;
    } else {
        c->stage = ST_START;
    }
    return 0;
}

static void end_prog(ce_tle9104 *c, int err, p_u32 now)
{
    c->running = 0;
    switch (c->prog) {
    case P_BOOT:
        /* DEVIATION: in rusEFI a failed Tle9104::init() (bad ID, parity error) leaves
         * drv_state at TLE9104_WAIT_INIT. On a board with several TLE9104s the shared
         * thread started by a chip that did come up keeps polling the failed one, and once
         * it answers its POR status bit makes chip_init() run and the chip READY. Here a
         * boot failure is final (CE_TLE9104_FAILED, never polled again): this driver is
         * one instance per chip and there is no shared thread to retry it. */
        if (err != 0) {
            c->drv = CE_TLE9104_FAILED;
            c->init_ret = err;
        }
        break;
    case P_DIAG:
        /* the thread calls updateStatus() whatever updateDiagState() returned */
        prog_start(c, P_STATUS);
        op_add(c, K_R, REG_GLOBAL_STATUS, 0, T_STATUS);
        op_add(c, K_STATUS_EVAL, 0, 0, T_NONE);
        break;
    default:
        /* the round is over; a failed chip_init stays flagged need_init for the next */
        c->stage = ST_WAIT;
        c->t_next = now + POLL_INTERVAL_US;
        break;
    }
}

/* run one frame or one piece of logic of the program; returns 0 if it used a frame */
static void prog_op(ce_tle9104 *c, p_u32 now, int *used)
{
    ce_tle9104_op o = c->ops[c->pc];
    p_u16 rx = 0;
    int ret;

    *used = 0;
    switch (o.kind) {
    case K_W:
        *used = 1;
        ret = spi_rw(c, wr_reg(o.addr, o.val), 0);
        if (ret != 0) {
            end_prog(c, ret, now);
            return;
        }
        break;
    case K_R:
        /* read_reg(): the same read twice, the second answer carries the value */
        *used = 1;
        if (c->sub == 0) {
            ret = spi_rw(c, rd_reg(o.addr), 0);
            if (ret != 0) {
                end_prog(c, ret, now);
                return;
            }
            c->sub = 1;
            return;
        }
        ret = spi_rw(c, rd_reg(o.addr), &rx);
        if (ret != 0) {
            end_prog(c, ret, now);
            return;
        }
        c->sub = 0;
        switch (o.tgt) {
        case T_ON12: c->diag_on12 = (p_u8)(rx & 0xffu); break;
        case T_ON34: c->diag_on34 = (p_u8)(rx & 0xffu); break;
        case T_OFF: c->diag_off = (p_u8)(rx & 0xffu); break;
        case T_STATUS: c->status = (p_u8)(rx & 0xffu); break;
        default: c->id = (p_u8)(rx & 0xffu); break;
        }
        break;
    case K_ID_CHECK:
        /* no chip detected if the ID is wrong */
        /* deviation: final, see end_prog(P_BOOT) */
        if (c->id != CHIP_ID) {
            c->running = 0;
            c->drv = CE_TLE9104_FAILED;
            c->init_ret = CE_TLE9104_ERR_NO_CHIP;
            return;
        }
        add_chip_init(c);
        break;
    case K_INIT_OK:
        c->drv = CE_TLE9104_READY;
        c->need_init = 0;
        if (c->prog == P_BOOT) {
            /* set hardware enable; the driver task starts */
            if (c->cfg->en_used) {
                c->hw->gpio_set(c->hw->ctx, CE_TLE9104_GPIO_EN, 1);
            }
            c->init_ret = 0;
            c->stage = ST_WAIT;
            c->t_next = now + POLL_INTERVAL_US;
        }
        break;
    default:    /* K_STATUS_EVAL: updateStatus() after the read */
        /* device was reset since last cleared */
        if ((c->status & 0x01u) != 0) {
            c->por_cnt++;
            c->need_init = 1;
        }
        /* communication watchdog timeout occurred */
        if ((c->status & 0x04u) != 0) {
            c->wdr_cnt++;
            c->need_init = 1;
        }
        if (c->need_init) {
            add_chip_init(c);
        }
        break;
    }
    c->pc++;
}

void ce_tle9104_step(ce_tle9104 *c, p_u32 now_us, int ign_voltage)
{
    int budget;

    if (c->cfg == 0 || (c->drv != CE_TLE9104_READY && c->drv != CE_TLE9104_WAIT_INIT)) {
        return;
    }
    budget = c->cfg->burst != 0 ? (int)c->cfg->burst : 32;
    for (;;) {
        if (c->running) {
            int used;

            if (c->pc >= c->nops) {
                end_prog(c, 0, now_us);
                continue;
            }
            /* a frame needs budget; the logic ops are free */
            if (budget <= 0 && (c->ops[c->pc].kind == K_W || c->ops[c->pc].kind == K_R)) {
                return;
            }
            prog_op(c, now_us, &used);
            budget -= used;
            continue;
        }
        switch (c->stage) {
        case ST_RESN_LOW:
            if (!due(now_us, c->t_next)) {
                return;
            }
            c->hw->gpio_set(c->hw->ctx, CE_TLE9104_GPIO_RESN, 1);
            c->t_next = now_us + RESN_STEP_US;
            c->stage = ST_RESN_HIGH;
            break;
        case ST_RESN_HIGH:
            if (!due(now_us, c->t_next)) {
                return;
            }
            c->stage = ST_START;
            break;
        case ST_START:
            /* read the ID register, then configure */
            prog_start(c, P_BOOT);
            op_add(c, K_R, REG_ICVID, 0, T_ID);
            op_add(c, K_ID_CHECK, 0, 0, T_NONE);
            c->stage = ST_BOOT;
            break;
        case ST_WAIT:
            /* DEVIATIONS from rusEFI's Tle9104::thread: (1) SEMAPHORE_DECL(tle9104_wake, 10)
             * makes its first 10 polls back to back; here every poll waits the 100 ms.
             * (2) rusEFI checks the gatekeeper before the 100 ms wait, this checks it
             * after. (3) rusEFI never sets IgnVoltageGatekeeper.isInitialized, so its
             * "Power loss?" branch is dead; had_voltage/power_loss_cnt make it live (an
             * extra counter, not in rusEFI). */
            if (!due(now_us, c->t_next)) {
                return;
            }
            if (!ign_voltage) {
                /* IgnVoltageGatekeeper: the smart chip needs battery voltage. rusEFI's
                 * thread returns here (a bug, it ends); this one tries again. */
                if (c->had_voltage) {
                    c->power_loss_cnt++;    /* "Power loss? Would have to re-init" */
                    c->had_voltage = 0;
                }
                c->t_next = now_us + NO_VOLTAGE_US;
                return;
            }
            c->had_voltage = 1;
            prog_start(c, P_DIAG);
            add_diag_state(c);
            c->stage = ST_POLL;
            break;
        default:    /* ST_BOOT or ST_POLL with nothing running: finished or failed */
            return;
        }
    }
}

p_u32 ce_tle9104_next_us(const ce_tle9104 *c, p_u32 now_us)
{
    if (c->cfg == 0 || (c->drv != CE_TLE9104_READY && c->drv != CE_TLE9104_WAIT_INIT)) {
        return 0xffffffffu;
    }
    if (c->running || c->stage == ST_START) {
        return 0;
    }
    if (c->stage == ST_WAIT || c->stage == ST_RESN_LOW || c->stage == ST_RESN_HIGH) {
        return due(now_us, c->t_next) ? 0u : c->t_next - now_us;
    }
    return 0xffffffffu;
}

int ce_tle9104_write(ce_tle9104 *c, unsigned int pin, int value)
{
    if (c->cfg == 0 || pin >= CE_TLE9104_OUT_COUNT || !c->cfg->direct_used[pin]) {
        return -1;      /* rusEFI asserts "unused 9104 port" */
    }
    /* inverted since the TLE9104 is active low (low level turns the output on) */
    c->hw->gpio_set(c->hw->ctx, CE_TLE9104_GPIO_DIRECT((int)pin), value == 0);
    return 0;
}

p_u8 ce_tle9104_get_diag(const ce_tle9104 *c, unsigned int pin)
{
    unsigned on_diag;
    unsigned off_diag;
    p_u8 result = 0;

    switch (pin) {
    case 0:
        on_diag = c->diag_on12;
        off_diag = c->diag_off;
        break;
    case 1:
        on_diag = (unsigned)c->diag_on12 >> 3;
        off_diag = (unsigned)c->diag_off >> 2;
        break;
    case 2:
        on_diag = c->diag_on34;
        off_diag = (unsigned)c->diag_off >> 4;
        break;
    case 3:
        on_diag = (unsigned)c->diag_on34 >> 3;
        off_diag = (unsigned)c->diag_off >> 6;
        break;
    default:
        return CE_PIN_UNKNOWN;
    }
    on_diag &= 0x7u;        /* the on diag has 3 bits */
    off_diag &= 0x3u;       /* the off diag has 2 bits */

    /* on-state faults */
    switch (on_diag) {
    case 2:
        result = (p_u8)(result | CE_PIN_SHORT_TO_BAT);
        break;
    case 3:
        /* overtemp and overcurrent (rusEFI falls through to case 4) */
        result = (p_u8)(result | CE_PIN_DRIVER_OVERTEMP | CE_PIN_OVERLOAD);
        break;
    case 4:
        result = (p_u8)(result | CE_PIN_OVERLOAD);
        break;
    case 5:
        result = (p_u8)(result | CE_PIN_DRIVER_OVERTEMP);
        break;
    default:
        break;
    }
    /* off-state faults */
    if (off_diag == 2) {
        result = (p_u8)(result | CE_PIN_OPEN);
    } else if (off_diag == 3) {
        result = (p_u8)(result | CE_PIN_SHORT_TO_GND);
    }
    return result;
}
