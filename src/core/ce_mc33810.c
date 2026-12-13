/* ce_mc33810.c - MC33810 engine control IC driver (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/mc33810.cpp and mc33810.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Deviations from rusEFI:
 *  - the driver thread, its semaphore and the critical sections are gone:
 *    ce_mc33810_step() is the thread body cut into frame-sized steps (see ce_chip.h), a
 *    write wakes the next step through `dirty`; the 2 ms start-up sleep is a time stamp;
 *  - SPI is the platform's xfer/done callbacks; the wait for SCK = low before releasing
 *    CS (spi_unselect) belongs to the platform's `done`;
 *  - the SPKDUR edge handler gets the pin level and a microsecond time stamp from the
 *    platform's interrupt instead of reading the pad and the NT clock;
 *  - nomi/maxi are single precision float (rusEFI compares and subtracts in double; the
 *    values are multiples of 0.25 so the result is the same);
 *  - the "No power?" / COR / unexpected message is kept as last_fail, not printed (the
 *    isIgnVoltage()/seven second throttling is the console's);
 *  - gpio_pin_markUsed (pin ownership), the exti request for SPKDUR and the pin mode
 *    setup are the board's business;
 *  - writePad's `BIT(pin)` was computed before the range check (undefined for pin >= 32);
 *    here the range is checked first. */
#include "ce_mc33810.h"
#include "ce_cfg.h"

#define MC_INVALID     0xf000u
#define SPI_CHECK_ACK  0x0d0au
#define SPI_CHECK_CMD  0x0f00u

#define REG_ALL_STAT       0x0u
#define REG_OUT10_FAULT    0x1u
#define REG_OUT32_FAULT    0x2u
#define REG_GPGD_FAULT     0x3u
#define REG_IGN_FAULT      0x4u
#define REG_REV            0xfu

#define REP_FLAG_RESET     0x8000u
#define REP_FLAG_COR       0x4000u
#define REP_FLAG_SOR       0x2000u
#define REP_FLAG_OV        0x2000u
#define REP_FLAG_LV        0x1000u

#define M_IDLE   0
#define M_INIT_A 1
#define M_INIT_B 2
#define M_INIT_C 3
#define M_UPD    4
#define M_OFF    5

p_u16 ce_mc33810_cmd_read_reg(unsigned reg)
{
    return (p_u16)(0x0a00u | ((reg & 0x0fu) << 4));
}

p_u16 ce_mc33810_cmd_mode_select(unsigned mode)
{
    return (p_u16)(0x1000u | (mode & 0x0fffu));
}

p_u16 ce_mc33810_cmd_driver_en(unsigned en)
{
    return (p_u16)(0x3000u | (en & 0x00ffu));
}

p_u16 ce_mc33810_cmd_spark(unsigned spark)
{
    return (p_u16)(0x4000u | (spark & 0x0fffu));
}

p_u16 ce_mc33810_cmd_dac(unsigned dac)
{
    return (p_u16)(0x6000u | (dac & 0x0fffu));
}

void ce_mc33810_defaults(ce_mc33810_cfg *cfg)
{
    cfg->direct_present = 0;
    cfg->has_en = 0;
    cfg->has_spkdur = 0;
}

int ce_mc33810_max_dwell_ms(int dwell)
{
    switch (dwell) {
    case CE_MC33810_DWELL_16MS: return 16;
    case CE_MC33810_DWELL_2MS:  return 2;
    case CE_MC33810_DWELL_32MS: return 32;
    case CE_MC33810_DWELL_4MS:  return 4;
    case CE_MC33810_DWELL_64MS: return 64;
    case CE_MC33810_DWELL_8MS:  return 8;
    default: break;
    }
    return 0;
}

int ce_mc33810_add(ce_mc33810 *c, const ce_mc33810_cfg *cfg, const ce_cfg *tune)
{
    unsigned i;

    if (c->drv_state != CE_CHIP_DISABLED)
        return -13;
    c->cfg = *cfg;
    c->tune = tune;
    c->o_state = 0;
    c->o_state_cached = 0;
    c->o_direct_mask = cfg->direct_present;
    c->o_gpgd_mask = 0;
    c->need_init = 0;
    c->had_successful_init = 0;
    c->init_err = 0;
    c->last_fail = 0;
    c->all_status_updated = 0;
    c->all_status_value = 0;
    c->out_fault[0] = c->out_fault[1] = 0;
    c->gp_fault = c->ign_fault = 0;
    c->recent_tx = (p_u16)MC_INVALID;
    c->coil_state = CE_MC33810_COIL_IDLE;
    c->active_coil_idx = 0;
    c->spark_fault_mask = 0;
    c->spark_fired_mask = 0;
    c->spark_sync_err = 0;
    for (i = 0; i < CE_MC33810_IGN_OUTPUTS; i++) {
        c->spark_start_us[i] = 0;
        c->spark_duration[i] = 0.0f;
    }
    c->rst_cnt = c->cor_cnt = c->sor_cnt = c->ov_cnt = c->lv_cnt = 0;
    c->init_cnt = c->alive_cnt = c->spi_error_cnt = 0;
    c->stage = M_OFF;
    c->dirty = 0;
    c->next_ms = 0;
    ce_seq_clear(&c->seq);
    c->drv_state = CE_CHIP_WAIT_INIT;
    return 0;
}

int ce_mc33810_start(ce_mc33810 *c, const ce_chip_hw *hw, p_u32 now_ms)
{
    unsigned n;

    /* check for multiple init */
    if (c->drv_state != CE_CHIP_WAIT_INIT)
        return -1;

    /* chip_init_data(): EN high = outputs disabled, direct inputs low */
    if (c->cfg.has_en)
        hw->pin(hw->ctx, CE_CHIP_PIN_EN, 1);
    for (n = 0; n < CE_MC33810_OUTPUTS; n++) {
        if (c->cfg.direct_present & (1u << n))
            hw->pin(hw->ctx, n, 0);
    }

    /* force init from the driver step */
    c->need_init = 1;
    c->drv_state = CE_CHIP_READY;
    c->stage = M_IDLE;
    /* rusEFI's thread first sleeps 2 ms to let BatteryVoltage appear */
    c->next_ms = now_ms + 2u;
    c->dirty = 0;
    return 0;
}

void ce_mc33810_req_init(ce_mc33810 *c)
{
    c->need_init = 1;
}

/* the reply parsing that spi_rw() and spi_rw_array() both do after each frame */
static void parse_reply(ce_mc33810 *c, p_u16 tx, p_u16 rx)
{
    unsigned cmd = ((unsigned)c->recent_tx >> 12) & 0x000fu;

    if (c->recent_tx != MC_INVALID) {
        /* update statistic counters - common flags */
        if (rx & REP_FLAG_RESET)
            c->rst_cnt++;
        if (rx & REP_FLAG_COR)
            c->cor_cnt++;

        if ((cmd >= 0x1u && cmd <= 0xau) || c->recent_tx == ce_mc33810_cmd_read_reg(REG_ALL_STAT)) {
            /* the reply to the previous command is the ALL STATUS RESPONSE */
            c->all_status_value = rx;
            c->all_status_updated = 1;
            if (rx & REP_FLAG_SOR)
                c->sor_cnt++;
            /* NMF ignored */
        } else {
            /* the reply to a READ REGISTER with an address other than REG_ALL_STAT */
            if (rx & REP_FLAG_OV)
                c->ov_cnt++;
            if (rx & REP_FLAG_LV)
                c->lv_cnt++;
        }
    }
    /* remember what was sent to know what to expect on the next reply */
    c->recent_tx = tx;
}

static int poll(ce_mc33810 *c, const ce_chip_hw *hw)
{
    unsigned k;

    if (ce_seq_poll(&c->seq, hw, &k))
        parse_reply(c, c->seq.tx[k], c->seq.rx[k]);
    return ce_seq_done(&c->seq);
}

/* update_output_and_diag(): enable the direct-less outputs, read the four fault
 * registers and the all-status reply; each reply arrives with the next frame */
static void build_update(ce_mc33810 *c)
{
    unsigned out_data;

    /* clear the flag before the state is read: a write from an interrupt in between
     * sets it again and is not lost (deviation: rusEFI signals a semaphore) */
    c->dirty = 0;
    out_data = (unsigned)c->o_state & ~(unsigned)c->o_direct_mask & 0xffu;
    c->out_sent = (p_u8)out_data;
    /* we need to get an updated status */
    c->all_status_updated = 0;
    ce_seq_clear(&c->seq);
    ce_seq_add(&c->seq, ce_mc33810_cmd_driver_en(out_data));
    ce_seq_add(&c->seq, ce_mc33810_cmd_read_reg(REG_OUT10_FAULT));
    ce_seq_add(&c->seq, ce_mc33810_cmd_read_reg(REG_OUT32_FAULT));
    ce_seq_add(&c->seq, ce_mc33810_cmd_read_reg(REG_GPGD_FAULT));
    ce_seq_add(&c->seq, ce_mc33810_cmd_read_reg(REG_IGN_FAULT));
    ce_seq_add(&c->seq, ce_mc33810_cmd_read_reg(REG_ALL_STAT));
}

static void finish_update(ce_mc33810 *c)
{
    /* the content of the requested register is transmitted with the next frame */
    c->out_fault[0] = c->seq.rx[1 + 1];
    c->out_fault[1] = c->seq.rx[2 + 1];
    c->gp_fault = c->seq.rx[3 + 1];
    c->ign_fault = c->seq.rx[4 + 1];
    c->alive_cnt++;
    /* deviation: rusEFI only clears o_state_cached (in add); cefi records the SPI-driven state
     * that went out in the finished cycle (diagnostic only, nothing reads it back) */
    c->o_state_cached = c->out_sent;
    ce_seq_clear(&c->seq);
}

/* chip_init() part 1 (the frames before the checks): the chip answers the SPI check
 * command with the next frame */
static void init_a(ce_mc33810 *c)
{
    /* we do not know what command was sent last (if any) */
    c->init_cnt++;
    c->recent_tx = (p_u16)MC_INVALID;
    ce_seq_clear(&c->seq);
    ce_seq_add(&c->seq, (p_u16)SPI_CHECK_CMD);
    ce_seq_add(&c->seq, ce_mc33810_cmd_read_reg(REG_REV));
}

static void init_fail(ce_mc33810 *c, int err)
{
    c->init_err = err;
    ce_seq_clear(&c->seq);
    /* rusEFI goes on with the output update every cycle and tries to init again */
    build_update(c);
    c->stage = M_UPD;
}

/* chip_init(): the spark / DAC / mode setup, then EN low */
static void init_c(ce_mc33810 *c)
{
    unsigned spark_cmd, nomi_current, maxi_current, dac_cmd, mode_select_cmd;
    const ce_cfg *t = c->tune;
    float nomi = CE_F_mc33810Nomi(t);
    float maxi = (float)t->mc33810Maxi;
    unsigned gpgd = (unsigned)(CE_B(t, mc33810Gpgd0Mode) ? 1u : 0u) | (unsigned)(CE_B(t, mc33810Gpgd1Mode) ? 2u : 0u) |
                    (unsigned)(CE_B(t, mc33810Gpgd2Mode) ? 4u : 0u) | (unsigned)(CE_B(t, mc33810Gpgd3Mode) ? 8u : 0u);

    /* Table 11. Maximum Dwell Timer; bit 8 enables max dwell control; Open Secondary
     * OSFLT = 100 uS (default); End Spark Threshold VPWR + 5.5 V (default) */
    spark_cmd = ((unsigned)t->mc33810maxDwellTimer << 9) | (1u << 8) | (3u << 2) | (1u << 0);

    nomi_current = 0x0au;       /* default = 5.5 A */
    if (nomi >= 3.0f && nomi <= 10.75f)
        nomi_current = (unsigned)((nomi - 3.0f) / 0.25f);
    maxi_current = 0x08u;       /* default = 14.0 A */
    if (maxi >= 6.0f && maxi <= 21.0f)
        maxi_current = (unsigned)(maxi - 6.0f);
    dac_cmd =
        /* Table 12. Nominal Current DAC Select */
        ((nomi_current & 0x1fu) << 0) |
        /* Table 10. Overlapping Dwell Compensation, default 35% */
        (0x4u << 5) |
        /* Table 13. Maximum Current DAC Select */
        ((maxi_current & 0xfu) << 8);

    /* update the local configuration mask */
    c->o_gpgd_mask = (p_u8)((gpgd & 0x0fu) << 4);
    /* TODO in rusEFI: check o_direct_mask against o_gpgd_mask */
    mode_select_cmd =
        /* IGN/GP mode for GPx outputs: [7:4] to [11:8] */
        (((unsigned)c->o_gpgd_mask & 0xf0u) << 4) |
        /* disable/enable retry after recovering from under/overvoltage */
        ((CE_B(t, mc33810DisableRecoveryMode) ? 1u : 0u) << 6);

    ce_seq_clear(&c->seq);
    ce_seq_add(&c->seq, ce_mc33810_cmd_spark(spark_cmd));
    ce_seq_add(&c->seq, ce_mc33810_cmd_dac(dac_cmd));
    ce_seq_add(&c->seq, ce_mc33810_cmd_mode_select(mode_select_cmd));
}

void ce_mc33810_step(ce_mc33810 *c, const ce_chip_hw *hw, p_u32 now_ms)
{
    switch (c->stage) {
    case M_IDLE:
        if (c->dirty || ce_chip_due(now_ms, c->next_ms)) {
            c->next_ms = now_ms + CE_MC33810_POLL_MS;
            if (c->need_init) {
                init_a(c);
                c->stage = M_INIT_A;
            } else {
                build_update(c);
                c->stage = M_UPD;
            }
        }
        break;
    case M_INIT_A:
        if (poll(c, hw)) {
            /* the reply to the check command is in the second reply */
            p_u16 rx = c->seq.rx[1];
            if (rx != SPI_CHECK_ACK) {
                c->spi_error_cnt++;
                if (rx == 0xffffu)
                    c->last_fail = 1;           /* no power? */
                else if (rx & REP_FLAG_COR)
                    c->last_fail = 2;
                else
                    c->last_fail = 3;
                init_fail(c, -2);
                break;
            }
            /* read the status once more: the reply must not be COR */
            ce_seq_clear(&c->seq);
            ce_seq_add(&c->seq, ce_mc33810_cmd_read_reg(REG_ALL_STAT));
            c->stage = M_INIT_B;
        }
        break;
    case M_INIT_B:
        if (poll(c, hw)) {
            if (c->seq.rx[0] & REP_FLAG_COR) {
                c->last_fail = 2;
                init_fail(c, -3);
                break;
            }
            init_c(c);
            c->stage = M_INIT_C;
        }
        break;
    case M_INIT_C:
        if (poll(c, hw)) {
            c->spark_fired_mask = 0x00;
            c->spark_fault_mask = 0x00;
            c->coil_state = CE_MC33810_COIL_IDLE;
            /* EN low = outputs enabled */
            if (c->cfg.has_en)
                hw->pin(hw->ctx, CE_CHIP_PIN_EN, 0);
            c->had_successful_init = 1;
            c->last_fail = 0;
            c->init_err = 0;
            c->need_init = 0;
            c->drv_state = CE_CHIP_READY;
            /* the same cycle goes on with the output update */
            build_update(c);
            c->stage = M_UPD;
        }
        break;
    case M_UPD:
        if (poll(c, hw)) {
            finish_update(c);
            c->stage = M_IDLE;
        }
        break;
    default:
        break;
    }
}

/* ign_event(): called right before an ignition input (GIN0..3) changes its state */
static void ign_event(ce_mc33810 *c, unsigned pin, int value)
{
    unsigned pin_mask = 1u << pin;
    unsigned new_o_state = c->o_state;

    /* SPKDUR not routed to the MCU */
    if (!c->cfg.has_spkdur)
        return;

    if (value)
        new_o_state |= pin_mask;
    else
        new_o_state &= ~pin_mask;

    /* nothing is going to change */
    if (c->o_state == new_o_state)
        return;

    if (value) {
        /* coil charge starting: nothing to do, we can still wait for the SPKDUR
         * event of another coil */
    } else {
        unsigned idx = pin - CE_MC33810_INJ_OUTPUTS;
        /* coil firing: if there was no event for the coil fired before ... */
        if (c->coil_state != CE_MC33810_COIL_IDLE) {
            /* ... mark that coil as failed */
            c->spark_fault_mask = (p_u8)(c->spark_fault_mask | (1u << (CE_MC33810_INJ_OUTPUTS + c->active_coil_idx)));
            c->spark_duration[c->active_coil_idx] = 0.0f;
        }
        c->active_coil_idx = (p_u8)idx;
        c->coil_state = CE_MC33810_COIL_WAIT_SPARK_START;
        c->spark_fired_mask = (p_u8)(c->spark_fired_mask | pin_mask);
    }
}

int ce_mc33810_write(ce_mc33810 *c, const ce_chip_hw *hw, unsigned pin, int value)
{
    unsigned pin_mask;

    if (pin >= CE_MC33810_OUTPUTS)
        return -12;
    pin_mask = 1u << pin;

    /* as rusEFI, the ignition bookkeeping and the state update are one critical section (the lock must
     * also mask the SPKDUR interrupt when the chip has one) */
    CE_CHIP_LOCK(hw, 1);
    if (pin_mask & 0xf0u)
        ign_event(c, pin, value);
    if (value)
        c->o_state = (p_u8)(c->o_state | pin_mask);
    else
        c->o_state = (p_u8)(c->o_state & ~pin_mask);
    CE_CHIP_LOCK(hw, 0);

    /* direct driven? (TODO in rusEFI: ensure that the output driver is enabled) */
    if (c->o_direct_mask & pin_mask)
        hw->pin(hw->ctx, pin, value ? 1 : 0);
    else
        c->dirty = 1;
    return 0;
}

void ce_mc33810_on_spkdur(ce_mc33810 *c, p_u32 now_us, int level)
{
    if (c->coil_state == CE_MC33810_COIL_IDLE) {
        /* ignore spurious events */
        return;
    }

    /* the signal is active low */
    if (!level && c->coil_state == CE_MC33810_COIL_WAIT_SPARK_START) {
        /* expected falling edge */
        c->spark_start_us[c->active_coil_idx] = now_us;
        c->coil_state = CE_MC33810_COIL_WAIT_SPARK_END;
    } else if (level && c->coil_state == CE_MC33810_COIL_WAIT_SPARK_END) {
        /* expected rising edge */
        p_u32 delta = (p_u32)(now_us - c->spark_start_us[c->active_coil_idx]);

        if (delta > 1000000u) {
            /* deviation: more than 1 s cannot be a spark (the engine stopped mid-spark);
             * treated as a fault, which also keeps the float conversion exact (a p_u32 above
             * 2^24 would round in an implementation-defined direction) */
            c->spark_sync_err++;
            c->spark_duration[c->active_coil_idx] = 0.0f;
            c->spark_fault_mask = (p_u8)(c->spark_fault_mask | (1u << (CE_MC33810_INJ_OUTPUTS + c->active_coil_idx)));
        } else {
            c->spark_duration[c->active_coil_idx] = (float)delta / 1000.0f;
            /* clear the fault flag */
            c->spark_fault_mask = (p_u8)(c->spark_fault_mask & ~(1u << (CE_MC33810_INJ_OUTPUTS + c->active_coil_idx)));
        }
        c->coil_state = CE_MC33810_COIL_IDLE;
    } else {
        /* unexpected event */
        c->spark_sync_err++;
        c->spark_duration[c->active_coil_idx] = 0.0f;
        c->spark_fault_mask = (p_u8)(c->spark_fault_mask | (1u << (CE_MC33810_INJ_OUTPUTS + c->active_coil_idx)));
        c->coil_state = CE_MC33810_COIL_IDLE;
    }
}

int ce_mc33810_diag(const ce_mc33810 *c, unsigned pin)
{
    unsigned val;
    int diag = CE_PIN_OK;

    if (pin >= CE_MC33810_OUTPUTS)
        return CE_PIN_UNKNOWN;

    if (pin < CE_MC33810_INJ_OUTPUTS) {
        /* OUT drivers */
        val = (unsigned)c->out_fault[(pin < 2u) ? 0 : 1] >> (4u * (pin & 0x01u));

        /* ON open fault */
        if (val & 0x01u)
            diag |= CE_PIN_OPEN;
        /* OFF open fault */
        if (val & 0x02u)
            diag |= CE_PIN_OPEN;
        if (val & 0x04u)
            diag |= CE_PIN_SHORT_TO_BAT;
        if (val & 0x08u)
            diag |= CE_PIN_DRIVER_OVERTEMP;
    } else {
        /* common GP faults */
        val = (unsigned)c->gp_fault >> (2u * (pin - 4u));

        if (val & 0x01u)
            diag |= CE_PIN_OPEN;
        if (val & 0x02u)
            diag |= CE_PIN_SHORT_TO_GND;

        /* IGN mode faults, only if not in GPGD mode */
        if ((c->o_gpgd_mask & (1u << pin)) == 0) {
            val = (unsigned)c->ign_fault >> (3u * (pin - 4u));

            /* open load */
            if (val & 0x01u)
                diag |= CE_PIN_OPEN;
            /* max dwell fault: too long coil charge time */
            if (val & 0x02u)
                diag |= CE_PIN_OVERLOAD;
            /* MAXI fault: too high coil current */
            if (val & 0x04u)
                diag |= CE_PIN_OVERLOAD;

            /* SPKDUR based checks make sense only once the coil has fired: before the
             * first spark the spark duration is still zero (rusEFI mc33810.cpp) */
            if (c->spark_fired_mask & (1u << pin)) {
                /* no SPKDUR detected */
                if (c->spark_fault_mask & (1u << pin))
                    diag |= CE_PIN_OPEN;

                /* a too short spark means oscillation on the coil, usually an open
                 * secondary (disconnected spark plug) */
                if (c->spark_duration[pin - CE_MC33810_IGN_OUTPUTS] < 0.150f)
                    diag |= CE_PIN_OPEN;
            }
        }
    }
    return diag;
}
