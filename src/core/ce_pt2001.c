/* ce_pt2001.c - driver for the NXP MC33816 / PT2001 gate driver (universal C).
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   firmware/libfirmware/pt2001/src/pt2001.cpp       Pt2001Base (Andrey Belomutskiy,
 *                                                    Matthew Kennedy)
 *   firmware/libfirmware/pt2001/include/rusefi/pt2001.h, pt2001_memory_map.h
 *   firmware/hw_layer/mc33816.cpp                    Pt2001 (the platform glue, the
 *                                                    100 ms thread, initIfNeeded)
 *   firmware/hw_layer/ign_voltage_gatekeeper.h       IgnVoltageGatekeeper
 *   firmware/config/engines/custom_engine.cpp        setBoschHDEV_5_injectors (defaults)
 *
 * The SPI word sequences are rusEFI's, word for word (tests/test_pt2001.c replays them
 * against rusEFI's own pt2001.cpp). Deviations from rusEFI are marked "cefi:":
 *   - restart() blocks in sleepMs(); here its five sleeps are wait states of a state
 *     machine stepped from ce_pt2001_poll (no RTOS, docs/PORTING.md);
 *   - the virtual methods are the function pointers of ce_pt2001_bus;
 *   - float to integer conversions clamp (an out-of-range conversion is undefined
 *     behaviour in C; on the Cortex-M4 rusEFI's wrap modulo 2^16 instead);
 *   - the currents are in amps. rusEFI's mc33816.cpp hands the tune's mc33_i_boost /
 *     i_peak / i_hold (milliamps, 13000 for a Bosch HDEV 5) to dacEquation, which is
 *     documented and written for amps; the result wraps in the 16-bit word and is not
 *     what the chip should get. The caller of this driver converts the tune's mA to A. */
#include "ce_pt2001.h"
#include "ce_fmath.h"

/* PLL x24 / CLK_DIV 4 = 6 MHz */
#define MC_CK 6U
/* max size for a register config transfer */
#define MAX_SPI_MODE_A_TRANSFER_SIZE 31U

#define CODE_RAM1 0
#define CODE_RAM2 1
#define DATA_RAM  2
#define REG_MAIN  0
#define REG_CH1   1
#define REG_CH2   2
#define REG_IO    3
#define REG_DIAG  4

#define BUS_MS_RETRY 100U      /* the rusEFI thread's period */

static void send(ce_pt2001 *p, p_u16 tx)
{
    (void)p->bus.xfer(p->bus.ctx, tx);
}

static p_u16 recv(ce_pt2001 *p)
{
    return p->bus.xfer(p->bus.ctx, 0xFFFFu);
}

static void select_chip(ce_pt2001 *p)
{
    p->bus.select(p->bus.ctx);
}

static void deselect_chip(ce_pt2001 *p)
{
    p->bus.deselect(p->bus.ctx);
}

static void acquire_bus(ce_pt2001 *p)
{
    if (p->bus.acquire)
        p->bus.acquire(p->bus.ctx);
}

static void release_bus(ce_pt2001 *p)
{
    if (p->bus.release)
        p->bus.release(p->bus.ctx);
}

static void logmsg(ce_pt2001 *p, const char *why)
{
    if (p->bus.log)
        p->bus.log(p->bus.ctx, why);
}

static p_u16 lo16(p_u32 v)
{
    return (p_u16)(v & 0xFFFFu);
}

static int validate_chip_id(p_u16 id)
{
    return (id >> 8) == 0x9Du;
}

static void setup_spi(ce_pt2001 *p)
{
    select_chip(p);
    send(p, 0x7FE1u);       /* Select Channel command */
    send(p, 0x0004u);       /* Common Page */
    send(p, 0x3901u);       /* Configure SPI command */
    send(p, 0x009Fu);       /* Mode A + Watchdog timer full, + fast slew rate on miso */
    deselect_chip(p);
}

static p_u16 read_id(ce_pt2001 *p)
{
    p_u16 id;

    select_chip(p);
    send(p, 0xBAA1u);
    id = recv(p);
    deselect_chip(p);
    return id;
}

/* writeDram: a single word in data RAM */
static void write_dram(ce_pt2001 *p, p_u32 addr, p_u16 data)
{
    select_chip(p);
    send(p, 0x7FE1u);
    send(p, 0x0004u);
    send(p, lo16((addr << 5) + 1u));                  /* write (MSB=0), 1 word */
    send(p, data);
    deselect_chip(p);
}

/* dacEquation: I = (DAC_VALUE * V_DAC_LSB - V_DA_BIAS) / (G_DA_DIFF * R_SENSEx), so
   DAC_VALUE = ((I * G_DA_DIFF * R_SENSEx) + V_DA_BIAS) / V_DAC_LSB, V_DAC_LSB = 9.77 mV,
   V_DA_BIAS = 250 mV, G_DA_DIFF one of 5.79, 8.68, [12.53], 19.25, R_SENSE = 10 mOhm */
p_u16 ce_pt2001_dac(float amps)
{
    p_u32 v = ce_f2u(((amps * 12.53f * 10.0f) + 250.0f) / 9.77f);

    return v > 0xFFFFu ? (p_u16)0xFFFFu : (p_u16)v;       /* cefi: clamped, not wrapped */
}

/* setBoostVoltage's word: a 1/32 divider on the input, the DAC at 9.77 mV per LSB */
p_u16 ce_pt2001_boost_word(float volts)
{
    p_u32 v = ce_f2u((volts * 3.25f) + 1.584f);

    return v > 0xFFFFu ? (p_u16)0xFFFFu : (p_u16)v;
}

static void set_boost_voltage(ce_pt2001 *p, float volts)
{
    p_u16 data;

    /* sanity checks: the datasheet says not too high, nor too low */
    if (volts > 72.0f) {
        logmsg(p, "DI Boost voltage setpoint too high");
        return;
    }
    if (volts < 10.0f) {
        logmsg(p, "DI Boost voltage setpoint too low");
        return;
    }
    data = ce_pt2001_boost_word(volts);
    write_dram(p, CE_MC_MEM_VBOOST_HIGH, lo16((p_u32)data + 1u));
    write_dram(p, CE_MC_MEM_VBOOST_LOW, lo16((p_u32)data - 1u));
    /* Remember to strobe driven (rusEFI) */
}

static void set_timings_locked(ce_pt2001 *p)
{
    const ce_pt2001_cfg *c = &p->cfg;

    set_boost_voltage(p, c->boost_voltage);

    /* A to DAC values */
    write_dram(p, CE_MC_MEM_IBOOST, ce_pt2001_dac(c->boost_current));
    write_dram(p, CE_MC_MEM_IPEAK, ce_pt2001_dac(c->peak_current));
    write_dram(p, CE_MC_MEM_IHOLD, ce_pt2001_dac(c->hold_current));

    /* microseconds to clock cycles */
    write_dram(p, CE_MC_MEM_TPEAK_OFF, lo16(MC_CK * c->t_peak_off));
    write_dram(p, CE_MC_MEM_TPEAK_TOT, lo16(MC_CK * c->t_peak_tot));
    write_dram(p, CE_MC_MEM_TBYPASS, lo16(MC_CK * c->t_bypass));
    write_dram(p, CE_MC_MEM_THOLD_OFF, lo16(MC_CK * c->t_hold_off));
    write_dram(p, CE_MC_MEM_THOLD_TOT, lo16(MC_CK * c->t_hold_tot));
    write_dram(p, CE_MC_MEM_TBOOST_MIN, lo16(MC_CK * c->t_boost_min));
    write_dram(p, CE_MC_MEM_TBOOST_MAX, lo16(MC_CK * c->t_boost_max));

    /* HPFP solenoid settings */
    write_dram(p, CE_MC_MEM_HPFP_IPEAK, ce_pt2001_dac(c->pump_peak_current));
    write_dram(p, CE_MC_MEM_HPFP_IHOLD, ce_pt2001_dac(c->pump_hold_current));
    write_dram(p, CE_MC_MEM_HPFP_THOLD_OFF, lo16(MC_CK * c->pump_t_hold_off));
    write_dram(p, CE_MC_MEM_HPFP_THOLD_TOT, lo16(MC_CK * c->pump_t_hold_tot));
}

void ce_pt2001_set_timings(ce_pt2001 *p)
{
    /* cefi: while the restart sequence holds the bus (BUSY) it writes the timings itself */
    if (p->state != CE_PT2001_READY)
        return;
    acquire_bus(p);
    set_timings_locked(p);
    release_bus(p);
}

static int check_flash(ce_pt2001 *p)
{
    select_chip(p);
    /* ch1: read (MSB=1) at location 0x100, 1 word */
    send(p, lo16((0x8000u | (0x100u << 5)) + 1u));
    if (!(recv(p) & (1u << 5))) {
        deselect_chip(p);
        return 0;
    }
    /* ch2: 0x120 */
    send(p, lo16((0x8000u | (0x120u << 5)) + 1u));
    if (!(recv(p) & (1u << 5))) {
        deselect_chip(p);
        return 0;
    }
    deselect_chip(p);
    return 1;
}

static void clear_driver_status(ce_pt2001 *p)
{
    /* There is a config at 0x1CE & 1 that can reset this status register on read;
       otherwise the reload/recheck occurs with this write. Resetting it is necessary
       to clear the default reset behaviour, and after an issue has been resolved. */
    setup_spi(p);                   /* ensure on common page */
    select_chip(p);
    send(p, lo16((0x0000u | (0x1D2u << 5)) + 1u));    /* write, location, one word */
    send(p, 0x0000u);               /* anything to clear */
    deselect_chip(p);
}

p_u16 ce_pt2001_read_status(ce_pt2001 *p, int reg)
{
    p_u16 st;

    setup_spi(p);                   /* ensure on common page */
    select_chip(p);
    send(p, lo16((0x8000u | ((p_u32)reg << 5)) + 1u));
    st = recv(p);
    deselect_chip(p);
    return st;
}

static p_u16 read_driver_status(ce_pt2001 *p)
{
    return ce_pt2001_read_status(p, 0x1D2);
}

static int check_undervolt_vccp(p_u16 st)
{
    return (st & (1u << 0)) != 0;
}

static int check_undervolt_v5(p_u16 st)
{
    return (st & (1u << 1)) != 0;
}

static int check_driven_enabled(p_u16 st)
{
    return (st & (1u << 4)) != 0;
}

static void enable_flash(ce_pt2001 *p)
{
    select_chip(p);
    send(p, 0x2001u);               /* ch1 */
    send(p, 0x0018u);               /* enable flash */
    send(p, 0x2401u);               /* ch2 */
    send(p, 0x0018u);               /* enable flash */
    deselect_chip(p);
}

static void download_ram(ce_pt2001 *p, int target)
{
    p_u16 memory_area = 0;
    p_u16 start_address = 0;
    p_u16 code_width_reg = 0;
    p_u16 size = 0;
    p_u16 command;
    const p_u16 *ptr = 0;

    setup_spi(p);                   /* rusEFI: "Why again? For every time, just in case?" */

    switch (target) {
    case CODE_RAM1:
        memory_area = 0x1;
        code_width_reg = 0x107;
        ptr = ce_pt2001_code_ram1;
        size = (p_u16)(sizeof ce_pt2001_code_ram1 / sizeof ce_pt2001_code_ram1[0]);
        break;
    case CODE_RAM2:
        memory_area = 0x2;
        code_width_reg = 0x127;
        ptr = ce_pt2001_code_ram2;
        size = (p_u16)(sizeof ce_pt2001_code_ram2 / sizeof ce_pt2001_code_ram2[0]);
        break;
    case DATA_RAM:                  /* ch1 only? (0x3 would write both) */
        memory_area = 0x4;
        ptr = ce_pt2001_data_ram;
        size = (p_u16)(sizeof ce_pt2001_data_ram / sizeof ce_pt2001_data_ram[0]);
        break;
    default:
        return;                     /* cefi: rusEFI would send from a null pointer */
    }

    select_chip(p);
    if (target != DATA_RAM) {
        command = lo16((p_u32)code_width_reg << 5);   /* the control width register */
        command = lo16((p_u32)command | 1u);          /* one word follows */
        send(p, command);
        send(p, size);                                /* code width */
    }
    send(p, 0x7FE1u);               /* Select Channel command */
    send(p, memory_area);           /* RAM1, RAM2, or Common Page (data RAM) */
    /* "Command" of the starting address: up to 0x03FE of code RAM, 0x0080 of data RAM */
    command = lo16((p_u32)start_address << 5);
    send(p, command);
    p->bus.send_block(p->bus.ctx, ptr, size);
    deselect_chip(p);
}

static void download_register(ce_pt2001 *p, int target)
{
    p_u32 start = 0;
    p_u32 size = 0;
    p_u32 remainder = 0;
    const p_u16 *ptr = 0;

    switch (target) {
    case REG_CH1:
        start = 0x100;
        ptr = ce_pt2001_ch1_config;
        size = (p_u32)P_ARRAY_LEN(ce_pt2001_ch1_config);
        break;
    case REG_CH2:
        start = 0x120;
        ptr = ce_pt2001_ch2_config;
        size = (p_u32)P_ARRAY_LEN(ce_pt2001_ch2_config);
        break;
    case REG_DIAG:
        start = 0x140;
        ptr = ce_pt2001_diag_config;
        size = (p_u32)P_ARRAY_LEN(ce_pt2001_diag_config);
        break;
    case REG_IO:
        start = 0x180;
        ptr = ce_pt2001_io_config;
        size = (p_u32)P_ARRAY_LEN(ce_pt2001_io_config);
        break;
    case REG_MAIN:
        start = 0x1C0;
        ptr = ce_pt2001_main_config;
        size = (p_u32)P_ARRAY_LEN(ce_pt2001_main_config);
        break;
    default:
        return;                     /* cefi: rusEFI would send from a null pointer */
    }

    /* too large for one transfer: split in two (rusEFI's limit; the largest, 53, needs two) */
    if (size > MAX_SPI_MODE_A_TRANSFER_SIZE) {
        remainder = size - MAX_SPI_MODE_A_TRANSFER_SIZE;
        size = MAX_SPI_MODE_A_TRANSFER_SIZE;
    }

    select_chip(p);
    send(p, lo16((start << 5) + size));           /* address and number of words to follow */
    p->bus.send_block(p->bus.ctx, ptr, size);
    if (remainder > 0) {
        start += size;
        send(p, lo16((start << 5) + remainder));
        p->bus.send_block(p->bus.ctx, ptr + size, remainder);
    }
    deselect_chip(p);
}

/* ---- the supervisor and the restart state machine */

const char *ce_pt2001_fault_name(int fault)
{
    switch (fault) {
    case CE_MC_NOCOMM:
        return "NoComm";
    case CE_MC_NOFLASH:
        return "NoFlash";
    case CE_MC_UNDERVOLTAGE_AFTER:
        return "UnderVoltageAfter";
    case CE_MC_FLAG0:
        return "flag0";
    case CE_MC_UNDERVOLTAGE5:
        return "UnderVoltage5";
    case CE_MC_DRIVEN:
        return "Driven";
    case CE_MC_UNDERVOLTAGE7:
        return "UnderVoltage7";
    default:
        return "TODO";              /* rusEFI: None gets "TODO" too */
    }
}

void ce_pt2001_shutdown(ce_pt2001 *p)
{
    p->bus.set_driven(p->bus.ctx, 0);       /* ensure HV is off */
    p->bus.set_resetb(p->bus.ctx, 0);       /* turn off the chip */
}

void ce_pt2001_cfg_defaults(ce_pt2001_cfg *c)
{
    /* Bosch HDEV 5 injectors: all times in microseconds */
    c->boost_voltage = 65.0f;
    c->boost_current = 13.0f;       /* 13000 mA in rusEFI */
    c->peak_current = 9.4f;
    c->hold_current = 3.7f;
    c->t_boost_min = 100;
    c->t_boost_max = 400;
    c->t_peak_off = 10;
    c->t_peak_tot = 700;
    c->t_bypass = 10;
    c->t_hold_off = 60;
    c->t_hold_tot = 10000;
    c->pump_peak_current = 5.0f;    /* A not mA like above */
    c->pump_hold_current = 3.0f;
    c->pump_t_hold_off = 10;        /* us */
    c->pump_t_hold_tot = 10;        /* this value in ms not us */
    c->error_on_unexpected_flag = 0;
}

void ce_pt2001_init(ce_pt2001 *p, const ce_pt2001_bus *bus, const ce_pt2001_cfg *cfg)
{
    p->bus = *bus;
    p->cfg = *cfg;
    p->vbatt = 0.0f;
    p->fault = CE_MC_NONE;
    p->status = 0;
    p->state = CE_PT2001_IDLE;
    p->step = 0;
    p->flag0_before = 0;
    p->wait_start = 0;
    p->wait_ms = 0;
    p->retry_at = 0;
    p->retry_set = 0;
    p->fails = 0;
}

static void wait_ms(ce_pt2001 *p, p_u32 now, p_u32 ms, int next)
{
    p->wait_start = now;
    p->wait_ms = ms;
    p->step = next;
}

/* a failed start: onError(fault); shutdown(); releaseBus() */
static int fail(ce_pt2001 *p, int fault, int release)
{
    p->fault = fault;
    if (p->fails < 6)
        p->fails++;                         /* cefi: retry back-off, see ce_pt2001_poll */
    ce_pt2001_shutdown(p);
    if (release)
        release_bus(p);
    p->state = CE_PT2001_IDLE;
    return CE_PT2001_IDLE;
}

void ce_pt2001_begin(ce_pt2001 *p, p_u32 now_ms)
{
    /* cefi: a sequence already running holds the bus; do not abandon it */
    if (p->state == CE_PT2001_BUSY)
        return;
    /* start with everything off */
    ce_pt2001_shutdown(p);
    deselect_chip(p);

    if (p->vbatt < 8.0f) {
        logmsg(p, "GDI not Restarting until we see VBatt");
        p->state = CE_PT2001_IDLE;          /* rusEFI returns false without a fault */
        return;
    }
    p->state = CE_PT2001_BUSY;
    /* wait for the chip to reset, then release reset and wait again */
    wait_ms(p, now_ms, 1, 1);
}

int ce_pt2001_step(ce_pt2001 *p, p_u32 now_ms)
{
    if (p->state != CE_PT2001_BUSY)
        return p->state;
    if ((p_u32)(now_ms - p->wait_start) < p->wait_ms)
        return CE_PT2001_BUSY;

    switch (p->step) {
    case 1: {
        p->bus.set_resetb(p->bus.ctx, 1);
        wait_ms(p, now_ms, 1, 2);
        return CE_PT2001_BUSY;
    }
    case 2: {
        p_u16 chip_id;

        /* FLAG0 should be floating: a pulldown means it reads low */
        p->flag0_before = p->bus.read_flag0 ? p->bus.read_flag0(p->bus.ctx) != 0 : 0;

        acquire_bus(p);
        setup_spi(p);

        clear_driver_status(p);     /* an initial clear is necessary */
        p->status = read_driver_status(p);
        if (check_undervolt_v5(p->status))
            return fail(p, CE_MC_UNDERVOLTAGE5, 1);

        chip_id = read_id(p);
        if (!validate_chip_id(chip_id))
            return fail(p, CE_MC_NOCOMM, 1);

        /* cefi: the download is split into one chunk per call (steps 20..29, no wait
           between them) so a call is a few hundred SPI words at most; the words on the
           wire are in rusEFI's order */
        p->step = 20;
        return CE_PT2001_BUSY;
    }
    case 20:
        download_ram(p, CODE_RAM1);         /* code RAM 1 */
        p->step = 21;
        return CE_PT2001_BUSY;
    case 21:
        download_ram(p, CODE_RAM2);         /* code RAM 2 */
        p->step = 22;
        return CE_PT2001_BUSY;
    case 22:
        download_ram(p, DATA_RAM);          /* data RAM */
        p->step = 23;
        return CE_PT2001_BUSY;
    case 23: {
        int flag0_after;

        download_register(p, REG_MAIN);     /* the main register configuration */

        /* the REG_MAIN configuration toggles FLAG0 from LOW to HIGH */
        flag0_after = p->bus.read_flag0 ? p->bus.read_flag0(p->bus.ctx) != 0 : 0;
        if (p->flag0_before || !flag0_after) {
            if (p->cfg.error_on_unexpected_flag)
                return fail(p, CE_MC_FLAG0, 1);
            logmsg(p, "****** unexpected mc33 flag state ******");
        }
        p->step = 24;
        return CE_PT2001_BUSY;
    }
    case 24:
        download_register(p, REG_CH1);
        p->step = 25;
        return CE_PT2001_BUSY;
    case 25:
        download_register(p, REG_CH2);
        p->step = 26;
        return CE_PT2001_BUSY;
    case 26:
        download_register(p, REG_IO);
        p->step = 27;
        return CE_PT2001_BUSY;
    case 27:
        download_register(p, REG_DIAG);
        p->step = 28;
        return CE_PT2001_BUSY;
    case 28:
        set_timings_locked(p);
        p->step = 29;
        return CE_PT2001_BUSY;
    case 29:
        /* finished downloading, let's run the code */
        enable_flash(p);

        /* give it a moment to take effect */
        wait_ms(p, now_ms, 10, 3);
        return CE_PT2001_BUSY;
    case 3:
        if (!check_flash(p))
            return fail(p, CE_MC_NOFLASH, 1);
        clear_driver_status(p);
        wait_ms(p, now_ms, 5, 4);
        return CE_PT2001_BUSY;
    case 4:
        p->status = read_driver_status(p);
        if (check_undervolt_vccp(p->status))
            return fail(p, CE_MC_UNDERVOLTAGE7, 1);
        /* drive high voltage */
        p->bus.set_driven(p->bus.ctx, 1);
        wait_ms(p, now_ms, 10, 5);         /* give it a moment */
        return CE_PT2001_BUSY;
    case 5:
    default:
        p->status = read_driver_status(p);
        if (!check_driven_enabled(p->status))
            return fail(p, CE_MC_DRIVEN, 1);
        p->status = read_driver_status(p);
        if (check_undervolt_vccp(p->status))
            return fail(p, CE_MC_UNDERVOLTAGE_AFTER, 1);   /* likely DC-DC LS7 is dead */
        p->fault = CE_MC_NONE;
        p->fails = 0;
        release_bus(p);
        p->state = CE_PT2001_READY;
        return CE_PT2001_READY;
    }
}

int ce_pt2001_poll(ce_pt2001 *p, p_u32 now_ms, int ign_voltage)
{
    if (p->state == CE_PT2001_BUSY)
        return ce_pt2001_step(p, now_ms);

    if (!ign_voltage) {
        /* IgnVoltageGatekeeper: a loss of power means the chip must be re-initialised */
        if (p->state == CE_PT2001_READY) {
            logmsg(p, "Power loss? Would have to re-init smart chip.");
            /* cefi: rusEFI only clears isInitialized here; the chip is also shut down (HV
               off, in reset) so it does not stay half-driven with the supply gone. */
            ce_pt2001_shutdown(p);
            p->state = CE_PT2001_IDLE;
        }
        return p->state;
    }
    if (p->state == CE_PT2001_READY)
        return CE_PT2001_READY;

    /* IDLE with voltage: try, then again every 100 ms (the rusEFI thread's period).
       cefi: after failed starts the interval doubles per failure (200 ms after the first .. 6.4 s), so a
       chip that keeps faulting late does not get the whole download over and over; rusEFI
       retries every 100 ms in its own thread. */
    if (p->retry_set && (p_u32)(now_ms - p->retry_at) < (BUS_MS_RETRY << p->fails))
        return CE_PT2001_IDLE;
    p->retry_at = now_ms;
    p->retry_set = 1;
    ce_pt2001_begin(p, now_ms);
    return p->state;
}
