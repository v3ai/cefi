/* ce_tle9104.h - Infineon TLE9104 4 channel gate driver (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/tle9104.cpp and tle9104.h and
 * firmware/hw_layer/ign_voltage_gatekeeper.h at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * The four outputs are driven directly by MCU pins (active low: the chip turns an output
 * on when its IN pin is low); SPI is used for configuration, diagnostics and the status
 * register. Like rusEFI's driver (whose TODO list says "support driving outputs over SPI")
 * this one does not switch outputs over SPI.
 *
 * rusEFI's thread (blocking SPI, chThdSleep, semaphore) is a non-blocking state machine
 * here: call ce_tle9104_step() from the loop; each call sends at most `burst` frames.
 * One chip per struct; rusEFI's shared thread polls all chips every 100 ms, here every
 * chip keeps its own 100 ms timer. Deviation: a boot failure (bad ID, parity error) is final
 * (CE_TLE9104_FAILED, never polled again); in rusEFI the chip stays WAIT_INIT and the shared
 * thread keeps polling it, so on a multi chip board it can still come up later.
 *
 * SPI: 16 bit frames, MSB first, mode 1 (CPHA=1), chip select around each frame (rusEFI:
 * SPI_CR1_CPHA, div 16). Frame: bit 15 write, bit 14 parity (odd over the frame), bit 13
 * fault communication, bit 12 fault global, bits 11:8 address, bits 7:0 data. A read
 * answers the address given in the previous frame, so a register is read with two frames.
 * Time is p_u32 microseconds, wrapping. */
#ifndef CE_TLE9104_H
#define CE_TLE9104_H

#include "port.h"

#define CE_TLE9104_OUT_COUNT        4       /* TLE9204_OUT_COUNT */

/* gpio ids for ce_tle9104_hw.gpio_out / gpio_set */
#define CE_TLE9104_GPIO_RESN        0
#define CE_TLE9104_GPIO_EN          1
#define CE_TLE9104_GPIO_DIRECT(i)   (2 + (i))

/* driver state (rusEFI tle9104_drv_state) */
#define CE_TLE9104_DISABLED         0
#define CE_TLE9104_WAIT_INIT        1
#define CE_TLE9104_READY            2
#define CE_TLE9104_FAILED           3

/* error codes of rusEFI */
#define CE_TLE9104_ERR_PARITY       (-53)
#define CE_TLE9104_ERR_NO_CHIP      (-54)

/* Settings: all from the board file's tle9104_config in rusEFI, none from the tune. */
typedef struct {
    p_u8 direct_used[CE_TLE9104_OUT_COUNT];   /* direct_io[i].port != NULL */
    p_u8 resn_used;                           /* resn pin is valid */
    p_u8 en_used;                             /* en pin is valid */
    p_u8 burst;                               /* platform constant (not tune data): frames per step, 0 = 32 */
} ce_tle9104_cfg;

typedef struct {
    void *ctx;
    /* exchange one 16 bit frame, chip select asserted around it */
    p_u16 (*spi)(void *ctx, p_u16 tx);
    void (*gpio_out)(void *ctx, int id);          /* push-pull output */
    void (*gpio_set)(void *ctx, int id, int level);
} ce_tle9104_hw;

typedef struct {
    p_u8 kind, addr, val, tgt;
} ce_tle9104_op;

typedef struct {
    const ce_tle9104_cfg *cfg;
    const ce_tle9104_hw *hw;
    p_u8 drv, stage, prog, running, boot, need_init, had_voltage;
    int init_ret;
    /* the program in progress: register reads and writes */
    ce_tle9104_op ops[24];
    p_u8 nops, pc, sub;
    /* diagnostic registers */
    p_u8 diag_off, diag_on12, diag_on34, status, id;
    p_u32 t_next;
    /* statistics */
    int por_cnt, wdr_cnt, init_req_cnt, fault_cnt, fault_comm_cnt;
    int spi_address_err_cnt, spi_cnt, spi_parity_err_cnt;
    int power_loss_cnt;
} ce_tle9104;

/* all four outputs wired, no RESN/EN pins (the alphax boards) */
void ce_tle9104_defaults(ce_tle9104_cfg *cfg);

/* tle9104_add() + Tle9104::init(). Outputs are off and EN low at once; RESN toggles over
 * 2 ms when used; then the ID register is read (must be 0xB1) and the chip configured;
 * EN goes high when that worked. Returns 0, or -1 for a null argument or a second init;
 * the outcome of the sequence is c->drv (CE_TLE9104_READY or _FAILED) and c->init_ret
 * (0, -53 parity, -54 no chip). The struct must be zeroed before the first call. */
int ce_tle9104_init(ce_tle9104 *c, const ce_tle9104_cfg *cfg, const ce_tle9104_hw *hw,
                    p_u32 now_us);

/* The driver thread: ign_voltage is rusEFI's isIgnVoltage() (IgnVoltageGatekeeper): no
 * polling while the ignition supply is off, retried every 300 ms. */
void ce_tle9104_step(ce_tle9104 *c, p_u32 now_us, int ign_voltage);
p_u32 ce_tle9104_next_us(const ce_tle9104 *c, p_u32 now_us);

/* Tle9104::writePad(): the pin is active low. -1 for a pin that is not wired. */
int ce_tle9104_write(ce_tle9104 *c, unsigned int pin, int value);
/* Tle9104::getDiag(): CE_PIN_* mask, CE_PIN_UNKNOWN for pin >= 4 */
p_u8 ce_tle9104_get_diag(const ce_tle9104 *c, unsigned int pin);

#endif
