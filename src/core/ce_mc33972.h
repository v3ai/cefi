/* ce_mc33972.h - MC33972 multiple switch detection interface: 22 switch inputs over SPI,
 * as an external GPIO chip (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/mc33972.{h,cpp} at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * Inputs 0..13 are SG0..SG13 (switch to ground), 14..21 SP0..SP7 (to ground or battery).
 * The chip is polled every 100 ms; the pin states come from the 24 status bits every
 * command is answered with. SPI: 24 bit frames as three 8 bit words in one chip select
 * (command byte, then 16 bit data, MSB first).
 * rusEFI's driver thread (reset, 3 ms wait, comm test, retry every second until it
 * works, then poll / wake) is the state machine in ce_mc33972_poll(), called from the
 * 1 kHz loop; the comm test runs one channel per poll. The platform zeroes the struct
 * (static or memset) before the first ce_mc33972_add(). Concurrency: see ce_gpio.h. */
#ifndef CE_MC33972_H
#define CE_MC33972_H

#include "ce_gpio.h"
#include "ce_spi.h"

P_BEGIN_DECLS

#define CE_MC33972_INPUTS        22
#define CE_MC33972_POLL_MS       100

#define CE_MC33972_SP_BANK       0
#define CE_MC33972_SG_BANK       1

/* 24 bit command: (cmd << 16) | data */
#define CE_MC33972_CMD_STATUS        0x000000UL
#define CE_MC33972_CMD_RST           0x7F0000UL
#define CE_MC33972_FLAG_THERM        0x800000UL
#define CE_MC33972_FLAG_INT          0x400000UL

#define CE_MC33972_DISABLED  0
#define CE_MC33972_WAIT_INIT 1
#define CE_MC33972_READY     2
#define CE_MC33972_FAILED    3

typedef struct ce_mc33972 {
    ce_gpio_chip chip;
    ce_spi_ops spi;
    p_u32 i_state;              /* last input state from the chip (24 status bits) */
    p_u32 en_pins;              /* enabled inputs */
    int state;                  /* CE_MC33972_* */
    int wake;                   /* pin configuration changed: update the pull-ups */
    int added;
    int init_step;              /* 0 idle, 1 reset sent, waiting 3 ms, 2 comm test running */
    int test_ch;                /* the next channel of the comm test */
    p_u32 t_next;               /* ms of the next step */
    int timer_set;
} ce_mc33972;

/* mc33972_add: register on [base, base + 22); returns the chip base, or -1 for no SPI or
 * an already added chip, or ce_gpio_register()'s error. The chip's init (called by
 * ce_gpio_init_all) clears en_pins and arms the state machine. */
int ce_mc33972_add(ce_mc33972 *m, ce_gpio_hub *hub, p_u16 base, const ce_spi_ops *spi);
/* the driver thread, one step: now_ms from the 1 kHz loop */
void ce_mc33972_poll(ce_mc33972 *m, p_u32 now_ms);

/* the pieces, for tests and tools */
int ce_mc33972_spi_w(ce_mc33972 *m, p_u32 tx);
int ce_mc33972_comm_test_step(ce_mc33972 *m, int channel);   /* one channel, 0 = ok */
int ce_mc33972_comm_test(ce_mc33972 *m);        /* all channels in one call */
int ce_mc33972_update_pullups(ce_mc33972 *m);

P_END_DECLS

#endif /* CE_MC33972_H */
