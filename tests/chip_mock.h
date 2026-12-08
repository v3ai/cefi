/* chip_mock.h - a fake SPI bus and GPIO pins for the smart driver chip tests: it logs
 * every frame and pin change, and asks an emulated chip (a function) for each reply. */
#ifndef CHIP_MOCK_H
#define CHIP_MOCK_H

#include "t.h"
#include "ce_chip.h"

#define MOCK_LOG 1024
#define MOCK_PINS 256

typedef p_u16 (*mock_chip_fn)(void *self, p_u16 tx);

typedef struct mock_pin_ev {
    unsigned which;
    int level;
    unsigned at_frame;          /* number of frames sent before the change */
} mock_pin_ev;

typedef struct mock {
    p_u16 tx[MOCK_LOG], rx[MOCK_LOG];
    unsigned char isr[MOCK_LOG];     /* 1: frame came from frame_isr */
    unsigned n;
    mock_chip_fn chip;
    void *self;
    int busy;
    p_u16 reply;
    unsigned latency, left;          /* a frame takes `latency` extra done() calls */
    int overlap;                     /* count of frames started while another was running */
    int isr_fail;                    /* frame_isr times out */
    mock_pin_ev pins[MOCK_PINS];
    unsigned npins;
    int pin_level[20];
    int wd_on;
    p_u32 wd_ticks, wd_left_v;
    unsigned wd_arms, wd_stops;
    int burst_depth, burst_max;
    int lock_depth;
    unsigned lock_cnt;
    ce_chip_hw hw;
} mock;

void mock_init(mock *m, mock_chip_fn chip, void *self);
/* number of pin changes of `which` and the last level set */
unsigned mock_pin_count(const mock *m, unsigned which);

#endif
