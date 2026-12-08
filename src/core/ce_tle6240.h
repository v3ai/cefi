/* ce_tle6240.h - Infineon TLE6240GP, 16 channel smart low-side switch on SPI (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/tle6240.cpp and tle6240.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Use: fill a ce_tle6240_cfg (ce_tle6240_defaults first), ce_tle6240_start(), then call
 * ce_tle6240_step() from the 1 kHz loop; ce_tle6240_write(pin, value) is rusEFI's
 * writePad(), ce_tle6240_diag(pin) its getDiag(). The step runs the reset pulse, the SPI
 * echo test, the direct-input test and then, every 100 ms or when a SPI-driven output
 * changed, writes the outputs and reads the 2 bit-per-channel diagnostic.
 *
 * Concurrency: write() does a read-modify-write of o_state. rusEFI brackets it with a
 * CriticalSectionLocker; here the platform provides hw->lock (ce_chip.h), or calls write()
 * from one interrupt priority only.
 *
 * Platform note: the init test leaves every direct input high (test #2). rusEFI relies on
 * OutputPin init to clear them, so the platform must write every direct TLE6240 output
 * low after the chip is READY, or OR-mode direct outputs are on until their first write. */
#ifndef CE_TLE6240_H
#define CE_TLE6240_H

#include "ce_chip.h"

P_BEGIN_DECLS

#define CE_TLE6240_OUTPUTS        16
#define CE_TLE6240_DIRECT_OUTPUTS 8
#define CE_TLE6240_POLL_MS        100       /* TLE6240_POLL_INTERVAL_MS */

/* tle6240_config without the SPI bus (the platform's xfer owns it) and the GPIO ports */
typedef struct ce_tle6240_cfg {
    /* bit n set: direct_io[n] is wired to a pin of the MCU (hw->pin(n, ...)). Input n
     * drives output n for n < 4 and output n + 4 for n >= 4 (IN1..4, IN9..12). */
    p_u8 direct_present;
    /* the reset pin (CE_CHIP_PIN_RESET) is wired */
    p_u8 has_reset;
} ce_tle6240_cfg;

typedef struct ce_tle6240 {
    ce_tle6240_cfg cfg;
    int drv_state;                  /* CE_CHIP_* */
    int init_err;                   /* 0, or -2..-4 as chip_init() returns them */
    volatile p_u16 o_state;                /* state to be sent to the chip */
    p_u16 o_state_cached;           /* the state last sent */
    p_u16 out_sent;                 /* what build_update put on the wire */
    p_u16 o_direct_mask;            /* outputs that are driven by their direct input */
    p_u16 diag[2];                  /* full diagnostic, outputs 0..7 and 8..15 */
    int diag_8_requested;           /* diag of 8..15 was requested by the last access */
    int stage;
    volatile int dirty;
    p_u32 next_ms;
    ce_seq seq;
    p_u32 update_cnt;               /* completed output/diag cycles */
} ce_tle6240;

void ce_tle6240_defaults(ce_tle6240_cfg *cfg);
/* tle6240_add(): 0, or -1 for a chip that is running already */
int ce_tle6240_add(ce_tle6240 *c, const ce_tle6240_cfg *cfg);
/* Init() : start the init sequence (the step runs it), state READY when it passed */
int ce_tle6240_start(ce_tle6240 *c);
void ce_tle6240_step(ce_tle6240 *c, const ce_chip_hw *hw, p_u32 now_ms);
/* writePad(): 0, or -1 for a pin >= 16. Direct driven outputs switch at once. */
int ce_tle6240_write(ce_tle6240 *c, const ce_chip_hw *hw, unsigned pin, int value);
/* getDiag(): CE_PIN_* mask */
int ce_tle6240_diag(const ce_tle6240 *c, unsigned pin);

/* the frames, for the tests */
p_u16 ce_tle6240_cmd_full_diag(unsigned ch);
p_u16 ce_tle6240_cmd_io_shortdiag(unsigned ch);
p_u16 ce_tle6240_cmd_echo(unsigned ch);
p_u16 ce_tle6240_cmd_or_diag(unsigned ch, unsigned data);
p_u16 ce_tle6240_cmd_and_diag(unsigned ch, unsigned data);

P_END_DECLS

#endif /* CE_TLE6240_H */
