/* ce_tle9201.h - TLE9201 H-bridge with SPI: diagnosis and revision polling (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/tle9201.{h,cpp} at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * The bridge itself is driven through its PWM/direction pins (the ETB's DC motor, not part
 * of this driver); the SPI side only reads the revision and the diagnosis register every
 * 100 ms and reports changes. rusEFI's driver thread becomes ce_tle9201_poll(), called from
 * the 1 kHz loop. Frames (8 bit words, one chip select per word): a register read is
 * {addr} then {addr} again, the answer is the byte received in the second; 0x00 reads the
 * diagnosis, 0x20 the revision, 0x80 resets the diagnosis. */
#ifndef CE_TLE9201_H
#define CE_TLE9201_H

#include "ce_spi.h"

P_BEGIN_DECLS

#define CE_TLE9201_POLL_MS      100     /* TLE9201_POLL_INTERVAL_MS */

#define CE_TLE9201_REG_RD_DIA   0x00
#define CE_TLE9201_REG_RES_DIA  0x80
#define CE_TLE9201_REG_RD_REV   0x20
#define CE_TLE9201_REG_RD_CTRL  0x60
#define CE_TLE9201_REG_WR_CTRL  0xE0
#define CE_TLE9201_REG_WR_CTRL_RD_DIA 0xC0

#define CE_TLE9201_REV_MAJOR_MASK 0xF0
#define CE_TLE9201_REV_MAJOR      0x20

#define CE_TLE9201_DIAG_CL      (1u << 4)   /* 0 = over current shutdown */
#define CE_TLE9201_DIAG_TV      (1u << 5)   /* transmission validation, should be 0 */
#define CE_TLE9201_DIAG_OT      (1u << 6)   /* 0 = over temperature */
#define CE_TLE9201_DIAG_EN      (1u << 7)   /* 1 = outputs enabled */
#define CE_TLE9201_DIAG_OUT_MASK 0xFu
#define CE_TLE9201_DIAG_OK      0xFu        /* no failure on the outputs */

#define CE_TLE9201_DISABLED 0
#define CE_TLE9201_READY    1
#define CE_TLE9201_FAILED   2

typedef struct ce_tle9201 {
    ce_spi_ops spi;
    int state;                  /* CE_TLE9201_* */
    unsigned index;
    int detected_rev;           /* last revision byte seen, 0 = none */
    p_u8 saved_diag;            /* last diagnosis byte seen */
    int rev_ok;                 /* the last revision had the TLE9201 major (0x2x) */
    unsigned diag_ok_counter;   /* times the outputs status went to "no failure" */
    unsigned diag_changes;
    p_u32 last_poll_ms;
    int polled;                 /* has polled once */
    /* flags of the last processed diagnosis byte, each 1 if set */
    int f_tv, f_overcurrent, f_overtemp, f_disabled;
    unsigned out_status;        /* diag & 0xF: index into ce_tle9201_out_text() */
} ce_tle9201;

/* Precondition: *c is zeroed (static, or memset) before the first add, which detects an
 * already added chip by reading state/spi. */
/* tle9201_add: 0 on success, -1 if there is no SPI or the chip was already added */
int ce_tle9201_add(ce_tle9201 *c, unsigned index, const ce_spi_ops *spi);
/* the ce_tle9201_poll body for one call: read diagnosis and revision and process them;
 * returns 0 (rusEFI's SPI read cannot fail) */
int ce_tle9201_read_status(ce_tle9201 *c, p_u8 *diag, p_u8 *rev);
void ce_tle9201_process(ce_tle9201 *c, p_u8 diag, p_u8 rev);
/* every CE_TLE9201_POLL_MS, and only with ignition voltage (rusEFI skips the chip
 * otherwise); call from the 1 kHz loop */
void ce_tle9201_poll(ce_tle9201 *c, p_u32 now_ms, int ign_voltage);
/* the "reset_9201" console command: reset the diagnosis register */
void ce_tle9201_reset(ce_tle9201 *c);
/* text of the output status (diag & 0xF) */
const char *ce_tle9201_out_text(unsigned status);

P_END_DECLS

#endif /* CE_TLE9201_H */
