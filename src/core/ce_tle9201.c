/* ce_tle9201.c - TLE9201 H-bridge diagnosis over SPI (universal C). See ce_tle9201.h.
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/tle9201.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 * Changes: no thread (poll function), no console messages (flags and counters instead),
 * no config struct with the STM32 SPI registers (the platform builds the ce_spi_ops). */
#include "ce_tle9201.h"

static const char *const diag_out[16] = {
    "?", "?", "?",
    "VS Undervoltage",                              /* 0x3 */
    "?",
    "Short to Bat at OUT1 and OUT2",                /* 0x5 */
    "Short to GND at OUT1, short to Bat at OUT2",   /* 0x6 */
    "Short to Bat at OUT2",                         /* 0x7 */
    "?",
    "Short to Bat at OUT1, short to GND at OUT2",   /* 0x9 */
    "Short to GND at OUT1 and OUT2",                /* 0xA */
    "Short to GND at OUT2",                         /* 0xB */
    "tle9201 Open Load",                            /* 0xC */
    "Short to Bat at OUT1",                         /* 0xD */
    "Short to GND at OUT1",                         /* 0xE */
    "No failure"                                    /* 0xF */
};

const char *ce_tle9201_out_text(unsigned status)
{
    return diag_out[status & 0xFu];
}

static void spi_rw(ce_tle9201 *c, p_u8 tx, p_u8 *rx)
{
    p_u16 t = tx, r = 0;

    ce_spi_xfer(&c->spi, &t, &r, 1);
    if (rx) {
        *rx = (p_u8)(r & 0xFFu);
    }
}

/* read_reg: the address is sent twice, the second answer is the value */
static void read_reg(ce_tle9201 *c, p_u8 addr, p_u8 *val)
{
    spi_rw(c, addr, 0);
    spi_rw(c, addr, val);
}

int ce_tle9201_read_status(ce_tle9201 *c, p_u8 *diag, p_u8 *rev)
{
    read_reg(c, CE_TLE9201_REG_RD_DIA, diag);
    read_reg(c, CE_TLE9201_REG_RD_REV, rev);
    return 0;
}

void ce_tle9201_process(ce_tle9201 *c, p_u8 diag, p_u8 rev)
{
    /* react on revision change */
    if (rev != c->detected_rev) {
        c->rev_ok = (rev & CE_TLE9201_REV_MAJOR_MASK) == CE_TLE9201_REV_MAJOR;
        c->detected_rev = rev;
    }
    /* react on diagnosis byte change */
    if (diag != c->saved_diag) {
        c->diag_changes++;
        c->f_tv = (diag & CE_TLE9201_DIAG_TV) != 0;                  /* should be always 0 */
        /* these bits are 0 if something happened */
        c->f_overcurrent = !(diag & CE_TLE9201_DIAG_CL);
        c->f_overtemp = !(diag & CE_TLE9201_DIAG_OT);
        c->f_disabled = !(diag & CE_TLE9201_DIAG_EN);
        c->out_status = diag & CE_TLE9201_DIAG_OUT_MASK;
        if (c->out_status == CE_TLE9201_DIAG_OK) {
            c->diag_ok_counter++;
        }
        c->saved_diag = diag;
    }
}

void ce_tle9201_poll(ce_tle9201 *c, p_u32 now_ms, int ign_voltage)
{
    p_u8 diag = 0, rev = 0;

    /* Deviations from rusEFI's Tle9201 thread: (1) it sleeps 100 ms before the first
     * read, cefi reads on the first poll; (2) its diagOkCounter is one static shared by
     * all chips, here one per chip. */
    if (c->state != CE_TLE9201_READY) {
        return;     /* DISABLED or FAILED */
    }
    if (c->polled && (p_u32)(now_ms - c->last_poll_ms) < CE_TLE9201_POLL_MS) {
        return;
    }
    c->polled = 1;
    c->last_poll_ms = now_ms;
    if (!ign_voltage) {
        return;     /* "Power loss? Would have to re-init TLE9201?" */
    }
    (void)ce_tle9201_read_status(c, &diag, &rev);
    ce_tle9201_process(c, diag, rev);
}

void ce_tle9201_reset(ce_tle9201 *c)
{
    spi_rw(c, CE_TLE9201_REG_RES_DIA, 0);
}

int ce_tle9201_add(ce_tle9201 *c, unsigned index, const ce_spi_ops *spi)
{
    if (!spi || !spi->exchange || !spi->select || !spi->unselect) {
        return -1;
    }
    if (c->state != CE_TLE9201_DISABLED || c->spi.exchange) {
        return -1;      /* already initted */
    }
    c->spi = *spi;
    c->state = CE_TLE9201_READY;
    c->index = index;
    c->detected_rev = 0;
    c->saved_diag = 0;
    c->rev_ok = 0;
    c->diag_ok_counter = 0;
    c->diag_changes = 0;
    c->last_poll_ms = 0;
    c->polled = 0;
    c->f_tv = c->f_overcurrent = c->f_overtemp = c->f_disabled = 0;
    c->out_status = 0;
    return 0;
}
