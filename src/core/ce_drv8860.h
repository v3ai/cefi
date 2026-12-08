/* ce_drv8860.h - DRV8860 8/16 channel low-side switch on SPI, as an external GPIO chip
 * (universal C).
 * Translated from rusEFI firmware/hw_layer/drivers/gpio/drv8860.{h,cpp} at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * All 16 outputs are one 16 bit SPI word (one exchange per update, so the bus must be set
 * up for 16 bit frames, <200 kHz). The word is sent when an output changes and at least
 * every 500 ms. Output only; pins are named "drv8860.OUT1".."OUT16".
 * Deviation: rusEFI's drv8860_add() starts with "already initted? if (!chip.cfg) return
 * -1", so a fresh chip can never be added; here a chip that was added already is refused. */
#ifndef CE_DRV8860_H
#define CE_DRV8860_H

#include "ce_gpio.h"
#include "ce_spi.h"

P_BEGIN_DECLS

#define CE_DRV8860_OUTPUTS      16
#define CE_DRV8860_POLL_MS      500     /* DRV8860_POLL_INTERVAL_MS */

#define CE_DRV8860_DISABLED  0
#define CE_DRV8860_WAIT_INIT 1
#define CE_DRV8860_READY     2
#define CE_DRV8860_FAILED    3

typedef struct ce_drv8860 {
    ce_gpio_chip chip;
    ce_spi_ops spi;
    p_u16 o_state_cached;       /* state last sent to the chip */
    p_u16 o_state;              /* state to be sent */
    int state;                  /* CE_DRV8860_* */
    int wake;
    int added;
    p_u32 t_next;
    int timer_set;
} ce_drv8860;

/* Precondition: *d is zeroed (static, or memset) before the first add (the added flag is
 * read to detect a second add). Concurrency: see ce_gpio.h. */
/* drv8860_add: returns the chip base, -1 for no SPI or an already added chip, or the
 * registration error */
int ce_drv8860_add(ce_drv8860 *d, ce_gpio_hub *hub, p_u16 base, const ce_spi_ops *spi);
/* the driver thread: send the outputs when woken or every CE_DRV8860_POLL_MS */
void ce_drv8860_poll(ce_drv8860 *d, p_u32 now_ms);
/* upload the pin states (spi_send) */
void ce_drv8860_update_outputs(ce_drv8860 *d);

P_END_DECLS

#endif /* CE_DRV8860_H */
