/* hw.h - board hardware for the engine core (STM32F7 boards; the board itself is
 * described by src/boards/<name>/board.h, see board_cfg.h). Platform code. */
#ifndef HW_H
#define HW_H

#include <stdint.h>
#include <stddef.h>

void     hw_outputs_safe(void);       /* every output low, driver enable released */
int      hw_clock_init(void);         /* 216 MHz; returns 0 if the crystal failed (HSI used) */
unsigned hw_hse_mhz(void);            /* the crystal as measured at start-up, 0 if not */
void     hw_init(void);               /* GPIO, timer, ADC (after the clock) */
uint32_t hw_us(void);                 /* free-running microseconds */
void     hw_adc(uint16_t *out);       /* latest conversion of each analog input, CE_AN_* order */
void     hw_out(int idx, int on);     /* engine output CE_OUT_* */
void     hw_engine_outs_off(void);
struct ce_cfg;
/* point injector/coil channels, the tach and the aux slots at the tune's board outputs;
   outputs that lose their job go low. Call with interrupts off. */
void     hw_map_outputs(const struct ce_cfg *c);
void     hw_aux_write(uint32_t mask);  /* aux slot levels, bit per CE_AUX_* */
struct ce_chips;
/* the smart driver chips (chips.c, only on a board with BOARD_CHIPS): start them, run them every ms, and the level of an
   output slot that is an SPI-only channel */
const struct ce_chips *hw_chips_init(const struct ce_cfg *c);
void     hw_chips_step(uint32_t now_us, int ign_voltage, int cranking);
void     hw_chips_out(unsigned slot, int on);
void     hw_board_controls(const struct ce_cfg *c);   /* the board switches the tune sets (BOARD_CONTROLS) */
int      hw_n_outputs(void);           /* the board's output count */
int      hw_in(int ch);               /* 0 crank, 1 cam pin level */
void     hw_trigger_start(void);      /* enable the crank/cam and timer interrupts */
void     hw_timer_arm(void);          /* re-arm the output timer for the queue head */
void     hw_drivers(int on);           /* the low-side drivers' shared enable */
void     hw_leds(int run, int comm, int warn, int err);
void     hw_wdg_start(void);
void     hw_systick_start(void (*cb)(void));   /* cb every ms (nominal, 216 MHz), lowest priority, from the interrupt */
void     hw_alarm(uint32_t at_us);        /* pend the SysTick callback when hw_us() reaches at_us; replaces the last */
void     hw_wdg_feed(void);
/* fault.c: the fault record in backup SRAM (src/core/ce_err.c) */
struct ce_err;
const struct ce_err *hw_fault_init(void);       /* at boot: read, clear, count */
struct ce_err *hw_fault_state(void);
void     hw_fault_critical(const char *msg);      /* firmwareError: latched, the outputs go safe */
void     hw_fault_note_reboot(uint32_t reason);   /* CE_REBOOT_*, just before a deliberate reset */
/* periph.c */
#include "ce_can.h"
void     hw_periph_init(void);
void     hw_aux(const p_s32 *duty10, const p_u32 *hz);   /* CE_AUX_* pins, PWM or on/off */
void     hw_pwm_irq(void);
uint32_t hw_din(uint32_t idle);       /* CE_DIN_* levels; inputs the board lacks read as `idle` */
void     hw_knock_window(int pos, int on);
void     hw_knock_poll(void);
void     hw_map_adc(int on);          /* the MAP averaging fast ADC callback (end of each scan) on or off */
/* start the controller: baud is the tune's can_baudrate_e (ce_cbus.h; the bxCAN bit timing is ce_cb_btr_f7, rusEFI's table for the 54 MHz APB1), silent the listen-only mode; 0: no bus */
int      hw_can_init(int baud, int silent);
int      hw_can_rx(ce_can_frame *f);
/* queue a frame for the mailboxes: 1 if queued, 0 if the controller is off or the queue is full */
int      hw_can_tx(const ce_can_frame *f);
void     hw_can_poll(void);
/* The SD card is never waited for: each of these does at most the SPI work the tick's
   budget allows (hw_sd_tick opens it, about 100 us) and keeps its place.
   hw_sd_init_step: 1 card ready, -1 no usable card, 0 not yet (call every tick).
   hw_sd_read/write: the ce_fat block callbacks; 1 (CE_FAT_BUSY) means call again with the
   same arguments, 0 done, -1 failed. */
void     hw_sd_tick(void);
int      hw_sd_init_step(void);
p_u32    hw_sd_blocks(void);        /* the card's size in blocks from its CSD (0 unknown), valid after init */
int      hw_sd_read(void *ctx, p_u32 lba, unsigned char *buf);
int      hw_sd_write(void *ctx, p_u32 lba, const unsigned char *buf);
void     hw_wbo_uart(int on);
int      hw_wbo_getc(void);
void     hw_wbo_putc(int c);
void     hw_wbo_pins(int boot0, int nrst);
#define HW_REBOOT_NORMAL 0
#define HW_REBOOT_DFU    1             /* the ST ROM bootloader (USB DFU) */
#define HW_REBOOT_BLT    2             /* the OpenBLT bootloader (firmware built with BLT=1) */
void     hw_reboot(int mode);
void     hw_dfu_check(void);
void     hw_mpu_guard(void);     /* a no-access MPU region under the stack reserve (hw.c) */
/* board_id.c: rusEFI getBoardId(): Hellen resistor detection (takes about 0.4 s) or the fixed ID;
   HW_BOARD_ID tells the shared main.c (src/plat/stm32common) to run it at boot */
#define  HW_BOARD_ID 1
int      hw_board_id_detect(void);
int      hw_board_id(void);         /* the ID once detected, -2 before */
/* The stored tune pages (ce_store.h internal ids), in the last two flash sectors of the part
   (flash_geom.h; ce_store.h, "two sectors"). hw_tune_map: the newest valid record of a page as
   mapped flash (no copy; valid until the next burn), *len its length, NULL if there is none (or
   the part has no room for the tune). hw_tune_save writes page `id` from `src` (a ce_store_src:
   only page `id` is asked for; a full sector is compacted into the other one from flash, so
   nothing of the other pages is kept in RAM). */
const uint8_t *hw_tune_map(int pg, size_t *len);
struct ce_store_src;
struct ce_store2_index;
int      hw_tune_save(int id, const struct ce_store_src *src);
void     hw_tune_index(struct ce_store2_index *x);   /* the records, for ce_page3.h; rebuild after a save */

#endif
