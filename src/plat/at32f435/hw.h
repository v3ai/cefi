/* hw.h - board hardware for the engine core (AT32F435 boards; the board itself is
 * described by src/boards/<name>/board.h, see board_cfg.h). Platform code. */
#ifndef HW_H
#define HW_H

#include <stdint.h>
#include <stddef.h>

void     hw_outputs_safe(void);       /* every output low, driver enable released */
int      hw_clock_init(void);         /* 288 MHz; returns 0 if the crystal failed (HICK, 8 MHz) */
int      hw_usb_clock_ok(void);       /* the 48 MHz USB clock is running (not a crystal fault) */
uint32_t hw_sysclk_hz(void);          /* what hw_clock_init set up */
uint32_t hw_pclk_hz(void);            /* APB1 = APB2 */
uint32_t hw_tmrclk_hz(void);          /* timer clock */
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
int      hw_n_outputs(void);           /* the board's output count */
int      hw_in(int ch);               /* 0 crank, 1 cam pin level */
void     hw_trigger_start(void);      /* enable the crank/cam and timer interrupts */
void     hw_timer_arm(void);          /* re-arm the output timer for the queue head */
void     hw_drivers(int on);           /* the low-side drivers' shared enable */
void     hw_leds(int run, int comm, int warn, int err);
void     hw_wdg_start(void);
void     hw_systick_start(void (*cb)(void));   /* cb every ms, lowest priority, from the interrupt */
void     hw_alarm(uint32_t at_us);        /* pend the SysTick callback when hw_us() reaches at_us; replaces the last */
void     hw_wdg_feed(void);
/* periph.c */
#include "ce_can.h"
void     hw_periph_init(void);
void     hw_aux(const p_s32 *duty10, const p_u32 *hz);   /* CE_AUX_* pins, PWM or on/off */
void     hw_pwm_irq(void);
uint32_t hw_din(uint32_t idle);       /* CE_DIN_* levels; inputs the board lacks read as `idle` */
void     hw_knock_window(int pos, int on);
void     hw_knock_poll(void);
void     hw_map_adc(int on);          /* the MAP averaging fast ADC callback (end of each scan) on or off */
/* start the controller: baud is the tune's can_baudrate_e (ce_cbus.h; the bxCAN bit timing is ce_cb_btr_at32, rusEFI's table for the 144 MHz APB), silent the listen-only mode; 0: no bus */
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
int      hw_sd_read(void *ctx, p_u32 lba, unsigned char *buf);
int      hw_sd_write(void *ctx, p_u32 lba, const unsigned char *buf);
void     hw_wbo_uart(int on);
int      hw_wbo_getc(void);
void     hw_wbo_putc(int c);
void     hw_wbo_pins(int boot0, int nrst);
void     hw_reboot(int dfu);
void     hw_dfu_check(void);
void     hw_mpu_guard(void);     /* a no-access MPU region under the stack reserve (hw.c) */
/* The stored tune pages (0: page 1, 1: page 2, 2: page 3), in the last 256 KB of the flash (ce_store.h,
   "two sectors"). hw_tune_map: the newest valid record of a page as mapped flash (no copy; valid
   until the next burn), *len its length, NULL if there is none. hw_tune_save writes page `id` from
   `src` (a ce_store_src: only page `id` is asked for; a full sector is compacted into the other one
   from flash, so nothing of the other pages is kept in RAM). */
const uint8_t *hw_tune_map(int pg, size_t *len);
struct ce_store_src;
struct ce_store2_index;
int      hw_tune_save(int id, const struct ce_store_src *src);
void     hw_tune_index(struct ce_store2_index *x);   /* the records, for ce_page3.h; rebuild after a save */

/* ---- what the shared main.c asks of this platform ---- */
#define HW_NO_DFU 1                     /* the jump to the chip's boot loader is not verified on hardware */
#define HW_USB_OK() (hw_usb_clock_ok() && !BOARD_NO_USB)
int      hw_timebase_ok(void);          /* TIM2 counts 32 bits (after hw_init); the engine stays off without it */
#define HW_TIMEBASE_OK() hw_timebase_ok()
#define HW_HAVE_RTC 1                   /* hw_rtc_* (no option bytes: rusEFI's AT32 port has only stubs) */

/* icu.c: crank (input 0) and cam (input 1) on timer input capture, BOARD_TRIG_ICU.
   hw_icu_enable returns 1 if the input is on a timer channel (then the caller leaves it off
   EXTI), 0 if it stays on EXTI. hw_icu_edge (hw.c) takes one stamped edge. */
int      hw_icu_enable(int input, uint32_t port_base, unsigned bit);
int      hw_icu_active(int input);
void     hw_icu_irq(unsigned timer);
void     hw_icu_edge(int input, uint32_t stamp_us);
/* hwx.c: real-time clock (ERTC on the LICK) and its backup registers */
struct ce_datetime;
int      hw_rtc_init(void);                   /* 1 if the RTC runs */
int      hw_rtc_get(struct ce_datetime *dt);  /* 1 if it holds a valid date (it was set) */
int      hw_rtc_set(const struct ce_datetime *dt);
uint32_t hw_bkp_load(int idx);                /* CE_BKP_* */
void     hw_bkp_save(int idx, uint32_t value);

#endif
