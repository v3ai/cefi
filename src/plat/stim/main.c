/* main.c - the cefi trigger stimulator: plays a crank/cam pattern out of two GPIO pins
 * so an ECU can be tested on the bench. Platform code (C99). The patterns, the edge
 * timing and the text protocol are the portable ce_stim module (src/core/ce_stim.c),
 * the same geometry the engine tests' simulator uses. Commands arrive on the USB
 * serial port (usb.c, the engine firmware's CDC code); see docs/BENCH.md.
 *
 * Timing: TIM2 free-runs at 84 MHz (the 32-bit counter, 11.9 ns). Each edge is written
 * to its pin from the TIM2 compare interrupt, the only interrupt in use and at the
 * highest priority, as the first thing it does; the time of the next edge is computed
 * afterwards. The jitter is the interrupt latency's variation: a few cycles at 168 MHz,
 * and a command line being parsed (some microseconds) can delay one edge. */
#include "stm32f4.h"
#include "board.h"
#include "hw.h"
#include "usb.h"
#include "ce_stim.h"

#define TIM_CLK 84000000u               /* APB1 timer clock: 168 MHz / 4 x 2 */

static ce_stim st;
static int hw_on;                       /* the compare interrupt is armed */

static void pin_out(uint32_t port, uint32_t bit)
{
    GPIO_BSRR(port) = 1u << (bit + 16u);
    GPIO_OSPEEDR(port) |= 3u << (2u * bit);                     /* very high speed */
    GPIO_MODER(port) = (GPIO_MODER(port) & ~(3u << (2u * bit))) | (1u << (2u * bit));
}

/* Called from reset and from the fault handler: only constants, no RAM. */
void hw_outputs_safe(void)
{
    RCC_AHB1ENR |= 0x1FFu;                                      /* GPIOA..I */
    (void)RCC_AHB1ENR;
    pin_out(STIM_CRANK_PORT, STIM_CRANK_BIT);
    pin_out(STIM_CAM_PORT, STIM_CAM_BIT);
    pin_out(STIM_LED_RUN_PORT, STIM_LED_RUN_BIT);
    pin_out(STIM_LED_ERR_PORT, STIM_LED_ERR_BIT);
}

void hw_dfu_check(void)                 /* no reboot-to-DFU command here: use BOOT0 */
{
}

static void pin_set(uint32_t port, uint32_t bit, int on)
{
    GPIO_BSRR(port) = on ? (1u << bit) : (1u << (bit + 16u));
}

static void write_edge(int ch, int lvl)
{
    if (ch)
        pin_set(STIM_CAM_PORT, STIM_CAM_BIT, lvl);
    else
        pin_set(STIM_CRANK_PORT, STIM_CRANK_BIT, lvl);
}

static int due(void)
{
    return (int32_t)(TIM2_CNT - st.t_next) >= 0;
}

/* compare match at st.t_next (or forced by arm() when that time has already passed) */
void TIM2_IRQHandler(void);
void TIM2_IRQHandler(void)
{
    int ch, lvl;

    TIM2_SR = ~(1u << 1);
    while (st.run && due()) {
        write_edge(st.pat.e[st.pi].ch, st.pat.e[st.pi].lvl);    /* the pin first */
        ce_stim_step(&st, &ch, &lvl);
    }
    if (st.run) {
        TIM2_CCR1 = st.t_next;
        if (due())
            TIM2_EGR = 1u << 1;                                 /* pass the time already: run again */
    }
}

/* Bring the pins and the interrupt in line with the player; interrupts off. */
static void reconcile(void)
{
    write_edge(0, st.level[0]);
    write_edge(1, st.level[1]);
    if (st.run) {
        TIM2_CCR1 = st.t_next;
        TIM2_SR = ~(1u << 1);
        TIM2_DIER |= 1u << 1;
        if (due())
            TIM2_EGR = 1u << 1;
    } else {
        TIM2_DIER &= ~(1u << 1);
    }
    hw_on = st.run;
    pin_set(STIM_LED_RUN_PORT, STIM_LED_RUN_BIT, st.run);
}

static void timer_init(void)
{
    RCC_APB1ENR |= 1u << 0;                                     /* TIM2 */
    (void)RCC_APB1ENR;
    TIM2_CR1 = 0;
    TIM2_PSC = 0;
    TIM2_ARR = 0xFFFFFFFFu;
    TIM2_CCMR1 = 0;                                             /* CC1: output compare, frozen */
    TIM2_EGR = 1u;                                              /* load the prescaler */
    TIM2_SR = 0;
    TIM2_CR1 = 1u;
    nvic_enable(IRQ_TIM2, 0u);                                  /* highest priority */
}

int main(void)
{
    static char reply[64];
    static uint8_t out[sizeof(reply) + 1];
    size_t outn = 0;
    int sending = 0;
    int hse;

    hse = hw_clock_init();
    timer_init();
    ce_stim_init(&st, TIM_CLK);
    if (hse)
        usb_init();
    else
        pin_set(STIM_LED_ERR_PORT, STIM_LED_ERR_BIT, 1);        /* no USB, no commands */
    irq_enable();

    for (;;) {
        const uint8_t *p;
        size_t n, used, i;

        if (st.run != hw_on) {                                  /* stopped by the player itself */
            irq_disable();
            reconcile();
            irq_enable();
        }
        if (!hse)
            continue;
        usb_poll();
        if (outn) {                                             /* the last reply goes out first */
            if (sending) {                                      /* usb_tx reads `out` in place until idle */
                if (usb_tx_idle() || !usb_configured())
                    outn = 0, sending = 0;
            } else if (usb_tx(out, outn)) {
                sending = 1;
            } else if (!usb_configured()) {
                outn = 0;
            }
            continue;
        }
        n = usb_rx_peek(&p);
        for (used = 0; used < n && !outn; used++) {
            int got;

            irq_disable();                                      /* the interrupt reads the player */
            got = ce_stim_putc(&st, p[used], reply, sizeof(reply), TIM2_CNT);
            if (got)
                reconcile();
            irq_enable();
            if (got) {
                for (i = 0; reply[i]; i++)
                    out[i] = (uint8_t)reply[i];
                out[i++] = '\n';
                outn = i;
            }
        }
        if (used)
            usb_rx_drop(used);
    }
}
