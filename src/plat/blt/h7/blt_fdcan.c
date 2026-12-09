/* blt_fdcan.c - polled FDCAN for the bootloader on the STM32H743: 500 kbit/s classic frames,
 * every standard and extended data frame into RX FIFO 0, no interrupts. The H7 platform's
 * hw_can_init/hw_can_rx/hw_can_tx (periph.c) with the interrupt and the queues taken out:
 * the same message RAM layout, bit timing (ce_h7_fdcan_nbtp for the 80 MHz kernel clock from
 * PLL1_Q: clock.c) and frame packing (ce_h7_fdcan_pack/unpack). Platform code (C99).
 * Depends on src/core/ce_h7.[ch] of the H7 platform branch (the FDCAN arithmetic) and on
 * stm32h7.h. */
#include "board_cfg.h"
#include "hw.h"
#include "blt_port.h"
#include "ce_h7.h"

#if BOARD_CAN

#if BOARD_CAN == 2
#define CANX    FDCAN2_BASE
#else
#define CANX    FDCAN1_BASE
#endif

#define CAN_KERNEL_HZ 80000000UL   /* PLL1_Q (clock.c) */
#define CAN_BITRATE   500000UL
#define CAN_RX_ELEMS 16u
#define CAN_TX_ELEMS 8u
#define CAN_RX_WORD  0u
#define CAN_TX_WORD  128u

extern void blt_fdcan_pins(void);       /* blt_mcu.c: the alternate function setup */

static int can_ok;

static int can_wait(uint32_t mask, uint32_t want)
{
    uint32_t t;

    for (t = 0; (FDCAN_CCCR(CANX) & mask) != want; t++)
        if (t > 1000000u)
            return 0;
    return 1;
}

int blt_mcu_can_init(void)
{
    uint32_t w;
    p_u32 nbtp;

    if (!ce_h7_fdcan_nbtp(CAN_KERNEL_HZ, CAN_BITRATE, &nbtp))
        return 0;
    blt_fdcan_pins();
    RCC_APB1HENR |= 1u << 8;                       /* FDCAN (both controllers) */
    (void)RCC_APB1HENR;
    for (w = 0; w < SRAMCAN_WORDS; w++)            /* clear the message RAM (ECC) */
        REG(SRAMCAN_BASE + 4u * w) = 0;
    FDCAN_CCCR(CANX) &= ~(1u << 4);                /* CSR = 0: clock running */
    if (!can_wait(1u << 3, 0u))                    /* CSA = 0 */
        return 0;
    FDCAN_CCCR(CANX) |= 1u;                        /* INIT */
    if (!can_wait(1u, 1u))
        return 0;
    FDCAN_CCCR(CANX) |= 1u << 1;                   /* CCE: configuration change */
    FDCAN_NBTP(CANX) = nbtp;
    FDCAN_GFC(CANX) = 3u;                          /* RRFS, RRFE: drop remote frames; the rest to FIFO 0 */
    FDCAN_SIDFC(CANX) = 0;                         /* no filter elements */
    FDCAN_XIDFC(CANX) = 0;
    FDCAN_RXF0C(CANX) = (CAN_RX_ELEMS << 16) | (CAN_RX_WORD << 2);
    FDCAN_RXF1C(CANX) = (CAN_RX_ELEMS * 4u) << 2;  /* FIFO 1: no elements */
    FDCAN_RXBC(CANX) = (CAN_RX_ELEMS * 4u) << 2;
    FDCAN_RXESC(CANX) = 0;                         /* 8-byte data fields */
    FDCAN_TXBC(CANX) = (CAN_TX_ELEMS << 24) | (CAN_TX_WORD << 2);   /* FIFO mode */
    FDCAN_TXESC(CANX) = 0;
    FDCAN_TXEFC(CANX) = (CAN_TX_WORD + CAN_TX_ELEMS * 4u) << 2;     /* no event FIFO */
    FDCAN_IR(CANX) = 0xFFFFFFFFu;
    FDCAN_IE(CANX) = 0;                            /* polled: no interrupt sources */
    FDCAN_ILE(CANX) = 0;
    FDCAN_CCCR(CANX) &= ~1u;                       /* leave initialisation: join the bus */
    if (!can_wait(1u, 0u))
        return 0;                                  /* no transceiver / bus stuck */
    can_ok = 1;
    return 1;
}

int blt_mcu_can_rx(ce_can_frame *f)
{
    uint32_t get, base;
    p_u32 w[4];
    int i;

    if (!can_ok || (FDCAN_RXF0S(CANX) & 0x7Fu) == 0u)
        return 0;
    get = (FDCAN_RXF0S(CANX) >> 8) & 0x3Fu;
    base = SRAMCAN_BASE + 4u * (CAN_RX_WORD + 4u * get);
    for (i = 0; i < 4; i++)
        w[i] = REG(base + 4u * (uint32_t)i);
    FDCAN_RXF0A(CANX) = get;                       /* release the element */
    ce_h7_fdcan_unpack(w, f);
    return 1;
}

/* canTransmitTimeout(..., 100 ms): wait for room in the TX FIFO for up to 100 ms */
void blt_mcu_can_tx(const ce_can_frame *f)
{
    uint32_t t0 = blt_mcu_us();

    if (!can_ok)
        return;
    if (FDCAN_PSR(CANX) & (1u << 7))               /* BO: bus off, the controller stopped itself */
        FDCAN_CCCR(CANX) &= ~1u;                   /* restart */
    for (;;) {
        uint32_t qs = FDCAN_TXFQS(CANX);

        if (!(qs & (1u << 21))) {                  /* TFQF: the FIFO is not full */
            uint32_t put = (qs >> 16) & 0x1Fu;
            uint32_t base = SRAMCAN_BASE + 4u * (CAN_TX_WORD + 4u * put);
            p_u32 w[4];
            int i;

            ce_h7_fdcan_pack(f, w);
            for (i = 0; i < 4; i++)
                REG(base + 4u * (uint32_t)i) = w[i];
            dsb();
            FDCAN_TXBAR(CANX) = 1u << put;         /* request the transmission */
            return;
        }
        if (blt_mcu_us() - t0 >= 100000u)
            return;
    }
}

#else /* no CAN on this board */

int blt_mcu_can_init(void) { return 0; }
int blt_mcu_can_rx(ce_can_frame *f) { (void)f; return 0; }
void blt_mcu_can_tx(const ce_can_frame *f) { (void)f; }

#endif
