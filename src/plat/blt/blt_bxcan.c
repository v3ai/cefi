/* blt_bxcan.c - polled bxCAN for the bootloader on the STM32F7 and the AT32F435 (whose CAN is
 * the STM32F4's bxCAN): 500 kbit/s, every frame into FIFO 0, no interrupts. The F4
 * bootloader's can_init/can_rx/can_tx (main.c) with the bit timing from the MCU
 * (blt_bxcan_btr() in <mcu>/blt_mcu.c: the same values as the application's
 * hw_can_init in periph.c) and the clock enable of the peripheral. Platform code (C99);
 * built with the platform's board_cfg.h and register header. */
#include "board_cfg.h"
#include "hw.h"
#include "blt_port.h"

#if BOARD_CAN

#if BOARD_CAN == 2
#define CAN_FB 14u
#define CAN_RCC ((1u << 25) | (1u << 26))        /* CAN1 owns the filters */
#define CANX   CAN2_BASE
#else
#define CAN_FB 0u
#define CAN_RCC (1u << 25)
#define CANX   CAN1_BASE
#endif

/* from blt_mcu.c: BTR for 500 kbit/s at this MCU's APB1 clock, 0 if none; the pin
   alternate function setup */
extern uint32_t blt_bxcan_btr(void);
extern void blt_bxcan_pins(void);

static int can_up;

int blt_mcu_can_init(void)
{
    uint32_t t, btr = blt_bxcan_btr();

    if (btr == 0u)
        return 0;
    blt_bxcan_pins();
    RCC_APB1ENR |= CAN_RCC;
    (void)RCC_APB1ENR;
    CAN_MCR(CANX) = 1u;                           /* INRQ, leave sleep */
    for (t = 0; !(CAN_MSR(CANX) & 1u); t++)
        if (t > 100000u)
            return 0;
    CAN_BTR(CANX) = btr;
    CAN_MCR(CANX) = 1u | (1u << 6) | (1u << 2);   /* + ABOM, TXFP */
    CAN_FMR = (CAN_FMR & ~(0x3Fu << 8)) | (14u << 8) | 1u;
    CAN_FA1R &= ~(1u << CAN_FB);
    CAN_FS1R |= 1u << CAN_FB;
    CAN_FM1R &= ~(1u << CAN_FB);
    CAN_FFA1R &= ~(1u << CAN_FB);
    CAN_FR1(CAN_FB) = 0;
    CAN_FR2(CAN_FB) = 0;
    CAN_FA1R |= 1u << CAN_FB;
    CAN_FMR &= ~1u;
    CAN_MCR(CANX) &= ~1u;
    for (t = 0; CAN_MSR(CANX) & 1u; t++)
        if (t > 1000000u)
            return 0;                             /* no transceiver / bus stuck */
    can_up = 1;
    return 1;
}

int blt_mcu_can_rx(ce_can_frame *f)
{
    uint32_t ri, dt, lo, hi;
    int i;

    if (!can_up || !(CAN_RF0R(CANX) & 3u))
        return 0;
    ri = CAN_RI0R(CANX);
    dt = CAN_RDT0R(CANX);
    lo = CAN_RDL0R(CANX);
    hi = CAN_RDH0R(CANX);
    CAN_RF0R(CANX) = 1u << 5;                     /* RFOM0: release */
    if (ri & 2u)
        return 0;                                 /* a remote frame carries no data */
    f->ext = (int)((ri >> 2) & 1u);
    f->id = f->ext ? ri >> 3 : ri >> 21;
    f->len = (int)(dt & 0xFu) > 8 ? 8 : (int)(dt & 0xFu);
    for (i = 0; i < 4; i++) {
        f->d[i] = (unsigned char)(lo >> (8 * i));
        f->d[4 + i] = (unsigned char)(hi >> (8 * i));
    }
    return 1;
}

/* canTransmitTimeout(..., 100 ms): wait for a free mailbox for up to 100 ms */
void blt_mcu_can_tx(const ce_can_frame *f)
{
    uint32_t lo = 0, hi = 0, t0 = blt_mcu_us(), m;
    int i;

    if (!can_up)
        return;
    for (i = 0; i < 4; i++) {
        lo |= (uint32_t)f->d[i] << (8 * i);
        hi |= (uint32_t)f->d[4 + i] << (8 * i);
    }
    for (;;) {
        uint32_t tsr = CAN_TSR(CANX);

        if (tsr & (7u << 26)) {                   /* TME0..2 */
            m = (tsr >> 24) & 3u;                 /* CODE: the next empty mailbox */
            CAN_TDTR(CANX, m) = (uint32_t)f->len & 0xFu;
            CAN_TDLR(CANX, m) = lo;
            CAN_TDHR(CANX, m) = hi;
            CAN_TIR(CANX, m) = (f->ext ? (f->id << 3) | (1u << 2) : f->id << 21) | 1u;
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
