/* board_id.c - the board ID (rusEFI's getBoardId()): the Hellen resistor/capacitor
 * detection on the boards that have the two ID pins, a fixed ID elsewhere. Platform code (C99).
 * Translated from rusEFI firmware/config/boards/hellen/hellen_board_id.cpp
 * (HellenBoardIdFinder::measureChargingTimes, detectHellenBoardId) and
 * firmware/config/boards/board_id.cpp at 4185dc5, (C) rusEFI contributors, GPL v3.
 * The decoding (Newton solver, resistor series) is src/core/ce_hbid.c.
 *
 * Deviations from rusEFI: it times the charge with a pin interrupt and a semaphore; here the
 * input pin is polled in a loop (the interrupt would only set the output low and stamp the time),
 * and the clock is the 1 MHz counter hw_us(), so a time has 1 us resolution (the shortest charge
 * time of the series is about 350 us). Every wait has a 50 ms timeout. */
#include "board_cfg.h"
#include "hw.h"
#include "ce_hbid.h"

static int the_id;                          /* hw_board_id(): -2 until detect has run */
static int the_id_set;

#ifdef BOARD_HELLEN_ID_PINS

#define TF_US 50000u                        /* "full" discharge, and the timeout, 50 ms */

static void p_write(pin p, int on)
{
    GPIO_BSRR(p.port) = on ? (1u << p.bit) : (1u << (p.bit + 16u));
}

static void p_mode(pin p, uint32_t mode)
{
    uint32_t s2 = 2u * p.bit;

    GPIO_OTYPER(p.port) &= ~(1u << p.bit);
    GPIO_PUPDR(p.port) &= ~(3u << s2);       /* no pull-up / pull-down: they would change R */
    GPIO_MODER(p.port) = (GPIO_MODER(p.port) & ~(3u << s2)) | (mode << s2);
}

static int p_read(pin p)
{
    return (int)((GPIO_IDR(p.port) >> p.bit) & 1u);
}

static void wait_us(uint32_t us)
{
    uint32_t t0 = hw_us();

    while (hw_us() - t0 < us)
        ;
}

/* one charge / discharge / charge cycle with pin i driving; 1 on success */
static int measure(const pin *r, int i, float *tc1, float *tc2)
{
    pin out = r[i], in = r[1 - i];
    uint32_t t1, t2, t3, t4, td;

    /* 1. both pins low through both resistors: the capacitor is empty (the longest wait) */
    p_write(r[0], 0);
    p_write(r[1], 0);
    p_mode(r[0], 1u);
    p_mode(r[1], 1u);
    wait_us(TF_US);
    /* 2. one pin drives, the other is a high-impedance input that sees the capacitor */
    p_mode(in, 0u);
    if (p_read(in))
        return 0;                           /* "Board detection error!": it should be low */
    t1 = hw_us();
    p_write(out, 1);
    do {
        if (p_read(in))
            break;
    } while (hw_us() - t1 < TF_US);
    p_write(out, 0);                        /* start discharging at once */
    t2 = hw_us();
    if (!p_read(in) && t2 - t1 >= TF_US)
        return 0;
    if (t2 - t1 < 100u)
        return 0;                           /* no circuit: the pin rose at once */
    td = t2 - t1;
    /* 3. discharge for the same time (Td = Tc1) */
    t3 = t2 + td;
    while ((int32_t)(hw_us() - t3) < 0)
        ;
    if (p_read(in))
        return 0;                           /* "Td is too small" */
    /* 4. charge again until the threshold */
    p_write(out, 1);
    do {
        if (p_read(in))
            break;
    } while (hw_us() - t3 < TF_US);
    p_write(out, 0);
    t4 = hw_us();
    if (!p_read(in) || t4 - t3 == 0u)
        return 0;
    *tc1 = (float)td;
    *tc2 = (float)(t4 - t3);
    return 1;
}

static int detect(void)
{
    static const pin r[2] = BOARD_HELLEN_ID_PINS;
    float tc1[2], tc2[2];
    int i, n, id;

    for (i = 0; i < 2; i++) {
        float a1 = 0.0f, a2 = 0.0f;

        for (n = 0; n < 3; n++) {           /* averaged over three tries, as rusEFI */
            float t1, t2;

            if (!measure(r, i, &t1, &t2)) {
                a1 = -1.0f;
                break;
            }
            a1 += t1;
            a2 += t2;
        }
        if (a1 < 0.0f) {
            id = -1;
            goto release;
        }
        tc1[i] = a1 / 3.0f;
        tc2[i] = a2 / 3.0f;
    }
    id = ce_hb_board_id(tc1, tc2, 0, 0);
release:
    /* the pins go back to their reset state (inputs) */
    p_mode(r[0], 0u);
    p_mode(r[1], 0u);
    return id;
}

#endif /* BOARD_HELLEN_ID_PINS */

/* rusEFI getBoardId(): the detected Hellen ID if there was one, else the board's fixed ID.
   When a Hellen board has resistor pins but no fixed ID and the detection fails, rusEFI
   returns -2 and so do we (the 4K-GDI case); every F7 board here has a static ID
   (MRE 0xF01D, Nucleo 0xF01F, ...) or ID pins, and the final 0 matches rusEFI's
   "#else return 0" of getBoardId().
   Not ported: the engine-type overrides of rusEFI's getBoardId() (MRE with
   MERCEDES_M111 -> STATIC_BOARD_ID_MRE_M111, 8chan GM_SBC / GEN4 / GEN5 and uaEFI
   GM_SBC_GEN4 -> their static IDs, Proteus engine types): cefi has no engine_type to
   test here. */
int hw_board_id_detect(void)
{
    int id = -1;

#ifdef BOARD_HELLEN_ID_PINS
    id = detect();
#endif
    if (id < 0) {
#ifdef BOARD_STATIC_ID
        id = (int)BOARD_STATIC_ID;
#elif defined(BOARD_HELLEN_ID_PINS)
        id = -2;                            /* detection failed, no fixed ID */
#else
        id = 0;
#endif
    }
    the_id = id;
    the_id_set = 1;
    return id;
}

int hw_board_id(void)
{
    return the_id_set ? the_id : -2;
}
