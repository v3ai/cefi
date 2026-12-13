/* ce_chips.h - the board's smart driver chips as one set (universal C).
 *
 * TLE8888, TLE9104 (up to four), MC33810, L9779 and TLE6240 each have a driver of their own (ce_tle8888.h, ce_tle9104.h,
 * ce_mc33810.h, ce_l9779.h, ce_tle6240.h). The first two were written with a blocking SPI exchange and gpio calls, the
 * last three with the stepped frame interface of ce_chip.h. This layer gives the platform one interface for all of them:
 *
 *   - ce_chip_wire: what a board says about one chip (data: which of its EN / RESN / reset pins and direct inputs are
 *     wired to the MCU), the same facts as the board header's board_chip (cs and the bus are the platform's, from the
 *     tune's chip select pins and SPI devices, ce_p2_chips.h);
 *   - ce_chips_io: the platform's four hardware calls, a SPI frame (start and collect), a pin and the interrupt lock, each
 *     naming the chip (kind and instance);
 *   - ce_chips_add / ce_chips_step: the drivers, configured from the wire data and the tune (the settings are the tune's
 *     fields, read in place), run from the 1 kHz loop;
 *   - the chip enables: a chip's EN (MC33810, TLE8888 IGN_EN), RESN / reset (TLE8888, TLE6240) and the TLE8888's INJ_EN
 *     are driven by the drivers through io->pin as rusEFI's drivers do, each with its own polarity (the MC33810's EN is
 *     active low: driven 1 while the chip is off and 0 once it is ready; the TLE8888's IGN_EN and INJ_EN are driven low
 *     first and high when the chip is ready). The TLE9104's EN and RESN are board pins in rusEFI: the boards that have
 *     the chips (alphax 4K-GDI, gold, silver) leave the chips' own en / resn Unassigned and the board code drives TleEn
 *     and TleReset high before the chips start, with no reset pulse. Here the first TLE9104 whose wire lists en / rst makes
 *     ce_chips_add drive the pin once (push-pull output, high), before that chip starts, and no TLE9104 touches the
 *     pins again (the drivers keep their own en_used / resn_used for a board with a pin of its own, ce_tle9104.h; ce_chips
 *     never sets them). So a chip never starts while another one holds the shared reset low, and a failed chip does not
 *     keep EN low for the others.
 *
 * Time: ce_chips_step takes microseconds (a 32 bit counter that wraps every 71.6 minutes). The TLE8888 and TLE9104 use
 * them as they are; the stepped chips count milliseconds, and ce_chips derives a millisecond counter that wraps at 2^32
 * ms of its own (adding the elapsed microseconds across the wrap), which their wrap-safe deadlines need.
 *
 * Size: the objects are the platform's (R7 of the tune plan): one ce_chips instance in src/plat/<mcu>/main.c, in the SRAM,
 * on a board that declares chips, and only the chips that board has. The board header (src/boards/<board>/board.h)
 * defines, as plain digits:
 *   CE_CHIPS_N_TLE9104       0 .. 4 TLE9104 chips (default 4)
 *   CE_CHIPS_HAVE_TLE8888, CE_CHIPS_HAVE_MC33810, CE_CHIPS_HAVE_L9779, CE_CHIPS_HAVE_TLE6240    0 or 1 (default 1)
 * build.sh reads those #define lines and passes them as -D to every firmware translation unit (the core, the platform
 * files and the budget link), because only the platform files see the board's include path: one source of truth, so
 * ce_chips.c, ce_p2_chips.c and the platform's `ce_chips chips;` agree on the layout. As a guard against any other
 * way of compiling them differently, ce_chips_init is renamed by the configuration (ce_chips_init_c<N>_<8888><33810>
 * <9779><6240>): a unit with another configuration references another symbol and the link fails.
 * A chip that is compiled out makes ce_chips_add return -1 for it. The defaults (every chip) are the superset the host
 * tests use: 2432 bytes on the ARM build. The budget link (build.sh) uses the board's set, or for a board that declares
 * none a conservative upper bound: TLE8888 + MC33810 + TLE6240 (848 bytes), at least as big as any single real F4
 * board's set (microRusEFI's TLE8888 472, four TLE9104 808, an L9779 832); it is not a real board (rusEFI's Subaru EG33
 * is an F7 board with two MC33810, a TLE6240 and an MC33972, and cefi's ce_chips has one MC33810: step 10). docs/
 * TUNE_LAYOUT.md has the row. ce_engine.chips points at it for the output channels. */
#ifndef CE_CHIPS_H
#define CE_CHIPS_H

#include "ce_chip.h"
#include "ce_tle8888.h"
#include "ce_tle9104.h"
#include "ce_mc33810.h"
#include "ce_l9779.h"
#include "ce_tle6240.h"

P_BEGIN_DECLS

struct ce_cfg;

/* the chips a board has (see the header comment) */
#ifndef CE_CHIPS_N_TLE9104
#define CE_CHIPS_N_TLE9104 4
#endif
#ifndef CE_CHIPS_HAVE_TLE8888
#define CE_CHIPS_HAVE_TLE8888 1
#endif
#ifndef CE_CHIPS_HAVE_MC33810
#define CE_CHIPS_HAVE_MC33810 1
#endif
#ifndef CE_CHIPS_HAVE_L9779
#define CE_CHIPS_HAVE_L9779 1
#endif
#ifndef CE_CHIPS_HAVE_TLE6240
#define CE_CHIPS_HAVE_TLE6240 1
#endif

/* the configuration guard: ce_chips_init carries the configuration in its name (the values must be plain digits) */
#define CE_CHIPS_INIT_NAME2(n, a, b, c, d) ce_chips_init_c##n##_##a##b##c##d
#define CE_CHIPS_INIT_NAME(n, a, b, c, d) CE_CHIPS_INIT_NAME2(n, a, b, c, d)
#define ce_chips_init CE_CHIPS_INIT_NAME(CE_CHIPS_N_TLE9104, CE_CHIPS_HAVE_TLE8888, CE_CHIPS_HAVE_MC33810, \
                                         CE_CHIPS_HAVE_L9779, CE_CHIPS_HAVE_TLE6240)

/* chip kinds (the numbers of the board header's CHIP_* where the board header has the chip; the boards' smart.h has
   CHIP_NKINDS at 7: when the boards merge (step 10) CHIP_L9779 7 is added there and CHIP_NKINDS becomes 8) */
#define CE_CHIPS_TLE9104 1
#define CE_CHIPS_MC33810 2
#define CE_CHIPS_TLE8888 3
#define CE_CHIPS_TLE6240 4
#define CE_CHIPS_L9779   7

#define CE_CHIPS_WAIT_TRIES 20000    /* polls of done() a blocking frame waits for */
#define CE_CHIPS_BACKOFF_MS 100     /* after a timeout the bus is left alone this long: a stuck bus costs one wait per period, not one per step */
#define CE_CHIPS_TLE9104_MAX 4      /* the most a ce_chips_add accepts; CE_CHIPS_N_TLE9104 is how many this build holds */

/* io->pin(which): the chip's own pins and its direct inputs */
#define CE_CHIPS_PIN_EN     0u      /* TLE9104 EN, MC33810 EN, TLE8888 IGN_EN */
#define CE_CHIPS_PIN_RST    1u      /* TLE9104 RESN, TLE8888 reset, TLE6240 reset */
#define CE_CHIPS_PIN_AUX    2u      /* TLE8888 INJ_EN */
#define CE_CHIPS_PIN_IO(i)  (8u + (unsigned)(i))     /* direct input i */

/* what a board header says about one chip */
typedef struct ce_chip_wire {
    p_u8 kind, inst;
    p_u8 en, rst, aux;          /* 1: the EN / RESN or reset / INJ_EN pin is wired to the MCU, and this chip drives it */
    p_u16 io;                   /* bit i: direct input i is wired to an MCU pin */
    p_u8 spkdur;                /* MC33810: SPKDUR is wired to an MCU input (the platform calls ce_chips_spkdur) */
    p_u8 map[4];                /* TLE8888: IN9..IN12 go to OUT n (1 based); all 0: the microRusEFI map */
    p_u8 burst;                 /* frames per step for the blocking drivers (TLE8888, TLE9104): 0 = the driver's default */
} ce_chip_wire;

/* the platform's hardware calls; kind and inst name the chip */
typedef struct ce_chips_io {
    void *ctx;
    /* start one 16-bit frame (chip select low, clock out tx, chip select high): 0 = started, nonzero = bus busy. Busy
       means only that the hardware is shifting a frame right now (a platform with a polled frame finishes it inside
       xfer and never reports busy); it must not mean "a frame of another chip is not collected yet". The bit order is
       the chip's (TLE8888 LSB first); the TLE9104 and the stepped chips MSB first */
    int (*xfer)(void *ctx, unsigned kind, unsigned inst, p_u16 tx);
    /* 1 when the frame started by xfer is finished, with the word clocked in at *rx. The platform keeps the received
       word per chip (kind and inst), so a stepped chip's frame that is not collected yet never blocks another chip's xfer.
       The blocking chips (TLE8888, TLE9104) wait for done for at most CE_CHIPS_WAIT_TRIES polls per frame and one step
       stops its burst after the first frame that timed out */
    int (*done)(void *ctx, unsigned kind, unsigned inst, p_u16 *rx);
    /* drive a pin (CE_CHIPS_PIN_*) */
    void (*pin)(void *ctx, unsigned kind, unsigned inst, unsigned which, int level);
    /* optional: make the pin a push-pull output before its first pin() */
    void (*pin_out)(void *ctx, unsigned kind, unsigned inst, unsigned which);
    /* optional: mask (begin = 1) / unmask the interrupts that call ce_chips_write (CE_CHIP_LOCK) */
    void (*lock)(void *ctx, int begin);
    /* L9779 only (ce_chip_hw): the watchdog frame in the timer interrupt and the timer */
    int (*frame_isr)(void *ctx, p_u16 tx, p_u16 *rx);
    void (*burst)(void *ctx, int begin);
    void (*wd_arm)(void *ctx, p_u32 ticks);
    void (*wd_stop)(void *ctx);
    int (*wd_active)(void *ctx);
    p_u32 (*wd_left)(void *ctx);
} ce_chips_io;

struct ce_chips;

typedef struct ce_chips_bind {
    struct ce_chips *s;
    p_u8 kind, inst;
} ce_chips_bind;

typedef struct ce_chips {
    const struct ce_cfg *tune;
    const ce_chips_io *io;
    p_u16 have;                 /* bits: 0 TLE8888, 1 MC33810, 2 L9779, 3 TLE6240, 8 + n TLE9104 n */
    p_u8 tle9104_n;
    p_u8 en_owner, rst_owner;   /* the shared EN / RESN of the TLE9104s are driven (once) */
    p_u8 blk_dead;              /* a blocking frame timed out (or the bus is backing off): the rest of the step's frames answer 0xFFFF at once */
    p_u8 blk_back;              /* the bus is stuck: no blocking frame touches it until blk_until */
    p_u32 blk_until;            /* ms: when the next blocking frame may try the bus again (CE_CHIPS_BACKOFF_MS after a timeout) */
    p_u32 blk_timeouts;         /* blocking frames that timed out (counted as SPI errors; the drivers also count the 0xFFFF answers) */
    p_u8 started;               /* the millisecond counter below has a first reading */
    p_u16 us_rem;               /* microseconds not yet counted in ms */
    p_u32 last_us;              /* the last now_us seen */
    p_u32 ms;                   /* milliseconds, wrapping at 2^32 (for the stepped chips' deadlines) */
#if CE_CHIPS_HAVE_TLE8888
    ce_tle8888 tle8888;
    ce_tle8888_cfg tle8888_cfg;
    ce_tle8888_hw tle8888_hw;
    ce_chips_bind tle8888_b;
#endif
#if CE_CHIPS_N_TLE9104 > 0
    ce_tle9104 tle9104[CE_CHIPS_N_TLE9104];
    ce_tle9104_cfg tle9104_cfg[CE_CHIPS_N_TLE9104];
    ce_tle9104_hw tle9104_hw[CE_CHIPS_N_TLE9104];
    ce_chips_bind tle9104_b[CE_CHIPS_N_TLE9104];
#endif
#if CE_CHIPS_HAVE_MC33810
    ce_mc33810 mc33810;
    ce_chip_hw mc33810_hw;
    ce_chips_bind mc33810_b;
#endif
#if CE_CHIPS_HAVE_L9779
    ce_l9779 l9779;
    ce_chip_hw l9779_hw;
    ce_chips_bind l9779_b;
#endif
#if CE_CHIPS_HAVE_TLE6240
    ce_tle6240 tle6240;
    ce_chip_hw tle6240_hw;
    ce_chips_bind tle6240_b;
#endif
} ce_chips;

/* zero the set and give it the tune (the chip settings are read from it) and the hardware calls */
void ce_chips_init(ce_chips *s, const struct ce_cfg *tune, const ce_chips_io *io);
/* add and start one chip: 0, -1 for an invalid argument, a second chip of a kind that has one instance, or a
   fifth TLE9104. The reset, enables and first frames go out from ce_chips_step. */
int ce_chips_add(ce_chips *s, const ce_chip_wire *w, p_u32 now_us);
/* the chips' threads, one slice: call from the 1 kHz loop. ign_voltage: the ignition supply is on (TLE9104), cranking:
   the engine is cranking (the TLE8888 reset hack) */
void ce_chips_step(ce_chips *s, p_u32 now_us, int ign_voltage, int cranking);
/* a GpioChip write: pin as the chip numbers its channels (rusEFI's: TLE8888 0 .. 27 and its MR, MC33810 0 .. 7, TLE9104 0 .. 3,
   L9779 0 .. 32, TLE6240 0 .. 15); 0 or -1 */
int ce_chips_write(ce_chips *s, unsigned kind, unsigned inst, unsigned pin, int value);
/* getDiag(): CE_PIN_* mask; CE_PIN_UNKNOWN for a chip that is not added */
int ce_chips_diag(const ce_chips *s, unsigned kind, unsigned inst, unsigned pin, p_u32 now_us);
/* the MC33810 SPKDUR edge */
void ce_chips_spkdur(ce_chips *s, p_u32 now_us, int level);
/* the L9779 watchdog timer interrupt */
void ce_chips_wd_isr(ce_chips *s, p_u32 now_us);
/* the TLE8888 / MC33810 "Reinitialize" buttons of the rusEFI dialogs (TS commands tle8888_init and mc33810_init) */
void ce_chips_reinit(ce_chips *s, unsigned kind);
/* the summed channel values of ce_p2_chips.h (ce_p2_chips_och) */
p_u32 ce_chips_state(const ce_chips *s);

P_END_DECLS

#endif /* CE_CHIPS_H */
