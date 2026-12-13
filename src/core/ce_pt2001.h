/* ce_pt2001.h - driver for the NXP MC33816 / PT2001 programmable gate driver (the GDI
 * injector and high pressure pump solenoid driver) (universal C).
 *
 * rusEFI's Pt2001Base (libfirmware) and mc33816.cpp, as a non-blocking state machine:
 * the chip is reset, its microcode, data and registers are loaded over SPI (the images
 * are in ce_pt2001_data.c), the currents and timings are written, the boost converter
 * is enabled, and the status is checked at each step. rusEFI's restart() sleeps in
 * five places (1, 1, 10, 5, 10 ms); here ce_pt2001_poll() is called every millisecond
 * and each sleep is a wait state. The download (about 570 SPI words) is cut into chunks,
 * one per call, with no wait between them: the largest call is the data RAM image (135 words: 128 and its setup and command; the
 * bound is asserted in tests/test_pt2001.c). At rusEFI's SPI clock (fPCLK/256, about
 * 164 kHz on SPI3; its 5 MHz setting is commented out) a 16-bit word takes ~100 us, so
 * one chunk can still take several ms: call poll from a low priority task rather than
 * the 1 kHz control loop unless the SPI is fast. After failed starts the retry interval
 * doubles per failure (200 ms after the first, up to 6.4 s; 100 ms before any failure).
 *
 * The SPI bus and the pins are reached through a ce_pt2001_bus the platform fills in
 * (16-bit words, mode 1, MSB first; rusEFI runs it at fPCLK/256, about 164 kHz); tests give it an emulated chip.
 *
 * Words on the wire, for reference (all 16 bit):
 *   select channel     0x7FE1, then the page: 0x0004 common, 1/2 code RAM 1/2
 *   command            bit15 = read, bits 14..5 = address, bits 4..0 = word count
 *   chip id            0xBAA1, then a read gives 0x9Dxx */
#ifndef CE_PT2001_H
#define CE_PT2001_H

#include "port.h"

P_BEGIN_DECLS

/* McFault */
#define CE_MC_NONE               0
#define CE_MC_NOFLASH            1
#define CE_MC_UNDERVOLTAGE_AFTER 2
#define CE_MC_NOCOMM             3
#define CE_MC_FLAG0              4
#define CE_MC_UNDERVOLTAGE5      5
#define CE_MC_DRIVEN             6
#define CE_MC_UNDERVOLTAGE7      7

/* data RAM word addresses (MC33816Mem; dram1.def at 0x00, dram2.def at 0x40) */
#define CE_MC_MEM_IBOOST       0x00
#define CE_MC_MEM_IPEAK        0x01
#define CE_MC_MEM_IHOLD        0x02
#define CE_MC_MEM_TPEAK_OFF    0x03
#define CE_MC_MEM_TPEAK_TOT    0x04
#define CE_MC_MEM_TBYPASS      0x05
#define CE_MC_MEM_THOLD_OFF    0x06
#define CE_MC_MEM_THOLD_TOT    0x07
#define CE_MC_MEM_TBOOST_MAX   0x08
#define CE_MC_MEM_TBOOST_MIN   0x09
#define CE_MC_MEM_VBOOST_HIGH  0x40
#define CE_MC_MEM_VBOOST_LOW   0x41
#define CE_MC_MEM_ISENSE4_HIGH 0x42
#define CE_MC_MEM_ISENSE4_LOW  0x43
#define CE_MC_MEM_HPFP_IPEAK   0x45
#define CE_MC_MEM_HPFP_IHOLD   0x46
#define CE_MC_MEM_HPFP_THOLD_OFF 0x47
#define CE_MC_MEM_HPFP_THOLD_TOT 0x48

/* ce_pt2001_poll results */
#define CE_PT2001_IDLE    0   /* not initialised, waiting to be (re)tried */
#define CE_PT2001_BUSY    1   /* the restart sequence is running */
#define CE_PT2001_READY   2   /* initialised, boost converter driven */

/* the images (ce_pt2001_data.c) */
extern const p_u16 ce_pt2001_code_ram1[114];
extern const p_u16 ce_pt2001_code_ram2[43];
extern const p_u16 ce_pt2001_data_ram[128];
extern const p_u16 ce_pt2001_main_config[29];
extern const p_u16 ce_pt2001_ch1_config[19];
extern const p_u16 ce_pt2001_ch2_config[19];
extern const p_u16 ce_pt2001_io_config[53];
extern const p_u16 ce_pt2001_diag_config[44];

typedef struct ce_pt2001_bus {
    void *ctx;
    void  (*acquire)(void *ctx);                 /* may be 0 (no bus sharing) */
    void  (*release)(void *ctx);                 /* may be 0 */
    void  (*select)(void *ctx);                  /* chip select low */
    void  (*deselect)(void *ctx);                /* and high */
    p_u16 (*xfer)(void *ctx, p_u16 tx);          /* one 16-bit word, returns the one received */
    void  (*send_block)(void *ctx, const p_u16 *data, size_t count);   /* count words, rx ignored */
    void  (*set_resetb)(void *ctx, int level);   /* RSTB pin */
    void  (*set_driven)(void *ctx, int level);   /* DRIVEN pin: high voltage on */
    int   (*read_flag0)(void *ctx);              /* FLAG0 pin, or 0 */
    void  (*log)(void *ctx, const char *msg);    /* may be 0 */
} ce_pt2001_bus;

/* The tune: rusEFI's mc33_* fields (units here: amps, microseconds, volts) */
typedef struct ce_pt2001_cfg {
    float boost_voltage;        /* mc33_hvolt, V (10 .. 72) */
    float boost_current;        /* mc33_i_boost, A (rusEFI's field is mA) */
    float peak_current;         /* mc33_i_peak, A (mA) */
    float hold_current;         /* mc33_i_hold, A (mA) */
    float pump_peak_current;    /* mc33_hpfp_i_peak, A */
    float pump_hold_current;    /* mc33_hpfp_i_hold, A */
    p_u16 t_peak_off;           /* mc33_t_peak_off, us */
    p_u16 t_peak_tot;           /* mc33_t_peak_tot, us */
    p_u16 t_bypass;             /* mc33_t_bypass, us */
    p_u16 t_hold_off;           /* mc33_t_hold_off, us */
    p_u16 t_hold_tot;           /* mc33_t_hold_tot, us */
    p_u16 t_boost_min;          /* mc33_t_min_boost, us */
    p_u16 t_boost_max;          /* mc33_t_max_boost, us */
    p_u16 pump_t_hold_off;      /* mc33_hpfp_i_hold_off, us */
    p_u16 pump_t_hold_tot;      /* mc33_hpfp_max_hold, ms (rusEFI scales it like the us ones) */
    int   error_on_unexpected_flag;   /* rusEFI's mc33816.cpp: 0 (it only logs) */
} ce_pt2001_cfg;

typedef struct ce_pt2001 {
    ce_pt2001_bus bus;
    ce_pt2001_cfg cfg;
    float vbatt;                /* set by the caller: the driver starts only above 8 V */
    int   fault;                /* CE_MC_*: why the last start failed */
    p_u16 status;               /* driver status register at the last check */
    int   state;                /* CE_PT2001_IDLE / BUSY / READY */
    int   step;
    int   flag0_before;
    p_u32 wait_start, wait_ms;
    p_u32 retry_at;
    int   retry_set;
    int   fails;                /* consecutive failed starts (capped), for the retry back-off */
} ce_pt2001;

/* rusEFI's Bosch HDEV 5 defaults (custom_engine.cpp setBoschHDEV_5_injectors), in A */
void ce_pt2001_cfg_defaults(ce_pt2001_cfg *c);
void ce_pt2001_init(ce_pt2001 *p, const ce_pt2001_bus *bus, const ce_pt2001_cfg *cfg);

/* mcFaultToString */
const char *ce_pt2001_fault_name(int fault);

/* Pt2001::initIfNeeded + the 100 ms thread: call every millisecond (or any rate, the
   retry is paced by now_ms). ign_voltage: the ignition switch voltage is present
   (IgnVoltageGatekeeper); the chip is only started with it, and a loss of it makes
   the next start re-initialise the chip. Returns CE_PT2001_*. */
int ce_pt2001_poll(ce_pt2001 *p, p_u32 now_ms, int ign_voltage);

/* Pt2001Base::restart, step by step: begin, then call ce_pt2001_step until it stops
   returning CE_PT2001_BUSY. Result CE_PT2001_READY, or CE_PT2001_IDLE with p->fault. */
void ce_pt2001_begin(ce_pt2001 *p, p_u32 now_ms);   /* does nothing while BUSY */
int  ce_pt2001_step(ce_pt2001 *p, p_u32 now_ms);

/* Pt2001Base::shutdown: HV off, chip in reset */
void ce_pt2001_shutdown(ce_pt2001 *p);
/* Pt2001Base::readStatus(reg) */
p_u16 ce_pt2001_read_status(ce_pt2001 *p, int reg);
/* setTimings(): re-read the tune and rewrite the chip; valid only in READY (does
   nothing otherwise; takes the bus itself). */
void ce_pt2001_set_timings(ce_pt2001 *p);

/* the DAC word for a current in A (dacEquation) and for a boost voltage */
p_u16 ce_pt2001_dac(float amps);
p_u16 ce_pt2001_boost_word(float volts);

P_END_DECLS

#endif /* CE_PT2001_H */
