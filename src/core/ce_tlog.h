/* ce_tlog.h - tooth logger and composite logger (universal C).
 * Translated from rusEFI firmware/console/binary/tooth_logger.cpp, tooth_logger.h,
 * tooth_logger_buffer.cpp and tooth_logger_buffer.h at 4185dc5, (C) rusEFI contributors,
 * GPL v3. The mailboxes and the big buffer of rusEFI become two small FIFO rings over a
 * static array of buffers; the critical section becomes two optional hooks.
 *
 * The buffers are not the logger's own: while it is on it holds the big buffer (ce_bigbuf.h)
 * and the interrupts write only while the big buffer's owner is the logger. Enabling returns 0
 * when the buffer is taken by another user (the script editor, the trigger scope).
 *
 * Producers: the trigger and output-timer interrupts call ce_tlog_primary, _cam, _tdc,
 * _sync, _coil, _inj and _acr, which add one 8-byte entry to the buffer being filled.
 * Consumers: the main loop (TunerStudio 'l' and '8', the SD logger) takes full buffers
 * with ce_tlog_get and gives them back with ce_tlog_return. A stopped logger keeps the big
 * buffer until then. A consumer whose other end may never read on (a TunerStudio host) takes one
 * with ce_tlog_lend instead: nothing waits for it, and it must ask ce_tlog_lent before each use.
 *
 * Locking: the producers must not preempt each other (cefi's trigger and output timer
 * interrupts share one priority). Every consumer call takes the lock hooks, which the
 * platform sets to mask the producing interrupts (they may stay NULL on a host).
 *
 * Entries are kept in TunerStudio's wire format (rusEFI composite_logger_s with its 8
 * bytes in reverse order): byte 0 = ACR bit, 1 = injector mask, 2 = coil mask,
 * 3 = flags (bit 0 primary level, 1 cam 1, 2 trigger, 3 sync, 4 TDC, 5..7 cam 2..4),
 * 4..7 = time in microseconds since the buffer's start, big-endian.
 */
#ifndef CE_TLOG_H
#define CE_TLOG_H

#include "ce_math.h"

P_BEGIN_DECLS

struct ce_engine;
struct ce_trig;
struct ce_cfg;

#define CE_TL_PACKET   8          /* COMPOSITE_PACKET_SIZE */
#define CE_TL_ENTRIES  250        /* toothLoggerEntriesPerBuffer */
#ifndef CE_TL_BUFS
#define CE_TL_BUFS     2          /* rusEFI EFI_TOOTH_LOGGER_STATICBUFFER_COUNT is 4; the two of the
                                     8192-byte big buffer (CompositeBuffers: 2 x 4024), ce_bigbuf.h */
#endif
#define CE_TL_STALE_US 5000000UL  /* a part-filled buffer is posted after 5 s */

/* TLmode */
#define CE_TLM_FULL     0
#define CE_TLM_PRIMARY  1         /* rising edges of the primary only */
#define CE_TLM_BACKGROUND 2       /* circular: the oldest buffer is overwritten */

/* TS_SET_LOGGER_SWITCH sub-commands */
#define CE_TL_ENABLE      1
#define CE_TL_DISABLE     2
#define CE_TL_READ        3
#define CE_TL_PRI_ENABLE  7

/* bit of the output channel "inputs" byte: a filled buffer is waiting (toothLogReady) */
#define CE_IN_TOOTHLOG  0x08u

/* composite flags, byte 3 of an entry */
#define CE_TLF_PRI   0x01u
#define CE_TLF_CAM1  0x02u
#define CE_TLF_TRIG  0x04u
#define CE_TLF_SYNC  0x08u
#define CE_TLF_TDC   0x10u
#define CE_TLF_CAM2  0x20u
#define CE_TLF_CAM3  0x40u
#define CE_TLF_CAM4  0x80u

/* composite_sensor_snapshot_s, sampled with each entry (used by the CSV writer) */
typedef struct ce_tl_snap {
    p_s16 vbatt;        /* V x 100 */
    p_u16 map;          /* kPa x 100 */
    p_s16 phase;        /* degrees x 40 after cylinder 1 TDC, -40 = unknown */
    p_u8 et;            /* -40 + raw, degrees C */
    p_u8 tps;           /* -17.5 + raw * 0.5, percent */
} ce_tl_snap;

typedef struct ce_tl_buf {
    unsigned char ent[CE_TL_ENTRIES * CE_TL_PACKET];
    ce_tl_snap snap[CE_TL_ENTRIES];
    p_u32 n;            /* nextIdx */
    p_u64 start;        /* microseconds, startTime */
    int state;
} ce_tl_buf;

/* The one setting, rusEFI's engineSnifferRpmThreshold (log only below this rpm, default 2500; 0 =
   never), is the tune's (ce_p2_log.h) and is read in place by ce_tlog_slow. */

typedef struct ce_tlog {
    ce_tl_buf *buf;     /* CE_TL_BUFS buffers in the big buffer while enabled (CE_BB_TOOTH for the
                           primary mode, CE_BB_COMPOSITE otherwise), NULL when it is off */
    int user;           /* the big buffer user id that holds it */
    int held;           /* buffers a consumer holds (ce_tlog_get / fetch / flush, not returned) */
    int release;        /* disabled with buffers held: the big buffer goes back at the last return */
    p_u32 gen;          /* +1 at every start and stop (ce_tlog_lent) */
    int freeq[CE_TL_BUFS], free_h, free_n;
    int fillq[CE_TL_BUFS], fill_h, fill_n;
    int cur;            /* buffer being filled, -1 none */
    p_u64 cur_start;
    int enabled, mode, circular, ready, sniffer;
    /* the current state, composite_logger_s cur */
    unsigned char flags, coil, inj, acr;
    p_u32 last_us, hi;  /* 64-bit time from the 32-bit microsecond clock */
    int t_init;         /* last_us is valid */
    p_u32 dropped;      /* events with no buffer to go into */
    p_u32 posted;       /* buffers posted */
    /* ce_tlog_edge: what it saw last */
    p_s32 last_angle;
    int last_sync;
    /* platform hooks, all optional */
    unsigned (*lock)(void);
    void (*unlock)(unsigned);
    void (*sample)(void *ctx, ce_tl_snap *s, p_u32 now_us);
    void *sctx;
} ce_tlog;

void ce_tlog_init(ce_tlog *t);

/* ---- enable / disable (consumer side). rusEFI: EnableToothLogger, DisableToothLogger,
   EnableToothLoggerIfNotEnabled, IsToothLoggerEnabled. Return 1 when it did it. */
int  ce_tlog_enable(ce_tlog *t, int mode);
int  ce_tlog_disable(ce_tlog *t, int mode);
int  ce_tlog_enable_if_not(ce_tlog *t, int mode);
int  ce_tlog_is_enabled(const ce_tlog *t);
/* main loop, every pass: engine sniffer gate (rpm < threshold) and the 64-bit time epoch
   (must be called at least every 35 minutes; takes the lock) */
void ce_tlog_slow(ce_tlog *t, const struct ce_cfg *c, p_u32 rpm, p_u32 now_us);
/* main loop after ce_engine_stall() returned 1: logs the sync drop of a stall */
void ce_tlog_stall(ce_tlog *t, const struct ce_trig *tr, p_u32 now_us);

/* ---- producers (interrupt side) */
void ce_tlog_primary(ce_tlog *t, p_u32 now_us, int level);
void ce_tlog_cam(ce_tlog *t, p_u32 now_us, int cam, int level);
void ce_tlog_tdc(ce_tlog *t, p_u32 now_us);
void ce_tlog_sync(ce_tlog *t, p_u32 now_us, int is_sync);
void ce_tlog_coil(ce_tlog *t, p_u32 now_us, int index, int state);
void ce_tlog_inj(ce_tlog *t, p_u32 now_us, int index, int state);
void ce_tlog_acr(ce_tlog *t, p_u32 now_us, int state);
/* After ce_engine_edge(): logs the edge (ch 0 primary, 1 cam 1: in cefi's decoders channel 1
   is always the cam signal, see ce_trig.h), and from the decoder
   the sync state and, when the tooth angle wraps, top dead centre (rusEFI logs TDC at
   trigger index 0). result is what ce_engine_edge returned. */
void ce_tlog_edge(ce_tlog *t, const struct ce_trig *tr, int ch, int level, int result,
                  p_u32 now_us);
/* an engine output (CE_OUT_*) changed: coil and injector bits */
void ce_tlog_out(ce_tlog *t, int out, int on, p_u32 now_us);

/* ---- consumers */
/* A filled buffer, or NULL (and not ready). rusEFI: GetToothLoggerBufferNonblocking */
ce_tl_buf *ce_tlog_get(ce_tlog *t);
/* the same without touching the ready flag (rusEFI fetchFilled(): the SD writer must not
   change the TunerStudio buffer-ready indication) */
ce_tl_buf *ce_tlog_fetch(ce_tlog *t);
/* give a buffer back. rusEFI: ReturnToothLoggerBuffer */
void ce_tlog_return(ce_tlog *t, ce_tl_buf *b);
/* ce_tlog_get for a consumer that nothing waits for: *stamp names this run of the logger. Once
   ce_tlog_lent says no, the logger was stopped (and perhaps started again) and the memory may be
   anybody's: the buffer is neither read nor given back. */
ce_tl_buf *ce_tlog_lend(ce_tlog *t, p_u32 *stamp);
int  ce_tlog_lent(const ce_tlog *t, p_u32 stamp);
void ce_tlog_lent_back(ce_tlog *t, ce_tl_buf *b, p_u32 stamp);    /* no effect when no longer lent */
/* take the part-filled buffer (SD logger idle flush); NULL if none */
ce_tl_buf *ce_tlog_flush(ce_tlog *t);
int  ce_tlog_has_data(ce_tlog *t);
/* toothLogReady for the output channels */
int  ce_tlog_ready(const ce_tlog *t);

/* ---- CSV (.teeth) */
/* header line with CRLF; returns its length, or -1 if cap is too small */
int  ce_tlog_csv_header(char *out, size_t cap);
/* row i of a buffer with CRLF; returns its length or -1 */
int  ce_tlog_csv_row(const ce_tl_buf *b, unsigned i, char *out, size_t cap);
/* all rows of a buffer; returns the length or -1 if cap is too small */
int  ce_tlog_csv_buffer(const ce_tl_buf *b, char *out, size_t cap);

/* snapshot encoders (rusEFI offset_scaled_u8); inputs in the engine's units, 0.1 */
p_u8  ce_tl_enc_et(p_s32 clt10);
p_u8  ce_tl_enc_tps(p_s32 tps10);
/* a sampler for an engine: set t->sample = ce_tlog_engine_sample, t->sctx = engine */
void  ce_tlog_engine_sample(void *ctx, ce_tl_snap *s, p_u32 now_us);

P_END_DECLS

#endif /* CE_TLOG_H */
