/* ce_mlg.h - MLG v2 binary log format (universal C), as read by MegaLogViewer and
 * TunerStudio, and the SD logger that writes it through ce_fat.
 *
 * The fields are the output channels (CE_OCH_FIELDS), so the log carries exactly
 * what TunerStudio shows. Header: 24 bytes, then 89 bytes per field; then one record
 * per sample: block type 0, a rolling counter, a 16-bit timestamp in 10 us units,
 * the field values big-endian, and an 8-bit sum of the value bytes.
 */
#ifndef CE_MLG_H
#define CE_MLG_H

#include "ce_engine.h"
#include "ce_fat.h"
#include "ce_tlog.h"

P_BEGIN_DECLS

#define CE_MLG_HDR   24
#define CE_MLG_FIELD 89

/* IEEE 754 single-precision bits for a decimal string such as "0.001" or "-12.5" */
p_u32 ce_float_bits(const char *dec);
/* bytes of one record's values */
int   ce_mlg_rec_len(void);
/* i = -1: the file header; i >= 0: field descriptor i. Returns the bytes written. */
int   ce_mlg_hdr(int i, unsigned char *out);
/* One record in pieces, so that a writer needs no buffer of a whole record (rusEFI writes it
   field by field through a 16-byte buffer, MLG::writeSdBlock). Begin it, then call ce_mlg_piece
   until it returns 0: each call puts the next whole fields in out (cap at least 4 bytes) and
   returns how many bytes. och is the output-channel block at that moment, so a record that has to
   wait for the card in the middle goes on with newer values, as rusEFI's does; a value is never
   cut in two. */
typedef struct ce_mlg_rec {
    int i;                      /* the next field; -1 the head, ce_och_nfields the sum, past it done */
    unsigned sum, counter;
    p_u32 t_us;
} ce_mlg_rec;
void  ce_mlg_rec_begin(ce_mlg_rec *r, unsigned counter, p_u32 t_us);
int   ce_mlg_piece(ce_mlg_rec *r, unsigned char *out, int cap, const unsigned char *och);
/* one whole record from the output-channel block; returns its length */
int   ce_mlg_record(unsigned char *out, const unsigned char *och, unsigned counter, p_u32 t_us);

/* ---- the logger ---- */
/* its buffer: a field descriptor, a piece of a record, the CSV header or one CSV row (ce_tlog.h:
   113 and at most 98 bytes) */
#define CE_LOG_PIECE   160
#define CE_LOG_OFF     0
#define CE_LOG_ON      1    /* writing */
#define CE_LOG_NOCARD  2
#define CE_LOG_NOFS    3    /* no FAT32 file system on the card */
#define CE_LOG_FULL    4
#define CE_LOG_IOERR   5

/* ---- SD logging options. Translated from rusEFI hw_layer/mmc_card.cpp (mlgLogger: the
   rate; sdLoggerStart: the modes), controllers/modules/sd_log_trigger/sd_log_trigger.cpp
   (the start / stop condition) and hw_layer/sd_log_file_extension.h at 4185dc5,
   (C) rusEFI contributors, GPL v3. The settings are the page-2 log area's (ce_p2_log.h, rusEFI's
   names); ce_logopt is the small cache of them that the logger works from (ce_logopt_configure,
   rebuilt by the platform when the checked tune changes). */
#define CE_SDM_NONE       0     /* SDLoggerMode: Off */
#define CE_SDM_MLG        1     /* Full MLG */
#define CE_SDM_TOOTH_BIN  2     /* Trigger bin: the raw composite entries, LOGnnnnn.TTB */
#define CE_SDM_TOOTH_CSV  3     /* Trigger CSV: LOGnnnnn.TTH (rusEFI: .teeth, a long name) */
/* 4 = DTC freeze frame: needs the DTC manager, not ported */

typedef struct ce_logopt {
    int mode;               /* sdLoggerMode, default MLG */
    p_u32 rate_hz;          /* sdCardLogFrequency, 1..250, default 50 */
    int cond;               /* sdCardConditionalLogging: log only while the condition holds */
    p_u32 start_rpm;        /* sdLogStartRpm, default 800 */
    p_u32 stop_rpm;         /* sdLogStopRpm, default 700 */
    p_u32 stop_delay_s;     /* sdLogStopDelay, default 30 */
    p_u32 min_tps;          /* sdLogMinTps, percent, 0 = ignore */
    p_u32 min_map;          /* sdLogMinMap, kPa, 0 = ignore */
    p_u32 min_vss;          /* sdLogMinVss, km/h, 0 = ignore */
} ce_logopt;
void ce_logopt_defaults(ce_logopt *o);
struct ce_cfg;
/* fill the cache from the tune's log fields */
void ce_logopt_configure(ce_logopt *o, const struct ce_cfg *c);

/* sd_log_state_e: why it is or is not logging */
#define CE_SDL_DISABLED      0
#define CE_SDL_SUPPRESSED    1
#define CE_SDL_FAILED        2
#define CE_SDL_UNCONDITIONAL 3
#define CE_SDL_ACTIVE        4
#define CE_SDL_STOP_DELAY    5
#define CE_SDL_WAIT_RPM      6
#define CE_SDL_WAIT_COND     7
#define CE_SDL_BUTTON_OFF    8

/* SdLogTrigger */
typedef struct ce_logtrig {
    int state;              /* CE_SDL_* */
    int logging;            /* m_logging */
    int last_button;
    p_u32 stop_ms;          /* m_stopTimer */
} ce_logtrig;
void ce_logtrig_init(ce_logtrig *t);
/* onSlowCallback, call every main-loop pass. Units are the engine's: tps10 0.1 %, map10
   0.1 kPa, speed10 0.1 km/h. button: -1 no toggle button fitted, else its level.
   Returns shouldLog. */
int  ce_logtrig_update(ce_logtrig *t, const ce_logopt *o, p_u32 ms, p_u32 rpm, p_s32 tps10,
                       p_s32 map10, p_s32 speed10, int button);

typedef struct ce_log {
    ce_fat fat;
    int state;                  /* CE_LOG_*, as published in e->log_status */
    unsigned counter;
    p_u32 next_ms, sync_ms;
    /* the state machine (see ce_mlg.c); zero the struct before the first ce_log_start */
    int phase, hdr_i, pend, do_sync, want_stop, n;
    ce_blk_rd rd;
    ce_blk_wr wr;
    void *ctx;
    /* options (ce_log_options); without them: MLG at 50 Hz */
    int have_opt;
    ce_logopt opt;
    int paused;                 /* ce_log_pause: the file stays open, no records */
    /* tooth modes (ce_log_tooth) */
    ce_tlog *tl;
    int tl_on;                  /* this logger enabled the tooth logger */
    int csv_hdr;                /* the CSV header line is still to write */
    ce_tl_buf *tb;              /* the buffer being written */
    unsigned ti;                /* next row of it (CSV) */
    const unsigned char *wp;    /* what rec_step writes: buf, or a tooth buffer's entries */
    p_u32 data_ms;              /* when a buffer last arrived */
    ce_mlg_rec rec;             /* the record being written (MLG mode) */
    unsigned char buf[CE_LOG_PIECE];
} ce_log;

/* Set the options before ce_log_start (MLG at 20 Hz, a record per 50 ms, without them). */
void ce_log_options(ce_log *l, const ce_logopt *o);
/* The tooth logger the tooth modes drain; it is enabled (full mode) when the log starts
   and disabled when it stops. */
void ce_log_tooth(ce_log *l, ce_tlog *tl);
/* While paused (the conditional logging says no) the file stays open and no records are
   written. DEVIATION from rusEFI: its sdCardRunIteration closes the file when !shouldLog()
   and opens a new one later, so each session is a file of its own; cefi keeps one file. */
void ce_log_pause(ce_log *l, int paused);

/* Mount the card and open a new log; sets e->log_status. With a block device that
   answers CE_FAT_BUSY (ce_fat.h) this only starts: it returns 0 and the rest happens in
   ce_log_poll, which reports ON when the file is open. Returns 1 if the log is open. */
int  ce_log_start(ce_log *l, ce_engine *e, ce_blk_rd rd, ce_blk_wr wr, void *ctx);
/* Call every main-loop pass: a record every 50 ms (20 Hz), a sync every second. A busy
   card is waited for across calls; each call does only what the card lets it. */
void ce_log_poll(ce_log *l, ce_engine *e, p_u32 ms, p_u32 now_us);
/* Sync and close (before the main relay drops). Like start, it finishes in the call on
   a card that is never busy, otherwise in the ce_log_poll calls that follow. */
void ce_log_stop(ce_log *l, ce_engine *e);
/* 1 when nothing is going on and ce_log_start may be called: off, failed, or closed */
int  ce_log_idle(const ce_log *l);

P_END_DECLS

#endif /* CE_MLG_H */
