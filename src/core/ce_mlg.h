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

P_BEGIN_DECLS

#define CE_MLG_HDR   24
#define CE_MLG_FIELD 89

/* IEEE 754 single-precision bits for a decimal string such as "0.001" or "-12.5" */
p_u32 ce_float_bits(const char *dec);
/* bytes of one record's values */
int   ce_mlg_rec_len(void);
/* i = -1: the file header; i >= 0: field descriptor i. Returns the bytes written. */
int   ce_mlg_hdr(int i, unsigned char *out);
/* one record from the output-channel block; returns its length */
int   ce_mlg_record(unsigned char *out, const unsigned char *och, unsigned counter, p_u32 t_us);

/* ---- the logger ---- */
#define CE_LOG_OFF     0
#define CE_LOG_ON      1    /* writing */
#define CE_LOG_NOCARD  2
#define CE_LOG_NOFS    3    /* no FAT32 file system on the card */
#define CE_LOG_FULL    4
#define CE_LOG_IOERR   5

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
    unsigned char buf[CE_OCH_SIZE + 8 > CE_MLG_FIELD ? CE_OCH_SIZE + 8 : CE_MLG_FIELD];
} ce_log;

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
