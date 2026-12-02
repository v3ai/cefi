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
    int state;
    unsigned counter;
    p_u32 next_ms, sync_ms;
} ce_log;

/* mount the card and open a new log; sets e->log_status */
int  ce_log_start(ce_log *l, ce_engine *e, ce_blk_rd rd, ce_blk_wr wr, void *ctx);
/* call every main-loop pass: a record every 50 ms (20 Hz), a sync every second */
void ce_log_poll(ce_log *l, ce_engine *e, p_u32 ms, p_u32 now_us);
/* sync and close (before the main relay drops) */
void ce_log_stop(ce_log *l, ce_engine *e);

P_END_DECLS

#endif /* CE_MLG_H */
