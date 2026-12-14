/* ce_sdw.h - the SD writers (universal C): log files with rusEFI's names and index file,
 * the tooth log writer (raw and CSV), and the DTC freeze frame writer, on the SD card
 * manager's file system (ce_sdm.h).
 * Translated from rusEFI firmware/hw_layer/mmc_card_util.cpp (incLogFileName),
 * hw_layer/mmc_card.cpp (prepareLogFileName, sdLoggerTooth, sdLoggerMlg, the 32 MB file
 * size), hw_layer/sd_log_file_extension.h, console/binary/tooth_logger.cpp
 * (ToothLoggerWriter: one file per burst of tooth events) and
 * controllers/modules/dtc_manager/dtc_manager.cpp (DtcManager::ThreadTask, createDirs,
 * createFile, writeMlgFile, writeCsvFile) at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Files: re_<n>.mlg, re_<n>.teeth (tooth log CSV), re_<n>.teethbin (raw composite
 * entries); n comes from index.txt on the card (10 at first, then one above the number
 * the file holds). rusEFI names a file after the RTC time when there is one; cefi has no
 * clock, so always the number. DTC freeze frames are /DTC/<iteration>/<seconds>_<P|C><code>/
 * freeze.mlg and trigger.csv (ce_dtc.h's ce_dtcm names them).
 *
 * Every function takes the file system from the manager for as long as one of its
 * operations is unfinished, and answers CE_FS_BUSY (1) while it is: call again with the
 * same arguments. CE_FS_ESTATE means the card is not mounted for the ECU (or is being
 * left: the writers' close functions still work then, and a write that was begun may be
 * finished, see ce_sdm_take). The file system is owned per client class: use one
 * ce_sdw_log at a time (the tooth writer is CE_SDO_TOOTH, so it may run beside one).
 * ce_sdw_log_close finishes an unfinished open or write first, then closes.
 */
#ifndef CE_SDW_H
#define CE_SDW_H

#include "ce_sdm.h"
#include "ce_mlg.h"

P_BEGIN_DECLS

#define CE_SDW_PREFIX     "re_"           /* RUSEFI_LOG_PREFIX */
#define CE_SDW_INDEX_FILE "index.txt"     /* LOG_INDEX_FILENAME */
#define CE_SDW_MIN_INDEX  10              /* MIN_FILE_INDEX */
#define CE_SDW_MAX_FILE   (32UL * 1024UL * 1024UL)    /* LOGGER_MAX_FILE_SIZE */
#define CE_SDW_PIECE      CE_LOG_PIECE    /* a writer's buffer: an MLG field descriptor, a piece of a record, the CSV
                                             header (113 bytes), a CSV row or the CSV comment lines */
#define CE_SDW_SYNC_EVERY 10              /* F_SYNC_FREQUENCY: log lines between syncs */

/* getSdLogFileExtension: ".mlg", ".teeth" (CSV), ".teethbin" */
const char *ce_sdw_ext(int logger_mode);

/* ---- a log file */
typedef struct ce_sdw_log {
    int st, mode, is_open, rc;
    int own;                    /* the file system client id; 0 = CE_SDO_LOG (the tooth writer sets its own) */
    int wbusy;                  /* a write answered CE_FS_BUSY: wp/wn say which */
    const unsigned char *wp;
    p_u32 wn;
    p_s32 index;                /* the number of the file */
    p_u32 got, since_sync, gen;
    ce_fs_file file;            /* the index file is read and written through s->jfile */
    unsigned char ibuf[16];
    char name[28];
} ce_sdw_log;

/* Find the next number in index.txt, write it back, create re_<n><ext>. Zero *w before
   the first call. Errors: the CE_FS_ code (rusEFI: sdLoggerFailed). */
int ce_sdw_log_open(ce_sdm *s, ce_sdw_log *w, int logger_mode);
int ce_sdw_log_write(ce_sdm *s, ce_sdw_log *w, const unsigned char *p, p_u32 n);
int ce_sdw_log_sync(ce_sdm *s, ce_sdw_log *w);
int ce_sdw_log_close(ce_sdm *s, ce_sdw_log *w);
/* 1 when n more bytes would take an MLG file past 32 MB: close it and open the next */
int ce_sdw_log_full(const ce_sdw_log *w, p_u32 n);
/* the libc atoi incLogFileName uses on the index file (saturating); 0 for text that is not a number */
p_s32 ce_sdw_atoi(const char *s);

/* ---- tooth log. The data comes from the tooth logger through these hooks. */
typedef struct ce_sdw_src {
    void *ctx;
    /* ToothLoggerHasData: something to write */
    int (*has_data)(void *ctx);
    /* The next piece of the file: >0 bytes put in buf (at most cap), 0 when there is no
       more for now (rusEFI: no tooth event for 3 s, the file is closed and the next burst
       starts another), <0 an error. first is 1 for the first piece of a file: the CSV
       writer puts its header line in it. Nothing tells the source that a file ended early (the
       card failed, the mode changed), so it must not keep a buffer of the tooth logger from one
       call to the next with ce_tlog_fetch: that would keep the big buffer. ce_tlog_lend does not. */
    int (*next)(void *ctx, unsigned char *buf, unsigned cap, int first);
} ce_sdw_src;

typedef struct ce_sdw_tooth {
    ce_sdw_log log;
    int st, first, failed;
    int n;
    unsigned char buf[CE_SDW_PIECE];    /* the CSV header line must fit (ce_tlog_csv_header) */
} ce_sdw_tooth;

/* One short step; call every pass while the logger mode is a tooth mode. Returns 1 while a
   file is being written, 0 when idle, <0 when the writer has failed (it stays failed:
   rusEFI's sdLoggerFailed). Zero *t first. */
int ce_sdw_tooth_poll(ce_sdm *s, ce_sdw_tooth *t, const ce_sdw_src *src, int logger_mode);
/* close the file (the logger mode changed, or the card is going away): 0 done, CE_FS_BUSY */
int ce_sdw_tooth_stop(ce_sdm *s, ce_sdw_tooth *t);

/* ---- DTC freeze frame: ce_dtcm (ce_dtc.h) says what to write, this does it */
typedef struct ce_sdw_dtc {
    ce_dtcm *m;
    ce_fs_file file;
    int st, ok, first;
    int err;                      /* the last CE_FS_ error of a write */
    p_u32 counter;
    char path[CE_DTCM_PATH_SIZE + 16];
    char dir[CE_DTCM_PATH_SIZE + 16];
    int i;
    int n;
    ce_mlg_rec rec;               /* the freeze frame's record */
    unsigned char buf[CE_SDW_PIECE];
} ce_sdw_dtc;

/* Zero *w, then set w->m. Each pass: when ce_dtcm_step asks for the freeze frame it makes
   the directories and writes freeze.mlg (the header and one record of the engine's
   output channels, read when they are written, as rusEFI does: ce_mlg_piece); when it asks for the tooth log it writes trigger.csv: the comment
   lines, then what src->next gives (the CSV header first, then the rows of the ring).
   Returns 1 while busy, 0 idle. */
int ce_sdw_dtc_poll(ce_sdm *s, ce_sdw_dtc *w, const ce_engine *e, const ce_sdw_src *src,
                    p_u64 now_us);

P_END_DECLS

#endif /* CE_SDW_H */
