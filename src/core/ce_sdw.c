/* ce_sdw.c - the SD writers: log files, tooth log, DTC freeze frame (universal C).
 * See ce_sdw.h. Translated from rusEFI hw_layer/mmc_card_util.cpp (incLogFileName),
 * hw_layer/mmc_card.cpp, hw_layer/sd_log_file_extension.h, console/binary/tooth_logger.cpp
 * (ToothLoggerWriter) and controllers/modules/dtc_manager/dtc_manager.cpp at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * Deviations: file names carry the index, never the RTC time (cefi has none); a log file
 * is not pre-allocated with f_expand (ce_fs has no such call): it grows cluster by
 * cluster and is synced every CE_SDW_SYNC_EVERY lines by the caller, so a power cut can
 * lose the clusters after the last sync; the DTC iteration directory number is the one
 * the caller gives ce_dtcm (rusEFI keeps 0, "TODO: scan FS for older items").
 */
#include "ce_sdw.h"
#include "p_util.h"

#define ATOI_ERR 311223344L             /* rusefi::stringutil::ATOI_ERROR_CODE (magnitude) */

const char *ce_sdw_ext(int logger_mode)
{
    switch (logger_mode) {
    case CE_SDLM_TOOTH_BIN: return ".teethbin";
    case CE_SDLM_TOOTH_CSV: return ".teeth";
    default:                return ".mlg";
    }
}

/* The libc atoi that incLogFileName calls (rusefi::stringutil has no atoi; safe_atoi is not
   used there): any number of leading blanks (isspace of the C locale), an optional sign,
   digits; what follows is ignored; no digits is 0. Deviation: a number past the int range
   saturates (libc atoi: undefined). */
p_s32 ce_sdw_atoi(const char *str)
{
    int neg = 0;
    p_u32 v = 0;

    if (!str)
        return 0;
    while (*str == ' ' || *str == '\t' || *str == '\n' || *str == '\r' || *str == '\f' ||
           *str == '\v')
        str++;
    if (*str == '+' || *str == '-') {
        neg = *str == '-';
        str++;
    }
    while (*str >= '0' && *str <= '9') {
        p_u32 d = (p_u32)(*str - '0');
        if (v > 214748364UL || (v == 214748364UL && d > (neg ? 8u : 7u)))
            v = neg ? 0x80000000UL : 0x7FFFFFFFUL;
        else
            v = v * 10u + d;
        str++;
    }
    if (neg)
        return v == 0x80000000UL ? (p_s32)(-2147483647L - 1L) : -(p_s32)v;
    return (p_s32)v;
}

/* decimal text of a non-negative number; returns the length */
static int itoa10(unsigned char *out, p_s32 v)
{
    unsigned char tmp[12];
    int n = 0, i;
    p_u32 u = v < 0 ? 0u : (p_u32)v;

    do {
        tmp[n++] = (unsigned char)('0' + (int)(u % 10u));
        u /= 10u;
    } while (u);
    for (i = 0; i < n; i++)
        out[i] = tmp[n - 1 - i];
    return n;
}

/* ---------------------------------------------------------------- log file */

/* the file system client id of this object: the tooth writer has its own, so the two never
   share an owner (the file system is owned per client) */
static int own(const ce_sdw_log *w)
{
    return w->own ? w->own : CE_SDO_LOG;
}

static int log_fail(ce_sdm *s, ce_sdw_log *w, int r)
{
    w->st = 0;
    s->err = ce_fs_fresult(r);
    ce_sdm_give(s, own(w));
    return r;
}

/* st: 1 opening index.txt, 2 reading it, 3 closing it, 5 opening it for writing, 6 writing
   the number, 7 closing it, 8 the name, 9 creating the log file */
int ce_sdw_log_open(ce_sdm *s, ce_sdw_log *w, int logger_mode)
{
    ce_fs *f;
    int r, n, i;

    if (w->st == 0 && w->is_open && w->file.gen != s->fs.gen) {
        w->is_open = 0;                 /* a file of an old mount: gone (nothing more to close) */
        w->file.mode = 0;
        w->wbusy = 0;
    }
    if (w->st == 0 && w->is_open)
        return CE_FS_EEXIST;
    /* every call takes the file system, also the continuation of a busy one: a switch may
       have taken it away in between (then the work is dropped) */
    r = ce_sdm_take(s, own(w), &f);
    if (r) {
        if (r == CE_FS_ESTATE)
            w->st = 0;
        return r;
    }
    if (w->st == 0) {
        w->mode = logger_mode;
        w->rc = 0;
        w->gen = s->fs.gen;
        s->jfile.mode = 0;              /* the shared handle: ours now, forget one a switch left */
        w->st = 1;
    } else if (w->gen != s->fs.gen) {
        w->st = 0;                      /* another mount: the steps so far are void */
        s->jfile.mode = 0;
        w->file.mode = 0;
        ce_sdm_give(s, own(w));
        return CE_FS_ESTATE;
    }
    if (w->st == 1) {
        r = ce_fs_open(f, &s->jfile, CE_SDW_INDEX_FILE, CE_FS_READ);
        if (r == CE_FS_BUSY)
            return r;
        if (r == 0) {
            w->st = 2;
        } else {
            w->index = CE_SDW_MIN_INDEX;   /* no index file: an empty card (or an error) */
            w->st = 5;
        }
    }
    if (w->st == 2) {
        r = ce_fs_read(f, &s->jfile, w->ibuf, 10, &w->got);
        if (r == CE_FS_BUSY)
            return r;
        if (r) {
            w->index = CE_SDW_MIN_INDEX;
        } else {
            p_s32 v;
            w->ibuf[w->got] = 0;
            v = ce_sdw_atoi((const char *)w->ibuf);
            if (v < CE_SDW_MIN_INDEX)
                v = CE_SDW_MIN_INDEX;      /* maxI(MIN_FILE_INDEX, atoi(data)) */
            if (v == ATOI_ERR)
                w->index = CE_SDW_MIN_INDEX;    /* absI(logFileIndex) == ATOI_ERROR_CODE */
            else if (v == 2147483647L)
                w->index = CE_SDW_MIN_INDEX;   /* deviation: rusEFI's ++ would overflow; wrap
                                                  to the first number, as for a bad index file
                                                  (staying at INT_MAX would truncate the one
                                                  re_2147483647 file on every later open) */
            else
                w->index = v + 1;          /* the next file uses the next number */
        }
        w->st = 3;
    }
    if (w->st == 3) {
        r = ce_fs_close(f, &s->jfile);
        if (r == CE_FS_BUSY)
            return r;
        if (r)
            return log_fail(s, w, r);
        w->st = 5;
    }
    if (w->st == 5) {
        r = ce_fs_open(f, &s->jfile, CE_SDW_INDEX_FILE, CE_FS_WRITE);
        if (r == CE_FS_BUSY)
            return r;
        if (r) {
            w->rc = r;
            w->st = 8;
        } else {
            w->st = 6;
        }
    }
    if (w->st == 6) {
        n = itoa10(w->ibuf, w->index);
        r = ce_fs_write(f, &s->jfile, w->ibuf, (p_u32)n);
        if (r == CE_FS_BUSY)
            return r;
        if (r)
            w->rc = r;
        w->st = 7;
    }
    if (w->st == 7) {
        r = ce_fs_close(f, &s->jfile);
        if (r == CE_FS_BUSY)
            return r;
        if (r)
            return log_fail(s, w, r);
        w->st = 8;
    }
    if (w->st == 8) {
        const char *ext;
        if (w->rc)
            return log_fail(s, w, w->rc);   /* the index could not be saved: no log */
        n = 0;
        for (i = 0; CE_SDW_PREFIX[i]; i++)
            w->name[n++] = CE_SDW_PREFIX[i];
        {
            unsigned char num[12];
            int k = itoa10(num, w->index);
            for (i = 0; i < k; i++)
                w->name[n++] = (char)num[i];
        }
        ext = ce_sdw_ext(w->mode);
        for (i = 0; ext[i]; i++)
            w->name[n++] = ext[i];
        w->name[n] = 0;
        w->st = 9;
    }
    r = ce_fs_open(f, &w->file, w->name, CE_FS_WRITE);
    if (r == CE_FS_BUSY)
        return r;
    if (r) {
        return log_fail(s, w, r);       /* "log file create" */
    }
    w->is_open = 1;
    w->since_sync = 0;
    w->st = 0;
    ce_sdm_give(s, own(w));
    return CE_FS_OK;
}

/* A write or sync on a handle of an old mount (the file system says ESTATE although the
   manager let us in): the file is gone, drop it so the caller can open a new one. */
static void drop_stale(ce_sdw_log *w)
{
    w->is_open = 0;
    w->file.mode = 0;
    w->wbusy = 0;
}

int ce_sdw_log_write(ce_sdm *s, ce_sdw_log *w, const unsigned char *p, p_u32 n)
{
    ce_fs *f;
    int r;

    if (!w->is_open)
        return CE_FS_ESTATE;
    r = ce_sdm_take(s, own(w), &f);
    if (r) {
        if (r == CE_FS_ESTATE)
            w->wbusy = 0;               /* the card is gone: a pending write is void */
        return r;
    }
    r = ce_fs_write(f, &w->file, p, n);
    if (r == CE_FS_BUSY) {
        w->wbusy = 1;                   /* the close finishes it before it closes */
        w->wp = p;
        w->wn = n;
    } else {
        w->wbusy = 0;
        if (r == CE_FS_ESTATE)
            drop_stale(w);
        ce_sdm_give(s, own(w));
    }
    return r;
}

int ce_sdw_log_sync(ce_sdm *s, ce_sdw_log *w)
{
    ce_fs *f;
    int r;

    if (!w->is_open)
        return CE_FS_ESTATE;
    r = ce_sdm_take(s, own(w), &f);
    if (r)
        return r;
    r = ce_fs_sync(f, &w->file);
    if (r != CE_FS_BUSY) {
        if (r == CE_FS_ESTATE)
            drop_stale(w);
        ce_sdm_give(s, own(w));
    }
    return r;
}

/* Finishes what is going on first (an unfinished open: the file is created and then
   closed; an unfinished write), so the file system never gets a second operation while
   one is busy and the manager's leave never ends with a writer in the middle of one. */
int ce_sdw_log_close(ce_sdm *s, ce_sdw_log *w)
{
    ce_fs *f;
    int r;

    if (w->st != 0) {
        r = ce_sdw_log_open(s, w, w->mode);
        if (r == CE_FS_BUSY)
            return r;
        /* opened (closed below), failed or void (nothing open) */
    }
    if (w->is_open && w->wbusy) {
        r = ce_sdw_log_write(s, w, w->wp, w->wn);
        if (r == CE_FS_BUSY)
            return r;
        w->wbusy = 0;                   /* done, failed or void */
    }
    if (!w->is_open)
        return CE_FS_OK;
    r = ce_sdm_take_close(s, own(w), &f);
    if (r) {
        if (r == CE_FS_ESTATE) {
            /* the card went away: nothing can be written any more */
            w->is_open = 0;
            w->file.mode = 0;
        }
        return r;
    }
    r = ce_fs_close(f, &w->file);
    if (r != CE_FS_BUSY) {
        w->is_open = 0;
        ce_sdm_give(s, own(w));
    }
    return r;
}

int ce_sdw_log_full(const ce_sdw_log *w, p_u32 n)
{
    if (w->mode != CE_SDLM_MLG || !w->is_open)
        return 0;
    return ce_fs_size(&w->file) + n > CE_SDW_MAX_FILE;
}

/* ---------------------------------------------------------------- tooth log */

/* st: 0 waiting for data, 1 creating the file, 2 getting a piece, 3 writing it, 4 closing */
int ce_sdw_tooth_poll(ce_sdm *s, ce_sdw_tooth *t, const ce_sdw_src *src, int logger_mode)
{
    int r;

    t->log.own = CE_SDO_TOOTH;
    if (t->failed)
        return -1;
    for (;;) {
        if (t->st == 0) {
            if (!src->has_data || !src->has_data(src->ctx))
                return 0;               /* nothing to log: wait for tooth data */
            t->st = 1;
        }
        if (t->st == 1) {
            r = ce_sdw_log_open(s, &t->log, logger_mode);
            if (r == CE_FS_BUSY)
                return 1;
            if (r == CE_FS_ESTATE)
                return 0;
            if (r) {
                t->failed = 1;
                return -1;
            }
            t->first = 1;
            t->st = 2;
        }
        if (t->st == 2) {
            t->n = src->next(src->ctx, t->buf, (unsigned)sizeof(t->buf), t->first);
            if (t->n < 0)
                t->failed = 1;          /* closed below, then reported */
            if (t->n <= 0) {
                t->st = 4;
            } else {
                t->st = 3;
            }
        }
        if (t->st == 3) {
            r = ce_sdw_log_write(s, &t->log, t->buf, (p_u32)t->n);
            if (r == CE_FS_BUSY)
                return 1;
            if (r == CE_FS_ESTATE) {
                if (!t->log.is_open)
                    t->st = 0;          /* the file is gone with its mount: the next burst opens a new one */
                return 1;
            }
            if (r) {
                t->failed = 1;
                t->st = 4;
            } else {
                t->first = 0;
                t->st = 2;
                return 1;               /* one piece a pass */
            }
        }
        if (t->st == 4) {
            r = ce_sdw_log_close(s, &t->log);
            if (r == CE_FS_BUSY)
                return 1;
            t->st = 0;                  /* the next burst makes a new file */
            if (t->failed)
                return -1;
            return 0;
        }
    }
}

int ce_sdw_tooth_stop(ce_sdm *s, ce_sdw_tooth *t)
{
    int r;

    t->log.own = CE_SDO_TOOTH;
    /* an unfinished open or write goes on until it is done, then the file is closed: the
       fs is never given two operations at once, and ownership ends with the close */
    if (t->st == 1) {
        r = ce_sdw_log_open(s, &t->log, t->log.mode);
        if (r == CE_FS_BUSY)
            return r;
        t->st = 0;                      /* opened (closed below) or failed (nothing open) */
    } else if (t->st == 3) {
        r = ce_sdw_log_write(s, &t->log, t->buf, (p_u32)t->n);
        if (r == CE_FS_BUSY)
            return r;
        t->st = 4;
    }
    if (t->st == 4 || t->log.is_open) {
        r = ce_sdw_log_close(s, &t->log);
        if (r == CE_FS_BUSY)
            return r;
    }
    t->st = 0;
    return CE_FS_OK;
}

/* ---------------------------------------------------------------- DTC freeze frame */

#define DW_MKDIR1  1
#define DW_MKDIR2  2
#define DW_MKDIR3  3
#define DW_MLG_OPEN 4
#define DW_MLG_HDR  5
#define DW_MLG_REC  6
#define DW_MLG_CLOSE 7
#define DW_MLG_WR   8
#define DW_CSV_OPEN 10
#define DW_CSV_COMMENT 11
#define DW_CSV_DATA 12
#define DW_CSV_CLOSE 13

/* the directory path cut after its n-th slash (n = 2: "/DTC", 3: "/DTC/0001") */
static void cut_dir(char *out, const char *dir, int nth)
{
    int i = 0, slashes = 0;

    while (dir[i]) {
        if (dir[i] == '/') {
            slashes++;
            if (slashes == nth + 1)
                break;
        }
        out[i] = dir[i];
        i++;
    }
    out[i] = 0;
}

/* Write the freeze frame's record to its end, a piece at a time (n == 0: the next piece is to be
   made; a write that answered busy is repeated with the same bytes). The channels are read once
   a call, when a piece needs them, so a card that keeps the record waiting gets the rest of it
   from a later pass: MLG::writeSdBlock too reads each field as it writes it. */
static int dtc_record(ce_fs *f, ce_sdw_dtc *w, const ce_engine *e)
{
    unsigned char och[CE_OCH_SIZE];
    int r, have = 0;

    for (;;) {
        if (w->n == 0) {
            if (!have)
                ce_engine_och(e, och);
            have = 1;
            w->n = ce_mlg_piece(&w->rec, w->buf, (int)sizeof(w->buf), och);
            if (w->n == 0)
                return CE_FS_OK;
        }
        r = ce_fs_write(f, &w->file, w->buf, (p_u32)w->n);
        if (r)
            return r;
        w->n = 0;
    }
}

int ce_sdw_dtc_poll(ce_sdm *s, ce_sdw_dtc *w, const ce_engine *e, const ce_sdw_src *src,
                    p_u64 now_us)
{
    ce_fs *f;
    int r, n, act;

    if (w->st == 0) {
        act = ce_dtcm_step(w->m, now_us);
        if (act == CE_DTCM_WRITE_MLG) {
            w->ok = 1;
            w->st = DW_MKDIR1;
        } else if (act == CE_DTCM_WRITE_CSV) {
            w->ok = 1;
            w->first = 1;
            w->st = DW_CSV_OPEN;
        } else {
            return 0;
        }
        (void)ce_dtcm_dir(w->m, w->dir, sizeof(w->dir));
    }
    r = ce_sdm_take(s, CE_SDO_DTC, &f);
    if (r == CE_FS_BUSY)
        return 1;
    if (r) {
        /* the card is not mounted (FsGuard: failed to lock FS): this event is lost */
        if (w->st >= DW_CSV_OPEN) {
            w->file.mode = 0;
            ce_dtcm_csv_done(w->m);
        } else {
            w->file.mode = 0;
            ce_dtcm_mlg_done(w->m, now_us);
        }
        w->st = 0;
        return 0;
    }
    if (w->st == DW_MKDIR1) {
        cut_dir(w->path, w->dir, 1);        /* "/DTC" */
        r = ce_fs_mkdir(f, w->path);
        if (r == CE_FS_BUSY)
            return 1;
        if (r)
            w->ok = 0;
        w->st = w->ok ? DW_MKDIR2 : DW_MLG_CLOSE + 100;
    }
    if (w->st == DW_MKDIR2) {
        cut_dir(w->path, w->dir, 2);        /* "/DTC/0001" */
        r = ce_fs_mkdir(f, w->path);
        if (r == CE_FS_BUSY)
            return 1;
        if (r)
            w->ok = 0;
        w->st = w->ok ? DW_MKDIR3 : DW_MLG_CLOSE + 100;
    }
    if (w->st == DW_MKDIR3) {
        r = ce_fs_mkdir(f, w->dir);         /* "/DTC/0001/00012_P0300/" */
        if (r == CE_FS_BUSY)
            return 1;
        if (r)
            w->ok = 0;
        w->st = w->ok ? DW_MLG_OPEN : DW_MLG_CLOSE + 100;
    }
    if (w->st == DW_MLG_OPEN) {
        (void)ce_dtcm_file(w->m, 0, w->path, sizeof(w->path));
        r = ce_fs_open(f, &w->file, w->path, CE_FS_WRITE);
        if (r == CE_FS_BUSY)
            return 1;
        if (r) {
            w->ok = 0;
            w->st = DW_MLG_CLOSE + 100;
        } else {
            w->i = -1;
            w->st = DW_MLG_HDR;
        }
    }
    if (w->st == DW_MLG_HDR) {
        /* MLG::writeFileHeader: the 24 byte header, then one descriptor per field */
        while (w->i < ce_och_nfields) {
            n = ce_mlg_hdr(w->i, w->buf);
            r = ce_fs_write(f, &w->file, w->buf, (p_u32)n);
            if (r == CE_FS_BUSY)
                return 1;
            if (r) {
                w->ok = 0;
                break;
            }
            w->i++;
        }
        w->st = w->ok ? DW_MLG_REC : DW_MLG_CLOSE;
    }
    if (w->st == DW_MLG_REC) {
        /* MLG::writeSdBlock: one record of the engine as it is now */
        ce_mlg_rec_begin(&w->rec, 0u, (p_u32)(now_us & 0xFFFFFFFFu));
        w->n = 0;
        w->st = DW_MLG_WR;
    }
    if (w->st == DW_MLG_WR) {
        r = dtc_record(f, w, e);
        if (r == CE_FS_BUSY)
            return 1;
        if (r)
            w->ok = 0;
        w->st = DW_MLG_CLOSE;
    }
    if (w->st == DW_MLG_CLOSE) {
        r = ce_fs_close(f, &w->file);
        if (r == CE_FS_BUSY)
            return 1;
        w->st = DW_MLG_CLOSE + 100;
    }
    if (w->st == DW_MLG_CLOSE + 100) {
        ce_sdm_give(s, CE_SDO_DTC);
        w->st = 0;
        ce_dtcm_mlg_done(w->m, now_us);     /* then it waits for the tooth ring */
        return 0;
    }
    if (w->st == DW_CSV_OPEN) {
        (void)ce_dtcm_file(w->m, 1, w->path, sizeof(w->path));
        r = ce_fs_open(f, &w->file, w->path, CE_FS_WRITE);
        if (r == CE_FS_BUSY)
            return 1;
        if (r) {
            w->ok = 0;
            w->st = DW_CSV_CLOSE + 100;
        } else {
            w->st = DW_CSV_COMMENT;
        }
    }
    if (w->st == DW_CSV_COMMENT) {
        n = (int)ce_dtcm_csv_comment(w->m, (char *)w->buf, sizeof(w->buf));
        r = ce_fs_write(f, &w->file, w->buf, (p_u32)n);
        if (r == CE_FS_BUSY)
            return 1;
        if (r)
            w->ok = 0;
        w->st = w->ok ? DW_CSV_DATA : DW_CSV_CLOSE;
        w->n = 0;
    }
    if (w->st == DW_CSV_DATA) {
        /* writeCsvCircular: the header, then the ring, oldest first (the source's job) */
        for (;;) {
            if (w->n == 0) {
                w->n = src->next(src->ctx, w->buf, (unsigned)sizeof(w->buf), w->first);
                if (w->n <= 0) {
                    if (w->n < 0)
                        w->ok = 0;
                    w->n = 0;
                    break;
                }
            }
            r = ce_fs_write(f, &w->file, w->buf, (p_u32)w->n);
            if (r == CE_FS_BUSY)
                return 1;
            w->n = 0;
            w->first = 0;
            if (r) {
                w->ok = 0;
                break;
            }
        }
        w->st = DW_CSV_CLOSE;
    }
    if (w->st == DW_CSV_CLOSE) {
        r = ce_fs_close(f, &w->file);
        if (r == CE_FS_BUSY)
            return 1;
        w->st = DW_CSV_CLOSE + 100;
    }
    ce_sdm_give(s, CE_SDO_DTC);
    w->st = 0;
    ce_dtcm_csv_done(w->m);
    return 0;
}
