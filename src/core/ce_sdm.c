/* ce_sdm.c - the SD card manager (universal C). See ce_sdm.h.
 * Translated from rusEFI firmware/hw_layer/mmc_card.cpp (MMCmonThread, sdModeSelector,
 * sdModeSwitcher, sdModeSwitchToIdle, sdModeExecuter, sdFormat, mountMmc / unmountMmc,
 * the SdBackupState word, sdCardRequestMode, sdCardRemoveReportFiles), mmc_card_util.cpp,
 * hw_layer/past_codes_storage.cpp (sdServicePastCodes), controllers/storage_sd.cpp
 * (SettingStorageSD), the report file functions of controllers/core/error_handling.cpp
 * (errorHandlerCheckReportFiles, errorHandlerDeleteReports) and the TS_SD_* commands of
 * controllers/bench_test.cpp, at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Deviations: the thread is a state machine (rusEFI sleeps 100 ms per pass; here a pass
 * costs one short step and the 1 s waits are timestamps); the card and the USB mass
 * storage are hooks; one operation at a time on the file system (ce_sdm_take) where
 * rusEFI's FatFs is thread safe and counts its users; the crash report file text is
 * given by the caller; the logger itself (ce_mlg.c, the SD writers of ce_sdw.c) is a
 * client, not part of this file. initMmc does not mount the card when a firmware error
 * is set (and it is not a watchdog reset): not ported, cefi has no such state here, the
 * caller leaves ce_sdm_poll out (or sets cfg.enabled = 0) when it wants that. A failed
 * close of the past-codes file is sdLoggerFinalizationError in rusEFI, which latches
 * sdLoggerFinalizationFailed and stops all further mode work until reboot; here it sets
 * s->failed (ce_sdm_set_failed clears it) and the mode work goes on, because ce_fs_close
 * drops the handle on failure so nothing stays open on a card that is being switched.
 */
#include "ce_sdm.h"
#include "ce_cfg.h"
#include "p_util.h"

#define PH_BOOT    0
#define PH_CONNECT 1
#define PH_MOUNT   2
#define PH_PAST    3
#define PH_REPORT  4
#define PH_WAIT    5
#define PH_UNMOUNT 6
#define PH_RUN     7
#define PH_DEAD    8


#define SW_LEAVE  1
#define SW_WAIT   2
#define SW_UNMNT  3
#define SW_ENTER  4
#define SW_MKFS   5
#define SW_VERIFY 6
#define SW_DONE   7

#define PAST_NAME "past-codes.csv"

static const char *const mode_names[] = {"Idle", "ECU/logging", "PC/MSD", "Unmount", "Format"};
static const char *const status_names[] = {"INIT", "MOUNTED", "MOUNT_FAILED", "OPEN_FAILED",
    "SEEK_FAILED", "NOT_INSERTED", "CONNECTING", "MSD", "MMC_CONNECT_FAILED"};
/* the report files, by the name errorHandlerGetErrorName gives them */
static const char *const report_pat[] = {"*FWerror*", "*HardFault*", "*OSpanic*", "*Watchdog*"};
#define N_REPORT_PAT 4

void ce_sdm_cfg_defaults(ce_sdm_cfg *c)
{
    /* rusEFI's defaults are all zero (no card configured, log mode None); cefi's boards
       have a card and log, so the defaults are the usual board setting */
    c->enabled = 1;
    c->always_write = 0;
    c->logger_mode = CE_SDLM_MLG;
}

const char *ce_sdm_mode_name(int mode)
{
    if (mode >= 0 && mode < 5)
        return mode_names[mode];
    return "INVALID";
}

const char *ce_sdm_status_name(int status)
{
    if (status >= 0 && status < 9)
        return status_names[status];
    return "INVALID";
}

/* ---------------------------------------------------------------- backup word */

/* SdBackupState: mode, status, unsafe power-off count, 0x5A marker; one 32-bit word */
static p_u32 bk_pack(int mode, int status, int cnt, int valid)
{
    return (p_u32)(mode & 0xFF) | ((p_u32)(status & 0xFF) << 8) | ((p_u32)(cnt & 0xFF) << 16) |
           ((p_u32)(valid & 0xFF) << 24);
}

static void bk_save(ce_sdm *s)
{
    s->backup = bk_pack(s->mode, s->status, (int)((s->backup >> 16) & 0xFFu), 0x5A);
    if (s->hw.backup_save)
        s->hw.backup_save(s->hw.ctx, s->backup);
}

/* sdCardInitBackupState */
static void bk_init(ce_sdm *s)
{
    p_u32 x = s->hw.backup_load ? s->hw.backup_load(s->hw.ctx) : 0u;
    int mode = (int)(x & 0xFFu), cnt = (int)((x >> 16) & 0xFFu);

    s->backup_valid = ((x >> 24) & 0xFFu) == 0x5Au;
    if (s->backup_valid) {
        if (mode != CE_SDMODE_IDLE && mode != CE_SDMODE_UNMOUNT && cnt < 255)
            cnt++;
        s->backup = bk_pack(mode, (int)((x >> 8) & 0xFFu), cnt, 0x5A);
    } else {
        s->backup = bk_pack(CE_SDMODE_IDLE, CE_SDST_INIT, 0, 0x5A);
    }
    if (s->hw.backup_save)
        s->hw.backup_save(s->hw.ctx, s->backup);
}

p_u32 ce_sdm_backup_word(const ce_sdm *s)
{
    return s->backup;
}

int ce_sdm_unsafe_count(const ce_sdm *s)
{
    return (int)((s->backup >> 16) & 0xFFu);
}

static void set_mode(ce_sdm *s, int mode)
{
    s->mode = mode;
    bk_save(s);
}

static void set_status(ce_sdm *s, int status)
{
    s->status = status;
    bk_save(s);
}

/* ---------------------------------------------------------------- the API */

void ce_sdm_configure(ce_sdm *s, const ce_cfg *c)
{
    s->cfg.enabled = CE_B(c, isSdCardEnabled);
    s->cfg.always_write = CE_B(c, alwaysWriteSdCard);
    s->cfg.logger_mode = (int)c->sdLoggerMode;
}

void ce_sdm_init(ce_sdm *s, const ce_sdm_hw *hw, const ce_sdm_cfg *cfg)
{
    s->hw = *hw;
    s->cfg = *cfg;
    s->ph = PH_BOOT;
    s->mode = CE_SDMODE_IDLE;
    s->target = CE_SDMODE_ECU;          /* "by default we want SD card for logs" */
    s->target_req = 0;
    s->status = CE_SDST_INIT;
}

int ce_sdm_request(ce_sdm *s, int mode)
{
    if (!s->cfg.enabled)
        return -1;                      /* "SD card is not enabled in config!" */
    if (!s->present)
        return -2;                      /* "SD card is not inserted/failed to init" */
    if (s->mode != mode) {
        s->target_req = 1;
        s->target = mode;
    }
    if (mode == CE_SDMODE_IDLE)
        s->target_req = 0;
    return 0;
}

int ce_sdm_mode(const ce_sdm *s)
{
    return s->mode;
}

int ce_sdm_remove_reports(ce_sdm *s)
{
    if (s->mode != CE_SDMODE_ECU)
        return 0;                       /* "SD card should be mounted to ECU" */
    s->rm_reports = 1;
    return 1;
}

int ce_sdm_ts_command(ce_sdm *s, int cmd)
{
    switch (cmd) {
    case CE_TS_SD_MOUNT_PC:
        (void)ce_sdm_request(s, CE_SDMODE_PC);
        return 1;
    case CE_TS_SD_MOUNT_ECU:
        (void)ce_sdm_request(s, CE_SDMODE_ECU);
        return 1;
    case CE_TS_SD_UNMOUNT:
        (void)ce_sdm_request(s, CE_SDMODE_UNMOUNT);
        return 1;
    case CE_TS_SD_FORMAT:
        (void)ce_sdm_request(s, CE_SDMODE_FORMAT);
        return 1;
    case CE_TS_SD_DELETE_REPORTS:
        (void)ce_sdm_remove_reports(s);
        return 1;
    default:
        return 0;
    }
}

void ce_sdm_set_report(ce_sdm *s, const char *name, const char *text)
{
    s->report_name = name;
    s->report_text = text;
}

void ce_sdm_suppress(ce_sdm *s)
{
    s->suppressed = 1;
}

void ce_sdm_set_failed(ce_sdm *s, int failed)
{
    s->failed = failed;
}

void ce_sdm_set_past(ce_sdm *s, ce_dtc_past *past)
{
    s->past = past;
}

int ce_sdm_booting(const ce_sdm *s)
{
    return s->cfg.enabled && s->ph < PH_RUN;
}

void ce_sdm_outputs(const ce_sdm *s, ce_sdm_out *o)
{
    int a = s->hw.activity ? s->hw.activity(s->hw.ctx) : 0;

    o->sd_present = (unsigned char)(s->present ? 1 : 0);
    o->sd_error = (unsigned char)s->err;
    o->sd_formating = (unsigned char)(s->formatting ? 1 : 0);
    o->sd_mode = (unsigned char)s->mode;
    o->sd_active_wr = (unsigned char)(a == 1);
    o->sd_active_rd = (unsigned char)(a == 2);
    o->sd_status = (unsigned char)s->status;
}

int ce_sdm_ecu_ready(const ce_sdm *s)
{
    /* in the second the card stays mounted after the first mount, the tune backup restore
       and the DTC writer may use it (rusEFI's storage manager does); nothing else is
       allowed there, rusEFI's logger only runs from the card thread in ECU mode */
    if (s->ph == PH_WAIT)
        return 1;
    if (s->ph < PH_RUN)
        return 0;
    return s->mode == CE_SDMODE_ECU && s->status == CE_SDST_MOUNTED && s->sw == 0 && !s->frozen;
}

/* closing: the caller closes a file the writers still hold (the ecu_leave hook) */
static int take(ce_sdm *s, int who, ce_fs **fs, int closing)
{
    if (s->ph == PH_WAIT) {
        if (who != CE_SDO_STORE && who != CE_SDO_DTC)
            return CE_FS_ESTATE;
    } else if (s->ph == PH_UNMOUNT) {
        /* the unmount is waiting for the owner; nobody else starts, nobody at all once
           the flush has started (the owner is cleared then) */
        if (s->owner == 0 || s->owner != who)
            return CE_FS_ESTATE;
    } else if (s->ph < PH_RUN) {
        return CE_FS_ESTATE;
    } else {
        if (s->mode != CE_SDMODE_ECU || s->status != CE_SDST_MOUNTED || s->frozen)
            return CE_FS_ESTATE;
        if (s->sw != 0) {
            /* leaving ECU mode: the writers close their files and finish what they have
               going (rusEFI: sdLoggerStop before unmountMmc). New work is refused; from
               the unmount on, everything is. */
            if (s->sw != SW_LEAVE && s->sw != SW_WAIT)
                return CE_FS_ESTATE;
            if (!closing && s->owner != who)
                return CE_FS_ESTATE;
        }
    }
    if (s->owner != 0 && s->owner != who)
        return CE_FS_BUSY;
    s->owner = who;
    *fs = &s->fs;
    return CE_FS_OK;
}

int ce_sdm_take(ce_sdm *s, int who, ce_fs **fs)
{
    return take(s, who, fs, 0);
}

int ce_sdm_take_close(ce_sdm *s, int who, ce_fs **fs)
{
    return take(s, who, fs, 1);
}

void ce_sdm_give(ce_sdm *s, int who)
{
    if (s->owner == who)
        s->owner = 0;
}

/* ---------------------------------------------------------------- report files */

/* errorHandlerCheckReportFiles (del = 0: sets has_report) and errorHandlerDeleteReports
   (del = 1): through the root directory for each name pattern (rm_i). rm_st 0 opening it,
   1 reading, 2 deleting what was found. Returns 0 when all patterns are done. */
static int rep_job(ce_sdm *s, int del)
{
    ce_fs *f = &s->fs;
    int r;

    for (;;) {
        if (s->rm_i >= N_REPORT_PAT)
            return 0;
        if (s->rm_st == 0) {
            r = ce_fs_opendir(f, "");
            if (r)
                return r == CE_FS_BUSY ? r : 0;
            s->rm_st = 1;
        }
        if (s->rm_st == 1) {
            r = ce_fs_readdir(f, &s->jinfo);
            if (r == CE_FS_BUSY)
                return r;
            if (r || s->jinfo.name[0] == 0) {
                /* nothing (more) matches this pattern */
                ce_fs_closedir(f);
                s->rm_st = 0;
                s->rm_i++;
                continue;
            }
            if (!ce_fs_match(s->jinfo.name, report_pat[s->rm_i]))
                continue;
            ce_fs_closedir(f);
            if (!del) {
                s->has_report = 1;
                s->rm_st = 0;
                s->rm_i++;
                continue;
            }
            p_strlcpy(s->jname, s->jinfo.name, sizeof(s->jname));
            s->rm_st = 2;
        }
        r = ce_fs_unlink(f, s->jname);
        if (r == CE_FS_BUSY)
            return r;
        s->rm_st = 0;
        if (r)
            s->rm_i++;                  /* "failed to delete": give up on this pattern */
    }
}

/* ---------------------------------------------------------------- past codes */

/* sdServicePastCodes. past_st: 0 idle, 1 opening the file, 2 reading it, 3 closing it,
   4 loading, 5 saving: opening, 6 writing, 7 closing. A step that fails (not a close)
   keeps the work for a retry after a second. Returns 0, CE_FS_BUSY, or a close error. */
static int past_job(ce_sdm *s)
{
    ce_fs *f = &s->fs;
    int r;
    ce_dtc_past *h = s->past;

    if (s->past_st == 0) {
        if (s->past_retry && (p_u32)(s->now - s->past_retry_ms) < CE_SDM_RETRY_MS)
            return 0;
        s->jfile.mode = 0;              /* nothing else has it now: forget a handle a switch left */
        s->past_rc = 0;
        s->past_st = s->past_loaded ? 5 : 1;
        if (s->past_st == 5 && !ce_dtc_past_dirty(h, &s->past_snap))
            s->past_st = 0;
    }
    if (s->past_st == 1) {
        r = ce_fs_open(f, &s->jfile, PAST_NAME, CE_FS_READ);
        if (r == CE_FS_BUSY)
            return r;
        if (r == CE_FS_ENOENT) {
            s->past_loaded = ce_dtc_past_load(h, "", 0) ? 1 : 0;
            s->past_st = 5;
            if (!s->past_loaded || !ce_dtc_past_dirty(h, &s->past_snap))
                s->past_st = 0;
        } else if (r == CE_FS_OK) {
            s->past_got = 0;
            s->past_st = 2;
        } else {
            s->past_rc = r;
            s->past_st = 8;
        }
    }
    if (s->past_st == 2) {
        r = ce_fs_read(f, &s->jfile, (unsigned char *)s->past_csv, CE_DTC_CSV_SIZE, &s->past_got);
        if (r == CE_FS_BUSY)
            return r;
        if (r)
            s->past_rc = r;
        s->past_st = 3;
    }
    if (s->past_st == 3) {
        int complete = ce_fs_tell(&s->jfile) == ce_fs_size(&s->jfile);
        r = ce_fs_close(f, &s->jfile);
        if (r == CE_FS_BUSY)
            return r;
        if (r) {
            s->past_st = 0;
            return r;                   /* closeResult: the caller gives up */
        }
        if (s->past_rc == 0) {
            s->past_csv[s->past_got] = 0;
            s->past_loaded = (complete && ce_dtc_past_load(h, s->past_csv, s->past_got)) ? 1 : 0;
            if (!s->past_loaded)
                s->past_rc = CE_FS_EPARAM;
        }
        if (s->past_rc != 0)
            s->past_st = 8;
        else
            s->past_st = ce_dtc_past_dirty(h, &s->past_snap) ? 5 : 0;
    }
    if (s->past_st == 5) {
        s->past_len = (unsigned)ce_dtc_past_format(&s->past_snap, s->past_csv);
        s->past_st = 9;
    }
    if (s->past_st == 9) {
        r = ce_fs_open(f, &s->jfile, PAST_NAME, CE_FS_WRITE);
        if (r == CE_FS_BUSY)
            return r;
        if (r) {
            s->past_rc = r;
            s->past_st = 8;
        } else {
            s->past_st = 6;
        }
    }
    if (s->past_st == 6) {
        r = ce_fs_write(f, &s->jfile, (const unsigned char *)s->past_csv, s->past_len);
        if (r == CE_FS_BUSY)
            return r;
        if (r)
            s->past_rc = r;
        s->past_st = 7;
    }
    if (s->past_st == 7) {
        r = ce_fs_close(f, &s->jfile);
        if (r == CE_FS_BUSY)
            return r;
        if (r) {
            s->past_st = 0;
            return r;
        }
        if (s->past_rc == 0) {
            ce_dtc_past_mark_saved(h, &s->past_snap);
            s->past_st = 0;
        } else {
            s->past_st = 8;
        }
    }
    if (s->past_st == 8) {
        s->past_retry = 1;              /* keep the dirty state, no tight retries */
        s->past_retry_ms = s->now;
        s->past_st = 0;
        return 0;
    }
    if (s->past_st == 0 && s->past_rc == 0)
        s->past_retry = 0;
    return 0;
}

/* something for the past-codes job to do? */
static int past_wanted(ce_sdm *s)
{
    if (!s->past)
        return 0;
    if (s->past_st != 0)
        return 1;
    if (s->past_retry && (p_u32)(s->now - s->past_retry_ms) < CE_SDM_RETRY_MS)
        return 0;
    return !s->past_loaded || ce_dtc_past_dirty(s->past, &s->past_snap);
}

/* ---------------------------------------------------------------- the mode machine */

/* sdModeSelector */
int ce_sdm_select(int req, int usb, int ign, int always_write, int msd)
{
    if (req >= 0)
        return req;                     /* preserved until power off */
    if (!usb && !ign)
        return CE_SDMODE_UNMOUNT;       /* about to switch off */
    if (always_write)
        return CE_SDMODE_ECU;
    if (usb && msd)
        return CE_SDMODE_PC;
    return CE_SDMODE_ECU;
}

static int selector(const ce_sdm *s)
{
    return ce_sdm_select(s->target_req ? s->target : -1, s->usb, s->ign, s->cfg.always_write,
                         s->hw.msd_attach != 0);
}


/* the switch to s->target: returns CE_FS_BUSY while it goes on; 0 when finished (mode set,
   or the failure handled) */
static int switch_step(ce_sdm *s)
{
    int r;
    ce_fs *f = &s->fs;

    if (s->sw == SW_LEAVE) {
        if (s->mode == CE_SDMODE_ECU) {
            r = s->hw.ecu_leave ? s->hw.ecu_leave(s->hw.ctx) : 0;
            if (r == CE_FS_BUSY) {
                if ((p_u32)(s->now - s->wait_since) < CE_SDM_FREE_MS)
                    return r;
                /* rusEFI: f_close waits FF_FS_TIMEOUT (1 s) for the volume lock, fails with
                   FR_TIMEOUT and sdLoggerFinalizationError follows: same as a failed close */
                r = CE_FS_EIO;
            }
            if (r < 0) {
                s->failed = 1;          /* sdLoggerFinalizationError */
                s->frozen = 1;          /* a live file must not be unmounted under */
                s->sw = 0;
                return 0;
            }
            s->wait_since = s->now;
            s->sw = SW_WAIT;
        } else {
            if (s->mode == CE_SDMODE_PC && s->hw.msd_detach)
                s->hw.msd_detach(s->hw.ctx);
            s->sw = SW_ENTER;
            s->sw_ret = 0;
        }
    }
    if (s->sw == SW_WAIT) {
        if (s->owner != 0 && (p_u32)(s->now - s->wait_since) < CE_SDM_FREE_MS)
            return CE_FS_BUSY;
        s->owner = 0;                   /* forced, as rusEFI's MMC_FS_protected.close() */
        s->sw = SW_UNMNT;
    }
    if (s->sw == SW_UNMNT) {
        r = ce_fs_flush(f);
        if (r == CE_FS_BUSY)
            return r;
        ce_fs_unmount(f);
        s->err = ce_fs_fresult(r);
        set_status(s, CE_SDST_INIT);
        set_mode(s, CE_SDMODE_IDLE);
        s->sw = SW_ENTER;
        s->sw_ret = 0;
    }
    if (s->sw == SW_ENTER) {
        switch (s->target) {
        case CE_SDMODE_ECU:
            r = ce_fs_mount(f, s->hw.rd, s->hw.wr, s->hw.ctx);
            if (r == CE_FS_BUSY)
                return r;
            s->err = ce_fs_fresult(r);
            if (r == 0) {
                set_status(s, CE_SDST_MOUNTED);
                set_mode(s, CE_SDMODE_ECU);
                s->sw = 0;
                return 0;
            }
            set_status(s, CE_SDST_MOUNT_FAILED);
            s->sw_ret = 1;              /* failed to mount SD card to ECU */
            break;
        case CE_SDMODE_PC:
            if (s->hw.msd_attach)
                s->hw.msd_attach(s->hw.ctx);
            set_status(s, CE_SDST_MSD);
            set_mode(s, CE_SDMODE_PC);
            s->sw = 0;
            return 0;
        case CE_SDMODE_FORMAT:
            s->formatting = 1;
            s->err = 0;
            s->sw = SW_MKFS;
            break;
        default:                        /* IDLE, UNMOUNT: all done leaving */
            set_mode(s, s->target);
            s->sw = 0;
            return 0;
        }
    }
    if (s->sw == SW_MKFS) {
        r = ce_fs_mkfs(f, s->hw.rd, s->hw.wr, s->hw.ctx,
                       s->hw.card_sectors ? s->hw.card_sectors(s->hw.ctx) : 0u, CE_FS_FMT_ANY,
                       CE_SDM_LABEL);
        if (r == CE_FS_BUSY)
            return r;
        s->err = ce_fs_fresult(r);      /* "SD: format failed" is a warning in rusEFI */
        s->sw = r ? SW_DONE : SW_VERIFY;
    }
    if (s->sw == SW_VERIFY) {
        /* rusEFI mounts the new file system (to set the label) and unmounts it */
        r = ce_fs_mount(f, s->hw.rd, s->hw.wr, s->hw.ctx);
        if (r == CE_FS_BUSY)
            return r;
        if (r)
            s->err = ce_fs_fresult(r);
        else
            ce_fs_unmount(f);
    }
    if (s->sw >= SW_VERIFY) {            /* verified, or the format failed */
        s->formatting = 0;
        set_status(s, CE_SDST_INIT);
        set_mode(s, CE_SDMODE_FORMAT);
        s->sw = 0;
        return 0;
    }
    if (s->sw_ret) {
        /* the target was not reached: forget the request, go idle, wait a second */
        s->target = CE_SDMODE_IDLE;
        s->target_req = 0;
        s->hold = 1;
        s->hold_until = s->now + CE_SDM_RETRY_MS;
        set_mode(s, CE_SDMODE_IDLE);
        s->sw = 0;
        s->sw_ret = 0;
    }
    return 0;
}

static void run_iter(ce_sdm *s)
{
    int target, r;

    if (s->frozen)
        return;
    if (s->hold) {
        if ((p_u32)(s->now - s->hold_until) >= 0x80000000UL)
            return;
        s->hold = 0;
    }
    if (s->sw == 0 && s->owner != CE_SDO_MGR) {   /* a manager job in the middle finishes first */
        target = selector(s);
        if (target != CE_SDMODE_IDLE && s->mode != target) {
            if (s->target_req == 0)
                s->target = target;
            s->sw = SW_LEAVE;
            s->sw_ret = 0;
            s->wait_since = s->now;     /* the writers get CE_SDM_FREE_MS to close */
        }
    }
    if (s->sw != 0) {
        r = switch_step(s);
        if (r == CE_FS_BUSY)
            return;
        if (s->sw != 0 || s->frozen)
            return;
    }
    if (s->mode != CE_SDMODE_ECU || s->status != CE_SDST_MOUNTED)
        return;
    /* ECU mode: the manager's own jobs, when no writer has an operation going */
    if (s->owner == 0 || s->owner == CE_SDO_MGR) {
        if (s->rm_reports) {
            /* rm_reports 1: delete the report files, 2: errorHandlerCheckReportFiles again
               ("update"), as errorHandlerDeleteReports does, so has_report stays set when a
               file could not be deleted */
            s->owner = CE_SDO_MGR;
            r = rep_job(s, s->rm_reports == 1);
            if (r != CE_FS_BUSY) {
                s->rm_i = 0;
                s->rm_st = 0;
                if (s->rm_reports == 1) {
                    s->has_report = 0;
                    s->rm_reports = 2;
                } else {
                    s->rm_reports = 0;
                }
                s->owner = 0;
            }
            return;
        }
        if (past_wanted(s)) {
            s->owner = CE_SDO_MGR;
            r = past_job(s);
            if (r != CE_FS_BUSY) {
                s->owner = 0;
                if (r)
                    s->failed = 1;      /* sdLoggerFinalizationError("past codes close") */
            }
        }
    }
}

/* the first mount, report file and unmount; one step per call */
static void boot_iter(ce_sdm *s)
{
    int r;
    ce_fs *f = &s->fs;

    switch (s->ph) {
    case PH_BOOT:
        bk_init(s);
        set_status(s, CE_SDST_CONNECTING);
        s->ph = PH_CONNECT;
        break;
    case PH_CONNECT:
        r = s->hw.card_start ? s->hw.card_start(s->hw.ctx) : 0;
        if (r == CE_FS_BUSY)
            break;
        if (r < 0) {
            s->present = 0;
            set_status(s, CE_SDST_NOT_INSERTED);
            if (s->hw.card_stop)
                s->hw.card_stop(s->hw.ctx);
            s->ph = PH_DEAD;            /* "SD logger has died": until the next boot */
            break;
        }
        s->present = 1;
        s->ph = PH_MOUNT;
        break;
    case PH_MOUNT:
        r = ce_fs_mount(f, s->hw.rd, s->hw.wr, s->hw.ctx);
        if (r == CE_FS_BUSY)
            break;
        s->err = ce_fs_fresult(r);
        s->ph = r == 0 ? PH_PAST : PH_RUN;
        break;
    case PH_PAST:
        if (!s->past) {
            s->ph = PH_REPORT;
            break;
        }
        s->owner = CE_SDO_MGR;
        r = past_job(s);
        if (r == CE_FS_BUSY)
            break;
        s->owner = 0;
        s->ph = r ? PH_DEAD : PH_REPORT;
        break;
    case PH_REPORT:
        if (s->report_name && !s->report_done) {
            if (s->sw == 0) {
                s->sw = 1;              /* 1 opening, 2 writing, 3 closing */
                s->rm_st = 0;
            }
            if (s->sw == 1) {
                r = ce_fs_open(f, &s->jfile, s->report_name, CE_FS_WRITE);
                if (r == CE_FS_BUSY)
                    break;
                s->sw = r ? 4 : 2;
            }
            if (s->sw == 2) {
                const char *t = s->report_text ? s->report_text : "";
                p_u32 n = 0;
                while (t[n])
                    n++;
                r = ce_fs_write(f, &s->jfile, (const unsigned char *)t, n);
                if (r == CE_FS_BUSY)
                    break;
                s->sw = 3;
            }
            if (s->sw == 3) {
                r = ce_fs_close(f, &s->jfile);
                if (r == CE_FS_BUSY)
                    break;
                if (r) {
                    s->sw = 0;
                    s->ph = PH_DEAD;
                    break;
                }
            }
            s->sw = 0;
            s->report_done = 1;
            s->rm_i = 0;
            s->rm_st = 0;
            s->has_report = 0;
            break;
        }
        r = rep_job(s, 0);
        if (r == CE_FS_BUSY)
            break;
        s->rm_i = 0;
        s->rm_st = 0;
        s->boot_since = s->now;
        s->ph = PH_WAIT;
        break;
    case PH_WAIT:
        if ((p_u32)(s->now - s->boot_since) >= CE_SDM_BOOT_MS) {
            s->wait_since = s->now;
            s->ph = PH_UNMOUNT;
        }
        break;
    case PH_UNMOUNT:
        if (s->owner != 0 && s->owner != CE_SDO_MGR && (p_u32)(s->now - s->wait_since) < CE_SDM_FREE_MS)
            break;                      /* a writer still has an operation going */
        s->owner = 0;
        r = ce_fs_flush(f);
        if (r == CE_FS_BUSY)
            break;
        ce_fs_unmount(f);
        s->err = ce_fs_fresult(r);
        s->ph = PH_RUN;
        break;
    default:
        break;
    }
}

void ce_sdm_poll(ce_sdm *s, p_u32 ms, int usb, int ign)
{
    s->now = ms;
    s->usb = usb;
    s->ign = ign;
    if (!s->cfg.enabled)
        return;                         /* initMmcCard: the thread is not even started */
    if (s->ph < PH_RUN)
        boot_iter(s);
    else if (s->ph == PH_RUN)
        run_iter(s);
}

/* ---------------------------------------------------------------- tune backup */

const char *ce_sdm_store_name(int id)
{
    switch (id) {
    case CE_STORE_LTFT:          return "ltft.bin";
    case CE_STORE_SECOND_TABLES: return "second_tables.bin";
    case CE_STORE_LUA_PAGE:      return "lua_script.bin";
    default:                     return 0;
    }
}

/* The item is written / read through the manager's jfile handle: only the owner of the file
   system (CE_SDO_STORE) uses it, so nothing else is going on with it. The call takes the
   file system every time, so after a switch (the mount changed under an unfinished call:
   sto_gen differs) it gives up with CE_STO_NOT_AVAILABLE instead of carrying on with a
   stale handle. sto_st: 0 not started, 1 opening, 2 writing / reading, 3 closing; sto_op
   says which of store / load is unfinished: the other one is refused (CE_FS_BUSY) until
   then. sto_got keeps the first failure (a CE_STO_ code) and, for load, nothing else. */
static int sto_enter(ce_sdm *s, int op, ce_fs **f)
{
    int r;

    if (s->sto_st != 0 && s->sto_op != op)
        return CE_FS_BUSY;
    r = ce_sdm_take(s, CE_SDO_STORE, f);
    if (r == CE_FS_BUSY)
        return r;
    if (r || (s->sto_st != 0 && s->sto_gen != s->fs.gen)) {
        if (r == 0) {                   /* ours, but the mount is another one: drop the handle */
            s->jfile.mode = 0;
            ce_sdm_give(s, CE_SDO_STORE);
        }
        s->sto_st = 0;
        return CE_STO_NOT_AVAILABLE;
    }
    if (s->sto_st == 0) {
        s->sto_op = op;
        s->sto_gen = s->fs.gen;
        s->sto_got = CE_STO_OK;
        s->jfile.mode = 0;
        s->sto_st = 1;
    }
    return CE_FS_OK;
}

static int sto_end(ce_sdm *s)
{
    int rc = (int)s->sto_got;

    s->sto_st = 0;
    ce_sdm_give(s, CE_SDO_STORE);
    return rc;
}

int ce_sdm_store(ce_sdm *s, int id, const unsigned char *data, p_u32 size)
{
    const char *name = ce_sdm_store_name(id);
    ce_fs *f;
    int r;

    if (!name)
        return CE_STO_NOT_SUPPORTED;
    r = sto_enter(s, 1, &f);
    if (r)
        return r;
    if (s->sto_st == 1) {
        r = ce_fs_open(f, &s->jfile, name, CE_FS_WRITE);
        if (r == CE_FS_BUSY)
            return r;
        if (r) {
            s->err = ce_fs_fresult(r);
            s->sto_got = CE_STO_FAILED;
            return sto_end(s);
        }
        s->sto_st = 2;
    }
    if (s->sto_st == 2) {
        r = ce_fs_write(f, &s->jfile, data, size);
        if (r == CE_FS_BUSY)
            return r;
        if (r)
            s->sto_got = CE_STO_FAILED;
        s->sto_st = 3;
    }
    /* f_close also syncs: a failure here means the data is not on the card */
    r = ce_fs_close(f, &s->jfile);
    if (r == CE_FS_BUSY)
        return r;
    if (r)
        s->sto_got = CE_STO_FAILED;
    return sto_end(s);
}

int ce_sdm_load(ce_sdm *s, int id, unsigned char *data, p_u32 size)
{
    const char *name = ce_sdm_store_name(id);
    ce_fs *f;
    int r;
    p_u32 got = 0;

    if (!name)
        return CE_STO_NOT_SUPPORTED;
    r = sto_enter(s, 2, &f);
    if (r)
        return r;
    if (s->sto_st == 1) {
        r = ce_fs_open(f, &s->jfile, name, CE_FS_READ);
        if (r == CE_FS_BUSY)
            return r;
        if (r) {
            s->sto_got = CE_STO_NOT_FOUND;
            return sto_end(s);
        }
        s->sto_st = 2;
    }
    if (s->sto_st == 2) {
        r = ce_fs_read(f, &s->jfile, data, size, &got);
        if (r == CE_FS_BUSY)
            return r;
        s->sto_got = (r == 0 && got == size) ? CE_STO_OK : CE_STO_FAILED;
        s->sto_st = 3;
    }
    r = ce_fs_close(f, &s->jfile);
    if (r == CE_FS_BUSY)
        return r;
    return sto_end(s);
}
