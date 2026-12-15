/* ce_sdm.h - the SD card manager (universal C): card modes, mount, unmount, format,
 * delete reports, past codes, tune backup files, and the arbitration of the file system
 * between the SD writers (log, DTC freeze frame, tune backup, wideband update).
 * Translated from rusEFI firmware/hw_layer/mmc_card.cpp, mmc_card.h, mmc_card_util.cpp,
 * sd_card_access.h, hw_layer/past_codes_storage.cpp, controllers/storage_sd.cpp and the
 * TS_SD_* commands of controllers/bench_test.cpp at 4185dc5, (C) rusEFI contributors,
 * GPL v3. rusEFI's SD thread (MMCmonThread) is a state machine here, called from the main
 * loop: ce_sdm_poll does one short step per call and never waits for the card; the file
 * system under it (ce_fs.h) is split-phase.
 *
 * Modes (SD_MODE): IDLE (nothing wanted), ECU (mounted for the logger), PC (handed to the
 * USB mass storage), UNMOUNT, FORMAT. The mode is picked as rusEFI does (sdModeSelector):
 * a request from TunerStudio (ce_sdm_ts_command) or the console (ce_sdm_request) wins and
 * is kept until power off; else UNMOUNT when neither USB nor ignition is there (power is
 * about to go), ECU when always_write is set, PC when USB is connected, else ECU. Every
 * change goes through IDLE: the writers are told to close their files (hooks.ecu_leave),
 * the file system is unmounted, then the new mode is entered.
 *
 * The platform provides the card (ce_sdm_hw): the two sector callbacks of ce_fat.h (they
 * may answer CE_FAT_BUSY), card_start (the card initialisation sequence, also may be
 * busy), the sector count for a format, and for PC mode attach / detach of the USB mass
 * storage class. rusEFI's backup-RAM word that counts power-offs while mounted is two
 * optional hooks.
 *
 * Writers share one file system and may not run two operations at once: a writer calls
 * ce_sdm_take before it starts a ce_fs operation and ce_sdm_give when the operation has
 * finished (not busy). Files can stay open between operations.
 */
#ifndef CE_SDM_H
#define CE_SDM_H

#include "ce_fs.h"
#include "ce_dtc.h"

P_BEGIN_DECLS

/* SD_MODE (mmc_card.h) */
#define CE_SDMODE_IDLE    0
#define CE_SDMODE_ECU     1
#define CE_SDMODE_PC      2
#define CE_SDMODE_UNMOUNT 3
#define CE_SDMODE_FORMAT  4

/* SD_STATUS (mmc_card.cpp) */
#define CE_SDST_INIT          0
#define CE_SDST_MOUNTED       1
#define CE_SDST_MOUNT_FAILED  2
#define CE_SDST_OPEN_FAILED   3
#define CE_SDST_SEEK_FAILED   4
#define CE_SDST_NOT_INSERTED  5
#define CE_SDST_CONNECTING    6
#define CE_SDST_MSD           7
#define CE_SDST_MMC_FAILED    8

/* SDLoggerMode (rusefi_enums.h) */
#define CE_SDLM_NONE       0
#define CE_SDLM_MLG        1
#define CE_SDLM_TOOTH_BIN  2
#define CE_SDLM_TOOTH_CSV  3
#define CE_SDLM_DTC        4

/* TunerStudio's bench commands (TS_SD_*, "ts_14_command" of rusEFI) */
#define CE_TS_SD_MOUNT_PC        0x17
#define CE_TS_SD_MOUNT_ECU       0x18
#define CE_TS_SD_UNMOUNT         0x19
#define CE_TS_SD_FORMAT          0x1A
#define CE_TS_SD_DELETE_REPORTS  0x1B

/* the clients of the file system (ce_sdm_take) */
#define CE_SDO_LOG    1          /* the log writer */
#define CE_SDO_DTC    2          /* the DTC freeze frame writer */
#define CE_SDO_STORE  3          /* tune backup (storage_sd) */
#define CE_SDO_WBO    4          /* wideband update from a file */
#define CE_SDO_TOOTH  6          /* the tooth log writer */
#define CE_SDO_USER   5          /* anything else */
#define CE_SDO_MGR    8          /* the manager's own jobs */

#define CE_SDM_LABEL     "rusEFI logs"   /* SD_CARD_LABEL */
#define CE_SDM_BOOT_MS   1000u           /* "give some time for storage manager to load settings" */
#define CE_SDM_RETRY_MS  1000u           /* wait after a failed switch, a failed past-codes save */
#define CE_SDM_FREE_MS   1000u           /* wait for the writers before the unmount is forced */

/* The settings. rusEFI fields: isSdCardEnabled (and an SPI device and CS pin, or SDIO),
   alwaysWriteSdCard, sdLoggerMode. */
typedef struct ce_sdm_cfg {
    int enabled;
    int always_write;
    int logger_mode;             /* CE_SDLM_*, kept for the writers: ce_sdm_cfg is the one place */
} ce_sdm_cfg;
void ce_sdm_cfg_defaults(ce_sdm_cfg *c);

/* what the platform provides; unused hooks may be NULL */
typedef struct ce_sdm_hw {
    void *ctx;
    ce_blk_rd rd;
    ce_blk_wr wr;
    /* initialise the card (initializeMmcBlockDevice + blkConnect): 0 done, CE_FAT_BUSY, <0 no card */
    int (*card_start)(void *ctx);
    void (*card_stop)(void *ctx);                    /* deinitMmc */
    p_u32 (*card_sectors)(void *ctx);                /* capacity, for a format */
    void (*msd_attach)(void *ctx);                   /* attachMsdSdCard: the PC gets the card */
    void (*msd_detach)(void *ctx);                   /* deattachMsdSdCard */
    /* the writers close their files (ce_sdw_log_close, ce_sdw_tooth_stop, which work while
       the card is being left) and finish what they have going: 0 all closed and nothing
       going on, CE_FAT_BUSY (called again every pass, for at most CE_SDM_FREE_MS for an
       owner that is not done: after that the leave counts as failed, like rusEFI's FR_TIMEOUT from f_close), <0 a file could not be closed (the manager then stops, as
       rusEFI does after sdLoggerFinalizationError). It must not return 0 while a writer
       is in the middle of an operation. */
    int (*ecu_leave)(void *ctx);
    /* a hook that returns 0 (card idle), 1 (writing) or 2 (reading), for sd_active_wr / _rd */
    int (*activity)(void *ctx);
    p_u32 (*backup_load)(void *ctx);                 /* the battery-backed word, or NULL */
    void (*backup_save)(void *ctx, p_u32 v);
} ce_sdm_hw;

/* the output channels this module publishes */
typedef struct ce_sdm_out {
    unsigned char sd_present;
    unsigned char sd_error;         /* a FatFs FRESULT of the last mount / unmount / format / open */
    unsigned char sd_formating;
    unsigned char sd_mode;          /* sdCardMode: CE_SDMODE_* */
    unsigned char sd_active_wr, sd_active_rd;
    unsigned char sd_status;        /* the SD_STATUS, for the console */
} ce_sdm_out;

typedef struct ce_sdm {
    ce_sdm_hw hw;
    ce_sdm_cfg cfg;
    ce_fs fs;
    /* inputs, set by the main loop */
    int usb, ign;                   /* the USB cable is in; the ignition voltage is there */
    /* state */
    int ph, sw, sw_ret, mode, target, target_req, status;
    int present, formatting, err;
    int owner, frozen, failed, suppressed;
    p_u32 hold_until, wait_since, boot_since, now;
    int hold, waiting;
    /* backup word (mmc_card.cpp: SdBackupState) */
    p_u32 backup;
    int backup_valid;
    /* jobs */
    int rm_reports, rm_st, rm_i;
    int has_report;
    const char *report_name, *report_text;   /* a crash report to write at boot (the caller keeps them) */
    int report_done;
    ce_dtc_past *past;              /* the history to keep in past-codes.csv, or NULL */
    int past_loaded, past_retry, past_st, past_rc;
    p_u32 past_retry_ms;
    unsigned past_len;
    p_u32 past_got;
    ce_dtc_past past_snap;
    char past_csv[CE_DTC_CSV_SIZE + 1];
    ce_fs_file jfile;               /* the one shared handle: the manager's jobs, the tune backup and
                                       the log index file; only the owner of the file system uses it */
    ce_fs_info jinfo;
    /* tune backup */
    int sto_st, sto_op;
    p_u32 sto_got, sto_gen;
    /* scratch for names */
    char jname[CE_FS_NAME + 1];
} ce_sdm;

/* Zero *s first. Starts the card thread's work: the first ce_sdm_poll connects the card. */
/* the manager's three settings are the tune's (area log: isSdCardEnabled, alwaysWriteSdCard, sdLoggerMode); this copies them
   into the cache in s->cfg, which the manager and the writers read (a derived cache: call it again when the tune changed) */
struct ce_cfg;
void ce_sdm_configure(ce_sdm *s, const struct ce_cfg *c);
void ce_sdm_init(ce_sdm *s, const ce_sdm_hw *hw, const ce_sdm_cfg *cfg);
/* Every main-loop pass. ms: the millisecond clock. usb, ign: see the struct. */
void ce_sdm_poll(ce_sdm *s, p_u32 ms, int usb, int ign);

/* rusEFI's sdModeSelector by itself: the mode the card should be in (CE_SDMODE_*). req: the
   mode asked for from TunerStudio or the console, -1 none; usb: the cable is in; ign: there is
   ignition voltage; always_write: alwaysWriteSdCard; msd: the board can hand the card to USB. */
int  ce_sdm_select(int req, int usb, int ign, int always_write, int msd);
/* rusEFI: sdCardRequestMode. 0 accepted, -1 SD card not enabled, -2 no card */
int  ce_sdm_request(ce_sdm *s, int mode);
/* rusEFI: sdCardGetCurrentMode */
int  ce_sdm_mode(const ce_sdm *s);
/* rusEFI: sdCardRemoveReportFiles (only in ECU mode); 1 when it will be done */
int  ce_sdm_remove_reports(ce_sdm *s);
/* TunerStudio command byte of the "ts_14_command" group: TS_SD_*; 1 when it was one */
int  ce_sdm_ts_command(ce_sdm *s, int cmd);
/* a crash report file to write on the first mount (errorHandlerWriteReportFile) */
void ce_sdm_set_report(ce_sdm *s, const char *name, const char *text);
/* rusEFI's sdsuppresslogging console command, and the writers' failure flag */
void ce_sdm_suppress(ce_sdm *s);
void ce_sdm_set_failed(ce_sdm *s, int failed);
void ce_sdm_outputs(const ce_sdm *s, ce_sdm_out *o);
/* the history of past codes the manager keeps in past-codes.csv */
void ce_sdm_set_past(ce_sdm *s, ce_dtc_past *past);
/* the battery-backed word and the power-offs that found the card mounted (255 at most) */
p_u32 ce_sdm_backup_word(const ce_sdm *s);
int   ce_sdm_unsafe_count(const ce_sdm *s);
/* 1 when the manager has not finished its first mount, report and unmount cycle */
int   ce_sdm_booting(const ce_sdm *s);

const char *ce_sdm_mode_name(int mode);     /* "Idle", "ECU/logging", "PC/MSD", "Unmount", "Format" */
const char *ce_sdm_status_name(int status); /* "INIT", "MOUNTED", ... */

/* the file system for a run of operations; see above. CE_FS_OK (*fs set), CE_FS_BUSY
   (another client has it: try again), CE_FS_ESTATE (not mounted for the ECU, or being
   left: from the start of a switch only the current owner may go on, and a file is closed
   through ce_sdm_take_close; in the second after the first mount only CE_SDO_STORE and
   CE_SDO_DTC get it). Call it for every operation, also the continuation of a busy one. */
int  ce_sdm_take(ce_sdm *s, int who, ce_fs **fs);
/* the same for closing a file: also allowed while the card is being left, which is when the
   ecu_leave hook closes the writers' files (take only lets the current owner go on then) */
int  ce_sdm_take_close(ce_sdm *s, int who, ce_fs **fs);
void ce_sdm_give(ce_sdm *s, int who);
/* 1 when the card is mounted for the ECU and no format or switch is going on */
int  ce_sdm_ecu_ready(const ce_sdm *s);

/* ---- tune backup (storage_sd.cpp). The ids are rusEFI's StorageItemId. */
#define CE_STORE_LTFT          3
#define CE_STORE_SECOND_TABLES 4
#define CE_STORE_LUA_PAGE      5
/* StorageStatus */
#define CE_STO_OK            0
#define CE_STO_NOT_SUPPORTED 3
#define CE_STO_NOT_FOUND     4
#define CE_STO_NOT_AVAILABLE 5
#define CE_STO_FAILED        6
/* the file name of an id, or NULL (isIdSupported) */
const char *ce_sdm_store_name(int id);
/* write / read a whole item. Both finish in one call when the card is not busy; after
   CE_FAT_BUSY (1) call again with the same arguments. Otherwise a CE_STO_ status. For
   read the item must be exactly size bytes (a short file is CE_STO_FAILED). */
int  ce_sdm_store(ce_sdm *s, int id, const unsigned char *data, p_u32 size);
int  ce_sdm_load(ce_sdm *s, int id, unsigned char *data, p_u32 size);

P_END_DECLS

#endif /* CE_SDM_H */
