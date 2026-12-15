/* ce_wbsd.c - wideband controller update from an SD file over CAN (universal C).
 * See ce_wbsd.h. Translated from rusEFI firmware/controllers/can/rusefi_wideband.cpp
 * (updateWidebandFirmwareFromFile) at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Deviations: rusEFI's thread blocks on the file; here a state machine takes the file system for one
 * operation at a time. A file no longer than the 6 KB bootloader is refused (rusEFI would compute a huge
 * size). The protocol's are ce_wbc.h's (a failed reboot command is FAILED, not BUSY forever; the unread
 * tail of the last frame is 0xFF, rusEFI sends what the stack held).
 */
#include "ce_wbsd.h"

#define WS_OPEN     1
#define WS_SEEK     2
#define WS_RUN      3
#define WS_CLOSE    4

void ce_wbsd_start(ce_wbsd *w, int hw_index)
{
    if (w->st != 0)
        return;
    w->hw_index = hw_index;
    w->st = WS_OPEN;
    w->tx_ready = 0;
}

void ce_wbsd_rx(ce_wbsd *w, const ce_can_frame *f, p_u32 ms)
{
    if (w->st == WS_RUN)
        ce_wbc_rx(&w->wb, f, ms);
}

/* ce_wbc's source: the next 8 bytes of the file (they are read in order) */
static int file_read(void *ctx, p_u32 off, unsigned char *dst)
{
    ce_wbsd *w = (ce_wbsd *)ctx;
    ce_fs *f;
    p_u32 got = 0;
    int r;

    (void)off;
    r = ce_sdm_take(w->sdm, CE_SDO_WBO, &f);
    if (r == CE_FS_BUSY)
        return CE_WBC_RD_BUSY;
    if (r != 0)
        return -1;                      /* the card went away */
    r = ce_fs_read(f, &w->file, dst, 8, &got);
    if (r == CE_FS_BUSY)
        return CE_WBC_RD_BUSY;          /* the file system stays taken until the read is done */
    ce_sdm_give(w->sdm, CE_SDO_WBO);
    return r ? -1 : (int)got;
}

int ce_wbsd_poll(ce_sdm *s, ce_wbsd *w, p_u32 ms)
{
    ce_wbc_cfg wc;
    ce_fs *f;
    int r;

    if (w->st == 0)
        return 0;
    if (w->tx_ready)
        return 1;                       /* the CAN driver has not taken the frame yet */
    w->sdm = s;
    if (w->st == WS_RUN) {
        if (ce_wbc_poll(&w->wb, ms, &w->tx))
            w->tx_ready = 1;
        if (w->wb.status != CE_WBC_BUSY) {
            w->status = w->wb.status;
            w->st = WS_CLOSE;
        }
        return 1;
    }
    /* the other file steps: take the file system for one operation at a time */
    r = ce_sdm_take(s, CE_SDO_WBO, &f);
    if (r == CE_FS_BUSY)
        return 1;
    if (r == CE_FS_ESTATE) {
        /* the card went away: fail (a file that was open is dropped with the mount) */
        if (w->status == CE_WBC_BUSY)
            w->status = CE_WBC_FAILED;
        w->file.mode = 0;
        w->st = 0;
        return 0;
    }
    if (w->st == WS_OPEN) {
        r = ce_fs_open(f, &w->file, CE_WBSD_FILE, CE_FS_READ);
        if (r == CE_FS_BUSY)
            return 1;
        ce_sdm_give(s, CE_SDO_WBO);
        if (r) {
            w->st = 0;                  /* "failed to open": nothing changes */
            return 0;
        }
        w->status = CE_WBC_BUSY;
        w->st = WS_SEEK;
        return 1;
    }
    if (w->st == WS_SEEK) {
        if (ce_fs_size(&w->file) <= CE_WBSD_OFFSET) {
            ce_sdm_give(s, CE_SDO_WBO);
            w->status = CE_WBC_FAILED;
            w->st = WS_CLOSE;
            return 1;
        }
        r = ce_fs_seek(f, &w->file, CE_WBSD_OFFSET);
        if (r == CE_FS_BUSY)
            return 1;
        ce_sdm_give(s, CE_SDO_WBO);
        if (r) {
            w->status = CE_WBC_FAILED;
            w->st = WS_CLOSE;
            return 1;
        }
        ce_wbc_cfg_defaults(&wc);
        ce_wbc_init(&w->wb, &wc);
        ce_wbc_start_read(&w->wb, file_read, w, ce_fs_size(&w->file) - CE_WBSD_OFFSET, w->hw_index, ms);
        w->st = WS_RUN;
        return 1;
    }
    /* WS_CLOSE */
    r = ce_fs_close(f, &w->file);
    if (r == CE_FS_BUSY)
        return 1;
    ce_sdm_give(s, CE_SDO_WBO);
    w->st = 0;
    return 0;
}
