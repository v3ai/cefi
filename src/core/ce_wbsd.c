/* ce_wbsd.c - wideband controller update from an SD file over CAN (universal C).
 * See ce_wbsd.h. Translated from rusEFI firmware/controllers/can/rusefi_wideband.cpp
 * (updateWidebandFirmwareFromFile and the Prepare / Finalize steps) at 4185dc5,
 * (C) rusEFI contributors, GPL v3.
 *
 * Deviations: rusEFI's thread sleeps and waits for an event; here a state machine with
 * deadlines. A failed reboot command leaves rusEFI's status at BUSY forever; here it is
 * FAILED. The unread tail of the last 8-byte frame is zero, rusEFI sends what the stack
 * held. A file no longer than the 6 KB bootloader is refused (rusEFI would compute a huge
 * size).
 */
#include "ce_wbsd.h"

#define WS_OPEN     1
#define WS_SEEK     2
#define WS_ENTER    3          /* sub 0, 1: the two entry requests */
#define WS_ENTER_W  4
#define WS_SLEEP    5
#define WS_ERASE    6
#define WS_ERASE_W  7
#define WS_READ     8
#define WS_DATA_W   9
#define WS_REBOOT   10
#define WS_REBOOT_W 11
#define WS_CLOSE    12

void ce_wbsd_start(ce_wbsd *w, int hw_index)
{
    if (w->st != 0)
        return;
    w->hw_index = hw_index;
    w->st = WS_OPEN;
    w->sub = 0;
    w->tx_ready = 0;
    w->ack = 0;
}

void ce_wbsd_ack(ce_wbsd *w)
{
    w->ack = 1;
}

/* a frame to send now, and the answer to wait for */
static void send(ce_wbsd *w, p_u32 id, int dlc, p_u32 ms)
{
    int i;

    w->tx.id = id;
    w->tx.dlc = dlc;
    for (i = 0; i < 8; i++)
        if (i >= dlc)
            w->tx.data[i] = 0;
    w->tx_ready = 1;
    w->ack = 0;
    w->deadline = ms + CE_WBSD_ACK_MS;
}

int ce_wbsd_poll(ce_sdm *s, ce_wbsd *w, p_u32 ms)
{
    ce_fs *f;
    int r, i;

    if (w->st == 0)
        return 0;
    if (w->tx_ready)
        return 1;                       /* the CAN driver has not taken the frame yet */
    /* waiting for an ack */
    if (w->st == WS_ENTER_W || w->st == WS_ERASE_W || w->st == WS_DATA_W ||
        w->st == WS_REBOOT_W) {
        if (!w->ack) {
            if ((p_u32)(ms - w->deadline) < 0x80000000UL) {
                /* "Expected ACK ..., didn't get one" */
                w->status = CE_WBO_RE_FAILED;
                w->st = WS_CLOSE;
            }
            return 1;
        }
        w->ack = 0;
        switch (w->st) {
        case WS_ENTER_W:
            w->deadline = ms + CE_WBSD_SLEEP_MS;
            w->st = WS_SLEEP;
            break;
        case WS_ERASE_W:
            w->off = 0;
            w->st = WS_READ;
            break;
        case WS_DATA_W:
            w->off += 8;
            w->st = WS_READ;
            break;
        default:                        /* the reboot was acked: done */
            w->status = CE_WBO_RE_DONE;
            w->st = WS_CLOSE;
            break;
        }
        return 1;
    }
    if (w->st == WS_SLEEP) {
        if ((p_u32)(ms - w->deadline) >= 0x80000000UL)
            return 1;
        if (w->sub == 0) {
            w->sub = 1;
            w->st = WS_ENTER;
        } else {
            w->st = WS_ERASE;
        }
        return 1;
    }
    if (w->st == WS_ENTER) {
        /* the first request reboots the chip into its bootloader (individually addressed when
           the hardware index is known), the second one makes the bootloader stay */
        if (w->hw_index != 0xFF && w->sub == 0) {
            w->tx.data[0] = (unsigned char)w->hw_index;
            send(w, CE_WB_BL_ENTER, 1, ms);
        } else {
            send(w, CE_WB_BL_ENTER, 0, ms);
        }
        w->st = WS_ENTER_W;
        return 1;
    }
    if (w->st == WS_ERASE) {
        send(w, CE_WB_BL_ERASE, 0, ms);
        w->st = WS_ERASE_W;
        return 1;
    }
    if (w->st == WS_REBOOT) {
        send(w, CE_WB_BL_REBOOT, 0, ms);
        w->st = WS_REBOOT_W;
        return 1;
    }
    /* the file steps: take the file system for one operation at a time */
    r = ce_sdm_take(s, CE_SDO_WBO, &f);
    if (r == CE_FS_BUSY)
        return 1;
    if (r == CE_FS_ESTATE) {
        /* the card went away: fail (a file that was open is dropped with the mount) */
        if (w->status == CE_WBO_RE_BUSY)
            w->status = CE_WBO_RE_FAILED;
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
        w->status = CE_WBO_RE_BUSY;
        w->st = WS_SEEK;
        return 1;
    }
    if (w->st == WS_SEEK) {
        if (ce_fs_size(&w->file) <= CE_WBSD_OFFSET) {
            ce_sdm_give(s, CE_SDO_WBO);
            w->status = CE_WBO_RE_FAILED;
            w->st = WS_CLOSE;
            return 1;
        }
        r = ce_fs_seek(f, &w->file, CE_WBSD_OFFSET);
        if (r == CE_FS_BUSY)
            return 1;
        ce_sdm_give(s, CE_SDO_WBO);
        if (r) {
            w->status = CE_WBO_RE_FAILED;
            w->st = WS_CLOSE;
            return 1;
        }
        w->total = ce_fs_size(&w->file) - CE_WBSD_OFFSET;
        w->sub = 0;
        w->st = WS_ENTER;
        return 1;
    }
    if (w->st == WS_READ) {
        if (w->off >= w->total) {
            ce_sdm_give(s, CE_SDO_WBO);
            w->st = WS_REBOOT;
            return 1;
        }
        for (i = 0; i < 8; i++)
            w->chunk[i] = 0;
        r = ce_fs_read(f, &w->file, w->chunk, 8, &w->got);
        if (r == CE_FS_BUSY)
            return 1;
        ce_sdm_give(s, CE_SDO_WBO);
        if (r) {
            w->status = CE_WBO_RE_FAILED;      /* "failed to read" */
            w->st = WS_CLOSE;
            return 1;
        }
        if (w->got == 0u) {                    /* EOF */
            w->st = WS_REBOOT;
            return 1;
        }
        for (i = 0; i < 8; i++)
            w->tx.data[i] = w->chunk[i];
        send(w, CE_WB_BL_DATA | w->off, 8, ms);
        w->st = WS_DATA_W;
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
