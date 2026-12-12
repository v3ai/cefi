/* ce_wbsd.h - update the rusEFI wideband controller over CAN from a firmware file on the
 * SD card (universal C).
 * Translated from rusEFI firmware/controllers/can/rusefi_wideband.cpp
 * (updateWidebandFirmwareFromFile, updateWidebandFirmwarePrepare, ...Finalize, handleWidebandCan,
 * waitAck) and the bootloader protocol of can/wideband_firmware/for_rusefi/wideband_can.h
 * at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * The protocol: ask the running firmware (and then the bootloader) to stay in the bootloader
 * (WB_BL_ENTER, twice, an ack for each, 200 ms between), erase the application flash
 * (0xEF15A5A, ack), send the image 8 bytes a frame (id 0xEF20000 | offset, ack for each),
 * then WB_BL_REBOOT (ack). The image is the file fw/wbo/wideband_image_with_bl.bin, which
 * holds the bootloader too: the first 6 KB are skipped.
 *
 * The CAN driver sends the frame in w->tx whenever w->tx_ready is set (and clears it) and
 * calls ce_wbsd_ack for every frame whose extended id is WB_ACK (0x727573, "rus") on the
 * wideband's bus. The state machine reads the file through the SD manager, an 8-byte read
 * at a time, so logging goes on while the update runs.
 */
#ifndef CE_WBSD_H
#define CE_WBSD_H

#include "ce_sdm.h"

P_BEGIN_DECLS

#define CE_WB_ACK        0x727573UL          /* WB_ACK: "rus" */
#define CE_WB_BL_ENTER   0x0EF00000UL        /* WB_BL_CMD(WB_OPCODE_START, 0) */
#define CE_WB_BL_ERASE   0x0EF15A5AUL        /* WB_BL_CMD(WB_OPCODE_ERASE, WB_ERASE_TAG) */
#define CE_WB_BL_DATA    0x0EF20000UL        /* WB_BL_CMD(WB_OPCODE_DATA, 0), or-ed with the offset */
#define CE_WB_BL_REBOOT  0x0EF30000UL        /* WB_BL_CMD(WB_OPCODE_REBOOT, 0) */

#define CE_WBSD_FILE     "fw/wbo/wideband_image_with_bl.bin"
#define CE_WBSD_OFFSET   6144u      /* wboFwOffset: the firmware follows the 6 KB bootloader */
#define CE_WBSD_ACK_MS   1000u               /* waitAck's timeout */
#define CE_WBSD_SLEEP_MS 200u                /* "let the controller reboot" */

/* can_wbo_re_status_e, the output channel canReWidebandCmdStatus */
#define CE_WBO_RE_IDLE   0
#define CE_WBO_RE_DONE   1
#define CE_WBO_RE_BUSY   2
#define CE_WBO_RE_FAILED 3

typedef struct ce_wbsd_frame {
    p_u32 id;                  /* 29 bit extended id */
    int dlc;
    unsigned char data[8];
} ce_wbsd_frame;

typedef struct ce_wbsd {
    int st, sub, status;
    int hw_index;              /* 0xFF: any wideband (a broadcast) */
    int tx_ready, ack;
    ce_wbsd_frame tx;
    p_u32 deadline, total, off, got;
    ce_fs_file file;
    unsigned char chunk[8];
} ce_wbsd;

/* Zero *w first. Starts an update of the controller with the hardware index hw_index
   (0xFF: the first one that answers); the file is opened by the following polls. */
void ce_wbsd_start(ce_wbsd *w, int hw_index);
/* an ack frame came in (handleWidebandCan: DLC 0 is an ack, 8 a ping reply; both wake) */
void ce_wbsd_ack(ce_wbsd *w);
/* Every pass. Returns 1 while an update runs, 0 when idle or finished (w->status says how). */
int  ce_wbsd_poll(ce_sdm *s, ce_wbsd *w, p_u32 ms);

P_END_DECLS

#endif /* CE_WBSD_H */
