/* ce_wbsd.h - update the rusEFI wideband controller over CAN from a firmware file on the
 * SD card (universal C).
 * Translated from rusEFI firmware/controllers/can/rusefi_wideband.cpp
 * (updateWidebandFirmwareFromFile) at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * The bootloader protocol itself (enter twice, erase, data, reboot, an acknowledge for each) is ce_wbc's;
 * this is its file end: the image is the file fw/wbo/wideband_image_with_bl.bin, which holds the
 * wideband's bootloader too, so the first 6 KB are skipped.
 *
 * The CAN driver sends the frame in w->tx whenever w->tx_ready is set (and clears it) and calls
 * ce_wbsd_rx for the frames received on the wideband's bus. The state machine reads the file through the
 * SD manager, an 8-byte read at a time, so logging goes on while the update runs.
 */
#ifndef CE_WBSD_H
#define CE_WBSD_H

#include "ce_sdm.h"
#include "ce_wbc.h"

P_BEGIN_DECLS

#define CE_WBSD_FILE     "fw/wbo/wideband_image_with_bl.bin"
#define CE_WBSD_OFFSET   6144u      /* wboFwOffset: the firmware follows the 6 KB bootloader */

typedef struct ce_wbsd {
    int st;
    int status;                /* CE_WBC_IDLE, _DONE, _BUSY, _FAILED: the output channel canReWidebandCmdStatus */
    int hw_index;              /* CE_WBC_ANY: any wideband (a broadcast) */
    int tx_ready;
    ce_can_frame tx;
    ce_wbc wb;                 /* the protocol */
    ce_sdm *sdm;
    ce_fs_file file;
} ce_wbsd;

/* Zero *w first. Starts an update of the controller with the hardware index hw_index
   (CE_WBC_ANY: the first one that answers); the file is opened by the following polls. */
void ce_wbsd_start(ce_wbsd *w, int hw_index);
/* a frame from the wideband's bus (handleWidebandCan: an acknowledge has no payload, a ping reply 8 bytes) */
void ce_wbsd_rx(ce_wbsd *w, const ce_can_frame *f, p_u32 ms);
/* Every pass. Returns 1 while an update runs, 0 when idle or finished (w->status says how). */
int  ce_wbsd_poll(ce_sdm *s, ce_wbsd *w, p_u32 ms);

P_END_DECLS

#endif /* CE_WBSD_H */
