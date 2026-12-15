/* ce_wbc.h - update the firmware of a rusEFI wideband controller over CAN (universal C).
 * The wideband controller (rusEFI's wideband project, STM32F1/F4, MIT) has its own small
 * CAN bootloader; the ECU reboots it into that, erases the application, streams the
 * image 8 bytes per frame (each acknowledged) and restarts it.
 *
 * Translated from rusEFI firmware/controllers/can/rusefi_wideband.cpp (updateWidebandFirmware,
 * updateWidebandFirmwareFromFile, updateWidebandFirmwarePrepare/Finalize, handleWidebandCan,
 * pingWideband) and firmware/controllers/can/wideband_firmware/for_rusefi/wideband_can.h at
 * 4185dc5, (C) rusEFI contributors, GPL v3. Differences: a polled state machine instead
 * of a thread blocking on acknowledgements (timeouts are the same: 1 s per acknowledge, 200 ms
 * for the controller to reboot), the image comes from memory or a read callback (rusEFI's
 * updateWidebandFirmwareFromFile is ce_wbsd.h, a callback that reads the SD card file), and an image larger than the 16-bit
 * offset the data frame ids can carry is refused (rusEFI would let the offset spill into
 * the opcode).
 *
 * Frames (all extended ids, 500 kbit/s by default): enter bootloader 0x0EF00000 (payload
 * the hardware index, or none for any controller; sent twice: the first makes the
 * application reboot into its bootloader, the second tells the bootloader to stay),
 * erase 0x0EF15A5A, data 0x0EF20000 | offset (8 bytes), reboot 0x0EF30000, ping 0x0EF60000.
 * Every one is answered with id 0x727573 ("rus"): no payload for an acknowledge, 8 bytes
 * (hw id, version, year-2000, month, day) for a ping.
 */
#ifndef CE_WBC_H
#define CE_WBC_H

#include "ce_can.h"

P_BEGIN_DECLS

#define CE_WBC_ID_ENTER   0x0EF00000UL   /* WB_BL_ENTER */
#define CE_WBC_ID_ERASE   0x0EF15A5AUL   /* WB_BL_ERASE (WB_OPCODE_ERASE, WB_ERASE_TAG) */
#define CE_WBC_ID_DATA    0x0EF20000UL   /* WB_BL_DATA_BASE | offset */
#define CE_WBC_ID_REBOOT  0x0EF30000UL   /* WB_BL_REBOOT */
#define CE_WBC_ID_PING    0x0EF60000UL   /* WB_MSG_PING */
#define CE_WBC_ID_ACK     0x727573UL     /* WB_ACK: "rus" */
#define CE_WBC_ANY        0xFFu          /* hwIndex: every controller on the bus */
#define CE_WBC_IMG_MAX    0x10000UL      /* the 16-bit offset in the data frame id */
/* the command that starts it is CE_SYS_WBC (17) in ce_engine.h's CE_CMD_SYS list */

/* can_wbo_re_status_e (rusEFI outputs canReWidebandCmdStatus) */
#define CE_WBC_IDLE    0
#define CE_WBC_DONE    1
#define CE_WBC_BUSY    2
#define CE_WBC_FAILED  3

/* which step gave up when the status is FAILED */
#define CE_WBC_E_NONE     0
#define CE_WBC_E_ENTER1   1   /* no acknowledge from the application */
#define CE_WBC_E_ENTER2   2   /* no acknowledge from the bootloader */
#define CE_WBC_E_ERASE    3
#define CE_WBC_E_DATA     4
#define CE_WBC_E_REBOOT   5
#define CE_WBC_E_IMAGE    6   /* no image, too large, or the read failed */

typedef struct ce_wbc_cfg {
    p_u32 ack_ms;                /* waitAck(): 1000 */
    p_u32 reboot_ms;             /* "let the controller reboot": 200 */
} ce_wbc_cfg;
void ce_wbc_cfg_defaults(ce_wbc_cfg *c);

#define CE_WBC_RD_BUSY  (-2)

typedef struct ce_wbc {
    ce_wbc_cfg cfg;
    const unsigned char *img;
    p_u32 len;                   /* image size */
    /* read 8 bytes at offset `off` into dst; returns the number of valid bytes (fewer at
       the end of a file; the rest is padded with 0xFF here), 0 at the end, -1 on error.
       (CE_WBC_RD_BUSY: not yet, asked again at the next poll). NULL: the image comes from `img` */
    int (*read)(void *ctx, p_u32 off, unsigned char *dst);
    void *ctx;
    int hw_index;
    int step, status, error;
    p_u32 off;
    p_u32 deadline;
    int sent;                    /* the frame of this step is out, its ack is awaited */
    /* the last ping answer */
    int pong, pong_hw, pong_version, pong_year, pong_month, pong_day;
    p_u32 acks;
} ce_wbc;

void ce_wbc_init(ce_wbc *w, const ce_wbc_cfg *c);
/* begin an update with the image in memory; hw_index CE_WBC_ANY for any controller */
void ce_wbc_start(ce_wbc *w, const unsigned char *img, p_u32 len, int hw_index, p_u32 ms);
/* begin an update with the image from a callback (a file); len is its size */
void ce_wbc_start_read(ce_wbc *w, int (*read)(void *, p_u32, unsigned char *), void *ctx,
                       p_u32 len, int hw_index, p_u32 ms);
/* a received frame on the wideband's bus: acknowledges and ping answers */
void ce_wbc_rx(ce_wbc *w, const ce_can_frame *f, p_u32 ms);
/* the next frame to send, if due (call every millisecond); 1 and *out filled if so */
int  ce_wbc_poll(ce_wbc *w, p_u32 ms, ce_can_frame *out);
/* percent done 0..100 */
int  ce_wbc_percent(const ce_wbc *w);
/* a ping frame, payload the hardware index (CE_WBC_ANY: every controller answers) */
void ce_wbc_ping_frame(ce_can_frame *out, int hw_index);

P_END_DECLS

#endif /* CE_WBC_H */
