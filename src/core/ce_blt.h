/* ce_blt.h - the OpenBLT bootloader's target side (universal C): the XCP slave that
 * OpenBLT's host tools (BootCommander, MicroBoot, libopenblt) program flash through,
 * the transport framing (CAN, and USB serial: OpenBLT's "RS232" length-prefixed
 * packets), the application image checksum, the shared parameters the application and
 * the bootloader exchange in RAM, the flash write buffering, and the boot decision.
 * Everything here is hardware independent; src/plat/blt is the STM32F4 bootloader that
 * drives it, and the firmware uses the shared parameters and the CAN frame test to
 * reboot into it.
 *
 * Translated from rusEFI (4185dc5): firmware/hw_layer/openblt/{hooks.c, blt_conf.h,
 * efi_blt_ids.h, shared_params.c}, firmware/bootloader/{bootloader_main.cpp,
 * openblt_chibios/{openblt_flash.cpp, nvm.c, openblt_can.cpp, openblt_usb.cpp}},
 * firmware/controllers/can/can_rx.cpp (isOpenBltCanFrame), and from the OpenBLT target
 * core (Target/Source/xcp.c, com.c, boot.c, backdoor.c, version 1.16.0; the rusEFI
 * checkout used here does not have its firmware/ext/openblt submodule, the copy read
 * is the one in the miata-ecus tree). OpenBLT is (C) Feaser, GPL v3.
 *
 * The XCP commands implemented are the ones OpenBLT's target has with
 * XCP_RES_PROGRAMMING_EN=1 and no calibration, paging or seed/key resources, as rusEFI
 * builds it: CONNECT, DISCONNECT, GET_STATUS, SYNCH, GET_ID, SET_MTA, UPLOAD,
 * SHORT_UPLOAD, BUILD_CHECKSUM, PROGRAM_START, PROGRAM, PROGRAM_MAX, PROGRAM_CLEAR,
 * PROGRAM_RESET, PROGRAM_PREPARE (refused), and rusEFI's two one-byte extras ('?'
 * version text, 0xBF signature).
 */
#ifndef CE_BLT_H
#define CE_BLT_H

#include "ce_can.h"

P_BEGIN_DECLS

/* ---- identifiers, from rusEFI's efi_blt_ids.h (500 kbit/s, both extended) ---- */
#define CE_BLT_CAN_RX_ID    0x10667UL   /* host -> target (BOOT_COM_CAN_RX_MSG_ID) */
#define CE_BLT_CAN_TX_ID    0x107E1UL   /* target -> host (BOOT_COM_CAN_TX_MSG_ID) */
#define CE_BLT_CAN_BAUD     500000UL

/* ---- XCP (OpenBLT xcp.h) ---- */
#define CE_XCP_PID_RES        0xFFu
#define CE_XCP_PID_ERR        0xFEu
#define CE_XCP_ERR_SYNCH      0x00u
#define CE_XCP_ERR_BUSY       0x10u
#define CE_XCP_ERR_UNKNOWN    0x20u
#define CE_XCP_ERR_RANGE      0x22u
#define CE_XCP_ERR_LOCKED     0x25u
#define CE_XCP_ERR_SEQUENCE   0x29u
#define CE_XCP_ERR_GENERIC    0x31u
#define CE_XCP_CONNECT        0xFFu
#define CE_XCP_DISCONNECT     0xFEu
#define CE_XCP_GET_STATUS     0xFDu
#define CE_XCP_SYNCH          0xFCu
#define CE_XCP_GET_ID         0xFAu
#define CE_XCP_SET_MTA        0xF6u
#define CE_XCP_UPLOAD         0xF5u
#define CE_XCP_SHORT_UPLOAD   0xF4u
#define CE_XCP_BUILD_CHECKSUM 0xF3u
#define CE_XCP_PROGRAM_START  0xD2u
#define CE_XCP_PROGRAM_CLEAR  0xD1u
#define CE_XCP_PROGRAM        0xD0u
#define CE_XCP_PROGRAM_RESET  0xCFu
#define CE_XCP_PROGRAM_PREP   0xCCu
#define CE_XCP_PROGRAM_MAX    0xC9u
#define CE_XCP_RES_PGM        0x10u
#define CE_XCP_CS_ADD11       0x01u
/* rusEFI's single-byte commands (hooks.c) */
#define CE_BLT_CMD_VERSION    0x3Fu     /* '?' */
#define CE_BLT_CMD_SIGNATURE  0xBFu

/* ---- interfaces ---- */
#define CE_BLT_IF_CAN     0
#define CE_BLT_IF_SERIAL  1             /* USB CDC, OpenBLT's RS232 framing */
#define CE_BLT_NIF        2
#define CE_BLT_PKT_MAX    240           /* BOOT_COM_RS232_RX/TX_MAX_DATA */
#define CE_BLT_CAN_PKT    8             /* BOOT_COM_CAN_RX/TX_MAX_DATA */

/* ---- configuration (what OpenBLT takes from blt_conf.h) ---- */
typedef struct ce_blt_cfg {
    unsigned cto[CE_BLT_NIF];       /* host -> target packet size, per interface */
    unsigned dto[CE_BLT_NIF];       /* target -> host */
    int upload;                     /* BOOT_XCP_UPLOAD_ENABLE: memory reads (else zeros) */
    const char *station;            /* XCP_STATION_ID, rusEFI: "<white label>.<board>" */
    unsigned v_main, v_minor, v_patch;   /* OpenBLT core version ('?' answer) */
    p_u32 timeout_ms;               /* BOOT_BACKDOOR_ENTRY_TIMEOUT_MS */
    p_u32 app_base;                 /* FlashGetUserProgBaseAddress() */
    p_u32 app_end;                  /* first address the application may not use */
    unsigned unit;                  /* flash programming unit in bytes (F4/F7: 4, H7: 32) */
} ce_blt_cfg;

/* rusEFI's values; app_base 0x08008000 (32 KB bootloader), app_end 0x080E0000 (the
   tune sector starts there) are the cefi STM32F4 layout */
void ce_blt_cfg_defaults(ce_blt_cfg *c);

/* ---- the hardware under it ---- */
typedef struct ce_blt_hw {
    void *ctx;
    /* program `len` bytes (a multiple of `unit`, `addr` aligned to it) and verify them;
       returns 1 on success */
    int (*write)(void *ctx, p_u32 addr, const unsigned char *data, p_u32 len);
    /* erase every flash sector that overlaps [addr, addr + len); 1 on success */
    int (*erase)(void *ctx, p_u32 addr, p_u32 len);
    /* 1 if [addr, addr + len) reads as erased */
    int (*is_erased)(void *ctx, p_u32 addr, p_u32 len);
    /* memory read (upload, checksum, image check): copy len bytes at addr; 1 ok */
    int (*read)(void *ctx, p_u32 addr, unsigned char *dst, p_u32 len);
    /* CpuStartUserProgram: jump to the application if its image is valid. Does not
       return when it starts it. */
    void (*start_app)(void *ctx);
} ce_blt_hw;

typedef struct ce_blt {
    ce_blt_cfg cfg;
    ce_blt_hw hw;
    int connected;
    p_u32 mta;
    int mta_id;                     /* the MTA points at the station id (GET_ID) */
    /* flash write buffering (openblt_flash.cpp's H7 buffer, used for every chip: the
       XCP packets carry 1..CTO-2 bytes, a flash word cannot be programmed twice) */
    unsigned char wbuf[32];
    p_u32 wbase;                    /* address of wbuf[0], valid while wn != 0 */
    unsigned wn;
    int wfail;                      /* a write failed this session: latched */
    p_u32 nrx, ntx;                 /* packets in / out */
} ce_blt;

void ce_blt_init(ce_blt *b, const ce_blt_cfg *c, const ce_blt_hw *hw);
/* One received packet on interface `iface`. Writes the response (if any) to
   `reply` (at least CE_BLT_PKT_MAX + 1 bytes) and returns its length; 0 = no response
   (not connected, or an unknown packet before CONNECT). May not return when the
   application is started (PROGRAM_RESET). */
unsigned ce_blt_rx(ce_blt *b, int iface, const unsigned char *data, unsigned len,
                   unsigned char *reply);
int  ce_blt_connected(const ce_blt *b);

/* ---- NVM layer (OpenBLT nvm.c + rusEFI openblt_flash.cpp), exposed for tests ---- */
int  ce_blt_nvm_write(ce_blt *b, p_u32 addr, const unsigned char *data, p_u32 len);
int  ce_blt_nvm_erase(ce_blt *b, p_u32 addr, p_u32 len);
int  ce_blt_nvm_done(ce_blt *b);                 /* NvmDone: flush the last word */
void ce_blt_nvm_reinit(ce_blt *b);               /* NvmInit: new session */

/* ---- CAN transport (openblt_can.cpp) ---- */
/* the host's frame for this bootloader: extended, id CE_BLT_CAN_RX_ID */
int  ce_blt_can_is_ours(const ce_can_frame *f);
/* rusEFI's isOpenBltCanFrame(): the 2-byte CONNECT (FF 00) the host starts a CAN update
   with. The firmware reboots into the bootloader when it sees one. */
int  ce_blt_can_is_connect(const ce_can_frame *f);
/* run a frame through the bootloader; returns 1 and fills *reply if a response is due */
int  ce_blt_can_rx(ce_blt *b, const ce_can_frame *f, ce_can_frame *reply);

/* ---- serial transport (openblt_usb.cpp's Rs232ReceivePacket): [len][len bytes] ---- */
#define CE_BLT_SER_TIMEOUT_MS 100u        /* RS232_CTO_RX_PACKET_TIMEOUT_MS */
typedef struct ce_blt_ser {
    unsigned char pkt[CE_BLT_PKT_MAX];
    unsigned want, got;               /* want == 0: waiting for the length byte */
    p_u32 start_ms;
    p_u32 ignored;                    /* bytes dropped while waiting for a length */
} ce_blt_ser;
void ce_blt_ser_init(ce_blt_ser *s);
/* feed one byte; returns the packet length when it is complete (s->pkt), else 0 */
unsigned ce_blt_ser_byte(ce_blt_ser *s, unsigned char byte, p_u32 ms, unsigned rx_max);
/* [len][data] into out (len + 1 bytes); returns len + 1 */
unsigned ce_blt_ser_frame(unsigned char *out, const unsigned char *data, unsigned len);

/* ---- boot decision (bootloader_main.cpp + BackDoorEntryHook) ---- */
#define CE_BLT_WAIT   0
#define CE_BLT_START  1
typedef struct ce_blt_boot {
    int stay;                         /* a reboot request, or a reset loop */
    int was_connected;
    int waited;                       /* the timeout has passed (the LEDs blink faster) */
} ce_blt_boot;
/* Called every pass of the main loop: CE_BLT_START when the application is to be
   started now (it then must still pass the image check). `ms` is the time since reset. */
int  ce_blt_boot_poll(ce_blt_boot *s, const ce_blt_cfg *c, int connected, p_u32 ms);

/* ---- application image (rusEFI openblt_flash.cpp FlashVerifyChecksum) ----
   The image starts with its vector table. Word 7 (offset 0x1C) holds the CRC-32 and word
   8 the image size in bytes; the CRC covers the whole image except the CRC word itself (the
   size word is covered), as FlashVerifyChecksum and rusEFI's hex2dfu -c do. */
#define CE_BLT_IMG_CRC   0x1Cu
#define CE_BLT_IMG_SIZE  0x20u
#define CE_BLT_IMG_MIN   0x28u
/* 1 if the image at c->app_base is a complete, matching application. Reads it through
   hw->read, so it works on flash and on a test image alike. */
int  ce_blt_image_ok(const ce_blt *b);
/* sign an image in memory (build time: tools/bltsum.c; tests): writes size and CRC.
   len must be a multiple of 4, >= CE_BLT_IMG_MIN. Returns the CRC (0 and no change on a
   bad length). */
p_u32 ce_blt_image_sign(unsigned char *img, p_u32 len);
/* the CRC of an image in memory, as the bootloader computes it (0 if too short) */
p_u32 ce_blt_image_crc(const unsigned char *img, p_u32 size);

/* ---- shared parameters (shared_params.c): 16 bytes of RAM kept across a reset ----
   [0..3] identifier 0xCAFEBABE little-endian, [4..13] data, [14..15] checksum
   (two's complement of the byte sum, little-endian). */
#define CE_BLT_SP_SIZE     16
#define CE_BLT_SP_DATA_LEN 10
#define CE_BLT_SP_ID       0xCAFEBABEUL
#define CE_BLT_SP_BOOT     0     /* 1: stay in the bootloader (rusEFI byte 0) */
#define CE_BLT_SP_WD       1     /* watchdog reset counter (rusEFI byte 1) */
#define CE_BLT_SP_SW       2     /* software reset counter (rusEFI byte 2) */
#define CE_BLT_SP_DFU      3     /* cefi: 1 = go to the ST ROM bootloader (DFU) next */
#define CE_BLT_MAX_WD_RESETS 10
#define CE_BLT_MAX_SW_RESETS 15
void ce_blt_sp_init(unsigned char *sp);                    /* SharedParamsInit */
int  ce_blt_sp_valid(const unsigned char *sp);
int  ce_blt_sp_read(const unsigned char *sp, unsigned idx, unsigned char *v);
int  ce_blt_sp_write(unsigned char *sp, unsigned idx, unsigned char v);

/* reset causes, as the platform reads them from its reset flags */
#define CE_BLT_RST_OTHER  0       /* power on, NRST pin, brown-out: clears the counters */
#define CE_BLT_RST_WDG    1       /* independent or window watchdog */
#define CE_BLT_RST_SOFT   2       /* NVIC_SystemReset */
/* checkIfResetLoop(): counts the resets in the shared parameters, 1 if there have been
   too many in a row (the bootloader then stays, so a crashing application can be
   replaced). *wd_reset is set if this reset was the watchdog's. */
int  ce_blt_reset_loop(unsigned char *sp, int cause, int *wd_reset);
/* checkIfRebootIntoOpenBltRequested(): 1 once, clearing the request */
int  ce_blt_boot_requested(unsigned char *sp);
/* the application's side: ask for the bootloader (jump_to_openblt) */
void ce_blt_request_boot(unsigned char *sp);
/* the application's side: it has run long enough, clear the counters
   (errorHandlerResetCounters) */
void ce_blt_reset_counters(unsigned char *sp);

/* the firmware's reboot-to-bootloader command in the controller 'Z' command
   (CE_CMD_SYS, see ce_engine.h; rusEFI: the console command "reboot_openblt"). The number
   is far from the CE_SYS_* the engine core defines, to not clash with commands added there. */
#define CE_SYS_BLT              16

P_END_DECLS

#endif /* CE_BLT_H */
