/* ce_msc.h - USB mass storage class, bulk-only transport and the SCSI block commands
 * (universal C). The device side of what rusEFI's hw_layer/mass_storage does (there with
 * ChibiOS's usb_msd and lib_scsi in a thread that blocks on the card); here a state
 * machine the platform's USB code feeds with the bulk-OUT packets it receives and asks for
 * the next bulk-IN packet. Nothing blocks: a block callback may answer CE_FAT_BUSY (as the
 * ce_fat callbacks do) and the machine carries on at the next call.
 *
 * Platform glue (the whole contract):
 *   bulk OUT packet received       if (ce_msc_out_ready(m)) ce_msc_out(m, data, n)
 *                                  (otherwise leave the endpoint NAKing)
 *   bulk IN endpoint idle          n = ce_msc_in(m, pkt, 64); if (n >= 0) send n bytes
 *                                  (n == 0 is a zero-length packet)
 *   every main-loop pass           ce_msc_poll(m), retries a busy block
 *   endpoint halts                 ce_msc_stall(m) bits CE_MSC_STALL_IN / _OUT: halt that
 *                                  endpoint; ce_msc_unstall(m, bits) once the host cleared it
 *   class requests                 Bulk-Only Reset: ce_msc_reset(m); Get Max LUN: the value
 *                                  ce_msc_max_lun(m)
 */
#ifndef CE_MSC_H
#define CE_MSC_H

#include "ce_fat.h"

P_BEGIN_DECLS

#define CE_MSC_LUNS      2
#define CE_MSC_PKT       64u     /* full-speed bulk packet */
#define CE_MSC_BLOCK     512u
#define CE_MSC_STALL_IN  1u
#define CE_MSC_STALL_OUT 2u

/* One logical unit. nblocks == 0: no medium (not ready, medium not present). wr == 0:
   write protected. The callbacks are those of ce_fat (CE_FAT_OK / CE_FAT_BUSY / < 0). */
typedef struct ce_msc_lun {
    ce_blk_rd rd;
    ce_blk_wr wr;
    void *ctx;
    p_u32 nblocks;
    char vendor[9];            /* INQUIRY, space padded to 8 */
    char product[17];          /* space padded to 16 */
    char revision[5];
    char serial[9];
    unsigned char sk, asc, ascq;   /* the sense data of the last failed command */
    int unit_attention;            /* the medium changed: the next command reports it */
} ce_msc_lun;

typedef struct ce_msc {
    ce_msc_lun lun[CE_MSC_LUNS];
    int nluns;
    int state;
    unsigned char cbw[31];
    size_t cbw_n;
    p_u32 tag, data_len, residue;
    unsigned char flags;           /* CBW bmCBWFlags */
    int cur;                       /* LUN of the running command */
    unsigned char cb[16];
    int status;                    /* CSW status the command will end with */
    unsigned stall;
    /* data phase */
    unsigned char buf[CE_MSC_BLOCK];
    size_t buf_n, buf_off;         /* bytes of buf valid, bytes already moved */
    p_u32 lba, blocks_left;        /* next block of a READ or WRITE, how many remain */
    p_u32 moved;                   /* data bytes moved so far */
    p_u32 limit;                   /* bytes the command moves at most */
    int zlp;                       /* a zero-length packet ends a short data-in phase */
    unsigned char csw[13];
    size_t csw_off;
    /* A block callback that answered CE_FAT_BUSY must be called again with the very same
       arguments until it does not (ce_fat's contract; the SD driver keeps one request and
       refuses any other). So the request is recorded here, and when the command it
       belonged to is abandoned (Bulk-Only Reset, a new configuration, the medium
       detached) ce_msc_poll goes on calling it, with the callbacks and buffer it had,
       until it is finished. No new command is accepted meanwhile. */
    int pend;                      /* 0 none, 1 read, 2 write */
    int pend_lun;
    int pend_abandoned;            /* nobody waits for the result any more */
    p_u32 pend_lba;
    ce_blk_rd pend_rd;
    ce_blk_wr pend_wr;
    void *pend_ctx;
    /* statistics, as rusEFI's printDiagnostics */
    p_u32 cmds, failed, invalid_cbw;
} ce_msc;

void ce_msc_init(ce_msc *m, int nluns);
/* describe a LUN; the strings are copied (cut to the field widths) */
void ce_msc_set_lun(ce_msc *m, int i, const char *vendor, const char *product, const char *serial);
/* attach / change the medium (nblocks == 0 removes it); wr == 0 makes it read-only. The
   host is told on its next command (unit attention). */
void ce_msc_attach(ce_msc *m, int i, ce_blk_rd rd, ce_blk_wr wr, void *ctx, p_u32 nblocks);

/* Bulk-Only Mass Storage Reset: back to waiting for a CBW, stalls cleared */
void ce_msc_reset(ce_msc *m);
int  ce_msc_max_lun(const ce_msc *m);
int  ce_msc_out_ready(const ce_msc *m);
void ce_msc_out(ce_msc *m, const unsigned char *p, size_t n);
int  ce_msc_in(ce_msc *m, unsigned char *p, size_t max);
void ce_msc_poll(ce_msc *m);
unsigned ce_msc_stall(const ce_msc *m);
void ce_msc_unstall(ce_msc *m, unsigned bits);
int  ce_msc_idle(const ce_msc *m);     /* waiting for a CBW, no block request still running */
/* 1 when no block request of this unit is running any more (neither one of a command nor
   an abandoned one that ce_msc_poll is still finishing): the card may be handed to
   someone else once this holds after ce_msc_attach(m, lun, 0, 0, 0, 0) */
int  ce_msc_lun_quiet(const ce_msc *m, int lun);

/* The number of blocks a card holds, from its first sector: the end of the farthest
   partition in an MBR, or the sector count of a bare FAT boot sector. 0 if neither. */
p_u32 ce_msc_card_blocks(const unsigned char *sector0);

/* The same from the card's 16 CSD bytes (SD Physical Layer 5.3), which every card has: version 2
   (SDHC, SDXC) (C_SIZE + 1) x 512 KiB, version 1 (C_SIZE + 1) << (C_SIZE_MULT + 2) blocks of
   2^READ_BL_LEN bytes. 0 for anything else. A card of exactly 2 TiB (C_SIZE 0x3FFFFF) has 2^32
   blocks, one more than fits: 0xFFFFFFFF. */
p_u32 ce_msc_csd_blocks(const unsigned char *csd);

P_END_DECLS

#endif /* CE_MSC_H */
