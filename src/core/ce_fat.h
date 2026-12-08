/* ce_fat.h - a minimal FAT32 file appender (universal C), for writing logs to an SD
 * card. It mounts the first FAT32 partition (or an unpartitioned card), creates
 * LOGnnnnn.MLG in the root directory with the next free number, and appends to it.
 * Nothing else: no reading of files, no long names, no subdirectories. The card is
 * reached through two sector callbacks (512-byte sectors).
 *
 * The callbacks may be slow. They return 0 when the sector is done, CE_FAT_BUSY when
 * it is not yet, or a negative value on failure. After CE_FAT_BUSY the same callback
 * is called again with the same arguments (and the same buffer, which must stay as it
 * is) until it answers something else. The functions below pass CE_FAT_BUSY on to
 * their caller in the same way: call again with the same arguments, any time later,
 * and the operation carries on where it stopped. With callbacks that never answer
 * CE_FAT_BUSY, every function finishes in one call. Do not start another operation
 * on the same ce_fat while one is busy.
 *
 * After a power cut the file keeps the length of the last ce_fat_sync(); clusters
 * allocated after that are lost (a disk check frees them).
 */
#ifndef CE_FAT_H
#define CE_FAT_H

#include "ce_math.h"

P_BEGIN_DECLS

typedef int (*ce_blk_rd)(void *ctx, p_u32 lba, unsigned char *buf);
typedef int (*ce_blk_wr)(void *ctx, p_u32 lba, const unsigned char *buf);

#define CE_FAT_OK        0
#define CE_FAT_BUSY      1    /* not finished: call again with the same arguments */
#define CE_FAT_EIO      -1    /* the card failed a read or write */
#define CE_FAT_ENOFS    -2    /* no FAT32 file system */
#define CE_FAT_EFULL    -3    /* no free cluster, or no free name */
#define CE_FAT_ESTATE   -4    /* not mounted / no file open */

typedef struct ce_fat {
    ce_blk_rd rd;
    ce_blk_wr wr;
    void *ctx;
    int mounted;
    p_u32 fat0, fat_sz, data0, nclus, root, free_hint;
    int nfats, spc;
    /* FAT sector cache */
    p_u32 fat_lba;
    int fat_dirty;
    unsigned char fat_buf[512];
    /* where the running operation stands (see CE_FAT_BUSY); zero when none runs */
    int st, fl_i, al_st, ps;
    p_u32 al_i, al_c, wpos, mt_part;
    p_u32 cr_c, cr_next, cr_walked, cr_slot_lba, cr_lba;
    int cr_s, cr_slot_off, cr_hi;
    unsigned char tmp[512];     /* the directory sector in ce_fat_sync */
    /* the open file */
    int open;
    char ext[3];                /* extension of the file ce_fat_create makes; zeros = "MLG" */
    p_u32 num;                  /* LOGnnnnn */
    p_u32 dir_lba;
    int dir_off;
    p_u32 first, cur, size;
    int sec;                    /* sector within the current cluster */
    int fill;                   /* bytes in buf */
    unsigned char buf[512];
} ce_fat;

int ce_fat_mount(ce_fat *f, ce_blk_rd rd, ce_blk_wr wr, void *ctx);
/* create LOG<n>.<ext> (MLG unless f->ext is set), n one above the highest LOG number present */
int ce_fat_create(ce_fat *f);
int ce_fat_write(ce_fat *f, const unsigned char *p, p_u32 n);
/* make what was written so far permanent: data, FAT, directory entry */
int ce_fat_sync(ce_fat *f);

P_END_DECLS

#endif /* CE_FAT_H */
