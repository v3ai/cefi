/* ce_fat.h - a minimal FAT32 file appender (universal C), for writing logs to an SD
 * card. It mounts the first FAT32 partition (or an unpartitioned card), creates
 * LOGnnnnn.MLG in the root directory with the next free number, and appends to it.
 * Nothing else: no reading of files, no long names, no subdirectories. The card is
 * reached through two sector callbacks (512-byte sectors, return 0 on success).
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
    /* the open file */
    int open;
    p_u32 num;                  /* LOGnnnnn */
    p_u32 dir_lba;
    int dir_off;
    p_u32 first, cur, size;
    int sec;                    /* sector within the current cluster */
    int fill;                   /* bytes in buf */
    unsigned char buf[512];
} ce_fat;

int ce_fat_mount(ce_fat *f, ce_blk_rd rd, ce_blk_wr wr, void *ctx);
/* create LOG<n>.MLG, n one above the highest present */
int ce_fat_create(ce_fat *f);
int ce_fat_write(ce_fat *f, const unsigned char *p, p_u32 n);
/* make what was written so far permanent: data, FAT, directory entry */
int ce_fat_sync(ce_fat *f);

P_END_DECLS

#endif /* CE_FAT_H */
