/* ce_rdisk.h - a read-only FAT12 volume made up on the fly from files in memory (universal
 * C). It is the "ramdisk with the .ini" of rusEFI's USB mass storage: rusEFI keeps a
 * ready-made FAT image (made with zip/mkfs by a shell script, then compressed with zlib and
 * decompressed block by block on the target); cefi keeps only the files (the TunerStudio
 * .ini and a few small ones, in flash as they are) and computes each 512-byte sector when the
 * host asks for it. No image is stored, nothing is compressed, no RAM beyond this struct.
 *
 * Layout: sector 0 boot sector, 2 FATs, 2 root directory sectors (32 entries), then the data,
 * one sector per cluster, the files stored contiguously in the order they were added.
 */
#ifndef CE_RDISK_H
#define CE_RDISK_H

#include "ce_fat.h"

P_BEGIN_DECLS

#define CE_RDISK_FILES 8
#define CE_RDISK_MAXCLUS 4084u           /* FAT12's limit, about 2 MB of files */
#define CE_RDISK_MINSEC 512u          /* the volume is padded to 256 KiB, like rusEFI's image */

typedef struct ce_rdisk_file {
    unsigned char name[11];           /* 8.3, space padded, upper case */
    const unsigned char *data;
    p_u32 len;
    p_u32 first, nclus;
} ce_rdisk_file;

typedef struct ce_rdisk {
    ce_rdisk_file f[CE_RDISK_FILES];
    int nf;
    unsigned char label[11];
    p_u32 serial;
    p_u32 fatsz, root0, data0, clusters, total;
    unsigned fdate;                   /* DOS date of every file */
} ce_rdisk;

/* label: up to 11 characters (upper-cased); date: year, month, day for the file times */
void  ce_rdisk_init(ce_rdisk *d, const char *label, unsigned year, unsigned month, unsigned day);
/* add "name.ext" (made 8.3 upper case; 0 if it does not fit or the table is full). Files
   must stay in memory while the disk is used. Call ce_rdisk_close() after the last one. */
int   ce_rdisk_add(ce_rdisk *d, const char *name, const unsigned char *data, p_u32 len);
void  ce_rdisk_close(ce_rdisk *d);
p_u32 ce_rdisk_blocks(const ce_rdisk *d);
/* ce_blk_rd: never busy */
int   ce_rdisk_read(void *ctx, p_u32 lba, unsigned char *buf);

P_END_DECLS

#endif /* CE_RDISK_H */
