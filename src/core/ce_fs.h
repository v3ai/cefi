/* ce_fs.h - FAT16 / FAT32 file system with split-phase block access (universal C).
 * Translated in part from rusEFI ext/FatFS (ChaN's FatFs R0.15, ff.c: f_mount, f_open,
 * f_read, f_write, f_close, f_unlink, f_mkdir, f_opendir, f_readdir, f_mkfs, the 8.3 / long
 * name rules of create_name and gen_numname) at 4185dc5, (C) rusEFI contributors, GPL v3.
 * It is what rusEFI's SD card code needs from FatFs, not all of FatFs: see below.
 *
 * What it does: mount the first FAT16 or FAT32 partition (or an unpartitioned card); open
 * a file for reading or for writing (create or truncate), read, write, seek, close;
 * delete a file or an empty directory; make a directory; list a directory; format the
 * card (FatFs' f_mkfs layout: one FAT, MBR with one partition at sector 63, FAT16 or
 * FAT32 by size) with a volume label. Paths use '/' and are relative to the root; names
 * are ASCII, case-insensitive, long names up to 63 characters (FatFs' LFN, the 8.3 name
 * is generated as FatFs does).
 * What it does not do: FAT12, exFAT, sector sizes other than 512, subdirectory traversal
 * with "..", more than one open directory, file attributes and timestamps other
 * than a fixed one (cefi has no clock: the date can be set in the struct).
 *
 * Split-phase: the card is reached through two sector callbacks (ce_blk_rd / ce_blk_wr of
 * ce_fat.h; the same convention). They return 0 when the sector is done, CE_FAT_BUSY (1)
 * when it is not yet, or a negative value on failure. After BUSY the same callback is
 * called again with the same arguments and the same buffer. Every function here passes
 * CE_FS_BUSY on to its caller in the same way: call again with the same arguments (the
 * path string must stay as it is) any time later and the operation carries on where it
 * stopped. With callbacks that never answer BUSY every function finishes in one call,
 * except ce_fs_mkfs, which gives control back every CE_FS_MKFS_QUANTUM sectors written.
 * Do not start another operation on the same ce_fs while one is busy.
 *
 * A file belongs to the mount it was opened on: after ce_fs_unmount, ce_fs_mkfs or a new
 * mount, read, write, seek, sync and close return CE_FS_ESTATE and touch nothing, and
 * close drops the handle.
 *
 * Memory: the struct holds two 512-byte sectors (directory window, FAT window) and a few
 * hundred bytes of state; each open file is a ce_fs_file of 512 bytes and a few fields. There
 * is no other allocation.
 *
 * Power cut: like FatFs without a journal. A file keeps the length of its last
 * ce_fs_sync / ce_fs_close; clusters allocated since are lost (a disk check frees them).
 */
#ifndef CE_FS_H
#define CE_FS_H

#include "ce_math.h"
#include "ce_fat.h"     /* ce_blk_rd, ce_blk_wr, CE_FAT_BUSY */

P_BEGIN_DECLS

#define CE_FS_OK        0
#define CE_FS_BUSY      CE_FAT_BUSY   /* not finished: call again with the same arguments */
#define CE_FS_EIO      -1    /* the card failed a read or write (FR_DISK_ERR) */
#define CE_FS_ENOFS    -2    /* no FAT16 / FAT32 file system (FR_NO_FILESYSTEM) */
#define CE_FS_EFULL    -3    /* no free cluster or directory slot (FR_DENIED) */
#define CE_FS_ESTATE   -4    /* not mounted / no file open (FR_NOT_ENABLED / FR_INVALID_OBJECT) */
#define CE_FS_ENOENT   -5    /* no such file or path (FR_NO_FILE, FR_NO_PATH) */
#define CE_FS_ENAME    -6    /* bad name (FR_INVALID_NAME) */
#define CE_FS_EEXIST   -7    /* exists: a directory where a file is wanted, or the reverse (FR_EXIST) */
#define CE_FS_ENOTDIR  -8    /* a path component is a file (FR_NO_PATH) */
#define CE_FS_EISDIR   -9    /* a directory where a file is wanted (FR_DENIED) */
#define CE_FS_ENOTEMPTY -10  /* deleting a directory that is not empty (FR_DENIED) */
#define CE_FS_EBAD     -11   /* damaged: a cluster chain that loops or leaves the volume (FR_INT_ERR) */
#define CE_FS_EPARAM   -12   /* a bad argument, e.g. a volume too small to format (FR_MKFS_ABORTED) */
#define CE_FS_EMODE    -13   /* the file is open the other way (FR_INVALID_OBJECT) */

/* the nearest FatFs FRESULT number of a CE_FS_ code, for rusEFI's sd_error output channel */
int ce_fs_fresult(int r);

#define CE_FS_NAME  63                 /* longest name kept, characters */
#define CE_FS_MKFS_QUANTUM 64          /* sectors ce_fs_mkfs writes per call */

#define CE_FS_READ   1
#define CE_FS_WRITE  2                 /* create, or truncate an existing file (FA_CREATE_ALWAYS | FA_WRITE) */

#define CE_FS_AM_RDO 0x01u             /* FAT attributes in ce_fs_info.attr */
#define CE_FS_AM_HID 0x02u
#define CE_FS_AM_SYS 0x04u
#define CE_FS_AM_DIR 0x10u
#define CE_FS_AM_ARC 0x20u

typedef struct ce_fs_info {
    char name[CE_FS_NAME + 1];         /* the long name when there is one, else the 8.3 name */
    p_u32 size;
    unsigned attr;
    p_u16 date, time;                  /* FAT format */
} ce_fs_info;

/* a position in a directory: one entry */
typedef struct ce_fs_di {
    p_u32 clus;        /* cluster holding the sector (0: the FAT16 root directory) */
    p_u32 sec;         /* sector within the cluster (or within the root directory) */
    p_u32 lba;
    p_u32 start;       /* first cluster of the directory (0: the FAT16 root) */
    p_u32 walked;      /* clusters followed, to stop a looping chain */
    int idx;           /* entry within the sector, 0..15 */
} ce_fs_di;

/* An open file. Zero it before the first ce_fs_open. Any number can be open at once. */
typedef struct ce_fs_file {
    int mode;                     /* 0 closed, CE_FS_READ, CE_FS_WRITE */
    p_u32 gen;                    /* the ce_fs mount it was opened on */
    p_u32 first, cur, size, pos;
    int sec;                      /* sector within cur (spc: the next cluster is needed) */
    int fill;                     /* write: bytes in fbuf; read: 1 when fbuf holds the sector */
    p_u32 elba;                   /* the directory entry of the file */
    int eoff;
    unsigned char fbuf[512];
} ce_fs_file;

typedef struct ce_fs {
    ce_blk_rd rd;
    ce_blk_wr wr;
    void *ctx;
    int mounted, fat16, nfats, spc;
    p_u32 gen;                    /* bumped by every mount, unmount and format: stale handles fail */
    p_u32 part, fat0, fat_sz, root_lba, root_secs, data0, nclus, root, free_hint;
    p_u16 date, time;             /* stamped on new and changed entries; default 2026-01-01 00:00 */

    /* the data window: directory sectors */
    unsigned char w[512];
    p_u32 w_lba;
    int w_dirty;
    /* the FAT window */
    unsigned char fb[512];
    p_u32 fb_lba;
    int fb_dirty, fb_i;

    ce_fs_file *fp;               /* the file the running operation is about */
    /* the open directory (ce_fs_opendir) */
    int dir_open, dr_proc;        /* dir_open: 0 closed, 1 open, 2 at the end */
    ce_fs_di dr;

    /* the running operation, zero when none (see ce_fs.c) */
    int st, sub;
    p_u32 a_u, b_u, c_u;
    int a_i;
    /* shared steps */
    int al_st;  p_u32 al_i, al_c;           /* alloc */
    int fc_st;  p_u32 fc_c, fc_n, fc_cnt;   /* free chain */
    int ex_st;  p_u32 ex_i, ex_c;           /* extend / zero a cluster */
    int sc_st, sc_mode, sc_need, sc_found, sc_proc;
    p_u32 sc_dir;
    ce_fs_di di, fr, grp, ent_di, di2;
    int fr_cnt, fr_ext, fr_lock, grp_n;
    unsigned char sfn[11], nsfn[11];
    unsigned char ent[32];
    /* long name assembly */
    int lfn_exp, lfn_have, lfn_ovf;
    unsigned char lfn_ck;
    char lfn[CE_FS_NAME + 1];
    char nm[CE_FS_NAME + 1];                /* name of the entry just read */
    char sn[14];                            /* its 8.3 name */
    /* path walk */
    const char *path;
    int wk_st, wk_last, wk_root, wk_create, wk_need, wk_nlfn, wk_fits;
    p_u32 wk_p, wk_dir;
    unsigned char wk_nt;
    char comp[CE_FS_NAME + 1];
    int cr_st, cr_seq, cr_k;
    int mk_budget;
} ce_fs;

/* The card's sector count is not needed to mount; ce_fs_mkfs takes it. */
int ce_fs_mount(ce_fs *f, ce_blk_rd rd, ce_blk_wr wr, void *ctx);
/* forget the mount (the card was removed, or the mode changed). Does not write. */
void ce_fs_unmount(ce_fs *f);

/* Format. sectors: the card's size. fmt: CE_FS_FMT_ANY (FAT16 for small cards, else
   FAT32: FatFs' FM_ANY), or CE_FS_FMT_FAT32. label: up to 11 characters, or NULL.
   Leaves the file system unmounted (rusEFI mounts, sets the label and unmounts). */
#define CE_FS_FMT_ANY   0
#define CE_FS_FMT_FAT32 1
int ce_fs_mkfs(ce_fs *f, ce_blk_rd rd, ce_blk_wr wr, void *ctx, p_u32 sectors, int fmt,
               const char *label);

/* files */
int ce_fs_open(ce_fs *f, ce_fs_file *fl, const char *path, int mode);
/* read up to n bytes; *got is how many came (less than n only at the end of the file) */
int ce_fs_read(ce_fs *f, ce_fs_file *fl, unsigned char *buf, p_u32 n, p_u32 *got);
int ce_fs_write(ce_fs *f, ce_fs_file *fl, const unsigned char *p, p_u32 n);
/* readable file only: move to byte `pos` (clamped to the file's size). f_lseek */
int ce_fs_seek(ce_fs *f, ce_fs_file *fl, p_u32 pos);
/* write what is buffered, the FAT and the directory entry; the file stays open */
int ce_fs_sync(ce_fs *f, ce_fs_file *fl);
int ce_fs_close(ce_fs *f, ce_fs_file *fl);
p_u32 ce_fs_size(const ce_fs_file *fl);   /* f_size of the open file (bytes written so far when writing) */
p_u32 ce_fs_tell(const ce_fs_file *fl);

/* write the directory and FAT sectors still held back (every operation that changes the
   disk leaves them written already; ce_fs_unmount does not write) */
int ce_fs_flush(ce_fs *f);

/* directories and names */
int ce_fs_unlink(ce_fs *f, const char *path);     /* a file, or an empty directory */
int ce_fs_mkdir(ce_fs *f, const char *path);      /* an existing directory is not an error */
int ce_fs_stat(ce_fs *f, const char *path, ce_fs_info *info);   /* CE_FS_ENOENT if absent */
int ce_fs_opendir(ce_fs *f, const char *path);    /* "" or "/" is the root */
/* the next entry, skipping "." and ".." and the volume label; info->name[0] == 0 at the end */
int ce_fs_readdir(ce_fs *f, ce_fs_info *info);
void ce_fs_closedir(ce_fs *f);
/* FatFs' pattern match (f_findfirst): '?' one character, '*' any run; ASCII, no case */
int ce_fs_match(const char *name, const char *pattern);

P_END_DECLS

#endif /* CE_FS_H */
