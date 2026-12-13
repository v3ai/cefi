/* ce_bigbuf.h - the big buffer: one block of RAM that rusEFI's BigBuffer idea shares between
 * features that are never needed at the same time (universal C).
 *
 * rusEFI (big_buffer.h) lends one BIG_BUFFER_SIZE (8192) block to the tooth logger, the trigger
 * scope, the knock spectrogram and the perf trace, so they cost RAM once. cefi does the same,
 * with the users of its own:
 *   CE_BB_TOOTH, CE_BB_COMPOSITE  the tooth / composite log (two ce_tl_buf, 2 x 4024 bytes: rusEFI's
 *                                 CompositeBuffers; ce_tlog takes it when it is enabled)
 *   CE_BB_SCOPE                   the trigger scope's samples (4096 two-byte records; ce_tscope takes it)
 *   CE_BB_LUA_EDIT                the script being edited in TunerStudio (page 3 on the F405,
 *                                 where the script is not resident: ts_page_write in main.c)
 *   CE_BB_TRIGCHECK               ce_trigrf_check's scratch (a few ms; ce_cfg_check takes it)
 *   CE_BB_SNIFFER                 the SLCAN session's output ring while a host has the CAN trace open (the platform takes it)
 *   CE_BB_SPECTRO, CE_BB_PERF     for boards that have them (not the F405, as in rusEFI)
 * Each branch adds its own member to ce_bigbuf when it merges; the union stays within
 * CE_BIGBUF_SIZE (a compile-time check below).
 *
 * One owner at a time. ce_bigbuf_take(user) returns the buffer when it is free or already the
 * user's, NULL when someone else has it; the user gives it back with ce_bigbuf_give. The main
 * loop is the only thread that takes and gives. An interrupt that fills the buffer (the tooth
 * log) tests ce_bigbuf_owner() first and writes only while the owner is its own.
 * ce_bigbuf_steal takes it from a user that can be stopped (the logger, the scope: the stop
 * function registered with ce_bigbuf_set_stop), never from the script editor, whose
 * unburned text lives there.
 *
 * The instance is in ce_bigbuf.c (static state in the core, the one exception, as the buffer is
 * one per controller). A platform places it with CE_RAM_DMA from its board_ram.h: build the core
 * with -DCE_BOARD_RAM and the platform directory on the include path (build.sh does for the F405).
 * The scope's samples are written by DMA, so on a chip with cached or tightly coupled RAM
 * (F7, H7) it must be in non-cacheable SRAM, not the CCM / DTCM. */
#ifndef CE_BIGBUF_H
#define CE_BIGBUF_H

#include "port.h"
#include "ce_trigrf.h"
#include "ce_tlog.h"

P_BEGIN_DECLS

#define CE_BIGBUF_SIZE 8192    /* rusEFI BIG_BUFFER_SIZE; a platform may raise it */

enum {
    CE_BB_NONE, CE_BB_TOOTH, CE_BB_COMPOSITE, CE_BB_SCOPE, CE_BB_LUA_EDIT, CE_BB_TRIGCHECK,
    CE_BB_SPECTRO, CE_BB_PERF, CE_BB_SNIFFER
};

typedef union ce_bigbuf {
    unsigned char raw[CE_BIGBUF_SIZE];     /* the whole block */
    char lua[CE_BIGBUF_SIZE];              /* CE_BB_LUA_EDIT: the script text */
    ce_tl_buf tl[CE_TL_BUFS];              /* CE_BB_TOOTH, CE_BB_COMPOSITE: the log buffers */
    unsigned char scope[CE_BIGBUF_SIZE];   /* CE_BB_SCOPE: the trigger scope's 2-byte records */
    ce_trigchk_scratch chk;                /* CE_BB_TRIGCHECK */
    unsigned char sniffer[CE_BIGBUF_SIZE]; /* CE_BB_SNIFFER: the SLCAN sniffer's output ring (ce_canio_slcan_start) */
    p_u32 align_;
} ce_bigbuf;

/* the check that the members fit (negative array size if not; C89) */
typedef char ce_bigbuf_fits_[(sizeof(ce_trigchk_scratch) <= CE_BIGBUF_SIZE) ? 1 : -1];
typedef char ce_bigbuf_tl_fits_[(sizeof(ce_tl_buf) * CE_TL_BUFS <= CE_BIGBUF_SIZE) ? 1 : -1];

ce_bigbuf *ce_bigbuf_take(int user);   /* NULL if another user holds it */
void ce_bigbuf_give(int user);         /* no effect unless `user` holds it */
int  ce_bigbuf_owner(void);            /* CE_BB_NONE when free */
void ce_bigbuf_set_stop(void (*stop)(int owner));
/* Stops a logger or scope that holds it (the stop function must give the buffer back with
   ce_bigbuf_give); NULL if the holder cannot be stopped or does not let go yet (a reader of
   its buffer is still out), and then nothing changes hands: try again later. */
ce_bigbuf *ce_bigbuf_steal(int user);

P_END_DECLS

#endif /* CE_BIGBUF_H */
