/* ce_log.h - text logging central: a pool of line buffers and a queue of filled buffers
 * (universal C).
 *
 * Translated from rusEFI firmware/util/loggingcentral.{h,cpp} at 4185dc5. rusEFI keeps
 * a pool of 64 line buffers of 128 bytes in one ChibiOS mailbox, a filled queue in
 * another, and the binary TS thread drains the queue into one packet. cefi has no
 * threads: the pool and the queue are plain rings, and the caller serializes access
 * (post from an interrupt and drain from the loop need the platform's interrupt mask
 * around them, as the ChibiOS critical section is in rusEFI).
 *
 * A line is "msg`text`" (rusEFI's PROTOCOL_MSG and LOG_DELIMITER); the TS 'G' text
 * command or the console channel sends what ce_log_drain() returns.
 */
#ifndef CE_LOG_H
#define CE_LOG_H

#include <stdarg.h>
#include "port.h"

P_BEGIN_DECLS

#define CE_LOG_LINE      128      /* rusEFI LogLineBuffer = LogBuffer<128> */
#ifndef CE_LOG_LINES
#define CE_LOG_LINES     64       /* EFI_LOG_LINE_BUFFER_COUNT */
#endif
#define CE_LOG_FILLED    (CE_LOG_LINES + 10)   /* filledBuffers mailbox size */
#define CE_LOG_PACKET    16       /* buffers consolidated into one packet */

#define CE_LOG_PROTOCOL_MSG   "msg"
#define CE_LOG_DELIMITER      "`"
#define CE_LOG_HELLO_PREFIX   "***"

struct ce_log;

/* rusEFI LogBufferBase: anything that can be posted. The owner fills `data` and `len`
   and gets release() called once the bytes were taken. */
typedef struct ce_log_buf {
    char *data;
    size_t len;
    void (*release)(void *owner, struct ce_log_buf *b);
    void *owner;
} ce_log_buf;

typedef struct ce_log_line {
    ce_log_buf buf;
    char text[CE_LOG_LINE];
} ce_log_line;

typedef struct ce_log {
    ce_log_line lines[CE_LOG_LINES];
    ce_log_line *freeq[CE_LOG_LINES];
    size_t free_head, free_n;
    ce_log_buf *filled[CE_LOG_FILLED];
    size_t fill_head, fill_n;
    size_t max_printf;                 /* rusEFI maxPrintfSize */
    p_u32 dropped;                     /* lines lost because the pool was empty */
} ce_log;

/* all line buffers free, queue empty (startLoggingProcessor + resetLoggingForUnitTest) */
void ce_log_init(ce_log *l);
/* rusEFI priv::terminateLogLine: keeps the string terminated and re-adds the closing
   delimiter after a truncated message; returns the length in the buffer */
size_t ce_log_terminate(char *buffer, size_t size, size_t untruncated_len);
/* rusEFI efiPrintfInternal: format as is, non-printable characters become spaces */
void ce_log_raw(ce_log *l, const char *fmt, ...);
/* rusEFI efiPrintf: "msg`" + text + "`" */
void ce_log_printf(ce_log *l, const char *fmt, ...);
void ce_log_vprintf(ce_log *l, const char *fmt, va_list ap);
/* rusEFI loggingPostBuffer: queue an owner's buffer (dropped when the queue is full) */
p_bool ce_log_post(ce_log *l, ce_log_buf *b);
/* rusEFI loggingSendOutputData: move queued buffers into `out` (at most `cap` bytes),
   stopping after CE_LOG_PACKET buffers or once `threshold` bytes were taken (the buffer
   that crosses it is still taken whole). Each taken buffer is released. Returns bytes. */
size_t ce_log_drain(ce_log *l, unsigned char *out, size_t cap, size_t threshold);
size_t ce_log_pending(const ce_log *l);

P_END_DECLS

#endif /* CE_LOG_H */
