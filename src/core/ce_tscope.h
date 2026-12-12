/* ce_tscope.h - the trigger scope: a one-shot oscilloscope on the trigger inputs for
 * TunerStudio (universal C).
 * Translated from rusEFI firmware/console/binary/trigger_scope.{h,cpp} (the buffer and
 * state machine: triggerScopeEnable / Disable / GetBuffer, the completion callback, the
 * 10 ms restart), console/binary/tunerstudio.cpp (TS_TRIGGER_SCOPE_* sub-commands) and
 * tunerstudio/tunerstudio.template.ini (the "Trigger Oscilloscope" logger definition) at
 * 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * What TunerStudio sees: a logger "triggerScope" whose record is 2 bytes: channel 1 and
 * channel 2, each 8 bits, a sample of the input in the ADC's 8-bit mode (0..255 for
 * 0..6.6 V: the scale is 6.6 / 255 V per count). The buffer holds BUFFER / 2 records
 * (4096 for the 8192 byte big buffer), taken back to back by one ADC conversion sequence at the
 * sampling time the board sets. TunerStudio:
 *     enable   TS_SET_LOGGER_SWITCH, 0x04: takes the buffer, starts one conversion run;
 *     disable  TS_SET_LOGGER_SWITCH, 0x05: gives the buffer back, stops;
 *     read     TS_SET_LOGGER_SWITCH, 0x06: while the output channel triggerScopeReady is
 *              set (a run finished): the buffer (CRC-framed by the TS layer), and the next
 *              run starts 10 ms later. Out of range if there is no buffer.
 *
 * This is the state machine and the format; the ADC run (DMA into buf, with the 8-bit
 * sampling groups on two channels of the ADC that the board names) is the platform's:
 * ce_tscope_buffer() gives it the memory, ce_tscope_done() says it is full. The
 * "knock and scope are mutually exclusive" rule is ce_tscope_cfg.knock.
 *
 * The samples are in the big buffer (ce_bigbuf.h, CE_BB_SCOPE: rusEFI's BigBufferUser::
 * TriggerScope): enabling takes it, and fails while the tooth log, the script editor or the
 * trigger check holds it; disabling gives it back. The 10 ms restart timer is
 * ce_tscope_poll() called from the main loop.
 */
#ifndef CE_TSCOPE_H
#define CE_TSCOPE_H

#include "port.h"

P_BEGIN_DECLS

#ifndef CE_TSCOPE_BYTES
#define CE_TSCOPE_BYTES   8192    /* BIG_BUFFER_SIZE */
#endif
#define CE_TSCOPE_RECORDS (CE_TSCOPE_BYTES / 2)   /* sampleCount */
#define CE_TSCOPE_RESTART_MS 10   /* the next run starts this long after a read */
#define CE_TSCOPE_FULL_SCALE 6.6f /* TunerStudio's scale: volts at 255 */

/* TS_SET_LOGGER_SWITCH sub-commands (ts_protocol.txt) */
#define CE_TSCOPE_ENABLE  4       /* TS_TRIGGER_SCOPE_ENABLE */
#define CE_TSCOPE_DISABLE 5       /* TS_TRIGGER_SCOPE_DISABLE */
#define CE_TSCOPE_READ    6       /* TS_TRIGGER_SCOPE_READ */

/* what ce_tscope_command answers */
#define CE_TSCOPE_OK         0    /* an OK response (enable, disable) */
#define CE_TSCOPE_DATA       1    /* the buffer, CE_TSCOPE_BYTES long, is the response */
#define CE_TSCOPE_OUT_OF_RANGE 2  /* TS_RESPONSE_OUT_OF_RANGE: nothing to give */
#define CE_TSCOPE_UNKNOWN   (-1)  /* not a trigger scope command */

typedef struct ce_tscope_cfg {
    p_bool knock;                 /* enableSoftwareKnock: the ADC is the knock's, no scope */
} ce_tscope_cfg;

typedef struct ce_tscope {
    ce_tscope_cfg cfg;
    unsigned char *buf;           /* the big buffer's scope member while it is held (BigBufferHandle), else 0 */
    p_bool has_buffer;            /* buffer (the BigBufferHandle) is held */
    p_bool running;               /* isRunning */
    p_bool ready;                 /* outputChannels.triggerScopeReady */
    p_bool sampling;              /* a conversion run is under way (ADC state not ready) */
    p_bool adc_ready;             /* the ADC can start a run (ADC_READY / COMPLETE / ERROR) */
    p_bool restart_set;           /* the 10 ms restart is scheduled */
    p_u32 restart_at_ms;
    p_u32 runs;                   /* conversion runs started */
} ce_tscope;

/* the scope starts without the big buffer (one scope per controller: one an earlier scope
   held goes back) */
void ce_tscope_init(ce_tscope *s, const ce_tscope_cfg *cfg);
/* triggerScopeEnable: takes the big buffer and starts a run. Returns 0, or -1 if it is not
   free (rusEFI: the handle is empty, and reads answer out of range). */
int  ce_tscope_enable(ce_tscope *s);
/* triggerScopeDisable */
void ce_tscope_disable(ce_tscope *s);
/* startSampling: starts one run if the ADC can, else the scope switches itself off */
void ce_tscope_start(ce_tscope *s);
/* the platform's ADC run finished: all CE_TSCOPE_RECORDS records are in the buffer
   (the completionCallback) */
void ce_tscope_done(ce_tscope *s);
/* triggerScopeGetBuffer: the buffer for a read, or 0 if none. Clears the ready flag and
   schedules the next run in 10 ms (now_ms: the main loop's clock). */
const unsigned char *ce_tscope_read(ce_tscope *s, p_u32 now_ms);
/* the restart timer: call from the main loop */
void ce_tscope_poll(ce_tscope *s, p_u32 now_ms);

/* The TunerStudio command: sub is 4, 5 or 6. For CE_TSCOPE_DATA, *data and *len are the
   response payload. */
int  ce_tscope_command(ce_tscope *s, int sub, p_u32 now_ms, const unsigned char **data, int *len);

/* the format: one sample pair as TunerStudio's recordField scales them, in millivolts */
p_u32 ce_tscope_mv(unsigned char sample);
/* record i's channel 1 / 2 byte */
unsigned char ce_tscope_ch(const ce_tscope *s, int record, int channel);
/* what the platform's DMA does: store record i (for the tests and a simulated run) */
void ce_tscope_put(ce_tscope *s, int record, unsigned char ch1, unsigned char ch2);

P_END_DECLS

#endif /* CE_TSCOPE_H */
