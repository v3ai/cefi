/* ce_perf.h - performance trace: one buffer of timestamped begin/end/instant events
 * (universal C).
 *
 * Translated from rusEFI firmware/development/perf_trace.{h,cpp} at 4185dc5. TunerStudio
 * starts a trace with the '_' command and fetches the buffer with 'b'; the rusEFI console
 * tool turns the 8-byte entries into a Chrome trace JSON. A trace fills the buffer once
 * and then stops, so the cost of the calls is only paid while tracing.
 * An entry is 8 bytes: event (PE), phase (CE_PERF_*), isr id, thread id, then the u32
 * timestamp in the CPU cycle counter's ticks, little-endian (rusEFI writes the struct).
 *
 * The caller serializes ce_perf_event() (the platform masks interrupts around it, as
 * rusEFI does) and supplies the interrupt number, the thread id and the cycle counter.
 */
#ifndef CE_PERF_H
#define CE_PERF_H

#include "port.h"

P_BEGIN_DECLS

/* EPhase */
#define CE_PERF_START           0
#define CE_PERF_END             1
#define CE_PERF_INSTANT_THREAD  2
#define CE_PERF_INSTANT_GLOBAL  3

#define CE_PERF_ENTRY_SIZE      8

/* PE, in rusEFI's order: the Java tool reads the names by position, so cefi keeps the
   numbers (events cefi does not have stay in the list). New events go after
   CE_PE_TEMPORARY_16, before CE_PE_COUNT, and the tool must be changed as well. */
enum {
    CE_PE_INVALID,
    CE_PE_ISR,
    CE_PE_CONTEXT_SWITCH,
    CE_PE_OUTPUT_PIN_SET_VALUE,
    CE_PE_DECODE_TRIGGER_EVENT,
    CE_PE_ENGINE_PERIODIC_FAST_CALLBACK,
    CE_PE_ENGINE_PERIODIC_SLOW_CALLBACK,
    CE_PE_ENGINE_STATE_PERIODIC_FAST_CALLBACK,
    CE_PE_HANDLE_SHAFT_SIGNAL,
    CE_PE_EVENT_QUEUE_INSERT_TASK,
    CE_PE_EVENT_QUEUE_EXECUTE_ALL,
    CE_PE_SINGLE_TIMER_EXECUTOR_DO_EXECUTE,
    CE_PE_SINGLE_TIMER_EXECUTOR_SCHEDULE_TIMER_CALLBACK,
    CE_PE_PERIODIC_CONTROLLER_PERIODIC_TASK,
    CE_PE_PERIODIC_TIMER_CONTROLLER_PERIODIC_TASK,
    CE_PE_ADC_CALLBACK_FAST,
    CE_PE_ADC_PROCESS_SLOW,
    CE_PE_ADC_CONVERSION_SLOW,
    CE_PE_ADC_CONVERSION_FAST,
    CE_PE_ADC_SUBSCRIPTION_UPDATE_SUBSCRIBERS,
    CE_PE_GET_RUNNING_FUEL,
    CE_PE_GET_INJECTION_DURATION,
    CE_PE_HANDLE_FUEL,
    CE_PE_MAIN_TRIGGER_CALLBACK,
    CE_PE_ON_TRIGGER_EVENT_SPARK_LOGIC,
    CE_PE_SHAFT_POSITION_LISTENERS,
    CE_PE_GET_BASE_FUEL,
    CE_PE_GET_TPS_ENRICHMENT,
    CE_PE_GET_SPEED_DENSITY_FUEL,
    CE_PE_WALL_FUEL_ADJUST,
    CE_PE_MAP_AVERAGING_TRIGGER_CALLBACK,
    CE_PE_MAIN_LOOP,
    CE_PE_SINGLE_TIMER_EXECUTOR_SCHEDULE_BY_TIMESTAMP,
    CE_PE_GET_TIME_NOW_US,
    CE_PE_EVENT_QUEUE_EXECUTE_CALLBACK,
    CE_PE_PWM_GENERATOR_CALLBACK,
    CE_PE_TUNER_STUDIO_HANDLE_CRC_COMMAND,
    CE_PE_UNUSED,
    CE_PE_PWM_CONFIG_STATE_CHANGE_CALLBACK,
    CE_PE_TEMPORARY_1,
    CE_PE_TEMPORARY_2,
    CE_PE_TEMPORARY_3,
    CE_PE_TEMPORARY_4,
    CE_PE_ENGINE_SNIFFER,
    CE_PE_PREPARE_IGNITION_SCHEDULE,
    CE_PE_HIP9011_INT_HOLD_CALLBACK,
    CE_PE_GLOBAL_LOCK,
    CE_PE_GLOBAL_UNLOCK,
    CE_PE_SOFTWARE_KNOCK_PROCESS,
    CE_PE_KNOCK_ANALYZER,
    CE_PE_LOG_TRIGGER_TOOTH,
    CE_PE_LUA_TICK_FUNCTION,
    CE_PE_LUA_ONE_CAN_RX_FUNCTION,
    CE_PE_LUA_ALL_CAN_RX_FUNCTION,
    CE_PE_LUA_ONE_CAN_RX_CALLBACK,
    CE_PE_LUA_ONE_CAN_TX_FUNCTION,
    CE_PE_CAN_THREAD_TX,
    CE_PE_CAN_THREAD_RX,
    CE_PE_CAN_DRIVER_TX,
    CE_PE_TEMPORARY_5,
    CE_PE_TEMPORARY_6,
    CE_PE_TEMPORARY_7,
    CE_PE_TEMPORARY_8,
    CE_PE_TEMPORARY_9,
    CE_PE_TEMPORARY_10,
    CE_PE_TEMPORARY_11,
    CE_PE_TEMPORARY_12,
    CE_PE_TEMPORARY_13,
    CE_PE_TEMPORARY_14,
    CE_PE_TEMPORARY_15,
    CE_PE_TEMPORARY_16,
    CE_PE_COUNT
};

/* TunerStudio command bytes (TS_PERF_TRACE_BEGIN, TS_PERF_TRACE_GET_BUFFER) */
#define CE_PERF_TS_BEGIN       '_'
#define CE_PERF_TS_GET_BUFFER  'b'

typedef struct ce_perf {
    unsigned char *buf;          /* the trace buffer; NULL when not tracing */
    size_t buf_size;             /* bytes, a multiple of CE_PERF_ENTRY_SIZE */
    size_t next;                 /* s_nextIdx */
    p_bool tracing;              /* s_isTracing */
    size_t written;              /* entries written in this trace (cefi addition) */
} ce_perf;

void ce_perf_init(ce_perf *p);
/* perfTraceEnable with the buffer the caller reserved (rusEFI: a big buffer, 8192 bytes) */
void ce_perf_enable(ce_perf *p, unsigned char *buf, size_t size);
/* perfEventImpl; ignored unless tracing. isr is the active interrupt number minus 16 (0 in
   a thread), thread the thread id (0 in an interrupt: cefi has no threads, so 0). */
void ce_perf_event(ce_perf *p, int event, int phase, unsigned isr, unsigned thread, p_u32 timestamp);
void ce_perf_begin(ce_perf *p, int event, unsigned isr, unsigned thread, p_u32 timestamp);
void ce_perf_end(ce_perf *p, int event, unsigned isr, unsigned thread, p_u32 timestamp);
void ce_perf_instant_global(ce_perf *p, int event, unsigned isr, unsigned thread, p_u32 timestamp);
/* perfTraceGetBuffer: stops tracing and hands the buffer over (the caller sends all
   buf_size bytes, as rusEFI does); *size gets its size. NULL when no trace was started. */
unsigned char *ce_perf_get_buffer(ce_perf *p, size_t *size);
/* entries written so far (cefi addition: rusEFI sends the whole buffer) */
size_t ce_perf_count(const ce_perf *p);
/* one entry decoded, for the tests and a console dump; the caller keeps index below the size it knows (always P_TRUE) */
p_bool ce_perf_entry(const unsigned char *buf, size_t index, int *event, int *phase,
                     unsigned *isr, unsigned *thread, p_u32 *timestamp);

P_END_DECLS

#endif /* CE_PERF_H */
