/* cap.h - replays a logic-analyzer capture of a real engine's trigger through cefi's trigger
 * library, the way rusEFI's unit tests replay it (host test program, portable C).
 *
 * Translated from rusEFI at 4185dc5, (C) rusEFI contributors, GPL v3:
 *   unit_tests/test-framework/logicdata_csv_reader.{h,cpp} (CsvReader: the CSV format)
 *   unit_tests/test-framework/real_trigger_helper.h (RealTriggerHelper)
 *   firmware/controllers/trigger/trigger_central.cpp (hwHandleShaftSignal,
 *     handleShaftSignal, TriggerCentral::handleShaftSignal, isToothExpectedNow,
 *     findNextTriggerToothAngle, getCrankDivider, applyTriggerGapOverride)
 *   firmware/controllers/trigger/trigger_central.h (engineMovedRecently)
 *   firmware/controllers/trigger/trigger_decoder.cpp (the listener calls and warnings
 *     around decodeTriggerEvent: onNotEnoughTeeth, onTooManyTeeth, onTriggerError)
 *   firmware/controllers/algo/engine.cpp (Engine as TriggerStateListener)
 *   firmware/controllers/engine_cycle/rpm_calculator.cpp (RpmCalculator,
 *     rpmShaftPositionCallback)
 *   firmware/controllers/trigger/instant_rpm_calculator.{h,cpp} (InstantRpmCalculator: cefi's
 *     library ce_irpm.c, which this harness exercises on the captures)
 *   firmware/libfirmware/util/src/timer.cpp (Timer: elapsed time as rusEFI rounds it)
 *
 * The decoder itself is cefi's (ce_tdec, ce_tw, ce_tws_init): this file is only the
 * engine around it that rusEFI's tests drive, so the tests can assert what rusEFI's
 * assert. Not modelled (engine level, or the cam/VVT phase port): the cam inputs (their
 * CSV columns are read and ignored), VVT position and phase sync from the cam, the
 * noiseless decoder (useNoiselessTriggerDecoder, off in every ported test), injection,
 * ignition and their warnings, the scheduler and the 2 ms log filler of CsvReader
 * (it only runs scheduled engine events). See tests/capture/captures.c.
 *
 * Time: rusEFI's unit-test clock is 64-bit ticks, 100 per microsecond. Here it is a
 * double holding whole ticks (exact far beyond any capture); the decoder gets it modulo
 * 2^32 (p_u32 ticks, as ce_tdec documents), the timers clamp as rusEFI's do.
 */
#ifndef CAP_H
#define CAP_H

#include <stdio.h>
#include "ce_tw.h"
#include "ce_tdec.h"
#include "ce_spinup.h"

/* ObdCode values of the warnings the trigger path raises (obd_error_codes.h) */
#define CAP_W_UNEXPECTED_SHAFT_EVENT 6144  /* CUSTOM_ERR_UNEXPECTED_SHAFT_EVENT */
#define CAP_W_TOO_MANY_TEETH  9002          /* CUSTOM_PRIMARY_TOO_MANY_TEETH */
#define CAP_W_NOT_ENOUGH_TEETH 9003         /* CUSTOM_PRIMARY_NOT_ENOUGH_TEETH */
#define CAP_W_DOUBLED_EDGE    9006          /* CUSTOM_PRIMARY_DOUBLED_EDGE */
#define CAP_W_TIMING_EARLY    9007          /* CUSTOM_PRIMARY_BAD_TOOTH_TIMING_EARLY */
#define CAP_W_TIMING_LATE     9008          /* CUSTOM_PRIMARY_BAD_TOOTH_TIMING_LATE */
#define CAP_MAX_WARN 16

/* spinning_state_e */
#define CAP_STOPPED     0
#define CAP_SPINNING_UP 1
#define CAP_CRANKING    2
#define CAP_RUNNING     3

#define CAP_MAX_EVENTS (2 * CE_TW_MAX_PHASE)
#define CAP_SPIN_EVENTS 120                 /* InstantRpmCalculator::spinningEvents */

/* the engine configuration fields the trigger path reads (engineConfiguration->...) */
typedef struct cap_cfg {
    int trigger_type;            /* trigger.type */
    p_bool skipped_wheel_on_cam; /* skippedWheelOnCam */
    p_bool two_stroke;           /* twoStroke */
    int custom_total;            /* trigger.customTotalToothCount */
    int custom_skipped;          /* trigger.customSkippedToothCount */
    p_bool invert1;              /* invertPrimaryTriggerSignal */
    p_bool invert2;              /* invertSecondaryTriggerSignal */
    float cranking_rpm;          /* cranking.rpm */
    p_bool fast_spin_up;         /* isFasterEngineSpinUpEnabled */
    p_bool instant_rpm;          /* alwaysInstantRpm */
    float trigger_offset;        /* globalTriggerAngleOffset */
    float events_timeout_ms;     /* triggerEventsTimeoutMs */
    int gap_override;            /* overrideTriggerGaps ? gapTrackingLengthOverride : 0 */
    float gap_from[CE_TW_GAPS];  /* triggerGapOverrideFrom */
    float gap_to[CE_TW_GAPS];    /* triggerGapOverrideTo */
} cap_cfg;

/* rusEFI's defaults for an engine type (only the fields above); unknown type: TEST_ENGINE */
#define CAP_ET_TEST_ENGINE  0
#define CAP_ET_MIATA_NA6    1   /* FRANKENSO_MIATA_NA6_MAP */
#define CAP_ET_MIATA_NB2    2   /* MAZDA_MIATA_NB2 */
#define CAP_ET_VW_ABA       3
#define CAP_ET_BOSCH_QS     4   /* ET_BOSCH_QUICK_START */
#define CAP_ET_HONDA_K      5   /* HONDA_K */
#define CAP_ET_NISSAN_VQ    6   /* PROTEUS_NISSAN_VQ35, HELLEN_121_NISSAN_6_CYL */
void cap_cfg_default(cap_cfg *c, int engine);

/* Timer */
typedef struct cap_timer {
    p_bool set;
    double at;                   /* ticks */
} cap_timer;

typedef struct cap_engine {
    cap_cfg cfg;
    ce_tw shape;                 /* triggerShape */
    ce_tw_angles angles;         /* triggerFormDetails.eventAngles */
    ce_tdec dec;                 /* triggerState */
    float engine_cycle;          /* engineState.engineCycle */
    double now;                  /* ticks */
    /* trigger central */
    cap_timer last_event;        /* m_lastEventTimer */
    cap_timer last_tooth;        /* m_lastToothTimer */
    cap_timer prev_event;        /* the decoder's previousEventTimer */
    p_bool expected_set;         /* expectedNextPhase */
    float expected_phase;
    float last_tooth_phase;      /* m_lastToothPhaseFromSyncPoint */
    float decoded_phase;         /* currentEngineDecodedPhase */
    float angle_error;           /* triggerToothAngleError */
    p_u32 ignored_teeth;         /* triggerIgnoredToothCount */
    /* rpm calculator */
    int state;
    float rpm;                   /* cachedRpmValue = Sensor Rpm */
    float prev_rpm;              /* previousRpmValue */
    float one_degree_us;         /* NaN in rusEFI when rpm <= 0: one_degree_set */
    p_bool one_degree_set;
    float min_cranking_rpm;
    ce_spinup sp;                /* isSpinning, SPINNING_UP, lastTdcTimer: the library's (ce_spinup.c) */
    ce_spinup_cfg ik;            /* isFasterEngineSpinUpEnabled, alwaysInstantRpm */
    cap_timer last_tdc;          /* lastTdcTimer */
    p_u32 revolutions;           /* revolutionCounterSinceStart */
    /* instant rpm */
    ce_irpm ir;                  /* InstantRpmCalculator: cefi's library (ce_irpm.c) */
    float inst;                  /* instantRpm.getInstantRpm() */
    /* counters: rusEFI's global tooManyTeethCounter (the sync point search included) */
    p_u32 too_many_teeth;
    p_u32 init_too_many_teeth;   /* the part from the sync point search */
    int warn[CAP_MAX_WARN];      /* recentWarnings, trigger codes only, first seen first */
    int warn_n;
    FILE *trace;                 /* optional: a line per CSV line */
} cap_engine;

/* EngineTestHelper + setTriggerType: shape, sync point, angles, a stopped engine */
void cap_engine_init(cap_engine *e, const cap_cfg *c);
/* setTimeNowUs + hwHandleShaftSignal(channel, rising) */
void cap_edge_us(cap_engine *e, long now_us, int channel, p_bool rising);
/* RpmCalculator::onSlowCallback: stop the engine when no trigger events came lately */
void cap_slow_callback(cap_engine *e);
p_bool cap_has_warning(const cap_engine *e, int code);
/* round(Sensor::getOrZero(SensorType::Rpm)) */
long cap_rpm_round(const cap_engine *e);

/* CsvReader */
typedef struct cap_reader {
    FILE *fp;
    char buf[255];
    int line;                    /* lineIndex(): -1 before the first read */
    int trigger_count, vvt_count;
    int order[2];                /* triggerColumnIndeces */
    p_bool flip;                 /* flipOnRead */
    int reading_offset;          /* readingOffset */
    int ts_column;               /* timestampColumnIndex, -1: the first column */
    double ts_scale;             /* timestampScale */
    p_bool normalize;            /* normalizeTimestamps */
    double ts_base;
    p_bool have_base;
    double ts_offset;            /* the constructor's timestampOffset */
    p_bool state[2];             /* currentState */
} cap_reader;

/* CsvReader(triggerCount, vvtCount, offset) + open(file, reverse ? REVERSE_ORDER : NORMAL);
   returns 0 if the file cannot be opened */
int cap_open(cap_reader *r, const char *path, int trigger_count, int vvt_count,
    p_bool reverse, double offset);
void cap_close(cap_reader *r);
/* haveMore() */
p_bool cap_more(cap_reader *r);
/* processLine() */
void cap_process(cap_reader *r, cap_engine *e);
/* the whole file */
void cap_run(cap_reader *r, cap_engine *e);

#endif /* CAP_H */
