/* ce_temu.h - the trigger emulator: play any trigger shape as signals, on the ECU itself
 * (universal C).
 * Translated from rusEFI firmware/controllers/trigger/trigger_emulator_algo.{h,cpp}
 * (TriggerEmulatorHelper::handleEmulatorCallback, needEvent, getRpmMultiplier,
 * setTriggerEmulatorRPM, updateTriggerWaveformIfNeeded, emulatorApplyPinState,
 * startSimulatedTriggerSignal, enableTriggerStimulator, enableExternalTriggerStimulator,
 * disableTriggerStimulator) and controllers/system/timer/pwm_generator_logic.cpp
 * (PwmConfig::togglePwmState, handleCycleStart, getNextSwitchTimeNt, setFrequency: the
 * timing of the phases) at 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * The emulator walks the waveform of the engine's own trigger (the crank shape) and of
 * its VVT shapes (the cam shapes: one waveform per cam position, so the cams of bank 1
 * and 2 share one) at a speed set in rpm, and says which signal changes when. Two uses,
 * as in rusEFI:
 *   self-stimulation (enableTriggerStimulator): each change is fed to the engine's own
 *     trigger input (ce_temu_feed): a bench test with no sensors, or a log replay;
 *   external stimulation (enableExternalTriggerStimulator): the changes go to output
 *     pins (the platform sets them from ce_temu_ev, ce_temu_level) so a second ECU
 *     can be driven. cefi's stim firmware (ce_stim.c, NA / NB / N-M only) is replaced
 *     by this: the shape is any of the library's.
 *
 * Time: the caller says what time it is (ce_temu_step(now)): p_u32 microseconds, as
 * everywhere in cefi's core. A timer interrupt asks ce_temu_next() for the moment to wake
 * up at and calls ce_temu_step() then.
 *
 * Deviations from rusEFI: the phases are timed from the schedule (not the moment the
 * scheduler actually called: no drift, no catch-up scheduling: a late call just
 * returns the events that fell due, in order); the engine's own scheduler and
 * OutputPin objects are the platform's; rpm 0 stops the signal and leaves the pins at
 * phase 0 (rusEFI's NaN-period pause calls the pin callback again every 100 ms, which
 * would re-send a phase's level; nothing here changes the level); a waveform change is
 * picked up by ce_temu_reload() (rusEFI polls the waveform's version), the pins are
 * the platform's (triggerSimulatorPins, camSimulatorPin).
 */
#ifndef CE_TEMU_H
#define CE_TEMU_H

#include "ce_tw.h"
#include "ce_tcam.h"

P_BEGIN_DECLS

struct ce_engine;

/* NUM_EMULATOR_CHANNELS: 1 crank + CAMS_PER_BANK cam waveforms */
#define CE_TEMU_CHANNELS (1 + CE_TCAM_CAMS)
#define CE_TEMU_WAVES    2          /* PWM_PHASE_MAX_WAVE_PER_PWM: signals per waveform */
#define CE_TEMU_MAX_RPM  30000      /* criticalAssert in setTriggerEmulatorRPM */
#define CE_TEMU_MAX_EVENTS 8        /* a call to ce_temu_step stops at this many events */

/* one signal change */
typedef struct ce_temu_ev {
    p_u32 time;                     /* when it falls due, us */
    int channel;                    /* 0 crank waveform, 1 + cam position for the cams */
    int wheel;                      /* the signal within the waveform: 0 primary, 1 secondary */
    p_bool rise;                    /* the level after the change */
    int input;                      /* the receiving input: channel 0: the wheel (rusEFI
                                       handleShaftSignal(i)); a cam: INDEX_BY_BANK_CAM(
                                       channel - 1, wheel), as rusEFI's helper has it */
} ce_temu_ev;

typedef struct ce_temu_ch {
    const ce_tw *shape;             /* triggerEmulatorWaveforms[channel]; 0 or empty: unused */
    p_bool active;                  /* weComplexInit ran: the channel plays */
    float period_us;                /* PwmConfig periodNt; 0 = NaN, paused */
    float safe_period_us;           /* safe.periodNt: the period of the cycle under way */
    int phase;                      /* safe.phaseIndex */
    int iteration;                  /* safe.iteration */
    p_u32 start;                    /* safe.startNt */
    p_u32 t_next;                   /* when the next togglePwmState is due */
    p_bool force_start;             /* forceCycleStart */
    p_bool level[CE_TEMU_WAVES];    /* the output pins' levels */
} ce_temu_ch;

typedef struct ce_temu {
    ce_temu_ch ch[CE_TEMU_CHANNELS];
    int rpm;                        /* triggerSimulatorRpm */
    int op_mode;                    /* the crank waveform's operation mode, for the speed */
    p_bool running;                 /* startSimulatedTriggerSignal ran (hasInitTriggerEmulator) */
    p_bool direct;                  /* directSelfStimulation */
    p_u32 events;                   /* signal changes produced */
} ce_temu;

/* The waveforms: crank (the engine's trigger shape) and the VVT shapes (cam 0 and 1 of
   a bank, 0 = none). Cam shapes of an inactive vvt mode are empty. */
void ce_temu_init(ce_temu *m, const ce_tw *crank, const ce_tw *cam0, const ce_tw *cam1);

/* From a set-up engine trigger (ce_trig_rusefi + ce_trigrf_cams): its shape and the cam
   shapes of its cam settings */
struct ce_trig;
void ce_temu_init_trig(ce_temu *m, const struct ce_trig *t);

/* setTriggerEmulatorRPM: 0 stops the signals (NaN period); 1..30000 sets the speed (the
   crank waveform: rpm times getCrankDivider / 2, the cams: half of it). The new
   period applies from the next cycle start (a stopped signal starts again at a cycle
   start, at now_us). Returns 0, or -1 if rpm is out of range. */
int ce_temu_set_rpm(ce_temu *m, int rpm, p_u32 now_us);

/* startSimulatedTriggerSignal + enable*TriggerStimulator: the waveforms start at `now`.
   direct: self-stimulation (the caller feeds the events to the engine), else external
   (the caller drives pins). */
void ce_temu_start(ce_temu *m, p_bool direct, p_u32 now_us);
/* disableTriggerStimulator */
void ce_temu_stop(ce_temu *m);

#define CE_TEMU_OFF      0
#define CE_TEMU_SELF     1          /* enableTriggerStimulator: into the engine's own decoder */
#define CE_TEMU_EXTERNAL 2          /* enableExternalTriggerStimulator: out of pins */
/* The console / TunerStudio commands (self_stimulation on|off, ext_stimulation on|off,
   TS_TRIGGER_STIMULATOR_ENABLE / DISABLE, TS_EXTERNAL_TRIGGER_STIMULATOR_ENABLE): starts
   or stops the emulator and, if e is not 0, makes the engine ignore its sensors while it
   plays into the decoder (ce_engine_self_stim). */
void ce_temu_stimulator(ce_temu *m, struct ce_engine *e, int mode, p_u32 now_us);
/* the Lua function selfStimulateRPM(rpm): below 1 stops; else starts self-stimulation
   if it is not on and sets the speed. Returns ce_temu_set_rpm's result. */
int  ce_temu_lua_rpm(ce_temu *m, struct ce_engine *e, int rpm, p_u32 now_us);
/* updateTriggerWaveformIfNeeded: the waveforms changed: restart their cycles */
void ce_temu_reload(ce_temu *m);

/* When the next phase is due; 0 if nothing is (stopped, or no rpm). *when is set. */
p_bool ce_temu_next(const ce_temu *m, p_u32 *when_us);
/* Runs every phase due at or before now_us, in time order, up to `max` events (at most
   CE_TEMU_MAX_EVENTS); returns the number of events in out[] (needEvent). Call again if
   ce_temu_next() is still due. Also keeps ce_temu_level up to date. */
int ce_temu_step(ce_temu *m, p_u32 now_us, ce_temu_ev *out, int max);

/* The level an output pin should have: the last change of that signal (applyPinState) */
p_bool ce_temu_level(const ce_temu *m, int channel, int wheel);

/* TriggerEmulatorHelper::handleEmulatorCallback: feed one change to the engine's trigger
   input (self-stimulation): the crank signals through ce_engine_stim_edge (as in rusEFI
   the invert-trigger settings cancel: the decoder sees the shape as it is), the cam ones to the cam
   side. Returns what ce_engine_edge returned for a crank edge, else 0. */
int ce_temu_feed(struct ce_engine *e, const ce_temu_ev *ev);

/* the same into a trigger decoder with no engine around it (tests, the bench) */
int ce_temu_feed_trig(struct ce_trig *t, const ce_temu_ev *ev);

/* the helpers rusEFI exports */
int  ce_temu_prev_index(int current, int size);                    /* getPreviousIndex */
p_bool ce_temu_need_event(const ce_tw *s, int index, int wheel);   /* needEvent */

P_END_DECLS

#endif /* CE_TEMU_H */
