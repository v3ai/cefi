/* ce_debounce.h - button debounce, generic signal debounce, and the ignition voltage
 * gatekeeper (universal C).
 * Translated from rusEFI firmware/hw_layer/debounce.{h,cpp}, signaldebounce.h,
 * ign_voltage_gatekeeper.h and controllers/ignition_controller.cpp (isIgnVoltage) at
 * 4185dc5, (C) rusEFI contributors, GPL v3.
 *
 * Time is p_u32 microseconds from the caller's clock (wrapping; the elapsed time of a timer
 * that was not reset for more than 2^32 us, 71 minutes, saturates only when it is read in
 * that period, so a button idle for hours may look "recently pressed" for one read in a
 * rare case; rusEFI's 64 bit ticks do not have this).
 */
#ifndef CE_DEBOUNCE_H
#define CE_DEBOUNCE_H

#include "ce_pinrepo.h"

P_BEGIN_DECLS

/* rusEFI Timer: "brand new instances have the most recent reset far in the past" */
typedef struct ce_dtimer {
    p_u32 last;
    int never;                  /* 1: never reset */
} ce_dtimer;

void ce_dtimer_init(ce_dtimer *t);                          /* back to constructed state */
void ce_dtimer_reset(ce_dtimer *t, p_u32 now_us);
p_u32 ce_dtimer_elapsed_us(const ce_dtimer *t, p_u32 now_us);   /* saturates at 2^32 - 1 */
p_bool ce_dtimer_has_elapsed_us(const ce_dtimer *t, p_u32 now_us, float us);
p_bool ce_dtimer_has_elapsed_sec(const ce_dtimer *t, p_u32 now_us, float seconds);

/* ---- ButtonDebounce ---- */
typedef struct ce_debounce {
    const char *name;
    p_u32 threshold_us;
    ce_dtimer time_last;
    ce_pinrepo *repo;
    const p_u16 *pin;           /* the tune's pin and mode: read live, applied at start_configuration */
    const int *mode;            /* CE_PI_* */
    p_u16 active_pin;
    int active_mode;
    int stored_value;
    int inverted;
    int registered;
    int needs_pin_init;
    struct ce_debounce *next;
} ce_debounce;

typedef struct ce_debounce_list {   /* ButtonDebounce::s_firstDebounce */
    ce_debounce *first;
} ce_debounce_list;

void ce_debounce_zero(ce_debounce *d, const char *name);
/* init(threshold ms, pin, mode, inverted): registers d in the list (once) and applies the
 * configuration */
void ce_debounce_init(ce_debounce *d, ce_debounce_list *list, ce_pinrepo *repo,
                      p_u32 threshold_ms, const p_u16 *pin, const int *mode, int inverted);
/* every button in the list: release pins whose configuration changed / claim the new ones */
void ce_debounce_stop_config_list(ce_debounce_list *list);
void ce_debounce_start_config_list(ce_debounce_list *list);
void ce_debounce_stop_config(ce_debounce *d);
void ce_debounce_start_config(ce_debounce *d);
/* the physical pin state, with the button's own "inverted" */
p_bool ce_debounce_physical(ce_debounce *d);
/* true while pressed; true again only after the threshold has passed */
p_bool ce_debounce_read_state(ce_debounce *d, p_u32 now_us);        /* readPinState */
p_bool ce_debounce_read_event(ce_debounce *d, p_u32 now_us);        /* readPinEvent */
p_bool ce_debounce_read_state2(ce_debounce *d, p_u32 now_us, int value_within_threshold);

/* ---- SignalDebounce: any signal (ADC, CAN, ...), used by Lua ---- */
typedef struct ce_sigdebounce {
    ce_dtimer timer;
    float period_s;
    int state;
} ce_sigdebounce;

void ce_sigdebounce_init(ce_sigdebounce *s, float debounce_seconds, int initial_state);
/* feed it the raw value periodically */
void ce_sigdebounce_set(ce_sigdebounce *s, int new_state, p_u32 now_us);
p_bool ce_sigdebounce_get(const ce_sigdebounce *s);

/* ---- isIgnVoltage and the gatekeeper ---- */
typedef struct ce_ign_in {
    p_u16 digital_pin;          /* ignitionKeyDigitalPin: priority over analog if valid */
    int digital_mode;           /* ignitionKeyDigitalPinMode, CE_PI_* */
    int has_key_sensor;         /* an IgnKeyVoltage sensor exists */
    float key_volts;
    float batt_volts;           /* BatteryVoltage, 0 if failed */
} ce_ign_in;

/* rusEFI defaults: ignitionKeyDigitalPin unassigned, mode CE_PI_DEFAULT, no key sensor,
 * no battery voltage */
void ce_ign_in_defaults(ce_ign_in *in);

/* isIgnVoltage: key pin if configured, else key voltage sensor, else battery voltage,
 * above 6 V. repo may be NULL (no digital pin). */
p_bool ce_ign_voltage(ce_pinrepo *repo, const ce_ign_in *in);

#define CE_IGN_GATE_NOTHING   0
#define CE_IGN_GATE_POWERLOSS 1     /* "Power loss? Would have to re-init smart chip." */
#define CE_IGN_GATE_NEEDS_BAT 2     /* "Smart chip needs battery voltage" */

typedef struct ce_ign_gate {
    int initialized;            /* the chip was initialised and has to be again after a loss */
    int last_event;             /* CE_IGN_GATE_* of the last haveVoltage() */
} ce_ign_gate;

/* IgnVoltageGatekeeper::haveVoltage: returns with_voltage; without it, clears
 * initialized and tells why in last_event */
p_bool ce_ign_gate_have_voltage(ce_ign_gate *g, int with_voltage);

P_END_DECLS

#endif /* CE_DEBOUNCE_H */
