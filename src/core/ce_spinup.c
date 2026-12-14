/* ce_spinup.c - faster engine spin-up (universal C).
 * Translated from rusEFI firmware/controllers/engine_cycle/rpm_calculator.cpp
 * (setSpinningUp, setStopSpinning, rpmShaftPositionCallback) and
 * firmware/controllers/algo/engine.cpp (OnTriggerStateProperState) at 4185dc5,
 * (C) rusEFI contributors, GPL v3. The changes are listed in ce_spinup.h. */
#include "ce_spinup.h"

#define NO_RPM_EVENTS_TIMEOUT_SECS 2UL   /* rpm_calculator.cpp */

void ce_spinup_defaults(ce_spinup_cfg *k)
{
    k->faster_spinup = 0;
    k->always_instant = 0;
}

int ce_spinup_usable(int len)
{
    return len > 0 && len <= CE_IRPM_EVENTS;
}

void ce_spinup_stop(ce_spinup *s, ce_irpm *r)
{
    s->spinning = 0;
    s->up = 0;
    ce_irpm_reset(r);
}

void ce_spinup_error(ce_spinup *s, ce_irpm *r)
{
    ce_irpm_reset(r);
    s->tdc_set = 0;
}

void ce_spinup_proper_state(ce_spinup *s, ce_irpm *r, const ce_spinup_cfg *k, int only_rising,
                            int synced, int stopped, p_u32 now)
{
    /* rusEFI: only a stopped and non-spinning engine can enter spinning up
       (isStopped() && !isSpinning); a setting switched on while the engine runs does not */
    if (k->faster_spinup && stopped && !s->spinning) {
        s->up = 1;
        r->spin_index = 0;
        s->spinning = 1;
    }
    /* update the variables the early instant rpm needs. rusEFI does this only while
       SPINNING_UP; cefi also keeps them when the setting is off (see ce_spinup.h) */
    if (!synced && (s->up || !k->faster_spinup))
        ce_irpm_spin_event(r, now, only_rising ? P_TRUE : P_FALSE);
}

int ce_spinup_shaft(ce_spinup *s, ce_irpm *r, const ce_spinup_cfg *k, const ce_tw *tw,
                    const ce_tw_angles *fa, p_u32 index, p_u32 now, p_u32 ticks_per_s,
                    float cycle, float *rpm)
{
    if (!k->faster_spinup)
        s->up = 0;                /* switched off while spinning up: cefi's own speed */
    if (index == 0u) {
        /* checkIfSpinning: lastTdcTimer within 2 s (the engine moved: this edge; the stop
           window of the shutdown controller is not modelled) */
        int had = s->tdc_set &&
                  (p_u32)(now - s->tdc_t) <= (p_u32)(NO_RPM_EVENTS_TIMEOUT_SECS * ticks_per_s);

        s->tdc_t = now;
        s->tdc_set = 1;
        if (had) {
            /* rusEFI sets the cycle rpm here (setRpmValue), which ends SPINNING_UP;
               cefi's own speed takes over */
            if (!k->always_instant)
                s->up = 0;
        } else {
            /* we are here only once the trigger is synchronized for the first time, while
               going from spinning to running */
            ce_irpm_move_presync(r, ce_tw_length(tw));
            r->spin_index = 0;    /* the pre-sync events are used once */
        }
    }
    (void)ce_irpm_update(r, tw, fa, cycle, index, now);
    if (k->always_instant) {
        s->up = 0;                /* setRpmValue leaves SPINNING_UP */
        *rpm = r->rpm;
        return 1;
    }
    if (s->up) {
        *rpm = r->rpm;
        return 1;
    }
    return 0;
}
