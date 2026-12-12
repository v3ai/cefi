/* ce_limp.c - limp / protection manager (universal C).
 * Translated from rusEFI firmware/controllers/limp_manager.{h,cpp} at 4185dc5
 * (rusefi/rusefi), (C) rusEFI contributors, GPL v3.
 * Deviations from rusEFI:
 *  - No engine singleton: the settings (ce_limp_cfg) and the sensor / state inputs
 *    (ce_limp_in) are passed in; time is p_u32 microseconds (ce_prot.h).
 *  - warning() calls become the CE_LIMPW_* bits in ce_limp.warn (the caller reports them);
 *    the shared 30 s rate limit (shouldReportCutWarning) is kept.
 *  - noFiringUntilVvtSync() (trigger operation mode, ignition mode, board hooks) is the
 *    caller's phase_sync_required input; so are lambdaMonitor.isCut(), the shutdown
 *    controller, the launch controller conditions, the GDI CAN timer and the injector duty
 *    cycle (getInjectorDutyCycle).
 *  - The "ignition switch off" cut is applied when ignition_on is false, as in rusEFI's
 *    production build (rusEFI skips it in unit tests, where nothing sets the switch):
 *    callers without a switch pass ignition_on = 1.
 *  - Settings are floats (rusEFI: scaled integers); the oil pressure bins default to
 *    setRpmTableBin (default_base_engine.cpp:612) via ce_pr_rpm_bin, not quantised to the
 *    byte scale of the stored bins. Defaults follow rusEFI at 4185dc5, including the
 *    300 kPa / 20 kPa boost cut (BoostController::setDefaultConfiguration) and
 *    isCylinderCleanupEnabled = true.
 *  - Level-triggered cuts and the latched ones (fatal error, ETB jam) are kept exactly:
 *    ce_limp_fatal_error() and ce_limp_report_etb_jammed() latch until reboot. */
#include "ce_limp.h"
#include "ce_fmath.h"
#include "ce_fuel.h"
#include "ce_tab.h"

#define CLEANUP_MODE_TPS 90.0f
#define KICK_START_MODE_MAX_RPM 800.0f

static void clr_init(ce_clearable *c, p_bool value)
{
    c->value = value;
    c->reason = value ? CE_CLR_NONE : CE_CLR_SETTINGS;
}

static void clr_clear(ce_clearable *c, int reason)
{
    if (c->value) {
        c->value = 0;
        c->reason = reason;
    }
}



void ce_limp_init(ce_limp *l)
{
    ce_pr_hyst_reset(&l->rev_hyst);
    ce_pr_hyst_reset(&l->boost_hyst);
    ce_pr_hyst_reset(&l->duty_hyst);
    l->fault_limit_set = 0;
    l->fault_rev_limit = 0;
    l->rpm_limit_reason = CE_CLR_NONE;
    clr_init(&l->allow_etb, 1);
    clr_init(&l->allow_inj, 1);
    clr_init(&l->allow_ign, 1);
    clr_init(&l->allow_trig, 1);
    clr_init(&l->t_inj, 1);
    clr_init(&l->t_ign, 1);
    l->had_oil_after_start = 0;
    l->checked_oil_after_start = 0;
    l->no_oil_after_start = 0;
    l->rev_limit = 0.0f;
    l->resume_rpm = 0.0f;
    l->timing_retard = 0.0f;
    l->fuel_correction = 1.0f;
    ce_tmr_init(&l->last_cut);
    ce_tmr_init(&l->last_warning);
    ce_tmr_init(&l->duty_sustained);
    ce_tmr_init(&l->low_oil);
    ce_tmr_init(&l->high_oil);
    l->warn = 0;
}

void ce_limp_update_rev_limit(ce_limp *l, const ce_cfg *c, p_bool clt_valid, float clt,
                              float rpm)
{
    float fuel_added;
    (void)clt_valid;            /* Sensor::getOrZero: the caller passes 0 when invalid */
    l->rev_limit = ((p_bool)CE_B(c, useCltBasedRpmLimit))
        ? ce_curve_s16_u16(c->cltRevLimitRpmBins, 1.0f, c->cltRevLimitRpm, 1.0f, CE_LIMP_CLT_N, clt)
        : ((float)c->rpmHardLimit);
    /* require a configurable rpm drop before resuming */
    l->resume_rpm = l->rev_limit - CE_F_rpmHardLimitHyst(c);
    l->timing_retard = ce_fx_interp_clamped(l->resume_rpm, 0.0f, l->rev_limit,
                                            CE_F_rpmSoftLimitTimingRetard(c), rpm);
    fuel_added = ce_fx_interp_clamped(l->resume_rpm, 0.0f, l->rev_limit,
                                      CE_F_rpmSoftLimitFuelAdded(c), rpm);
    l->fuel_correction = 1.0f + fuel_added / 100.0f;
}

/* shouldReportCutWarning: at most every 30 s for all the cut warnings together */
static p_bool report_cut_warning(ce_limp *l, p_u32 now)
{
    if (!ce_tmr_is_init(&l->last_warning) &&
        ce_tmr_elapsed_us(&l->last_warning, now) < 30000000u) {
        return 0;
    }
    ce_tmr_reset(&l->last_warning, now);
    return 1;
}

static void set_fault_rev_limit(ce_limp *l, int limit, int reason)
{
    /* only decreasing: the limit of the worst fault so far */
    if (!l->fault_limit_set || limit < l->fault_rev_limit) {
        l->fault_limit_set = 1;
        l->fault_rev_limit = limit;
        l->rpm_limit_reason = reason;
    }
}

void ce_limp_update(ce_limp *l, const ce_cfg *c, const ce_limp_in *in)
{
    ce_clearable fuel, spark;
    p_u32 now = in->now_us;
    float rpm = in->rpm;

    /* saturate the timers (ce_prot.h): this update must run at least every 35 minutes */
    ce_tmr_poll(&l->last_cut, now);
    ce_tmr_poll(&l->last_warning, now);
    ce_tmr_poll(&l->duty_sustained, now);
    ce_tmr_poll(&l->low_oil, now);
    ce_tmr_poll(&l->high_oil, now);

    l->warn = 0;
    /* ClearReason::Settings: the user disabled injection or ignition in the tune */
    clr_init(&fuel, ((p_bool)CE_B(c, isInjectionEnabled)));
    clr_init(&spark, ((p_bool)CE_B(c, isIgnitionEnabled)));

    /* a jam is latched even if the ETB controller no longer reports it */
    if (l->allow_etb.reason == CE_CLR_ETB_PROBLEM && report_cut_warning(l, now)) {
        l->warn |= CE_LIMPW_ETB_JAM;
    }

    if (!in->ignition_on) {
        clr_clear(&fuel, CE_CLR_IGNITION_OFF);
        clr_clear(&spark, CE_CLR_IGNITION_OFF);
    }

    if (in->is_gdi && in->gdi_comms_lost) {
        clr_clear(&fuel, CE_CLR_GDI_COMMS);
    }
    if (in->lua_ign_cut) {
        clr_clear(&spark, CE_CLR_LUA);
    }
    if (in->lua_fuel_cut) {
        clr_clear(&fuel, CE_CLR_LUA);
    }
    if (in->immobilizer_block) {
        clr_clear(&fuel, CE_CLR_IMMOBILIZER);
        clr_clear(&spark, CE_CLR_IMMOBILIZER);
    }

    ce_limp_update_rev_limit(l, c, in->clt_valid, in->clt_valid ? in->clt : 0.0f, rpm);
    if (ce_pr_hyst_f(&l->rev_hyst, rpm, l->rev_limit, l->resume_rpm, 0, 0)) {
        if (((p_bool)CE_B(c, cutFuelOnHardLimit))) {
            clr_clear(&fuel, CE_CLR_HARD_LIMIT);
        }
        if (((p_bool)CE_B(c, cutSparkOnHardLimit))) {
            clr_clear(&spark, CE_CLR_HARD_LIMIT);
        }
    }

    if (in->lambda_cut) {
        clr_clear(&fuel, CE_CLR_LAMBDA);
        if (report_cut_warning(l, now)) {
            l->warn |= CE_LIMPW_LEAN;
        }
    }

    if (!in->phase_synced && in->phase_sync_required) {
        /* no firing until the cam phase is known */
        clr_clear(&fuel, CE_CLR_ENGINE_PHASE);
        clr_clear(&spark, CE_CLR_ENGINE_PHASE);
    }

    /* force fuel limiting on the fault rev limit */
    if (l->fault_limit_set && rpm > (float)l->fault_rev_limit) {
        clr_clear(&fuel, l->rpm_limit_reason);
    }

    /* limit fuel only on boost pressure (limiting spark bends valves) */
    if (!ce_pr_is0(c->boostCutPressure)) {
        /* an active cut stays until a valid MAP falls below the resume pressure */
        if (in->map_valid) {
            ce_pr_maxlim(&l->boost_hyst, in->map, c->boostCutPressure, CE_F_boostCutPressureHyst(c), 0);
        }
        if (l->boost_hyst.state) {
            clr_clear(&fuel, CE_CLR_BOOST_CUT);
            if (report_cut_warning(l, now)) {
                l->warn |= CE_LIMPW_BOOST;
            }
        }
    } else {
        ce_pr_hyst_reset(&l->boost_hyst);
    }

    if (in->running) {
        p_bool is_in_after_start_window = 0;

        /* only if the setting is enabled and there is an oil pressure sensor */
        if (((float)c->minOilPressureAfterStart) > 0.0f && in->oil_present) {
            /* has it been long enough that there should be pressure? */
            p_bool timed_out = in->secs_since_start > 5.0f;
            is_in_after_start_window = !timed_out;

            if (!timed_out) {
                if (in->oil_valid && in->oil > ((float)c->minOilPressureAfterStart)) {
                    l->had_oil_after_start = 1;
                }
            } else if (!l->checked_oil_after_start) {
                /* decide once, when time is up: a failed sensor is assumed fine */
                l->checked_oil_after_start = 1;
                l->no_oil_after_start = !l->had_oil_after_start && in->oil_valid;
            }

            if (l->no_oil_after_start) {
                clr_clear(&fuel, CE_CLR_OIL_PRESSURE);
            }
        }

        if (in->oil_valid && ((p_bool)CE_B(c, enableOilPressureProtect))) {
            float min_pressure = ce_curve_u08_u08(c->minimumOilPressureBins, CE_BM_minimumOilPressureBins,
                                                  c->minimumOilPressureValues, CE_S_minimumOilPressureValues,
                                                  CE_LIMP_OILMIN_N, rpm);
            p_bool sufficient = in->oil > min_pressure;

            /* #9879: cold oil needs time to reach running pressure */
            if (sufficient || is_in_after_start_window) {
                ce_tmr_reset(&l->low_oil, now);
            }
            if (!sufficient && !is_in_after_start_window &&
                ce_tmr_has_s(&l->low_oil, now, CE_F_minimumOilPressureTimeout(c))) {
                clr_clear(&fuel, CE_CLR_OIL_PRESSURE);
            }
        }

        /* the maximum oil pressure */
        {
            float max_pressure = ce_curve_u08_u08(c->maximumOilPressureBins, CE_BM_maximumOilPressureBins,
                                                  c->maximumOilPressureValues, CE_S_maximumOilPressureValues,
                                                  CE_LIMP_OILMAX_N, rpm);
            if (max_pressure > 0.0f && in->oil_valid) {
                p_bool too_high = in->oil >= max_pressure;
                if (ce_tmr_is_init(&l->high_oil) || !too_high) {
                    ce_tmr_reset(&l->high_oil, now);
                }
                if (too_high && ce_tmr_has_s(&l->high_oil, now, CE_F_maxOilPressureTimeout(c))) {
                    clr_clear(&fuel, CE_CLR_OIL_PRESSURE);
                }
            } else {
                ce_tmr_reset(&l->high_oil, now);
            }
        }
    } else {
        /* reset state in case of a stalled engine */
        l->had_oil_after_start = 0;
        l->checked_oil_after_start = 0;
        l->no_oil_after_start = 0;
        ce_tmr_reset(&l->low_oil, now);
        ce_tmr_reset(&l->high_oil, now);
    }
    /* a stop was requested: inhibit fuel so the engine winds down (spark is not cut) */
    if (in->engine_stop) {
        clr_clear(&fuel, CE_CLR_STOP_REQUESTED);
    }

    {
        /* injector duty cycle protection: an instant excursion above the instant limit, or
           a sustained one above the sustained limit for the timeout; it only resets once
           below 20 % so the driver has to lift off the pedal */
        float duty = in->inj_duty;
        p_bool over_instant = duty > ((float)c->maxInjectorDutyInstant);
        p_bool over_sustained = duty > ((float)c->maxInjectorDutySustained);
        p_bool under_low = duty < 20.0f;
        p_bool sustained_timed_out, some_tripped;

        if (!over_sustained) {
            ce_tmr_reset(&l->duty_sustained, now);
        }
        sustained_timed_out = over_sustained &&
            ce_tmr_has_s(&l->duty_sustained, now, CE_F_maxInjectorDutySustainedTimeout(c));
        some_tripped = over_instant || sustained_timed_out;

        if (ce_pr_hyst_b(&l->duty_hyst, some_tripped, under_low)) {
            clr_clear(&fuel, CE_CLR_INJ_DUTY);
            if (report_cut_warning(l, now)) {
                l->warn |= CE_LIMPW_INJ_DUTY;
            }
        }
    }

    /* GDI driver injector time limit */
    if (in->is_gdi && in->inj_duration_ms > ((float)c->mc33_t_hold_tot)) {
        clr_clear(&fuel, CE_CLR_GDI_LIMITS);
        l->warn |= CE_LIMPW_GDI_TIME;
    }

    /* pedal pushed while not running: cut fuel to clear a flood */
    if (!in->running && ((p_bool)CE_B(c, isCylinderCleanupEnabled)) && in->intent > CLEANUP_MODE_TPS) {
        clr_clear(&fuel, CE_CLR_FLOOD_CLEAR);
    }

    if (in->launch_fuel_cut) {
        clr_clear(&fuel, CE_CLR_LAUNCH_CUT);
    }
    if (in->launch_spark_cut) {
        clr_clear(&spark, CE_CLR_LAUNCH_CUT);
    }

    if (((p_bool)CE_B(c, kickStartCranking)) && rpm < KICK_START_MODE_MAX_RPM) {
        clr_clear(&spark, CE_CLR_KICK_START);
    }

    l->t_inj = fuel;
    l->t_ign = spark;
    if (!l->t_inj.value || !l->t_ign.value) {
        ce_tmr_reset(&l->last_cut, now);
    }
}

void ce_limp_report_etb_jammed(ce_limp *l)
{
    clr_clear(&l->allow_etb, CE_CLR_ETB_PROBLEM);
    set_fault_rev_limit(l, 1500, CE_CLR_ETB_JAM_REVLIM);
}

void ce_limp_fatal_error(ce_limp *l)
{
    clr_clear(&l->allow_etb, CE_CLR_FATAL);
    clr_clear(&l->allow_ign, CE_CLR_FATAL);
    clr_clear(&l->allow_inj, CE_CLR_FATAL);
    clr_clear(&l->allow_trig, CE_CLR_FATAL);
    set_fault_rev_limit(l, 0, CE_CLR_FATAL_REVLIM);
}

p_bool ce_limp_allow_injection(const ce_limp *l, int *reason)
{
    int dummy;
    if (reason == 0) {
        reason = &dummy;
    }
    if (!l->allow_inj.value) {
        *reason = l->allow_inj.reason;
        return 0;
    }
    if (!l->t_inj.value) {
        *reason = l->t_inj.reason;
        return 0;
    }
    *reason = CE_CLR_NONE;
    return 1;
}

p_bool ce_limp_allow_ignition(const ce_limp *l, int *reason)
{
    int dummy;
    if (reason == 0) {
        reason = &dummy;
    }
    if (!l->allow_ign.value) {
        *reason = l->allow_ign.reason;
        return 0;
    }
    if (!l->t_ign.value) {
        *reason = l->t_ign.reason;
        return 0;
    }
    *reason = CE_CLR_NONE;
    return 1;
}

p_bool ce_limp_allow_etb(const ce_limp *l, p_bool etb_ignore_jam_protection)
{
    /* allowElectronicThrottle(): m_allowEtb || engine->etbIgnoreJamProtection */
    return l->allow_etb.value || etb_ignore_jam_protection;
}

p_bool ce_limp_allow_trigger(const ce_limp *l)
{
    return l->allow_trig.value;
}

float ce_limp_timing_retard(const ce_limp *l, const ce_cfg *c)
{
    if (!((p_bool)CE_B(c, cutSparkOnHardLimit))) {
        return 0.0f;
    }
    return l->timing_retard;
}

float ce_limp_fuel_correction(const ce_limp *l, const ce_cfg *c)
{
    if (!((p_bool)CE_B(c, cutFuelOnHardLimit))) {
        return 1.0f;
    }
    return l->fuel_correction;
}

float ce_limp_time_since_cut(const ce_limp *l, p_u32 now_us)
{
    return ce_tmr_elapsed_s(&l->last_cut, now_us);
}
