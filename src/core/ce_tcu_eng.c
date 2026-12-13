/* ce_tcu_eng.c - the engine's side of the transmission control (universal C): the 20 Hz step. See ce_tcu.h.
 * rusEFI polls the gear controller from the slow callback (engine_controller.cpp, SLOW_CALLBACK_RATE 20 Hz) and the transmission
 * controller from its own periodic callback. Here: ce_aux_slow calls ce_tcu_step every pass and the step runs every 50 ms while tcuEnabled.
 *
 * Inputs: the vehicle speed, throttle and engine speed are the engine's; the input shaft speed and the detected gear are the sensor
 * registry's (ce_engine.sr, running only with sens_en: the shaft sensors are its frequency sensors, configured from the tune's
 * tcuInputSpeedSensor* and outputShaftSpeedSensor* fields, edges from ce_sensors_iss_edge and ce_sensors_oss_edge); the range sensors
 * are the engine's analog inputs named by tcu_rangeAnalogInput (n = the engine's analog input n, as the sensor layer's channels), through
 * ResistanceFunc. Deviations: rusEFI subscribes the range channels with a 10 Hz biquad low-pass at the ADC rate and a 50 ms sensor
 * timeout; here a one-pole average at the 20 Hz step (alpha 0.5), and a channel whose analog input is not running reads 0 ohms (the
 * selector keeps its last range). The buttons and the digital range pins are not wired (the tune's pins are plain ids no platform maps
 * yet): they read as released, and the solenoid and PWM outputs of ce_tcu stay with the platform that maps them. The airflow estimate
 * is not available in the engine: 0. (C) rusEFI contributors, GPL v3. */
#include "ce_tcu.h"
#include "ce_engine.h"
#include "ce_p2_sens.h"
#include "ce_fmath.h"

void ce_tcu_rt_init(ce_tcu_rt *r)
{
    int i;

    ce_tcu_init(&r->t);
    for (i = 0; i < CE_TCU_RANGE_INPUTS; i++) {
        r->range_volts[i] = 0.0f;
        r->range_seen[i] = 0;
    }
    r->last_ms = 0;
    r->updates = 0;
}

void ce_tcu_step(ce_tcu_rt *r, const ce_engine *e, p_u32 ms)
{
    ce_tcu_cfg v;
    ce_tcu_in in;
    const ce_sensrt *sr = e->sr;
    int i;

    if (ce_time_age(ms, r->last_ms) < 50u)
        return;
    r->last_ms = ms;
    ce_tcu_view(&v, e->cfg);
    if (!v.enabled)
        return;
    in.now_us = ms * 1000u;
    in.up_raw = 1;
    in.down_raw = 1;
    for (i = 0; i < CE_TCU_RANGE_INPUTS; i++) {
        in.range_raw[i] = 1;
        in.range_ohms[i] = 0.0f;
        if (v.range_adc[i] != 0u && sr != 0 && sr->run && sr->adc != 0 && v.range_adc[i] <= CE_NAN) {
            float volts = (float)sr->adc[v.range_adc[i] - 1] * sr->volts_per_count * sr->cfg.adc_divider;
            float ohms;

            r->range_volts[i] = r->range_seen[i] ? 0.5f * (r->range_volts[i] + volts) : volts;
            r->range_seen[i] = 1;
            if (ce_tcu_range_ohms(&v, r->range_volts[i], &ohms))
                in.range_ohms[i] = ohms;
        }
    }
    in.vss_ok = 1;
    in.vss = (float)e->speed10 * 0.1f;
    in.tps_ok = 1;
    in.tps = (float)e->tps10 * 0.1f;
    in.rpm_ok = e->rpm != 0u;
    in.rpm = (float)e->rpm;
    in.iss_ok = 0;
    in.iss_rpm = 0.0f;
    in.detected_ok = 0;
    in.detected_gear = 0.0f;
    in.airflow = 0.0f;
    if (sr != 0 && sr->run) {
        ce_sres a = ce_sensor_get(&sr->S.reg, CE_ST_InputShaftSpeed);
        ce_sres g = ce_sensor_get(&sr->S.reg, CE_ST_DetectedGear);

        in.iss_ok = a.ok;
        in.iss_rpm = a.ok ? a.v : 0.0f;
        in.detected_ok = g.ok;
        in.detected_gear = g.ok ? g.v : 0.0f;
    }
    ce_tcu_update(&r->t, &v, &in);
    r->updates++;
}
