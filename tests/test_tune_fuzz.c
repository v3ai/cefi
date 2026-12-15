/* test_tune_fuzz.c - the core is total for every tune the range invariant allows.
 *
 * The tune keeps every element within its lo..hi (I1, ce_tune.h) and nothing else: bins need
 * not ascend, a minimum may exceed its maximum, a gain may be 0. Readers must therefore be
 * defined for any such combination. This builds tunes whose every element is random within its
 * limits (an F32 random, finite, within its limits), starts the engine on each with tune_ok
 * forced (a live edit keeps running), runs the 1 kHz loop for 200 simulated ms with random ADC
 * counts, and for most tunes feeds synthetic crank edges and the measured speed, from cranking
 * to 15000 rpm (7 speeds). Each ms it also does what tick_1ms does: ce_engine_publish, a stall
 * check on a third of the tunes late in the run, and a drain of the output queue, so the closed
 * loops, limiters, cranking and the interrupt-side scheduler (schedule_spark/coil/inj/knock,
 * trim_pw) run on the tune-derived targets.
 * The output block of the first 20 tunes goes into the digest, so armtest compares it with the host. Under `./build.sh strict` (UBSan and
 * ASan, no recovery) any undefined behaviour, out-of-bounds access or crash fails the run;
 * this host build checks the outputs stay finite. Each library merged into the tree adds its
 * update call here (docs/TUNE_LAYOUT.md, "Adding a library").
 *
 * FUZZ_TUNES is the number of tunes: 2000 on the host, fewer where a run costs more. */
#include <string.h>
#include "t.h"
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_fmath.h"
#include "ce_p2_sens.h"
#include "ce_trigio.h"
#include "ce_knockc.h"
#include "ce_swknock.h"
#include "ce_misfire.h"
#include "ce_dtc.h"
#include "ce_igx.h"
#include "ce_idlex.h"
#include "ce_boostx.h"
#include "ce_vvtx.h"
#include "ce_ignidle_out.h"
#include "ce_fuelout.h"
#include "ce_blend.h"
#include "ce_etb.h"
#include "ce_thrm.h"
#include "ce_hpfp.h"
#include "ce_gdi.h"
#include "ce_canio.h"
#include "ce_chips.h"
#include "ce_extdev.h"
#include "ce_act.h"
#include "ce_p2_act.h"
#include "ce_tcu.h"
#include "ce_p2_tcu.h"
#include "ce_dyno.h"
#include "ce_torque.h"
#include "ce_con.h"
#include "ce_str.h"
#include "ce_p2_can.h"
#include "ce_p2_candash.h"
#include "ce_tsch.h"
#ifdef CE_LUA
#include "ce_lua.h"
#include "ce_lua_eng.h"
#endif

#ifndef FUZZ_TUNES
#define FUZZ_TUNES 2000
#endif
#define FUZZ_MS 200
/* the tunes whose output block goes into the digest: the same on every platform, so the host
   (FUZZ_TUNES 2000) and the Cortex-M4 run (20) mix the same 20 and armtest can compare them */
#define FUZZ_DIGEST_TUNES 20

static ce_cfg fz_cfg;
static ce_engine fz_eng;
static ce_sensrt fz_sr;
static unsigned char fz_och[CE_OCH_SIZE];

#ifdef CE_LUA
/* the Lua library reads the tune in place (scriptSetting, the six curves, the four tables, the
   names, the VIN, the shutdown period, the CAN workaround bit): a script that reads every kind of
   object on a tune with unsorted bins, NaN-free but arbitrary floats and arbitrary name bytes,
   then a start with a CAN frame, a poll and the stop window. */
static union { double align; unsigned char b[48 * 1024]; } fz_heap;
static ce_lua fz_lua;

static p_u32 fz_lua_run(const ce_cfg *c)
{
    ce_lua_region r;
    ce_lua_host h;
    ce_lua_frame f;
    float v = 0.0f;
    p_u32 acc = 0;
    int i;

    r.p = fz_heap.b;
    r.n = sizeof fz_heap.b;
    memset(&h, 0, sizeof h);
    ce_lua_init(&fz_lua, &r, 1, &h, c);
    acc += (p_u32)ce_lua_run_number(&fz_lua,
        "function testFunc() local s = 0 "
        "for i = 1, 6 do s = s + curve(i, 17 * i) + curve(i, -1e9) + curve(i, 1e9) + curve(i, 0 / 0) end "
        "for i = 1, 4 do s = s + table3d(i, 3000, 70) + table3d(i, -1e9, 1e9) + table3d(i, 1e9, -1e9) end "
        "for i = 0, 17 do local v = vin(i) if v then s = s + v end end "
        "return s + findSetting('x', 1) + findCurveIndex('y') + findTableIndex('z') end", &v);
    if (v < 1e30f && v > -1e30f)
        acc += (p_u32)ce_f2i(v);
    f.id = 0x123u;
    f.ext = 0;
    f.len = 1;
    memset(f.d, 0, sizeof f.d);
    if (ce_lua_start(&fz_lua, "setTickRate(300) canRxAdd(0x123, function(bus, id, dlc, data) end) function onTick() end")) {
        for (i = 0; i < 3; i++) {
            ce_lua_can_rx(&fz_lua, 0, &f);
            ce_lua_poll(&fz_lua, (p_u32)i * 10000u);
        }
        acc += 1u;
    }
    fz_lua.stop_requested = 1;
    fz_lua.stop_t_us = 0;
    acc += (p_u32)ce_lua_stop_window(&fz_lua);
    ce_lua_stop(&fz_lua);
    return acc;
}
/* The engine glue: aux digital inputs through luaDigitalInputPins, getCalibration / setCalibration
   of a random tune field through ce_tune, the channels (publish_stat), and ce_lua_eng_apply onto the
   targets. Run on a copy of the tune and of the engine so that the fuzz that follows is unchanged. */
static ce_cfg fz_gcfg;
static ce_tune fz_gtune;
static ce_engine fz_geng;
static ce_lua_eng fz_gl;

static p_u32 fz_lua_eng_run(const ce_cfg *c, const ce_engine *e, p_u32 seed)
{
    ce_lua_region r;
    char script[900];
    const ce_field *fl = &ce_cfg_fields[seed % (p_u32)ce_cfg_nfields];
    char nm[80];
    p_u32 acc = 0;
    int i;

    memcpy(&fz_gcfg, c, sizeof fz_gcfg);
    memcpy(&fz_geng, e, sizeof fz_geng);
    fz_geng.rpm = 0;                                  /* a start waits for rpm 0 (ce_lua_eng_poll) */
    ce_tune_init(&fz_gtune, &fz_gcfg);
    r.p = fz_heap.b;
    r.n = sizeof fz_heap.b;
    ce_lua_eng_init(&fz_gl, &fz_geng, &fz_gtune, &r, 1, 0);
    if (fl->rows != 0)
        sprintf(nm, "%s[%d]", fl->name, (int)(seed >> 8) % fl->rows);
    else
        sprintf(nm, "%s", fl->name);
    sprintf(script,
        "setTickRate(200) local n = 0 "
        "function onTick() for i = 0, 7 do if getAuxDigital(i) then n = n + 1 end end "
        "local v = getCalibration('%s') if v then setCalibration('%s', v * 1.5 + 1, true) end "
        "setCalibration('%s', 1e9) setCalibration('%s', -1e9) setCalibration('%s', 0 / 0) "
        "setFuelMult(1e9) setTimingAdd(-1e9) setFuelAdd(0 / 0) end", nm, nm, nm, nm, nm);
    fz_gl.rt.opt.script = script;
    ce_lua_reset(&fz_gl.rt);
    for (i = 0; i < 6; i++) {
        ce_lua_eng_apply(&fz_gl);
        ce_lua_eng_poll(&fz_gl, (p_u32)i * 5000u, (p_u32)i * 5u);
        acc += fz_gl.stat.invocations + fz_gl.stat.state + fz_gl.stat.tx_dropped;
    }
    ce_lua_stop(&fz_gl.rt);
    return acc;
}
#endif

/* the trigger input / output libraries on the tune (trigio): the VR threshold PWM at a few speeds, the
   comparator's hysteresis from its four bytes, the emulator and the engine sniffer from the tune */
static ce_tcomp fz_comp;
static ce_wchart fz_wchart;
static ce_temu fz_temu;

static p_u32 fz_trigio_run(const ce_cfg *c, p_u32 seed)
{
    static const float rpm[] = { 0.0f, 650.0f, 1500.0f, 3000.0f, 7000.0f, 30000.0f };
    ce_tcomp_cfg tc;
    p_u32 acc = 0u;
    int i, dac;

    for (i = 0; i < 6; i++) {
        float d0 = ce_vrpwm_duty(c, 3.3f, 0, rpm[i]);
        float d1 = ce_vrpwm_duty(c, 5.0f, 1, rpm[i]);

        acc += (p_u32)(d0 < 0.0f ? 1 : 2) + (p_u32)(d1 < 0.0f ? 3 : 4);
    }
    ce_tcomp_cfg_default(&tc);
    ce_tcomp_cfg_tune(&tc, c);
    tc.adaptive = (seed & 1u) ? P_TRUE : P_FALSE;
    dac = ce_tcomp_start(&fz_comp, &tc, seed);
    for (i = 0; i < 40; i++)
        dac += ce_tcomp_edge(&fz_comp, (i & 1) ? P_TRUE : P_FALSE, seed + (p_u32)i * 700u);
    acc += (p_u32)dac;
    memset(&fz_temu, 0, sizeof(fz_temu));
    ce_trigio_apply(&fz_temu, &fz_wchart, c);
    return acc + (p_u32)fz_temu.rpm + (p_u32)fz_wchart.size;
}

/* the diagnostics on the tune (diag): the knock controller's tables and rates at a few loads and speeds, a knock
   on every cylinder, the burst knock's table, the software knock's band-pass from the bore or the set frequency,
   misfire detection over two engine cycles of teeth with a random window, and the warning period */
static ce_knockc fz_knock;
static ce_burst fz_burst;
static ce_swknock fz_swk;
static ce_misfire fz_mis;
static ce_dtc fz_dtc;
static p_u16 fz_samp[400];

static p_u32 fz_diag_run(const ce_cfg *c, p_u32 seed)
{
    static const float rpm[] = { 0.0f, 650.0f, 1500.0f, 3000.0f, 7000.0f, 30000.0f };
    static const float load[] = { -10.0f, 0.0f, 35.0f, 100.0f, 400.0f };
    ce_knockc_in in;
    ce_burst_in bi;
    ce_swknock_hw hw;
    ce_misfire_eng me;
    float tdc[12], ph, acc_f = 0.0f;
    p_u16 recent[8], last;
    p_u32 acc = 0u;
    int i, j, k;

    ce_swknock_hw_defaults(&hw);
    ce_knockc_init(&fz_knock);
    for (i = 0; i < 6; i++)
        for (j = 0; j < 5; j++) {
            in.rpm = rpm[i];
            in.load = load[j];
            in.tps = (float)((seed >> (i + j)) & 127u);
            in.now_us = (p_u64)(i * 5 + j) * 5000u;
            ce_knockc_fast(&fz_knock, c, &in);
            for (k = 0; k < 12; k++)
                (void)ce_knockc_sensed(&fz_knock, c, k, (float)((int)((seed >> k) & 63u) - 30), in.now_us, 10.0f);
            acc_f += ce_knockc_retard(&fz_knock) + ce_knockc_fuel_mult(&fz_knock);
        }
    ce_burst_init(&fz_burst);
    for (i = 0; i < 6; i++) {
        bi.delta_tps = (float)((seed >> i) & 255u);
        bi.above_threshold = (i & 1) ? P_FALSE : P_TRUE;
        bi.lookback = (float)((seed >> 3) & 3u) * 0.1f;
        bi.rpm = rpm[i];
        bi.now_us = (p_u64)i * 400000u;
        ce_burst_slow(&fz_burst, c, &bi);
        acc_f += ce_burst_retard(&fz_burst);
    }
    ce_swknock_init(&fz_swk, &hw, 0, 0);
    acc += (p_u32)(ce_swknock_configure(&fz_swk, c) + 2);
    for (i = 0; i < 400; i++)
        fz_samp[i] = (p_u16)(2048u + ((seed >> (i & 15)) & 255u) * (p_u32)((unsigned)i & 3u));
    if (fz_swk.ok)
        acc_f += ce_swknock_process(&fz_swk, fz_samp, 400u, 12);
    ce_dtc_init(&fz_dtc, 0);
    ce_dtc_configure(&fz_dtc, c);
    ce_misfire_init(&fz_mis, &fz_dtc);
    for (i = 0; i < 12; i++)
        tdc[i] = (float)(60 * i);
    me.cylinders = (int)c->cylinders;
    me.tdc = tdc;
    me.cycle = 720.0f;
    me.trigger_events = 116;
    me.idle = P_TRUE;
    for (i = 0; i < 2 * 120; i++) {
        ph = (float)(6 * (i % 120));
        ce_misfire_phase(&fz_mis, c, &me, 900.0f, (p_u64)(i + 1) * 1000u + ((seed >> (i & 7)) & 63u) * (p_u64)(i % 7 == 3 ? 1 : 0), ph, ph + 6.0f);
    }
    ce_misfire_slow(&fz_mis, 3000000u);
    (void)ce_dtc_warning(&fz_dtc, CE_OBD_OBD_Random_Misfire, "fuzz", P_FALSE, 1000u, 0u);
    acc += (p_u32)ce_dtc_channels(&fz_dtc, 2000000u, recent, 8, &last) + (p_u32)last + (p_u32)recent[0];
    acc += fz_mis.total_count;
    return acc + (p_u32)(acc_f > 0.0f ? 1 : 0);
}

/* the ignition, idle, boost and VVT libraries on the tune (ignidle): every table, curve, blend and PID of a random tune
   at a few speeds and loads, the corner inputs (NaN-free but arbitrary), and the channels they publish */
static ce_igx fz_igx;
static ce_ix fz_ix;
static ce_bx fz_bx;
static ce_vx fz_vx[CE_VX_CAMS];
static ce_vl fz_vl;
static ce_ignidle_out fz_igo;
static unsigned char fz_igb[CE_OCH_SIZE];

static p_bool fz_rd(void *ctx, int ch, float *out)
{
    p_u32 *seed = (p_u32 *)ctx;

    *seed = (p_u32)(*seed * 1664525UL + 1013904223UL);
    if ((*seed >> 28) == 0u)
        return P_FALSE;
    *out = (float)((int)((*seed >> 8) & 1023u) - 100) * (ch & 1 ? 0.7f : 3.1f);
    return P_TRUE;
}

static p_u32 fz_ignidle_run(const ce_cfg *c, p_u32 seed)
{
    static const float rpm[] = { 0.0f, 650.0f, 900.0f, 3000.0f, 7000.0f, 30000.0f };
    static const float load[] = { -10.0f, 0.0f, 35.0f, 100.0f, 400.0f };
    ce_igx_in gi;
    ce_ix_env *env;
    ce_bx_in bi;
    ce_vx_in vi;
    ce_vl_in li;
    float acc_f = 0.0f, a;
    p_u32 acc = 0u;
    int i, j, k;

    ce_igx_init(&fz_igx);
    memset(&gi, 0, sizeof(gi));
    gi.rd = fz_rd;
    gi.rd_ctx = &seed;
    gi.clt_ok = gi.iat_ok = gi.tps_ok = 1;
    gi.battery_v = 13.5f;
    gi.engine_cycle = 720.0f;
    gi.lua_mult = 1.0f;
    gi.sparks_per_cycle = 4.0f;
    gi.min_cranking_rpm = 100.0f;
    ce_ix_init(&fz_ix, c);
    env = &fz_ix.env;
    env->running = 1;
    env->ac_secs_since_change = 1.0f;
    ce_bx_init(&fz_bx, c);
    memset(&bi, 0, sizeof(bi));
    bi.rd = fz_rd;
    bi.rd_ctx = &seed;
    bi.intent_ok = bi.ol_ok = bi.map_ok = bi.clt_ok = bi.iat_ok = 1;
    for (j = 0; j < CE_VX_CAMS; j++)
        ce_vx_init(&fz_vx[j], c, j);
    ce_vl_init(&fz_vl);
    memset(&vi, 0, sizeof(vi));
    vi.plant_ok = 1;
    vi.secs_since_start = 20.0f;
    memset(&li, 0, sizeof(li));
    li.rpm_ok = li.tps_ok = li.clt_ok = li.map_ok = li.lambda_ok = 1;
    for (i = 0; i < 6; i++)
        for (j = 0; j < 5; j++) {
            gi.rpm = rpm[i];
            gi.load = load[j];
            gi.cranking = (i == 1);
            gi.clt = (float)(((seed >> 3) & 255u)) - 40.0f;
            gi.iat = (float)(((seed >> 5) & 127u)) - 20.0f;
            gi.tps = (float)((seed >> (i + j)) & 127u);
            gi.vss = (float)((seed >> 2) & 255u);
            gi.wheel_slip = (float)((seed >> 4) & 15u) * 0.1f;
            gi.t2_pin_active = (int)((seed >> j) & 1u);
            gi.als_cond = (int)((seed >> 7) & 1u);
            gi.pre_launch = (int)((seed >> 9) & 1u);
            gi.launch_cond = (int)((seed >> 10) & 1u);
            gi.flat_shift = (int)((seed >> 11) & 1u);
            gi.nitrous_cond = (int)((seed >> 12) & 1u);
            gi.idle_idling_or_taper = (int)((seed >> 13) & 1u);
            seed = (p_u32)(seed * 1664525UL + 1013904223UL);
            acc_f += ce_igx_wrapped_advance(&fz_igx, c, &gi);
            for (k = 0; k < 12; k++)
                acc_f += ce_igx_cyl_trim(c, k, gi.rpm, gi.load);
            acc_f += ce_igx_trailing_angle(c, gi.rpm, gi.load, 1) + ce_igx_hw_latency_angle(c, 100.0f);
            ce_igx_update_dwell(&fz_igx, c, &gi, gi.cranking);
            acc_f += fz_igx.spark_dwell + fz_igx.dwell_angle;
            acc += (p_u32)ce_igx_multispark_count(&fz_igx, c, gi.rpm);
            acc += (p_u32)ce_ri_skip_spark(&fz_igx, c, gi.clt, gi.tps) + (p_u32)ce_ri_skip_fuel(&fz_igx, c, gi.clt, gi.tps);
            /* idle */
            env->now_us += 20000u;
            env->revs_since_start += 3.0f;
            env->secs_since_cranking += 0.02f;
            env->ac_button = (int)((seed >> 14) & 1u);
            env->fan1_on = (int)((seed >> 15) & 1u);
            env->clutch_down = (int)((seed >> 16) & 1u);
            acc_f += ce_ix_position(&fz_ix, c, rpm[i], gi.clt, 1, gi.tps, gi.vss, load[j]);
            acc_f += ce_ix_timing_adjust_cached(&fz_ix, c, rpm[i]);
            /* boost */
            bi.rpm = rpm[i];
            bi.tps1 = gi.tps;
            bi.intent = bi.ol_axis = load[j];
            bi.map = load[j] + 100.0f;
            bi.clt = gi.clt;
            bi.iat = gi.iat;
            bi.gear = (float)((seed >> 17) & 15u) - 2.0f;
            acc_f += ce_bx_fast(&fz_bx, c, &bi);
            /* VVT */
            vi.rpm = rpm[i];
            vi.clt = gi.clt;
            vi.load = load[j];
            vi.plant = (float)((seed >> 3) & 127u) - 30.0f;
            vi.oil_pressure = (float)((seed >> 6) & 511u);
            for (k = 0; k < CE_VX_CAMS; k++)
                acc_f += ce_vx_fast(&fz_vx[k], c, &vi);
            li.rpm = rpm[i];
            li.tps = gi.tps;
            li.clt = gi.clt;
            li.map = load[j];
            li.lambda = 0.8f + (float)((seed >> 5) & 15u) * 0.02f;
            ce_vl_slow(&fz_vl, c, &li);
            acc_f += ce_vl_fuel_coefficient(&fz_vl, c) + ce_vl_timing_modifier(&fz_vl, c);
        }
    ce_ignidle_publish(&fz_igo, &fz_igx, &fz_ix, &fz_bx, fz_vx, &fz_vl);
    memset(fz_igb, 0, sizeof(fz_igb));
    ce_ignidle_och_ign(&fz_igo, fz_igb);
    ce_ignidle_och_idle(&fz_igo, fz_igb);
    ce_ignidle_och_boost(&fz_igo, fz_igb);
    ce_ignidle_och_vvt(&fz_igo, fz_igb);
    for (i = 0; i < CE_OCH_SIZE; i++)
        acc += fz_igb[i];
    a = acc_f;
    return acc + (p_u32)(a > 0.0f ? 1 : 0);
}

/* the protection, launch, torque reduction, nitrous, antilag, DFCO and long-term trim libraries on the tune (protfuel): every
   table, curve and setting of a random tune at corner inputs, and the channels they publish */
static ce_limp fz_limp;
static ce_launch fz_launch;
static ce_trq fz_trq;
static ce_nos fz_nos;
static ce_als fz_als;
static ce_dfco fz_dfco;
static ce_ltft fz_ltft;
static ce_ltft_state fz_ltst;
static ce_fuelout fz_fo;

static p_u32 fz_next(p_u32 *s)
{
    *s = (p_u32)(*s * 1664525UL + 1013904223UL);
    return *s >> 8;
}

static p_u32 fz_prot_run(const ce_cfg *c, p_u32 seed)
{
    static const float rpm[] = { 0.0f, 650.0f, 2500.0f, 3850.0f, 7000.0f, 30000.0f };
    static const float load[] = { -10.0f, 0.0f, 35.0f, 100.0f, 400.0f };
    float lbins[CE_LTFT_LOAD], rbins[CE_LTFT_RPM];
    ce_limp_in li;
    ce_launch_in la;
    ce_trq_in ti;
    ce_nos_in ni;
    ce_als_in ai;
    ce_dfco_in di;
    ce_cl_result cl, tr;
    float acc_f = 0.0f;
    p_u32 acc = 0u, now = 1000u;
    int i, j, k, gear;

    for (k = 0; k < CE_LTFT_LOAD; k++) {
        lbins[k] = (float)k * 10.0f;
        rbins[k] = 500.0f + (float)k * 450.0f;
    }
    ce_limp_init(&fz_limp);
    ce_launch_init(&fz_launch);
    ce_trq_init(&fz_trq);
    ce_nos_init(&fz_nos);
    ce_als_init(&fz_als);
    ce_dfco_init(&fz_dfco);
    ce_ltft_state_reset(&fz_ltst);
    ce_ltft_init(&fz_ltft, &fz_ltst);
    ce_ltft_loaded(&fz_ltft, &fz_ltst, 1);
    memset(&li, 0, sizeof(li));
    memset(&la, 0, sizeof(la));
    memset(&ti, 0, sizeof(ti));
    memset(&ni, 0, sizeof(ni));
    memset(&ai, 0, sizeof(ai));
    memset(&di, 0, sizeof(di));
    memset(&cl, 0, sizeof(cl));
    cl.banks[0] = cl.banks[1] = 1.0f;
    for (i = 0; i < 6; i++)
        for (j = 0; j < 5; j++) {
            p_u32 r = fz_next(&seed);

            now += 200000u;
            gear = (int)(r & 7u) - 1;
            li.now_us = now;
            li.rpm = rpm[i];
            li.running = (p_bool)((r >> 3) & 1u);
            li.secs_since_start = (float)((r >> 4) & 15u);
            li.ignition_on = 1;
            li.clt_valid = (p_bool)((r >> 8) & 1u);
            li.clt = (float)((r >> 9) & 255u) - 40.0f;
            li.map_valid = 1;
            li.map = load[j] + 100.0f;
            li.oil_present = 1;
            li.oil_valid = (p_bool)((r >> 17) & 1u);
            li.oil = (float)((r >> 5) & 511u);
            li.intent = load[j] > 0.0f ? load[j] * 0.25f : 0.0f;
            li.inj_duty = (float)((r >> 11) & 255u);
            li.inj_duration_ms = (float)((r >> 12) & 63u);
            li.is_gdi = (p_bool)((r >> 20) & 1u);
            li.phase_synced = (p_bool)((r >> 21) & 1u);
            li.phase_sync_required = (p_bool)((r >> 22) & 1u);
            ce_limp_update(&fz_limp, c, &li);
            acc_f += ce_limp_timing_retard(&fz_limp, c) + ce_limp_fuel_correction(&fz_limp, c);
            ce_limp_update_rev_limit(&fz_limp, c, li.clt_valid, li.clt, rpm[i]);
            /* launch */
            la.rpm = rpm[i];
            la.switch_pin = (p_bool)(r & 1u);
            la.clutch_down = (p_bool)((r >> 1) & 1u);
            la.brake = (p_bool)((r >> 2) & 1u);
            la.speed_valid = la.tps_valid = 1;
            la.speed = (float)((r >> 4) & 127u);
            la.tps = (float)((r >> 6) & 63u);
            ce_launch_update(&fz_launch, c, &la);
            acc_f += ce_launch_fuel_coefficient(&fz_launch, c);
            acc += (p_u32)ce_launch_spark_retard(&fz_launch, c, rpm[i]) + (p_u32)ce_launch_fuel_retard(&fz_launch, c, rpm[i]);
            {
                float adv = 0.0f, out = 0.0f;

                acc += (p_u32)ce_launch_timing(&fz_launch, c, rpm[i], 20.0f, &adv);
                acc_f += adv;
                acc += (p_u32)ce_trq_timing(&fz_trq, c, 1, load[j], gear, &out);
                acc_f += out;
            }
            /* shift torque reduction */
            ti.now_us = now;
            ti.rpm = rpm[i];
            ti.clt = li.clt;
            ti.app_valid = 1;
            ti.app = li.intent;
            for (k = 0; k < 4; k++) {
                ti.pin_valid[k] = (p_bool)((r >> (k + 3)) & 1u);
                ti.pin_state[k] = (p_bool)((r >> (k + 7)) & 1u);
                ti.lua_state[k] = (p_bool)((r >> (k + 11)) & 1u);
            }
            ce_trq_update(&fz_trq, c, &ti, (p_bool)((r >> 5) & 1u), load[j], gear);
            acc_f += ce_trq_spark_skip_ratio(&fz_trq, c, 1, load[j], gear) + ce_trq_ignition_retard(c, 1, load[j], gear);
            /* nitrous */
            ni.arming_pin = (p_bool)(r & 1u);
            ni.gauge_valid = ni.speed_valid = ni.tps_valid = ni.clt_valid = ni.map_valid = ni.lambda_valid = ni.rpm_valid = 1;
            ni.gauge = (float)((r >> 3) & 127u);
            ni.speed = (float)((r >> 4) & 255u);
            ni.tps = (float)((r >> 5) & 127u);
            ni.clt = li.clt;
            ni.map = li.map;
            ni.lambda = 0.7f + (float)((r >> 6) & 15u) * 0.03f;
            ni.rpm = rpm[i];
            ni.allow_injection = (p_bool)((r >> 14) & 3u);
            ce_nos_slow(&fz_nos, c, &ni);
            ce_nos_fast(&fz_nos, c, &ni);
            acc_f += ce_nos_fuel_coefficient(&fz_nos, c) + ce_nos_ignition_retard(&fz_nos, c);
            /* antilag */
            ai.now_us = now;
            ai.rpm = rpm[i];
            ai.clt = li.clt;
            ai.intent_valid = 1;
            ai.intent = (float)((r >> 3) & 127u);
            ai.switch_pin = (p_bool)((r >> 4) & 1u);
            ai.lua = (p_bool)((r >> 5) & 1u);
            ce_als_update(&fz_als, c, &ai);
            acc_f += ce_als_fuel_correction(&fz_als, c, ai.intent, rpm[i]) + fz_als.timing_correction;
            acc_f += ce_tc_etb_drop(c, (float)((r >> 3) & 255u) * 0.01f, (float)((r >> 5) & 255u)) +
                     ce_tc_timing_drop(c, 0.9f, (float)((r >> 5) & 255u)) + ce_tc_ign_skip(c, 1.3f, 40.0f);
            /* DFCO */
            di.now_us = now;
            di.rpm = rpm[i];
            di.vss = (float)((r >> 3) & 255u);
            di.gear = (float)gear;
            di.tps_valid = di.clt_valid = di.map_valid = di.has_map = di.has_vss = 1;
            di.tps = (float)((r >> 4) & 31u);
            di.clt = li.clt;
            di.map = load[j];
            di.sm_enabled = (p_bool)((r >> 9) & 1u);
            di.sm_decelerating = (p_bool)((r >> 10) & 1u);
            ce_dfco_update(&fz_dfco, c, &di);
            acc += (p_u32)ce_dfco_cut_fuel(&fz_dfco, c, now);
            acc_f += ce_dfco_timing_retard(&fz_dfco, c, now);
            /* long-term trim */
            cl.region = (int)((r >> 6) & 3u);
            cl.banks[0] = 0.8f + (float)((r >> 8) & 15u) * 0.03f;
            cl.banks[1] = 1.2f - (float)((r >> 12) & 15u) * 0.03f;
            ce_ltft_learn(&fz_ltft, &fz_ltst, c, &cl, rpm[i], load[j], lbins, rbins, 0.005f, 1, (p_bool)((r >> 16) & 1u));
            tr = ce_ltft_get_trims(&fz_ltft, &fz_ltst, c, rpm[i], load[j], lbins, rbins);
            acc_f += tr.banks[0] + tr.banks[1];
        }
    fz_fo.rev_limit = 0.0f;
    memset(&fz_fo, 0, sizeof(fz_fo));
    ce_fuelout_publish_prot(&fz_fo, &fz_limp, &fz_launch, &fz_trq, &fz_nos, &fz_als, &fz_dfco, c, now);
    acc_f += fz_fo.rev_limit + fz_fo.dfco_retard;
    return acc + (p_u32)(acc_f > 0.0f ? 1 : 0);
}

/* the staging, injection phase, short-term trim, lambda monitor, rolling launch, blend and second VE table, secondary injector
   (fuel2) on the tune: random tunes at corner inputs, and the channels they publish */
static ce_stft fz_stft;
static ce_lmon fz_lmon;
static ce_roll fz_roll;
static ce_stage fz_stage;
static ce_injev fz_injev;

static p_u32 fz_f2_run(const ce_cfg *c, p_u32 seed)
{
    static const float rpm[] = { 0.0f, 650.0f, 2500.0f, 7000.0f, 30000.0f };
    static const float load[] = { -10.0f, 0.0f, 35.0f, 100.0f, 400.0f };
    ce_stft_in si;
    ce_lmon_in mi;
    ce_blend_result br[4];
    ce_blend_info bi;
    ce_inj_cfg ic;
    ce_inj_model im;
    float acc_f = 0.0f, d1, d2;
    p_u32 acc = 0u, now = 1000u;
    int i, j, b;

    ce_stft_init(&fz_stft);
    ce_lmon_init(&fz_lmon);
    ce_roll_init(&fz_roll);
    ce_stage_init(&fz_stage);
    ce_injev_init(&fz_injev);
    memset(&si, 0, sizeof(si));
    memset(&mi, 0, sizeof(mi));
    si.running = 1;
    si.dt_s = 0.005f;
    ce_inj_configure_secondary(&ic, c);
    for (i = 0; i < 5; i++)
        for (j = 0; j < 5; j++) {
            p_u32 r = fz_next(&seed);

            now += 100000u;
            si.rpm = rpm[i];
            si.load = load[j];
            si.clt_valid = (p_bool)(r & 1u);
            si.clt = (float)((r >> 1) & 127u);
            for (b = 0; b < CE_STFT_BANKS; b++) {
                si.lambda_valid[b] = (p_bool)((r >> (3 + b)) & 1u);
                si.lambda[b] = 0.7f + (float)((r >> (5 + b)) & 15u) * 0.04f;
            }
            si.target_lambda = 1.0f;
            si.secs_since_cranking = (float)((r >> 9) & 127u);
            si.secs_since_dfco = (float)((r >> 12) & 15u);
            si.secs_since_accel = (float)((r >> 14) & 15u);
            si.secs_since_cut = (float)((r >> 16) & 15u);
            si.sm_state = (int)((r >> 18) & 15u);
            si.tuning_ve_now = (p_bool)((r >> 22) & 1u);
            si.launch_active = (p_bool)((r >> 23) & 1u);
            {
                ce_cl_result cr = ce_stft_correct(&fz_stft, c, &si);

                acc_f += cr.banks[0] + cr.banks[1];
                for (b = 0; b < 12; b++)
                    acc_f += ce_stft_cyl_trim(c, b, &cr, 0);
            }
            for (b = 0; b < 4; b++)
                acc_f += ce_stft_cell_max(c, b) + ce_stft_cell_min(c, b) + ce_stft_cell_gain(c, b);
            mi.now_us = now;
            mi.rpm = rpm[i];
            mi.load = load[j];
            mi.tps = (float)((r >> 3) & 127u);
            mi.lambda_valid = (p_bool)((r >> 4) & 1u);
            mi.lambda = 0.7f + (float)((r >> 5) & 31u) * 0.04f;
            mi.target_lambda = 1.0f;
            mi.secs_since_dfco = (float)((r >> 12) & 15u);
            mi.secs_since_cut = (float)((r >> 16) & 15u);
            ce_lmon_update(&fz_lmon, c, &mi);
            acc += (p_u32)ce_lmon_is_cut(&fz_lmon);
            ce_roll_slow(&fz_roll, c, now, 1, rpm[i], 1, (float)((r >> 2) & 255u), (p_bool)((r >> 10) & 1u));
            acc_f += ce_roll_spark_skip(&fz_roll) + ce_roll_fuel_coef(&fz_roll, c) + ce_roll_timing_retard(&fz_roll);
            acc_f += ce_stage_fraction(&fz_stage, c, rpm[i], load[j]);
            acc_f += ce_injph_offset(c, rpm[i], load[j], 720.0f);
            acc += (p_u32)ce_injev_update(&fz_injev, (int)((r >> 4) & 3u), ce_injph_offset(c, rpm[i], load[j], 720.0f),
                                        (float)((r >> 6) & 31u), 100.0f + (float)((r >> 8) & 255u), 120.0f, 720.0f, 0);
            acc_f += ce_second_ve(c, fz_rd, &seed, (p_bool)((r >> 5) & 1u), rpm[i], load[j], 80.0f, &bi);
            acc_f += ce_ve_blends(c, fz_rd, &seed, rpm[i], load[j], 80.0f, br);
            acc_f += ce_target_lambda_blends(c, fz_rd, &seed, rpm[i], load[j], 1.0f, br);
            acc_f += ce_inj_lag(&ic, load[j] + 100.0f, 8.0f + (float)((r >> 4) & 15u));
            ce_inj_prepare_secondary(&im, &ic, 1.0f, ce_inj_lag(&ic, 300.0f, 12.0f));
            ce_stage_split(&fz_stage, c, &im, &ic, &im, &ic, rpm[i], load[j], 0.01f, &d1, &d2);
            acc_f += d1 + d2;
        }
    memset(&fz_fo, 0, sizeof(fz_fo));
    ce_fuelout_publish_fuel2(&fz_fo, &fz_stft, &fz_lmon, &fz_roll, 0, &fz_stage, &fz_injev, d2, 1.0f);
    return acc + (p_u32)(acc_f > 0.0f ? 1 : 0);
}

/* the TPS accel detector, the predictive MAP and the cranking fuel (transient) on the tune: the views of a random tune at corner
   inputs */
static ce_accel fz_accel;
static ce_pmap fz_pmap;

static p_u32 fz_accel_run(const ce_cfg *c, p_u32 seed)
{
    ce_accel_cfg ac;
    ce_crank_cfg kc;
    ce_accel_in ai;
    ce_crank_out ko;
    float acc_f = 0.0f;
    p_u32 acc = 0u, now = 1000u;
    int i;

    ce_accel_view(&ac, &kc, c);
    ce_accel_init(&fz_accel);
    ce_pmap_init(&fz_pmap);
    (void)ce_accel_configure(&fz_accel, &ac);
    memset(&ai, 0, sizeof(ai));
    ai.running = 1;
    for (i = 0; i < 60; i++) {
        p_u32 r = fz_next(&seed);
        float tps = (float)((r >> 3) & 127u);

        now += 50000u;
        ai.now_us = now;
        ai.rpm = (float)((r >> 8) & 8191u);
        ai.flex_sensor = (p_bool)(r & 1u);
        ai.eth_ok = (p_bool)((r >> 1) & 1u);
        ai.ethanol = (float)((r >> 10) & 127u);
        ai.clt_ok = (p_bool)((r >> 2) & 1u);
        ai.clt = (float)((r >> 12) & 255u) - 40.0f;
        ce_accel_on_new_value(&fz_accel, &ac, tps);
        acc_f += ce_accel_tps_enrichment(&fz_accel, &ac, &ai);
        if ((i & 3) == 0)
            ce_accel_on_engine_cycle(&fz_accel, &ac);
        acc_f += ce_accel_lua_enrichment(&fz_accel, &ac, &ai);
        acc_f += ce_flex_transient_mult(&ac.flex, ac.flex_ae_mult, ai.flex_sensor, ai.clt_ok, ai.clt, ai.eth_ok, ai.ethanol);
        acc_f += ce_pmap_get_map(&fz_pmap, &fz_accel, &ac, now, ai.rpm, tps, (p_bool)((r >> 20) & 1u), 40.0f + tps, 50.0f, 1);
        acc_f += ce_crank_fuel3(&kc, &ko, 10.0f, (p_u32)i, ai.clt_ok, ai.clt, ai.flex_sensor, ai.eth_ok, ai.ethanol, 1, tps);
    }
    memset(&fz_fo, 0, sizeof(fz_fo));
    ce_fuelout_publish_accel(&fz_fo, &fz_accel, &fz_pmap);
    return acc + (p_u32)(acc_f > 0.0f ? 1 : 0);
}

/* the per-cylinder trims, odd fire and the injection / ignition mode helpers (cylfuel) on the tune: the view of a random tune */
static p_u32 fz_cyl_run(const ce_cfg *c, p_u32 seed)
{
    ce_cyl_cfg v;
    float acc_f = 0.0f;
    p_u32 acc = 0u;
    int i, n, m;

    ce_cyl_view(&v, c);
    for (i = 0; i < CE_NCYL_MAX; i++) {
        p_u32 r = fz_next(&seed);

        acc_f += ce_cyl_fuel_trim(&v, i, (float)(r & 16383u), (float)((r >> 14) & 255u) - 20.0f);
        acc += (p_u32)ce_cyl_fuel_trim10(&v, i, 3000.0f, 80.0f);
    }
    for (n = 1; n <= CE_NCYL_MAX; n++) {
        for (i = 0; i < n; i++) {
            acc += (p_u32)ce_cyl_tdc_cdeg(&v, n, i, i, CE_CYCLE);
            acc_f += ce_cyl_angle_offset(&v, n, i, i, 720.0f);
        }
        acc += (p_u32)ce_cyl_is_odd_fire(&v, n);
        for (m = 0; m < 4; m++) {
            acc += (p_u32)(ce_cyl_injections(m, n) + ce_cyl_sparks(m, n) + ce_cyl_coil_index(m, n, n - 1));
            acc_f += ce_cyl_inj_multiplier(m, n);
        }
    }
    return acc + (p_u32)(acc_f > 0.0f ? 1 : 0);
}

/* the electronic throttle on the tune (etb): both controllers, their pedal, trim and traction tables, the bias curves and the
   PIDs of a random tune, with sensors that come and go, a few seconds of 500 Hz updates, a configuration change, and the
   channels they publish */
static ce_etbs fz_etbs;
static ce_limp fz_etb_limp;
static ce_engine fz_etb_eng;
static unsigned char fz_etbb[CE_OCH_SIZE];

static float fz_thr_flow(const void *ctx, float map)
{
    return map * *(const float *)ctx;
}

static ce_thr fz_thr;

static p_u32 fz_etb_run(const ce_cfg *c, p_u32 seed)
{
    ce_etb_env env;
    float acc_f = 0.0f;
    p_u32 acc = 0u;
    int i, j;

    ce_limp_init(&fz_etb_limp);
    ce_etbs_create(&fz_etbs, c, 0, &fz_etb_limp);
    memset(&env, 0, sizeof(env));
    env.engine_moved_recently = P_TRUE;
    env.ign_on = P_TRUE;
    env.sensors_should_work = P_TRUE;
    env.batt_ok = P_TRUE;
    env.batt_v = 13.5f;
    env.pedal_primary_present = P_TRUE;
    env.pedal.present = P_TRUE;
    env.pedal.redundant = P_TRUE;
    for (i = 0; i < CE_POS_COUNT; i++) {
        env.pos[i].present = P_TRUE;
        env.pos[i].redundant = P_TRUE;
    }
    env.board_allows_no_pps = (seed & 1u) ? P_TRUE : P_FALSE;
    for (i = 0; i < 300; i++) {
        seed = (p_u32)(seed * 1664525UL + 1013904223UL);
        env.now_us = (p_u32)i * 2000u;
        env.rpm = (float)((seed >> 8) & 8191u) * ((seed & 2u) ? 1.5f : 0.0f);
        env.pedal.val = (seed & 0x10u) ? ce_sres_bad(CE_SC_UNKNOWN) : ce_sres_val((float)((seed >> 4) & 255u) - 20.0f);
        env.driver_intent = env.pedal.val;
        for (j = 0; j < CE_POS_COUNT; j++)
            env.pos[j].val = ((seed >> (j + 12)) & 15u) == 0u ? ce_sres_bad(CE_SC_HIGH) :
                             ce_sres_val((float)((seed >> (j + 2)) & 127u) - 10.0f);
        env.vehicle_speed = (float)((seed >> 9) & 255u);
        env.wheel_slip = (float)((seed >> 13) & 31u) * 0.07f;
        env.antilag_condition = (seed & 0x400u) ? P_TRUE : P_FALSE;
        env.lua_disable_etb = (seed & 0x4000u) ? P_TRUE : P_FALSE;
        env.auto_tune = ((seed & 0x60000u) == 0u) ? P_TRUE : P_FALSE;
        if (i == 0)
            acc += (p_u32)ce_etbs_init(&fz_etbs, &env, P_TRUE);
        if (i == 150)
            ce_etbs_config_changed(&fz_etbs, &env);
        if (i == 100)
            ce_etbs_set_lua(&fz_etbs, &env, (float)((seed >> 5) & 63u) - 30.0f);
        if (i == 120)
            ce_etbs_set_idle(&fz_etbs, (float)((seed >> 5) & 127u));
        ce_etbs_update(&fz_etbs, &env);
        acc_f += ce_dcm_get(&fz_etbs.m[0]) + ce_dcm_get(&fz_etbs.m[1]) + fz_etbs.e[0].m_adjustedTarget +
                 fz_etbs.e[1].m_adjustedTarget + fz_etbs.e[0].etbFeedForward + fz_etbs.e[1].etbFeedForward;
        acc += (p_u32)fz_etbs.e[0].state + (p_u32)fz_etbs.e[1].etbErrorCode;
    }
    /* the throttle model on the random area table, with an engine that flows 0 to 8 g/s per kPa */
    {
        float k = (float)((seed >> 6) & 7u);

        ce_thr_init(&fz_thr, c);
        fz_thr.max_flow = fz_thr_flow;
        fz_thr.max_ctx = &k;
        for (i = 0; i < 40; i++) {
            seed = (p_u32)(seed * 1664525UL + 1013904223UL);
            acc_f += ce_thr_estimate(&fz_thr, (float)((seed >> 4) & 255u), (float)((seed >> 12) & 127u),
                                     (float)((seed >> 3) & 255u), (float)((seed >> 20) & 127u) - 40.0f);
            acc_f += ce_thr_position_for_flow(&fz_thr, (float)((seed >> 5) & 1023u), (float)((seed >> 14) & 127u) * 0.01f,
                                              (float)((seed >> 9) & 255u), 20.0f);
        }
    }
    acc_f += ce_etb_pedal_table(c, (float)(seed & 9999u), (float)((seed >> 4) & 127u));
    acc_f += ce_etb_trim_table(c, (float)((seed >> 3) & 9999u), (float)((seed >> 4) & 127u));
    memset(&fz_etb_eng, 0, sizeof(fz_etb_eng));
    fz_etb_eng.etb = &fz_etbs;
    fz_etb_eng.thr = &fz_thr;
    memset(fz_etbb, 0, sizeof(fz_etbb));
    ce_p2_etb_och(&fz_etb_eng, fz_etbb);
    for (i = 0; i < CE_OCH_SIZE; i++)
        acc += fz_etbb[i];
    return acc + (p_u32)(acc_f > 0.0f ? 1 : 0);
}

/* the high pressure pump and the GDI libraries on the tune (gdi): the pump's tables, profile and deadtime of a random tune
   through a few seconds of 5 ms updates and the events they schedule, the injector's mass compensation, flow linearization and
   deadtime, the module's frames and cut reasons, and the channels they publish */
static ce_hpfp fz_hpfp;
static ce_gdi_out fz_gdio;
static ce_engine fz_gdi_eng;
static unsigned char fz_gdib[CE_OCH_SIZE];

static p_u32 fz_gdi_run(const ce_cfg *c, p_u32 seed)
{
    ce_hpfp_in in;
    ce_hpfp_ev ev, nx;
    ce_gdi_lag lag;
    ce_gdi_comms comms;
    ce_gdi_tx tx;
    unsigned char frame[7];
    p_u32 id, acc = 0u;
    float acc_f = 0.0f;
    int i, pending = 0, kind = 0;

    ce_hpfp_init(&fz_hpfp);
    memset(&in, 0, sizeof(in));
    in.cycle_deg = (seed & 1u) ? 720.0f : 360.0f;
    in.valve_ok = (int)((seed >> 1) & 1u);
    in.vbatt_ok = 1;
    for (i = 0; i < 400; i++) {
        seed = (p_u32)(seed * 1664525UL + 1013904223UL);
        in.rpm = (float)((seed >> 8) & 8191u);
        in.vbatt = (float)((seed >> 4) & 31u);
        in.load = (float)((seed >> 3) & 255u);
        in.injection_mass_g = (float)((seed >> 9) & 255u) * 0.0005f;
        in.fp_ok = (int)((seed >> 5) & 1u);
        in.fp_kpa = (float)((seed >> 6) & 16383u);
        in.vvt[0][0] = (float)((seed >> 7) & 63u) - 30.0f;
        in.vvt[1][1] = (float)((seed >> 10) & 63u) - 30.0f;
        if (ce_hpfp_fast(&fz_hpfp, c, &in, &ev)) {
            pending = 1;
            kind = ev.kind;
        }
        if (pending && (seed & 3u) == 0u) {
            pending = ce_hpfp_event(&fz_hpfp, c, &in, kind, (float)((seed >> 12) & 1023u) * 0.7f, &nx) ? 1 : 0;
            kind = nx.kind;
            acc_f += nx.angle;
        }
        acc_f += fz_hpfp.requested_pump + fz_hpfp.deadangle + fz_hpfp.pressure_target_kpa;
    }
    ce_gdi_lag_init(&lag);
    ce_gdi_comms_init(&comms);
    ce_gdi_tx_init(&tx);
    for (i = 0; i < 12; i++) {
        seed = (p_u32)(seed * 1664525UL + 1013904223UL);
        acc_f += ce_gdi_mass_comp(c, (seed & 1u) ? P_TRUE : P_FALSE, (float)((seed >> 4) & 32767u), (float)((seed >> 3) & 255u) * 0.0003f);
        acc_f += ce_gdi_flow_lin_ms(c, (seed & 2u) ? P_TRUE : P_FALSE, (float)((seed >> 6) & 32767u), (float)((seed >> 5) & 255u) * 0.0003f);
        ce_gdi_lag_update(&lag, c, (seed & 4u) ? P_TRUE : P_FALSE, (float)((seed >> 9) & 8191u), (seed & 8u) ? P_TRUE : P_FALSE,
                          (float)((seed >> 12) & 255u));
        acc_f += ce_gdi_deadtime_ms(c, &lag, (seed & 16u) ? P_TRUE : P_FALSE, (float)((seed >> 14) & 255u),
                                    (seed & 32u) ? P_TRUE : P_FALSE, (float)((seed >> 16) & 31u));
        ce_gdi_tx_tick(&tx, c, &id, frame);
        acc += id + frame[1] + frame[3] + frame[5];
        acc += (p_u32)ce_gdi_cut_reason(&comms, (p_u32)i * 400u, (int)((seed >> 20) & 1u), c, (float)((seed >> 21) & 1023u) * 0.01f);
    }
    {
        ce_pt2001_cfg pc;

        ce_gdi_pt2001_cfg(c, &pc);
        acc_f += pc.boost_current + pc.pump_peak_current;
    }
    acc += (p_u32)ce_hpfp_validate(c) + (p_u32)ce_gdi_flow_validate(c) + (ce_p2_gdi_check(c) != 0 ? 1u : 0u);
    memset(&fz_gdi_eng, 0, sizeof(fz_gdi_eng));
    fz_gdio.h = &fz_hpfp;
    fz_gdio.fp_ok = P_TRUE;
    fz_gdio.fp_kpa = 12345.0f;
    fz_gdio.fp_raw_v = 2.5f;
    fz_gdio.status = CE_GDIS_DRIVER_READY;
    fz_gdi_eng.gdi = &fz_gdio;
    memset(fz_gdib, 0, sizeof(fz_gdib));
    ce_p2_gdi_och(&fz_gdi_eng, fz_gdib);
    for (i = 0; i < CE_OCH_SIZE; i++)
        acc += fz_gdib[i];
    return acc + (p_u32)(acc_f > 0.0f ? 1 : 0);
}

/* the CAN stack on the tune (can, candash): ce_canio_configure on a random tune (bit rates, listen modes, dash type, wideband entries,
   IMU, I/O box and VSS settings), random frames on both buses (the wideband, AEM, IMU, I/O box, OBD-II, ECU control and CAN VSS ids
   among them), the periodic service and the channels */
static ce_canio fz_canio;
static ce_engine fz_can_eng;
static ce_sreg fz_can_reg;
static unsigned char fz_canb[CE_OCH_SIZE];

static int fz_can_send(void *ctx, int bus, const ce_can_frame *f)
{
    (void)ctx;
    (void)bus;
    return f->len >= 0 ? 1 : 0;
}

static p_u32 fz_can_run(const ce_cfg *c, p_u32 seed)
{
    static const p_u32 ids[] = { 0x190u, 0x191u, 0x192u, 0x1A0u, 0x180u, 0x181u, 0x0A0305UL, 0x200u, 0x201u, 0x7DFu, 0x7E8u, 0x100u,
                                 0x620u, 0x360u, 0x1C0u, 0x0EF50000UL, 0x180u, 0x727573UL };
    ce_can_frame f;
    p_u32 acc = 0, t;
    int i, k;

    (void)c;
    memset(&fz_can_eng, 0, sizeof(fz_can_eng));
    ce_engine_init(&fz_can_eng, &fz_cfg);
    fz_can_eng.tune_ok = 1;
    fz_can_eng.canio = &fz_canio;
    memset(&fz_can_reg, 0, sizeof(fz_can_reg));
    ce_sreg_init(&fz_can_reg);
    ce_canio_init(&fz_canio, &fz_can_eng, 2, "CEFI-FUZZ");
    acc += (p_u32)ce_canio_configure(&fz_canio, &fz_can_eng, &fz_can_reg);
    for (t = 0; t < 40u; t++) {
        seed = (p_u32)(seed * 1664525UL + 1013904223UL);
        f.id = ids[(seed >> 8) % (sizeof(ids) / sizeof(ids[0]))] + ((seed >> 4) & 3u);
        f.ext = (int)((seed >> 3) & 1u);
        f.len = (int)((seed >> 16) % 9u);
        for (i = 0; i < 8; i++) {
            seed = (p_u32)(seed * 1664525UL + 1013904223UL);
            f.d[i] = (unsigned char)(seed >> 17);
        }
        acc += (p_u32)ce_canio_rx(&fz_canio, &fz_can_eng, (int)((seed >> 2) & 1u), &f, t * 3u);
        ce_canio_service(&fz_canio, &fz_can_eng, t * 3u, fz_can_send, 0);
        if ((t & 15u) == 0u)
            acc += (p_u32)ce_canio_configure(&fz_canio, &fz_can_eng, &fz_can_reg);
    }
    for (t = 0; t < 400u; t++)
        ce_canio_service(&fz_canio, &fz_can_eng, 200u + t, fz_can_send, 0);
    memset(fz_canb, 0, sizeof(fz_canb));
    ce_p2_can_och(&fz_can_eng, fz_canb);
    ce_p2_candash_och(&fz_can_eng, fz_canb);
    for (k = 0; k < CE_OCH_SIZE; k++)
        acc += fz_canb[k];
    return acc;
}

/* the actuator libraries on the tune (actuators): the fans, A/C, fuel pump (all three modes), alternator, tach, speedometer, aux
   valves, CEL ranges, GPPWM channels, LTIT, advanced VVT and Harley ACR, each through its view of a random tune, run for 120 steps
   on random inputs, and the channels */
static cea_rt fz_art;
static ce_engine fz_act_eng;
static unsigned char fz_actb[CE_OCH_SIZE];

static float fz_af(p_u32 *s, float scale)
{
    *s = (p_u32)(*s * 1664525UL + 1013904223UL);
    return (float)((*s >> 8) & 0xFFFFu) * scale / 65536.0f;
}

static cea_val fz_av(p_u32 *s, float scale)
{
    cea_val v;

    v.v = fz_af(s, scale) - scale * 0.2f;
    v.ok = (int)((*s >> 5) & 7u) != 0;
    return v;
}

static p_u32 fz_act_run(const ce_cfg *c, p_u32 seed)
{
    cea_fan_cfg fv;
    cea_fan_in fin;
    cea_fan fan[2];
    cea_fp_cfg pv;
    cea_fp_in pin;
    cea_alt_cfg av;
    cea_alt_in ain;
    cea_ac_cfg acv;
    cea_ac_in acin;
    cea_tach_cfg tv;
    cea_speedo_cfg sv;
    cea_aux_cfg xv;
    cea_cel_cfg cv;
    cea_cel_in cin;
    cea_gp_cfg gv;
    cea_ltit_cfg lv;
    cea_vvt_adv_cfg vv;
    cea_acr_cfg rv;
    cea_acr_in rin;
    cea_bench_cfg bv;
    cea_val axes[CEA_GP_AXES], none;
    ce_fpid_cfg vpid;
    p_u32 acc = 0, s = seed;
    p_u16 save[CEA_LTIT_N];
    float acc_f = 0.0f, l_rpm, l_clt, l_tps, l_a, l_b, l_c;
    int i, k, l_b1, l_b2;

    memset(&fz_act_eng, 0, sizeof(fz_act_eng));
    cea_rt_init(&fz_art);
    cea_fan_init(&fan[0]);
    cea_fan_init(&fan[1]);
    none.v = 0.0f;
    none.ok = 0;
    cea_ac_view(&acv, c);
    cea_tach_view(&tv, c);
    cea_speedo_view(&sv, c);
    cea_aux_view(&xv, c);
    cea_cel_view(&cv, c);
    cea_ltit_view(&lv, c);
    cea_acr_view(&rv, c);
    cea_bench_view(&bv, c);
    cea_fp_view(&pv, c);
    cea_alt_view(&av, c);
    cea_fp_start(&fz_art.fp, &pv);
    cea_tach_init(&fz_art.tach, 1);
    cea_speedo_init(&fz_art.speedo, 1);
    for (i = 0; i < CEA_GP_AXES; i++)
        axes[i].ok = 0, axes[i].v = 0.0f;
    for (i = 0; i < 120; i++) {
        p_u32 now = (p_u32)i * 50u;

        fin.cranking = (int)((s >> 3) & 1u);
        fin.running = !fin.cranking && (int)((s >> 4) & 1u);
        fin.vss = fz_av(&s, 300.0f);
        fin.clt = fz_av(&s, 300.0f);
        fin.ac_active = (int)((s >> 6) & 1u);
        fin.ac_pressure = fz_av(&s, 3000.0f);
        fin.bench = (int)(((s >> 9) & 15u) == 0u);
        fin.board_disable = (int)(((s >> 13) & 31u) == 0u);
        fin.board_enable = (int)(((s >> 18) & 31u) == 0u);
        for (k = 0; k < 2; k++) {
            cea_fan_view(&fv, c, k);
            cea_fan_slow(&fan[k], &fv, &fin);
            acc_f += fan[k].speed_applied + fan[k].pwm_applied + fan[k].speed_target;
            acc += (p_u32)fan[k].status + (p_u32)fan[k].pin;
        }
        acin.rpm = fz_af(&s, 9000.0f);
        acin.clt = fz_av(&s, 300.0f);
        acin.tps = fz_af(&s, 120.0f);
        acin.ac_pressure = fz_av(&s, 3000.0f);
        acin.pressure_sensor_configured = (int)((s >> 7) & 1u);
        acin.ac_button = (int)((s >> 8) & 1u);
        acin.disabled_by_lua = (int)((s >> 9) & 1u);
        cea_ac_slow(&fz_art.ac, &acv, &acin, now);
        acc += (p_u32)fz_art.ac.compressor;
        cea_fp_view(&pv, c);
        if ((i & 31) == 0)
            cea_fp_start(&fz_art.fp, &pv);
        pin.rpm = fz_af(&s, 9000.0f);
        pin.rpm_s = fz_av(&s, 9000.0f);
        pin.tps = fz_av(&s, 120.0f);
        pin.load = fz_af(&s, 400.0f);
        pin.pressure = fz_av(&s, 700.0f);
        pin.fuel_mass_mg = fz_af(&s, 60.0f);
        pin.engine_moved_recently = (int)((s >> 10) & 1u);
        pin.firmware_error = (int)(((s >> 11) & 15u) == 0u);
        pin.bench = (int)(((s >> 15) & 15u) == 0u);
        cea_fp_ignition(&fz_art.fp, (int)((s >> 12) & 1u), now);
        cea_fp_slow(&fz_art.fp, &pv, &pin, now);
        cea_fp_fast(&fz_art.fp, &pv, &pin, 0.005f);
        acc_f += fz_art.fp.duty + fz_art.fp.duty_cmd + fz_art.fp.pressure_target;
        cea_alt_view(&av, c);
        ain.rpm = fz_af(&s, 9000.0f);
        ain.load = fz_af(&s, 400.0f);
        ain.vbatt = fz_av(&s, 20.0f);
        ain.ac_button = (int)((s >> 14) & 1u);
        ain.dt_s = 0.005f;
        cea_alt_fast(&fz_art.alt, &av, &ain);
        acc_f += fz_art.alt.duty;
        cea_tach_fast(&fz_art.tach, &tv, fz_af(&s, 9000.0f));
        cea_speedo_update(&fz_art.speedo, &sv, fz_af(&s, 300.0f), now);
        acc_f += fz_art.tach.freq_hz + fz_art.tach.duty + fz_art.speedo.freq_hz;
        cea_aux_recalc(&fz_art.aux, &xv, fz_av(&s, 100.0f));
        acc_f += cea_aux_open_angle(&fz_art.aux, i & 1, (i >> 1) & 1) + cea_aux_close_angle(&fz_art.aux, i & 1, 0);
        cin.analog_should_work = (int)((s >> 16) & 1u);
        cin.battery = fz_av(&s, 20.0f);
        cin.map_raw_ok = (int)((s >> 17) & 1u);
        cin.iat_raw_ok = (int)((s >> 18) & 1u);
        cin.tps_raw_ok = (int)((s >> 19) & 1u);
        cin.map_v = fz_af(&s, 5.0f);
        cin.iat_v = fz_af(&s, 5.0f);
        cin.tps_v = fz_af(&s, 5.0f);
        cea_cel_slow(&fz_art.cel, &cv, &cin, &fz_art.errs, now);
        cea_mil_ignition(&fz_art.mil, (int)((s >> 20) & 1u));
        cea_mil_slow(&fz_art.mil, &fz_art.errs, (int)((s >> 21) & 1u), 0, 0, now);
        acc += (p_u32)fz_art.mil.lamp + (p_u32)fz_art.errs.count;
        for (k = 1; k < CEA_GP_AXES; k++)
            axes[k] = fz_av(&s, 3000.0f);
        for (k = 0; k < CEA_GP_CHANNELS; k++) {
            cea_gp_view(&gv, c, k);
            cea_gp_update_channel(&fz_art.gp, k, &gv, axes, (i & 7) == 0 ? fz_av(&s, 100.0f) : none);
            acc_f += fz_art.gp.out[k] + fz_art.gp.ch[k].pwm_duty;
        }
        cea_ltit_view(&lv, c);
        cea_ltit_ignition(&fz_art.ltit, (int)((s >> 22) & 1u), now);
        /* every random draw is made into a local first: C leaves argument evaluation order unspecified */
        l_rpm = fz_af(&s, 1500.0f);
        l_b1 = (int)((s >> 23) & 1u);
        l_b2 = (int)((s >> 24) & 1u);
        l_clt = fz_af(&s, 200.0f) - 40.0f;
        l_tps = fz_af(&s, 30.0f) - 10.0f;
        cea_ltit_update(&fz_art.ltit, &lv, l_rpm, l_b1, l_b2, l_clt, 900.0f, l_tps, now * 40u);
        l_clt = fz_af(&s, 200.0f) - 40.0f;
        acc_f += cea_ltit_factor(&fz_art.ltit, &lv, l_clt);
        if (cea_ltit_check_save(&fz_art.ltit, &lv, save, now * 40u))
            acc += save[0];
        if ((i & 15) == 0)
            cea_ltit_smooth(&fz_art.ltit, &lv, fz_af(&s, 150.0f));
        for (k = 0; k < 2; k++) {
            vpid.p = 1.0f;
            vpid.i = 0.01f;
            vpid.d = 0.0f;
            vpid.offset = 0.0f;
            vpid.period_ms = 10.0f;
            vpid.min_v = -100.0f;
            vpid.max_v = 100.0f;
            cea_vvt_adv_view(&vv, c, k);
            l_a = fz_af(&s, 80.0f) - 40.0f;
            (void)cea_vvt_adv_allow(&fz_art.vvt[k], &vv, k, l_a);
            l_a = fz_af(&s, 80.0f) - 40.0f;
            l_b = fz_af(&s, 80.0f) - 40.0f;
            l_c = fz_af(&s, 1000.0f);
            acc_f += cea_vvt_adv_closed_loop(&fz_art.vvt[k], &vv, &vpid, k, l_a, l_b, l_c);
        }
        cea_acr_view(&rv, c);
        rin.engine_moved_recently = (int)((s >> 25) & 1u);
        rin.phase_ok = (int)((s >> 26) & 1u);
        rin.phase = fz_af(&s, 720.0f);
        rin.sync_counter = (int)((s >> 27) & 7u);
        rin.hold = (int)(((s >> 28) & 7u) == 0u);
        rin.board_state_set = rin.board_state = rin.outputs_set = rin.out1 = rin.out2 = 0;
        cea_acr_slow(&fz_art.acr, &rv, &rin);
        acc += (p_u32)fz_art.acr.active;
        if ((i & 7) == 0) {
            unsigned char d8[8];

            for (k = 0; k < 8; k++)
                d8[k] = (unsigned char)(fz_af(&s, 256.0f));
            d8[0] = CEA_CAN_BENCH_HEADER;
            cea_bench_ts(&fz_art.bench, &bv, (unsigned)(s >> 3) & 63u, (unsigned)(s >> 9) & 0xFFFFu, (int)((s >> 5) & 1u));
            cea_bench_category(&fz_art.bench, &bv, (unsigned)(s >> 7) & 63u);
            acc += (p_u32)cea_bench_can(&fz_art.bench, &bv, CEA_CAN_USER_CONTROL_ID, d8, (int)((s >> 6) & 1u));
        }
    }
    fz_act_eng.fanrt[0] = fan[0];
    fz_act_eng.fanrt[1] = fan[1];
    fz_act_eng.act = &fz_art;
    memset(fz_actb, 0, sizeof(fz_actb));
    ce_p2_act_och(&fz_act_eng, fz_actb);
    for (k = 0; k < CE_OCH_SIZE; k++)
        acc += fz_actb[k];
    acc += (ce_p2_act_check(c) != 0 ? 1u : 0u);
    return acc + (p_u32)(acc_f > 0.0f ? 1 : 0);
}

/* the transmission control on the tune (tcu): the view of a random tune, the gear and transmission controllers (every mode) on random
   inputs for 200 updates, the engine's 20 Hz step on the same engine state, the range sensors' conversion and the channels */
static ce_tcu_rt fz_trt;
static ce_engine fz_tcu_eng;
static unsigned char fz_tcub[CE_OCH_SIZE];

static p_u32 fz_tcu_run(const ce_cfg *c, p_u32 seed)
{
    ce_tcu_cfg v;
    ce_tcu_in in;
    ce_tcu t;
    p_u32 acc = 0, s = seed;
    float acc_f = 0.0f, ohms;
    int i, k;

    ce_tcu_view(&v, c);
    v.enabled = 1;                                       /* a random tune may leave it off: run it anyway */
    ce_tcu_init(&t);
    for (i = 0; i < 200; i++) {
        s = (p_u32)(s * 1664525UL + 1013904223UL);
        in.now_us = (p_u32)(1000000UL + (unsigned long)i * 50000UL);
        in.up_raw = (int)((s >> 3) & 1u);
        in.down_raw = (int)((s >> 4) & 1u);
        for (k = 0; k < CE_TCU_RANGE_INPUTS; k++) {
            s = (p_u32)(s * 1664525UL + 1013904223UL);
            in.range_raw[k] = (int)((s >> 9) & 1u);
            in.range_ohms[k] = (float)((s >> 8) & 0x7FFFu);
        }
        s = (p_u32)(s * 1664525UL + 1013904223UL);
        in.vss_ok = (int)((s >> 3) & 3u) != 0;
        in.vss = (float)((s >> 8) & 255u);
        in.tps_ok = (int)((s >> 5) & 3u) != 0;
        in.tps = (float)((s >> 12) & 127u);
        in.iss_ok = (int)((s >> 7) & 3u) != 0;
        in.iss_rpm = (float)((s >> 14) & 8191u);
        in.rpm_ok = (int)((s >> 9) & 3u) != 0;
        in.rpm = (float)((s >> 16) & 8191u);
        in.detected_ok = (int)((s >> 11) & 3u) != 0;
        in.detected_gear = (float)(((s >> 20) & 15u)) - 2.0f;
        in.airflow = (float)((s >> 18) & 1023u);
        if ((i & 63) == 0) {
            v.gear_mode = (p_u8)((s >> 24) & 3u);
            v.trans_mode = (p_u8)((s >> 26) & 3u);
        }
        ce_tcu_update(&t, &v, &in);
        acc += (p_u32)(t.desired + 2) + (p_u32)(t.current_gear + 2) + (p_u32)t.sol[0] + (p_u32)t.sol[5];
        acc_f += t.pc_duty + t.s32_duty + t.tc_ratio + t.last_shift_time;
        acc += (p_u32)ce_tcu_range_ohms(&v, (float)((s >> 8) & 1023u) * 0.005f, &ohms);
        acc_f += ohms;
    }
    memset(&fz_tcu_eng, 0, sizeof(fz_tcu_eng));
    ce_engine_init(&fz_tcu_eng, c);
    ce_tcu_rt_init(&fz_trt);
    fz_tcu_eng.tcu = &fz_trt;
    fz_tcu_eng.rpm = (p_u32)((seed >> 4) & 4095u);
    fz_tcu_eng.speed10 = (p_s32)((seed >> 8) & 2047u);
    fz_tcu_eng.tps10 = (p_s32)((seed >> 12) & 1023u);
    for (i = 0; i < 400; i++)
        ce_tcu_step(&fz_trt, &fz_tcu_eng, (p_u32)i * 3u);
    acc += fz_trt.updates + (ce_p2_tcu_check(c) != 0 ? 1u : 0u);
    memset(fz_tcub, 0, sizeof(fz_tcub));
    ce_p2_tcu_och(&fz_tcu_eng, fz_tcub);
    for (k = 0; k < CE_OCH_SIZE; k++)
        acc += fz_tcub[k];
    return acc + (p_u32)(acc_f > 0.0f ? 1 : 0);
}

/* the external devices on the tune (ce_extdev): a random tune on a platform that has everything, the buses answering noise; 400 ms of
   the loop, SENT pulses, K-line bytes, and the channels */
static ce_extdev fz_xd;
static ce_engine fz_xd_eng;
static p_u32 fz_xd_s, fz_xd_acc;
static ce_spi_ops fz_xd_spi_ops;
static ce_i2c_bus fz_xd_bus;
static unsigned char fz_xdb[CE_OCH_SIZE];

static p_u32 fz_xd_rnd(void)
{
    fz_xd_s = (p_u32)(fz_xd_s * 1664525UL + 1013904223UL);
    return fz_xd_s >> 8;
}

static int fz_xd_block(void *ctx, const p_u8 *tx, p_u8 *rx, size_t n)
{
    size_t i;

    P_UNUSED(ctx);
    for (i = 0; i < n; i++) {
        fz_xd_acc += tx ? tx[i] : 0u;
        if (rx)
            rx[i] = (p_u8)fz_xd_rnd();
    }
    return (fz_xd_rnd() & 15u) == 0u ? -1 : 0;
}

static const ce_spi_ops *fz_xd_spi(void *ctx, unsigned what, unsigned dev, unsigned cs, unsigned mode)
{
    P_UNUSED(ctx);
    fz_xd_acc += what + dev + cs + mode;
    fz_xd_spi_ops.block = fz_xd_block;
    return &fz_xd_spi_ops;
}

static int fz_xd_w(void *ctx, p_u8 addr, const p_u8 *tx, size_t n)
{
    P_UNUSED(ctx);
    fz_xd_acc += addr + (n ? tx[n - 1] : 0u);
    return (fz_xd_rnd() & 15u) == 0u ? -1 : 0;
}

static int fz_xd_wr(void *ctx, p_u8 addr, const p_u8 *tx, size_t tn, p_u8 *rx, size_t rn)
{
    size_t i;

    P_UNUSED(ctx);
    fz_xd_acc += addr + (tn ? tx[0] : 0u);
    for (i = 0; i < rn; i++)
        rx[i] = (p_u8)fz_xd_rnd();
    if (addr == 0x5C && rn == 1)
        rx[0] = 0xBD;
    return (fz_xd_rnd() & 15u) == 0u ? -1 : 0;
}

static ce_i2c_bus *fz_xd_i2c(void *ctx, unsigned scl, unsigned sda, int speed)
{
    P_UNUSED(ctx);
    fz_xd_acc += scl + sda + (unsigned)speed;
    fz_xd_bus.op_write = fz_xd_w;
    fz_xd_bus.op_write_read = fz_xd_wr;
    return &fz_xd_bus;
}

static void fz_xd_pin(void *ctx, unsigned pin, int v)
{
    P_UNUSED(ctx);
    fz_xd_acc += pin * 3u + (p_u32)v;
}

static int fz_xd_read(void *ctx, unsigned pin)
{
    P_UNUSED(ctx);
    P_UNUSED(pin);
    return (int)(fz_xd_rnd() & 1u);
}

static void fz_xd_wind(void *ctx, unsigned i, const ce_dcm *m)
{
    P_UNUSED(ctx);
    fz_xd_acc += i + (p_u32)ce_f2u(ce_dcm_out(m, 0) * 100.0f) + (p_u32)ce_f2u(ce_dcm_out(m, 1) * 100.0f);
}

static void fz_xd_dac(void *ctx, int drv, unsigned v)
{
    P_UNUSED(ctx);
    fz_xd_acc += (p_u32)drv + v;
}

static size_t fz_xd_krx(void *ctx, p_u8 *buf, size_t max)
{
    size_t n = fz_xd_rnd() & 7u, i;

    P_UNUSED(ctx);
    if (n > max)
        n = max;
    for (i = 0; i < n; i++)
        buf[i] = (p_u8)fz_xd_rnd();
    return n;
}

static int fz_xd_ktx(void *ctx, const p_u8 *buf, size_t n)
{
    P_UNUSED(ctx);
    fz_xd_acc += n ? buf[n - 1] : 0u;
    return 0;
}

static p_u32 fz_xd_run(const ce_cfg *c, p_u32 seed)
{
    static ce_xd_io fio;
    int i;

    fz_xd_s = seed;
    fz_xd_acc = 0;
    fio.spi = fz_xd_spi;
    fio.i2c = fz_xd_i2c;
    fio.pin_mode = fz_xd_pin;
    fio.pin_write = fz_xd_pin;
    fio.pin_read = fz_xd_read;
    fio.winding = fz_xd_wind;
    fio.dac_put = fz_xd_dac;
    fio.kline_rx = fz_xd_krx;
    fio.kline_tx = fz_xd_ktx;
    memset(&fz_xd_spi_ops, 0, sizeof(fz_xd_spi_ops));
    memset(&fz_xd_bus, 0, sizeof(fz_xd_bus));
    memset(&fz_xd, 0, sizeof(fz_xd));
    memset(&fz_xd_eng, 0, sizeof(fz_xd_eng));
    ce_engine_init(&fz_xd_eng, c);
    ce_xd_start(&fz_xd, &fz_xd_eng, &fio);
    fz_xd_eng.xd = &fz_xd;
    for (i = 0; i < 400; i++) {
        if ((i & 63) == 0) {
            fz_xd_eng.vbat = (p_s32)(fz_xd_rnd() & 16383u);
            fz_xd_eng.idle_pos10 = (p_s32)(fz_xd_rnd() % 1001u);
            fz_xd_eng.clt10 = (p_s32)(fz_xd_rnd() % 3000u) - 500;
        }
        ce_xd_poll(&fz_xd, (p_u32)i, (p_u32)i * 1000u);
        (void)ce_xd_sent(&fz_xd, 0, 2000u + fz_xd_rnd() % 16000u, 0, (p_u32)i * 1000u);
    }
    ce_xd_dac(&fz_xd, (int)(seed & 3u), (float)(fz_xd_rnd() & 1023u) * 0.01f);
    fz_xd_acc += ce_xd_state(&fz_xd) + (p_u32)fz_xd.repo.err.count;
    memset(fz_xdb, 0, sizeof(fz_xdb));
    ce_p2_boards_och(&fz_xd_eng, fz_xdb);
    ce_p2_chips_och(&fz_xd_eng, fz_xdb);
    ce_p2_candash_och(&fz_xd_eng, fz_xdb);
    for (i = 0; i < CE_OCH_SIZE; i++)
        fz_xd_acc += fz_xdb[i];
    return fz_xd_acc;
}

/* the virtual dyno and the torque table generator on the tune (console), and the console's set and get of any field
   through the tune; the tune's bytes are back as they were at the end (the generator's table is restored) */
static ce_dyno fz_dyno;
static ce_tune fz_con_tune;
static ce_con fz_con;

static p_u32 fz_console_run(ce_cfg *c, p_u32 seed)
{
    ce_engine *e = &fz_tcu_eng;
    p_u8 table[CE_TORQUE_SIZE * CE_TORQUE_RPM_SIZE];
    p_u32 acc = 0, s = seed;
    float acc_f = 0.0f, v;
    int i;

    memset(e, 0, sizeof(*e));
    ce_engine_init(e, c);
    ce_dyno_clear(&fz_dyno);
    e->dyno = &fz_dyno;
    for (i = 0; i < 120; i++) {
        s = (p_u32)(s * 1664525UL + 1013904223UL);
        ce_dyno_slow(&fz_dyno, c, (p_u32)(i * 60), (float)(1500 + 50 * i) + (float)((s >> 9) & 63u),
                     ((s >> 16) & 7u) == 0u ? 20.0f : 90.0f);
        acc += (p_u32)ce_dyno_hp(&fz_dyno) + (p_u32)ce_dyno_torque(&fz_dyno);
    }
    memset(fz_tcub, 0, sizeof(fz_tcub));
    ce_p2_misc_och(e, fz_tcub);
    for (i = 500; i < 504; i++)
        acc += fz_tcub[i];

    memcpy(table, c->torqueTable, sizeof(table));
    ce_tune_init(&fz_con_tune, c);
    acc_f += ce_torque_estimate(&fz_con_tune, 5u);
    CHECK(fz_con_tune.hold.nr == 0);                      /* every estimate is stored, none out of range */
    for (i = 0; i < 20; i++) {
        s = (p_u32)(s * 1664525UL + 1013904223UL);
        acc_f += ce_torque_indicated(c, (float)((s >> 8) & 511u), (float)((s >> 17) & 8191u));
    }
    memcpy(c->torqueTable, table, sizeof(table));

    ce_con_init(&fz_con, 0, 0, 0);
    ce_con_set_tune(&fz_con, &fz_con_tune);
    for (i = 0; i < 8; i++) {
        const ce_field *f;
        char name[64];
        int r;

        s = (p_u32)(s * 1664525UL + 1013904223UL);
        f = &ce_cfg_fields[(s >> 8) % (p_u32)ce_cfg_nfields];
        if (f->rows > 0)
            (void)ce_snprintf(name, sizeof(name), "%s[%d]", f->name, (int)((s >> 3) % (p_u32)ce_field_count(f)));
        else
            (void)ce_snprintf(name, sizeof(name), "%s", f->name);
        if (!ce_con_get_value(&fz_con, name, &v))
            continue;
        r = ce_con_set_value(&fz_con, name, v);           /* its own value: nothing to change, never out of range */
        CHECK(r != CE_TUNE_HELD || ce_field_restart((int)(f - ce_cfg_fields)));
        acc += (p_u32)r;
    }
    return acc + (p_u32)(acc_f > 0.0f ? 1 : 0);
}

/* the smart driver chips on the tune (chips): every chip added on a random tune, the SPI answering random words, the 1 kHz step
   for 150 ms with writes, the MC33810's settings (dwell timer, currents, gate driver modes) read at its init, and the channels */
static ce_chips fz_chips;
static ce_engine fz_chips_eng;
static p_u32 fz_chips_seed;
static unsigned char fz_chipsb[CE_OCH_SIZE];

static int fz_chip_xfer(void *ctx, unsigned kind, unsigned inst, p_u16 tx)
{
    (void)ctx;
    (void)kind;
    (void)inst;
    (void)tx;
    return 0;
}

static int fz_chip_done(void *ctx, unsigned kind, unsigned inst, p_u16 *rx)
{
    (void)ctx;
    (void)kind;
    (void)inst;
    fz_chips_seed = (p_u32)(fz_chips_seed * 1664525UL + 1013904223UL);
    *rx = (fz_chips_seed & 0x300u) == 0u ? (p_u16)0xFFFFu : (p_u16)(fz_chips_seed >> 12);
    return 1;
}

static void fz_chip_pin(void *ctx, unsigned kind, unsigned inst, unsigned which, int level)
{
    (void)ctx;
    (void)kind;
    (void)inst;
    (void)which;
    (void)level;
}

static p_u32 fz_chips_run(const ce_cfg *c, p_u32 seed)
{
    static const ce_chips_io io = { 0, fz_chip_xfer, fz_chip_done, fz_chip_pin, 0, 0, 0, 0, 0, 0, 0, 0 };
    static const unsigned kinds[] = { CE_CHIPS_TLE8888, CE_CHIPS_MC33810, CE_CHIPS_L9779, CE_CHIPS_TLE6240 };
    ce_chip_wire w;
    p_u32 acc = 0, t;
    int i, k;

    fz_chips_seed = seed;
    memset(&fz_chips_eng, 0, sizeof(fz_chips_eng));
    ce_engine_init(&fz_chips_eng, &fz_cfg);
    fz_chips_eng.chips = &fz_chips;
    ce_chips_init(&fz_chips, c, &io);
    memset(&w, 0, sizeof(w));
    w.en = 1;
    w.rst = 1;
    w.aux = 1;
    w.io = 0x0fffu;
    w.spkdur = 1;
    for (i = 0; i < 4; i++) {
        w.kind = (p_u8)kinds[i];
        acc += (p_u32)ce_chips_add(&fz_chips, &w, 0u);
    }
    w.kind = CE_CHIPS_TLE9104;
    for (i = 0; i < 4; i++) {
        w.inst = (p_u8)i;
        acc += (p_u32)ce_chips_add(&fz_chips, &w, 0u);
    }
    for (t = 0; t < 150u; t++) {
        seed = (p_u32)(seed * 1664525UL + 1013904223UL);
        ce_chips_step(&fz_chips, t * 1000u, (int)((seed >> 3) & 1u), (int)((seed >> 4) & 1u));
        acc += (p_u32)ce_chips_write(&fz_chips, kinds[(seed >> 5) & 3u], (seed >> 7) & 3u, (seed >> 9) & 31u, (int)((seed >> 14) & 1u));
        acc += (p_u32)ce_chips_write(&fz_chips, CE_CHIPS_TLE9104, (seed >> 15) & 3u, (seed >> 17) & 3u, (int)((seed >> 19) & 1u));
        acc += (p_u32)ce_chips_diag(&fz_chips, kinds[(seed >> 21) & 3u], 0u, (seed >> 23) & 31u, t * 1000u);
        ce_chips_spkdur(&fz_chips, t * 1000u, (int)((seed >> 28) & 1u));
        if ((t & 31u) == 0u) {
            ce_chips_reinit(&fz_chips, CE_CHIPS_TLE8888);
            ce_chips_reinit(&fz_chips, CE_CHIPS_MC33810);
        }
    }
    memset(fz_chipsb, 0, sizeof(fz_chipsb));
    ce_p2_chips_och(&fz_chips_eng, fz_chipsb);
    for (k = 0; k < CE_OCH_SIZE; k++)
        acc += fz_chipsb[k];
    return acc + (p_u32)(ce_p2_chips_check(c) != 0 ? 1 : 0);
}

/* the TunerStudio UARTs (tsuart): whatever the tune says, the divisor fits the register and the pins are pins */
static p_u32 fz_conn_run(const ce_cfg *c)
{
    ce_tsch_cfg t;
    p_u32 a, b;

    ce_tsch_cfg_tune(&t, c);
    a = ce_tsch_brr(84000000UL, t.console_speed);
    b = ce_tsch_brr(42000000UL, t.ts_speed);
    CHECK(a >= 16u && a <= 65535u && b >= 16u && b <= 65535u);
    CHECK(t.tx_pin <= 144u && t.rx_pin <= 144u);
    return a + b + t.tx_pin + t.rx_pin;
}

/* one simulated engine speed per tune: stopped, cranking, idle, running, high */
static const p_u32 fz_rev[] = { 0u, 400000u, 120000u, 40000u, 15000u, 6000u, 4000u };
#define FZ_NREV ((int)(sizeof(fz_rev) / sizeof(fz_rev[0])))

void test_tune_fuzz(void)
{
    p_u32 seed = 0xC0FFEEu;
    p_u16 adc[CE_NAN];
    int t, ms, i;
    unsigned long sum = 0;

    for (t = 0; t < FUZZ_TUNES; t++) {
        p_u32 rev = fz_rev[t % FZ_NREV], now_us = 0, next_edge = 0;
        int lvl = 0;

        t_random_tune(&fz_cfg, &seed);
        if ((t & 3) != 3)
            CE_SETB(&fz_cfg, sens_en, 1);               /* the sensor library runs on most of the tunes */
        ce_engine_init(&fz_eng, &fz_cfg);
        memset(&fz_sr, 0, sizeof(fz_sr));
        fz_eng.sr = &fz_sr;
        ce_p2_sens_configure(&fz_eng, 0u, 1);    /* as the platform does on a checked tune */
        /* a tune edited live keeps running: the engine behaves as if the check passed */
        fz_eng.tune_ok = 1;
        fz_eng.key_on = 1;
        for (ms = 1; ms <= FUZZ_MS; ms++) {
            for (i = 0; i < CE_NAN; i++) {
                seed = (p_u32)(seed * 1664525UL + 1013904223UL);
                /* a quarter of the samples at a rail, where the sensor faults are */
                adc[i] = (p_u16)((seed >> 20) & 3u ? ((seed >> 8) & 0xFFFu) : (((seed >> 10) & 1u) ? 0u : 4095u));
            }
            if (rev != 0u) {
                /* synthetic edges on both channels through the decoder (36 per turn, 100 us
                   steps), then the speed the decoder would have measured */
                p_u32 step, end = (p_u32)ms * 1000u, tp = rev / 36u;

                for (step = now_us; step < end; step += 100u) {
                    if (step >= next_edge) {
                        lvl ^= 1;
                        (void)ce_engine_edge(&fz_eng, 0, lvl, step);
                        if (lvl)
                            ce_p2_sens_vss_edge(&fz_eng, step);   /* the speed interrupt */
                        if ((seed >> 5) & 1u)
                            (void)ce_engine_edge(&fz_eng, 1, lvl, step + 50u);
                        next_edge = step + (tp ? tp : 1u);
                    }
                }
                now_us = end;
                fz_eng.trig.rev_us = rev;
                fz_eng.trig.teeth += 36u;
                if (fz_eng.trig.sync == CE_SYNC_NONE)
                    fz_eng.trig.sync = (t & 1) ? CE_SYNC_FULL : CE_SYNC_HALF;
            }
            ce_engine_slow(&fz_eng, (p_u32)ms, (p_u32)ms * 1000u, adc);
            {
                /* what tick_1ms does each ms: publish the targets to the interrupt side,
                   stall check, and drain the output queue */
                ce_act act;

                (void)ce_engine_publish(&fz_eng, (p_u32)ms * 1000u);
                /* the fast ADC interrupt: a few scans per ms, whatever the MAP channel is */
                for (i = 0; i < 4; i++) {
                    int ch = ce_p2_sens_map_ch(&fz_eng);

                    seed = (p_u32)(seed * 1664525UL + 1013904223UL);
                    if (ch > 0 && ch <= CE_NAN)
                        ce_p2_sens_map_adc(&fz_eng, (p_u32)adc[ch - 1] ^ ((seed >> 24) & 7u));
                }
                while (ce_q_pop_due(&fz_eng.q, (p_u32)ms * 1000u + 1000u, &act)) {
                    if (CE_IS_MAPW(act.out))      /* the MAP window of a cylinder opens or closes */
                        ce_p2_sens_mapw(&fz_eng, act.out - CE_OUT_MAPW(0), act.on, (p_u32)ms * 1000u);
                }
                if (ms > 150 && (t % 3) == 0)
                    (void)ce_engine_stall(&fz_eng, (p_u32)ms * 1000u);
            }
            if (ms % 50 == 0) {
                ce_engine_och(&fz_eng, fz_och);
                for (i = 0; i < CE_OCH_SIZE; i++)
                    sum += fz_och[i];
            }
        }
        if (rev == 0u || t % 11 == 0)
            (void)ce_engine_stall(&fz_eng, (p_u32)FUZZ_MS * 1000u + 2000000u);
#ifdef CE_LUA
        {
            p_u32 lr = fz_lua_run(&fz_cfg) + fz_lua_eng_run(&fz_cfg, &fz_eng, seed);

            if (t < FUZZ_DIGEST_TUNES)
                t_mix_u32(lr);
            sum += lr;
        }
#endif
        {
            p_u32 tr = fz_trigio_run(&fz_cfg, seed);

            if (t < FUZZ_DIGEST_TUNES)
                t_mix_u32(tr);
            sum += tr;
        }
        {
            p_u32 dr = fz_diag_run(&fz_cfg, seed) + fz_ignidle_run(&fz_cfg, seed) + fz_prot_run(&fz_cfg, seed) + fz_f2_run(&fz_cfg, seed) + fz_accel_run(&fz_cfg, seed) + fz_cyl_run(&fz_cfg, seed) + fz_etb_run(&fz_cfg, seed) + fz_gdi_run(&fz_cfg, seed) + fz_can_run(&fz_cfg, seed) + fz_chips_run(&fz_cfg, seed) + fz_act_run(&fz_cfg, seed) + fz_tcu_run(&fz_cfg, seed) + fz_xd_run(&fz_cfg, seed) + fz_conn_run(&fz_cfg);

            dr += fz_console_run(&fz_cfg, seed);          /* on its own: it writes the tune (its own values back) */

            if (t < FUZZ_DIGEST_TUNES)
                t_mix_u32(dr);
            sum += dr;
        }
        ce_engine_och(&fz_eng, fz_och);
        if (t < FUZZ_DIGEST_TUNES)
            t_mix(fz_och, CE_OCH_SIZE);  /* the output block of the first tunes is in the digest */
        for (i = 0; i < CE_OCH_SIZE; i++)
            sum += fz_och[i];
    }
    /* reaching here without a sanitizer report is the test; the sum keeps the loop alive */
    CHECK(sum > 0u || FUZZ_TUNES == 0);
    EQ(fz_cfg.cylinders >= 1, 1);
}
