/* ce_cfg_defaults.c - factory tune for the miata-ecus board (universal C).
 *
 * Board facts (from the miata-ecus design): MPX5700AP MAP sensor 0.2 V @ 0 kPa ..
 * 4.70 V @ 700 kPa; analog inputs reach the ADC through 5.6k/10k (x1.56); battery
 * through 33k/6.8k (x5.853); CLT/IAT: 2.7k pull-up to 5 V loaded by the 15.6k divider.
 *
 * The CLT/IAT curve is computed from the Mazda workshop thermistor points
 * (-20 C 16000 ohm, 20 C 2450 ohm, 80 C 322 ohm; Steinhart-Hart fit) through that
 * front end, as the voltage at the connector pin.
 *
 * Engine numbers are for a 1990-93 1.6 (1597 cc, 212 cc/min injectors, stock harness:
 * batch injection, wasted spark); ce_presets.c adjusts them for the other years.
 * The VE, ignition, idle and VVT tables are a smooth generic shape made by the
 * formulas below, NOT a tune: they exist so the engine can be started and tuned with
 * a wideband. Check base timing with a timing light first.
 *
 * Board-level choices follow the miata-ecus rusEFI configuration: closed-loop fuel
 * from the on-board CAN wideband (may add 10 %, remove 10 %, 5 % under load), lambda
 * protection, a coolant-based rev limit, a TPS x rpm MAP fallback, overboost cut at
 * 170 kPa, CAN broadcast and SD logging on, the A/C and clutch switches active low.
 */
#include <string.h>
#include "ce_cfg.h"

static const p_s16 therm_mv[16] = {
    112, 167, 230, 323, 410, 523, 671, 863, 1109, 1415, 1782, 2198, 2636, 3059, 3726, 4081
};
static const p_s16 therm_t[16] = {
    1500, 1300, 1150, 1000, 900, 800, 700, 600, 500, 400, 300, 200, 100, 0, -200, -400
};
static const p_s16 clt8[8]     = { -400, -200, 0, 200, 400, 600, 700, 800 };
static const p_s16 wue[8]      = { 1800, 1600, 1400, 1250, 1150, 1050, 1020, 1000 };
static const p_s16 crank_pw[8] = { 20000, 15000, 10000, 7000, 5500, 4500, 4000, 3500 };
static const p_s16 volt_bins[8] = { 6000, 8000, 10000, 12000, 13000, 14000, 15000, 16000 };
static const p_s16 dead[8]     = { 2400, 1600, 1150, 900, 800, 720, 650, 600 };
static const p_s16 dwell[8]    = { 6000, 4500, 3500, 3000, 2700, 2500, 2300, 2100 };
static const p_s16 rpm_bins[16] = {
    500, 800, 1100, 1400, 1700, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000, 6500, 7000
};
static const p_s16 map_bins[16] = {
    200, 300, 400, 500, 600, 700, 800, 900, 1000, 1100, 1200, 1300, 1400, 1500, 1600, 1700
};
/* VE at 100 kPa per rpm bin, % */
static const p_s16 ve_wot[16] = { 50, 55, 60, 64, 68, 72, 76, 80, 84, 87, 89, 90, 89, 87, 84, 80 };
/* advance at 100 kPa per rpm bin, degrees */
static const p_s16 adv_wot[16] = { 10, 12, 15, 18, 20, 22, 25, 27, 28, 29, 30, 30, 30, 30, 30, 30 };
static const p_s16 rpm8[8] = { 800, 1500, 2500, 3500, 4500, 5500, 6500, 7500 };
static const p_s16 map8[8] = { 200, 400, 600, 800, 1000, 1200, 1500, 2000 };
static const p_s16 tps8[8] = { 0, 20, 50, 100, 200, 400, 700, 1000 };
static const p_s16 lam_by_map[8] = { 1000, 1000, 1000, 960, 900, 850, 800, 800 };

static const p_s16 idle_open[8]   = { 450, 420, 390, 360, 330, 300, 290, 280 };
static const p_s16 idle_target[8] = { 1500, 1400, 1300, 1200, 1050, 950, 900, 850 };
static const p_s16 idle_crank[8]  = { 600, 560, 520, 480, 440, 400, 380, 360 };
static const p_s16 iat_adv_bins[8] = { -200, 0, 200, 400, 500, 600, 700, 800 };
static const p_s16 iat_adv[8]     = { 0, 0, 0, 0, -10, -20, -30, -40 };
static const p_s16 clt_adv[8]     = { 60, 40, 20, 10, 0, 0, 0, 0 };
static const p_s16 ase[8]         = { 400, 350, 300, 250, 200, 150, 100, 80 };
static const p_s16 clt_rev_bins[8] = { -200, 0, 400, 700, 800, 900, 1000, 1100 };
static const p_s16 ae_bins[8]     = { 50, 100, 200, 400, 600, 800, 1000, 1500 };
static const p_s16 ae_amt[8]      = { 100, 150, 250, 350, 450, 550, 600, 650 };
static const p_s16 flex_bins[8]   = { 0, 10, 20, 30, 50, 70, 85, 100 };
static const p_s16 flex_adv[8]    = { 0, 10, 20, 30, 40, 50, 60, 60 };
static const p_s16 flex_crank[8]  = { 1000, 1050, 1100, 1150, 1250, 1350, 1450, 1500 };
static const p_s16 maf_gs[16] = {
    0, 0, 30, 80, 160, 280, 450, 680, 980, 1350, 1800, 2350, 3000, 3750, 4600, 5600
};
static const p_s16 prime[8]       = { 8000, 6000, 4500, 3500, 2500, 1800, 1400, 1200 };
static const p_s16 coast_rpm[8]   = { 1000, 1500, 2000, 2500, 3000, 4000, 5000, 6000 };
static const p_s16 coast[8]       = { 360, 340, 320, 310, 300, 290, 280, 280 };
static const p_s16 cyl_num[12]    = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12 };  /* trim x axis */
static const p_u8 fire1342[12]    = { 1, 3, 4, 2 };
/* miata-ecus: INJ1-4 are board outputs 1-4, IGN1-4 outputs 5-8; the stock harness
   wires the 2/3 coil to IGN2, so cylinder 3 uses IGN2 and cylinder 2 IGN3 */
static const p_u8 inj_pin[12]     = { 1, 2, 3, 4 };
static const p_u8 ign_pin[12]     = { 5, 7, 6, 8 };
static const p_s16 knock_thr[8]   = { 600, 600, 620, 640, 660, 680, 700, 720 };
/* VVT target at full load per rpm bin, degrees of advance */
static const p_s16 vvt_wot[8]     = { 0, 10, 30, 40, 40, 30, 20, 10 };

/* e^-x for x >= 0, both in Q16 (1.0 = 65536), integer only */
static p_s32 exp_neg_q16(p_s32 x)
{
    p_s32 r = 65536L, term, f;
    int k;

    while (x >= 65536L) {             /* e^-1 = 0.367879 */
        r = ce_muldiv(r, 24109L, 65536L);
        x -= 65536L;
    }
    /* e^-f = sum (-f)^k / k! for f in [0, 1): 8 terms are plenty */
    f = 65536L;
    term = 65536L;
    for (k = 1; k < 9; k++) {
        term = ce_muldiv(term, -x, 65536L * (p_s32)k);
        f += term;
    }
    return ce_muldiv(r, f, 65536L);
}

#define CP(dst, src) memcpy(c->dst, src, sizeof(c->dst))

/* The fuel models translated from rusEFI (ce_fuel.c): all off, so the factory fuel is
   as before; the values are rusEFI's defaults (controllers/algo/defaults/default_fuel.cpp,
   default_cranking.cpp, modules/wot_enrichment at 4185dc5) where it has them, so turning
   a model on starts from rusEFI's numbers. */
static const p_s16 ww_clt_bins[8] = { -400, -200, 0, 200, 400, 600, 800, 1000 };
static const p_u8 ww_map_bins[8]  = { 10, 20, 30, 40, 50, 60, 70, 80 };
static const p_u8 ww_tau_clt[8]   = { 145, 130, 117, 105, 90, 82, 75, 70 };
static const p_u8 ww_tau_map[8]   = { 38, 55, 69, 86, 90, 95, 97, 100 };
static const p_u8 ww_beta_clt[8]  = { 73, 66, 57, 46, 38, 31, 24, 19 };
static const p_u8 ww_beta_map[8]  = { 21, 40, 60, 79, 85, 90, 95, 100 };
/* cefi's own (rusEFI leaves these zero): air flow bins, kg/h, and the air-interpolation
   line (0.098 at 0 .. 0.902 at 153.6 kg/h) at them */
static const p_s16 tchg_bins[8]   = { 0, 25, 50, 75, 100, 125, 150, 200 };
static const p_u8 tchg_vals[8]    = { 10, 23, 36, 49, 62, 75, 88, 90 };
static const p_s16 ve_idle_load[4] = { 20, 30, 40, 60 };
static const p_s16 ve_idle_rpm[4]  = { 600, 800, 1000, 1200 };

static void fuel_models(ce_cfg *c)
{
    int i, j;

    c->tchg_mode = 0;                      /* off: the intake air temperature, as before */
    c->tchg_k_500_0 = 250;                 /* tChargeMinRpmMinTps 0.25 */
    c->tchg_k_500_100 = 250;
    c->tchg_k_8000_0 = 250;
    c->tchg_k_8000_100 = 900;
    c->tchg_coef_min = 98;
    c->tchg_coef_max = 902;
    c->tchg_flow_max = 1536;
    c->tchg_incr = 10;                     /* 1 C/s */
    c->tchg_decr = 125;                    /* 12.5 C/s */
    for (i = 0; i < 8; i++) {
        c->tchg_bins[i] = tchg_bins[i];
        c->tchg_vals[i] = tchg_vals[i];
        c->iat_fuel_bins[i] = iat_adv_bins[i];
        c->iat_fuel[i] = 1000;             /* 100 %: no correction */
        c->ww_clt_bins[i] = ww_clt_bins[i];
        c->ww_map_bins[i] = ww_map_bins[i];
        c->ww_tau_clt[i] = ww_tau_clt[i];
        c->ww_tau_map[i] = ww_tau_map[i];
        c->ww_beta_clt[i] = ww_beta_clt[i];
        c->ww_beta_map[i] = ww_beta_map[i];
        c->wot_time[i] = (p_s16)ce_muldiv(300L, (p_s32)i, 7L);   /* 0 .. 30 s */
        c->wot_afr[i] = 0;
        c->crank_tps_bins[i] = (p_s16)ce_muldiv(1000L, (p_s32)i, 7L); /* 0 .. 100 % */
        c->crank_tps[i] = 100;             /* 1.00 */
    }
    c->iat_fuel_on = 0;
    c->ww_tau = 0;                         /* tau or beta below 0.01: wall wetting off */
    c->ww_beta = 0;
    c->ww_complex = 0;
    c->inj_nl_mode = 0;
    c->inj_nl_below = 0;
    c->inj_ford_slope = 0;
    c->inj_ford_bp = 0;
    c->wot_on = 0;
    c->wot_tps = 900;                      /* smWotTpsThreshold 90 % */
    c->crank_tps_on = 0;
    /* barometric correction: off; rusEFI's axes (75 .. 105 kPa, setRpmTableBin's 650,
       800, 3750, 7000 rpm) and its neutral table */
    c->baro_corr_on = 0;
    for (i = 0; i < 4; i++) {
        static const p_u8 kpa[4] = { 75, 85, 95, 105 }, rpm50[4] = { 13, 16, 75, 140 };
        c->baro_corr_kpa[i] = kpa[i];
        c->baro_corr_rpm[i] = rpm50[i];
    }
    for (i = 0; i < 16; i++)
        c->baro_corr[i] = 1000;
    /* idle VE: off; filled from the main VE table at its bins, so turning it on starts
       from the same fuel */
    c->ve_idle_on = 0;
    for (i = 0; i < 4; i++) {
        c->ve_idle_rpm[i] = (p_u8)(ve_idle_rpm[i] / 10);
        c->ve_idle_load[i] = (p_u8)ve_idle_load[i];
    }
    for (j = 0; j < 4; j++)
        for (i = 0; i < 4; i++)
            c->ve_idle[j * 4 + i] = (p_s16)ce_interp2(c->ve_rpm, 16, c->ve_map, 16, c->ve, (p_s32)ve_idle_rpm[i],
                                                      (p_s32)ve_idle_load[j] * 10L);
}

void ce_cfg_defaults(ce_cfg *c)
{
    int r, m;

    memset(c, 0, sizeof(*c));
    c->tune_layout = CE_CFG_LAYOUT;
    c->tune1_rev = CE_TUNE_REV;
    c->displacement_cc = 1597;
    c->cylinders = 4;
    c->trigger_type = CE_TRIG_NA_CAS;
    /* miata-ecus outputs: 9 IACV, 10 VVT, 11 boost, 12 alternator, 13 fuel pump,
       14 main relay, 15 A/C, 16 fan, 17 CEL, 18 tach, 19 LS7 (other boards change these) */
    c->pin_iacv = 9;
    c->pin_vvt = 10;
    c->pin_boost = 11;
    c->pin_alt = 12;
    c->pin_fp = 13;
    c->pin_mainrly = 14;
    c->pin_ac = 15;
    c->pin_fan = 16;
    c->pin_cel = 17;
    c->pin_tach = 18;
    c->pin_ls7 = 19;
    c->trig_teeth = 36;                   /* used when trigger_type is a wheel */
    c->trig_missing = 1;
    c->trigger_offset = 0;
    c->trigger_invert = 0;
    c->ign_mode = CE_IGN_WASTED;
    c->inj_mode = CE_INJ_BATCH;
    c->cam_sync_angle = 900;           /* NB: second tooth of the cam pair ~90 deg ATDC 1 */
    c->inj_flow = 212;
    c->fuel_density = 740;
    c->stoich = 1470;
    c->rev_limit = 7200;
    c->rev_hyst = 200;
    c->crank_rpm = 400;
    c->crank_advance = 100;
    c->max_dwell = 8000;
    c->map_v0 = 200;
    c->map_v1 = 4700;
    c->map_p0 = 0;
    c->map_p1 = 7000;
    c->tps_v0 = 500;
    c->tps_v1 = 4500;
    c->vref = 3300;
    c->an_div = 1560;
    c->vbat_div = 5853;
    c->ae_rate = 50;
    c->ae_time = 300;
    c->fan_on = 950;
    c->fan_off = 900;
    c->fp_prime = 2;
    c->drv_delay = 20;

    /* strategies */
    c->load_mode = CE_LOAD_SD;
    c->lambda_src = CE_LAM_CAN;
    c->stft_on = 1;
    c->rev_cut = CE_CUT_FUEL;
    c->timing_mode = 0;
    c->tach_on = 0;                    /* 1989-95: the igniter drives the tach */
    c->idle_mode = 1;
    c->idle_timing_on = 0;
    c->vvt_on = 0;
    c->boost_mode = CE_BOOST_OFF;
    c->alt_on = 0;
    c->knock_on = 0;
    c->flex_on = 0;
    c->launch_on = 0;
    c->n2o_on = 0;
    c->ign_sense = 0;
    c->can_on = 1;
    c->can_bcast = 1;
    c->sd_log = 1;
    c->lam_prot_on = 1;
    c->ac_sw_pol = 1;                  /* the switches pull the wire to ground */
    c->clutch_pol = 1;
    c->n2o_pol = 0;                    /* the arming switch goes to 12 V */
    c->fps_comp = 0;
    c->dfco_on = 1;

    /* what each output pin does */
    c->out_iacv = CE_FN_IDLE;
    c->out_vvt = CE_FN_OFF;            /* 1989-93: purge; 1996-97 and NB1: O2 heater; NB2: VVT */
    c->out_boost = CE_FN_BOOST;
    c->out_alt = CE_FN_OFF;            /* NB: alternator */
    c->out_fp = CE_FN_PUMP;
    c->out_mainrly = CE_FN_OFF;        /* 2003-05: main relay */
    c->out_ac = CE_FN_AC;
    c->out_fan = CE_FN_FAN1;
    c->out_cel = CE_FN_CEL;
    c->out_ls7 = CE_FN_FAN2;
    c->gp1_axis = CE_AXIS_MAP;
    c->gp2_axis = CE_AXIS_MAP;
    c->wbo_idx = 0;

    /* idle */
    c->idle_hz = 200;
    c->idle_tps = 30;
    c->idle_p = 65;                    /* 0.0065 %/rpm */
    c->idle_i = 200;                   /* 0.02 %/rpm/s */
    c->idle_d = 20;
    c->idle_min = -200;
    c->idle_max = 200;
    c->idle_ac_add = 150;
    c->idle_fan_add = 50;
    c->idle_taper = 3000;
    c->idle_tmg_gain = 200;            /* 2 deg per 100 rpm below target */
    c->idle_tmg_max = 80;
    c->idle_window = 350;
    c->idle_ac_rpm = 100;

    /* VVT (NB2), boost, alternator (NB) */
    c->vvt_hz = 300;
    c->vvt_p = 2000;
    c->vvt_i = 5;
    c->vvt_d = 2;
    c->vvt_min = 200;
    c->vvt_max = 900;
    c->vvt_base = 330;
    c->vvt_offset = 0;
    c->vvt_min_clt = 400;
    c->vvt_min_rpm = 1200;
    /* cam inputs for the trigger library (ce_tcam): none, rusEFI's 2JZ window */
    c->vvt_cam_2jz_pos = 95;
    c->vvt_cam_2jz_prec = 40;
    c->boost_hz = 33;
    c->boost_p = 500;
    c->boost_i = 200;
    c->boost_d = 0;
    c->boost_min = 0;
    c->boost_max = 900;
    c->boost_cut = 1700;
    c->alt_hz = 250;
    c->alt_target = 14000;
    c->alt_p = 160;
    c->alt_i = 80;
    c->alt_d = 1;
    c->alt_min = 0;
    c->alt_max = 900;
    c->alt_base = 200;

    /* fans, A/C */
    c->fan2_on = 1000;
    c->fan2_off = 950;
    c->ac_min_rpm = 600;
    c->ac_max_tps = 900;
    c->ac_max_clt = 1150;
    c->ac_delay = 500;

    /* closed-loop fuel and lambda */
    c->stft_min_clt = 600;
    c->stft_delay = 60;
    c->stft_gain = 50;
    c->stft_idle_add = 100;
    c->stft_idle_rem = 100;
    c->stft_cruise_add = 100;
    c->stft_cruise_rem = 100;
    c->stft_power_add = 100;
    c->stft_power_rem = 50;
    c->stft_power_map = 900;
    c->lam_v0 = 0;                     /* 0-5 V = AFR 10-20, the usual controller output */
    c->lam_v1 = 5000;
    c->lam_l0 = 680;
    c->lam_l1 = 1361;

    /* protections */
    c->lamp_rpm = 2500;
    c->lamp_map = 600;
    c->lamp_tps = 500;
    c->lamp_dev = 150;
    c->lamp_time = 500;
    c->lamp_restore_tps = 200;
    c->soft_window = 200;
    c->soft_retard = 50;

    /* fuel cut on overrun, after-start enrichment, cranking */
    c->dfco_rpm = 1600;
    c->dfco_resume = 1200;
    c->dfco_tps = 10;
    c->dfco_map = 300;
    c->dfco_clt = 600;
    c->dfco_delay = 1000;
    c->ase_time = 10000;
    c->crank_dwell = 4000;
    c->flood_tps = 900;
    c->fixed_adv = 100;
    c->fps_ref = 3000;
    c->fps_rail = 3000;

    /* flex, launch, nitrous, speed */
    c->flex_stoich = 900;
    c->launch_rpm = 4000;
    c->launch_speed = 50;
    c->launch_tps = 800;
    c->launch_adv = 0;
    c->nls_rpm = 0;
    c->n2o_tps = 900;
    c->n2o_min_rpm = 3000;
    c->n2o_max_rpm = 6800;
    c->n2o_min_clt = 700;
    c->n2o_fuel = 100;
    c->n2o_retard = 30;
    c->vss_ppkm = 2548;                /* 4 pulses per speedometer turn, 637 turns per km */

    /* knock: bore 78 mm, 900 / (pi * 39) kHz */
    c->knock_hz = 7350;
    c->knock_start = 100;
    c->knock_len = 600;
    c->knock_step = 20;
    c->knock_max = 80;
    c->knock_recover = 10;

    /* generic PWM, AUX inputs (volts by default), CAN, main relay */
    c->gp1_hz = 0;
    c->gp1_on = 500;
    c->gp1_off = 400;
    c->gp2_hz = 0;
    c->gp2_on = 500;
    c->gp2_off = 400;
    c->aux1_v1 = 5000;
    c->aux1_y1 = 50;
    c->aux2_v1 = 5000;
    c->aux2_y1 = 50;
    c->aux3_v1 = 5000;
    c->aux3_y1 = 50;
    c->can_base = 0x200;
    c->main_off_delay = 2000;

    CP(clt_mv, therm_mv);
    CP(clt_t, therm_t);
    CP(iat_mv, therm_mv);
    CP(iat_t, therm_t);
    CP(wue_bins, clt8);
    CP(wue, wue);
    CP(crank_bins, clt8);
    CP(crank_pw, crank_pw);
    CP(dead_bins, volt_bins);
    CP(dead, dead);
    CP(dwell_bins, volt_bins);
    CP(dwell, dwell);
    CP(ve_rpm, rpm_bins);
    CP(ve_map, map_bins);
    CP(ign_rpm, rpm_bins);
    CP(ign_map, map_bins);
    CP(lam_rpm, rpm8);
    CP(lam_map, map8);
    CP(idle_bins, clt8);
    CP(idle_open, idle_open);
    CP(idle_target, idle_target);
    CP(idle_crank, idle_crank);
    CP(iat_adv_bins, iat_adv_bins);
    CP(iat_adv, iat_adv);
    CP(clt_adv_bins, clt8);
    CP(clt_adv, clt_adv);
    CP(ase_bins, clt8);
    CP(ase, ase);
    CP(clt_rev_bins, clt_rev_bins);
    CP(ae_bins, ae_bins);
    CP(ae_amt, ae_amt);
    CP(flex_bins, flex_bins);
    CP(flex_adv, flex_adv);
    CP(flex_crank, flex_crank);
    CP(maf_gs, maf_gs);
    CP(mest_tps, tps8);
    CP(mest_rpm, rpm8);
    CP(boost_rpm, rpm8);
    CP(boost_tps, tps8);
    CP(vvt_rpm, rpm8);
    CP(vvt_map, map8);
    CP(gp1_rpm, rpm8);
    CP(gp1_load, map8);
    CP(gp2_rpm, rpm8);
    CP(gp2_load, map8);
    CP(phase_rpm, rpm8);
    CP(phase_map, map8);
    CP(knock_rpm, rpm8);
    CP(knock_thr, knock_thr);
    CP(prime_bins, clt8);
    CP(prime, prime);
    CP(coast_rpm, coast_rpm);
    CP(coast, coast);
    CP(cyl_num, cyl_num);
    CP(firing_order, fire1342);
    CP(inj_pin, inj_pin);
    CP(ign_pin, ign_pin);

    /* coolant-based rev limit: 4000 at -20 C, 4500 at 0 C, 5500 at 40 C, the limit from 70 C */
    c->clt_rev[0] = 4000;
    c->clt_rev[1] = 4500;
    c->clt_rev[2] = 5500;
    for (r = 3; r < 8; r++)
        c->clt_rev[r] = (p_s16)c->rev_limit;
    for (r = 0; r < 16; r++)
        c->maf_mv[r] = (p_s16)(r * 5000 / 15);

    for (m = 0; m < 16; m++) {
        p_s32 kpa10 = map_bins[m];
        for (r = 0; r < 16; r++) {
            p_s32 ve10, adv10, rpm = rpm_bins[r];
            /* VE: 70 % of the WOT value at 0 kPa rising to 100 % at 100 kPa, flat above */
            p_s32 lf = kpa10 > 1000 ? 1000 : kpa10;
            ve10 = ce_muldiv((p_s32)ve_wot[r] * 10L, 700L + ce_muldiv(300L, lf, 1000L), 1000L);
            c->ve[m * 16 + r] = (p_s16)ve10;
            /* advance: +0.12 deg per kPa below 100 kPa (ramped in from 800 to 2000 rpm),
               -0.15 deg per kPa above it */
            adv10 = (p_s32)adv_wot[r] * 10L;
            if (kpa10 < 1000) {
                p_s32 ramp = ce_clamp(rpm - 800L, 0L, 1200L);
                adv10 += ce_muldiv(ce_muldiv(1000L - kpa10, 12L, 100L), ramp, 1200L);
            } else {
                adv10 -= ce_muldiv(kpa10 - 1000L, 15L, 100L);
            }
            c->ign[m * 16 + r] = (p_s16)ce_clamp(adv10, -100L, 450L);
        }
    }
    for (m = 0; m < 8; m++) {
        for (r = 0; r < 8; r++) {
            p_s32 rp = rpm8[r] < 500 ? 500L : (p_s32)rpm8[r];
            p_s32 x;
            c->lambda[m * 8 + r] = lam_by_map[m];
            /* injection ends at intake TDC (360 deg BTDC compression) */
            c->inj_phase[m * 8 + r] = 3600;
            /* MAP fallback: about 30 kPa closed, towards 100 kPa open, never above it:
               100 - 70 e^(-0.125 tps% / krpm) kPa */
            x = ce_muldiv((p_s32)tps8[m], 819200L, rp);
            c->mest[m * 8 + r] = (p_s16)(1000L - ce_muldiv(700L, exp_neg_q16(x), 65536L));
            /* boost (when fitted): no target above atmosphere until it is tuned */
            c->boost_target[m * 8 + r] = 1000;
            c->boost_duty[m * 8 + r] = 0;
            /* VVT: the full-load shape, scaled down below 80 kPa */
            c->vvt_target[m * 8 + r] = (p_s16)ce_muldiv((p_s32)vvt_wot[r] * 10L,
                                                       ce_clamp(map8[m], 0L, 800L), 800L);
            c->gp1[m * 8 + r] = 0;
            c->gp2[m * 8 + r] = 0;
        }
    }
    fuel_models(c);
    ce_cfg2_defaults(c);                  /* page 2 */
    ce_p4_defaults(c);                    /* page 4: the second tables, copies of the tables of page 1 above */
}
