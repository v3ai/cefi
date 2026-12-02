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
 * batch injection, wasted spark). The VE and ignition tables are a smooth generic
 * shape made by the formulas below, NOT a tune: they exist so the engine can be
 * started and tuned with a wideband. Check base timing with a timing light first.
 */
#include <string.h>
#include "ce_cfg.h"

static const p_s16 therm_mv[16] = {
    112, 167, 230, 323, 410, 523, 671, 863, 1109, 1415, 1782, 2198, 2636, 3059, 3726, 4081
};
static const p_s16 therm_t[16] = {
    1500, 1300, 1150, 1000, 900, 800, 700, 600, 500, 400, 300, 200, 100, 0, -200, -400
};
static const p_s16 wue_bins[8] = { -400, -200, 0, 200, 400, 600, 700, 800 };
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
static const p_s16 lam_rpm[8] = { 800, 1500, 2500, 3500, 4500, 5500, 6500, 7500 };
static const p_s16 lam_map[8] = { 200, 400, 600, 800, 1000, 1200, 1500, 2000 };
static const p_s16 lam_by_map[8] = { 1000, 1000, 1000, 960, 900, 850, 800, 800 };

void ce_cfg_defaults(ce_cfg *c)
{
    int r, m;

    memset(c, 0, sizeof(*c));
    c->displacement_cc = 1597;
    c->cylinders = 4;
    c->trigger_type = CE_TRIG_NA_CAS;
    c->trigger_offset = 0;
    c->trigger_invert = 0;
    c->ign_mode = CE_IGN_WASTED;
    c->inj_mode = CE_INJ_BATCH;
    c->cam_sync_angle = 900;           /* NB: second tooth of the cam pair ~90 deg ATDC 1 */
    c->inj_flow = 212;
    c->fuel_density = 740;
    c->stoich = 1470;
    c->inj_end_angle = 3600;           /* injection ends at intake TDC */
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
    c->ae_amount = 300;
    c->ae_time = 300;
    c->fan_on = 950;
    c->fan_off = 900;
    c->fp_prime = 2;
    c->drv_delay = 20;

    memcpy(c->clt_mv, therm_mv, sizeof(c->clt_mv));
    memcpy(c->clt_t, therm_t, sizeof(c->clt_t));
    memcpy(c->iat_mv, therm_mv, sizeof(c->iat_mv));
    memcpy(c->iat_t, therm_t, sizeof(c->iat_t));
    memcpy(c->wue_bins, wue_bins, sizeof(c->wue_bins));
    memcpy(c->wue, wue, sizeof(c->wue));
    memcpy(c->crank_bins, wue_bins, sizeof(c->crank_bins));
    memcpy(c->crank_pw, crank_pw, sizeof(c->crank_pw));
    memcpy(c->dead_bins, volt_bins, sizeof(c->dead_bins));
    memcpy(c->dead, dead, sizeof(c->dead));
    memcpy(c->dwell_bins, volt_bins, sizeof(c->dwell_bins));
    memcpy(c->dwell, dwell, sizeof(c->dwell));
    memcpy(c->ve_rpm, rpm_bins, sizeof(c->ve_rpm));
    memcpy(c->ve_map, map_bins, sizeof(c->ve_map));
    memcpy(c->ign_rpm, rpm_bins, sizeof(c->ign_rpm));
    memcpy(c->ign_map, map_bins, sizeof(c->ign_map));
    memcpy(c->lam_rpm, lam_rpm, sizeof(c->lam_rpm));
    memcpy(c->lam_map, lam_map, sizeof(c->lam_map));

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
    for (m = 0; m < 8; m++)
        for (r = 0; r < 8; r++)
            c->lambda[m * 8 + r] = lam_by_map[m];
}
