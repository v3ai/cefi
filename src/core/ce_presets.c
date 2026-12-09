/* ce_presets.c - model-year presets (universal C).
 *
 * Each preset starts from the factory tune (ce_cfg_defaults) and changes the engine
 * facts and the jobs of the outputs whose use differs between years, following the
 * miata-ecus board's rusEFI configuration (firmware/board/miata_board.cpp):
 *
 *   1989-93 NA6   1.6, batch fire on two injector wires, wasted spark, no ECU tach
 *                 (the igniter drives it), the VVT driver free (purge on these cars).
 *   1994-95 NA8   1.8, four injector wires: sequential. No ECU tach. ALT driver = the
 *                 pressure regulator solenoid, left off.
 *   1996-97 NA8   as 1994-95, plus the front O2 heater on the VVT driver and the tach.
 *   1999-2000 NB1 crank + cam trigger, sequential, wasted spark, O2 heater on the VVT
 *                 driver, alternator on ALT (off until checked on the car), knock on.
 *   2001-02 NB2   NB1 plus VVT on the VVT driver, 265 cc/min returnless (400 kPa).
 *   2003-05 NB2   2001-02 plus the ECU-held main relay and key sense on VIGN.
 *
 * Injector flows and the NB alternator/VVT controller settings are the ones the
 * miata-ecus configuration uses. Nothing here is a calibration: check timing with a
 * light and fuel with the wideband.
 */
#include <string.h>
#include "ce_cfg.h"

static void na8(ce_cfg *c)
{
    int i;

    c->displacement_cc = 1839;
    c->inj_flow = 230;
    c->inj_mode = CE_INJ_SEQ;
    c->rev_limit = 7000;
    c->knock_hz = 6900;               /* bore 83 mm */
    for (i = 3; i < 8; i++)
        c->clt_rev[i] = (p_s16)c->rev_limit;
}

static void nb(ce_cfg *c)
{
    int i;

    c->displacement_cc = 1839;
    c->trigger_type = CE_TRIG_NB;
    c->inj_mode = CE_INJ_SEQ;
    c->ign_mode = CE_IGN_WASTED;
    c->rev_limit = 7200;
    c->crank_rpm = 400;
    c->crank_dwell = 4000;
    c->tach_on = 1;
    c->idle_timing_on = 1;
    c->idle_window = 350;
    c->idle_ac_add = 150;
    c->idle_min = -80;
    c->idle_max = 100;
    c->knock_on = 1;
    c->knock_hz = 6900;
    c->out_vvt = CE_FN_O2H;
    c->out_alt = CE_FN_ALT;
    c->alt_on = 0;                    /* see INSTALL notes: check the wire on the car first */
    /* speedometer gear 3.909 * 6 / 21 sensor turns per wheel turn, 4 pulses per turn,
       195/50R15 about 1.81 m round: 2470 pulses per km */
    c->vss_ppkm = 2470;
    for (i = 3; i < 8; i++)
        c->clt_rev[i] = (p_s16)c->rev_limit;
}

/* keep_knock: whether the board enables software knock survives (the board path); the year
   preset button resets it as it always did, so the engine behaves as before on every board */
static void keep_board(ce_cfg *c, int keep_knock)
{
    /* what the board, not the engine, decides: the output assignment, the analog front
       end (reference, divider, battery divider), the thermistor tables for the board's
       pull-ups, the MAP and TPS calibration of the board's sensors, and whether the board
       wires a software knock input and enables it (rusEFI's board configuration sets
       enableSoftwareKnock; the default tune and the miata-ecus board leave it off) */
    p_u8 inj[CE_MAXCYL], ign[CE_MAXCYL], aux[CE_NAUX_PINS + 1];
    p_u16 vref = c->vref, an_div = c->an_div, vbat_div = c->vbat_div;
    p_u16 map_v0 = c->map_v0, map_v1 = c->map_v1, map_p0 = c->map_p0, map_p1 = c->map_p1;
    p_u16 tps_v0 = c->tps_v0, tps_v1 = c->tps_v1;
    p_u8 knock_on = c->knock_on;
    p_s16 clt_mv[16], clt_t[16], iat_mv[16], iat_t[16];

    memcpy(inj, c->inj_pin, sizeof(inj));
    memcpy(ign, c->ign_pin, sizeof(ign));
    memcpy(clt_mv, c->clt_mv, sizeof(clt_mv));
    memcpy(clt_t, c->clt_t, sizeof(clt_t));
    memcpy(iat_mv, c->iat_mv, sizeof(iat_mv));
    memcpy(iat_t, c->iat_t, sizeof(iat_t));
    ce_cfg_aux_pins(c, aux);
    aux[CE_NAUX_PINS] = c->pin_tach;
    ce_cfg_defaults(c);
    c->vref = vref;
    c->an_div = an_div;
    c->vbat_div = vbat_div;
    c->map_v0 = map_v0;
    c->map_v1 = map_v1;
    c->map_p0 = map_p0;
    c->map_p1 = map_p1;
    c->tps_v0 = tps_v0;
    c->tps_v1 = tps_v1;
    if (keep_knock)
        c->knock_on = knock_on;
    memcpy(c->clt_mv, clt_mv, sizeof(clt_mv));
    memcpy(c->clt_t, clt_t, sizeof(clt_t));
    memcpy(c->iat_mv, iat_mv, sizeof(iat_mv));
    memcpy(c->iat_t, iat_t, sizeof(iat_t));
    memcpy(c->inj_pin, inj, sizeof(inj));
    memcpy(c->ign_pin, ign, sizeof(ign));
    c->pin_iacv = aux[0];
    c->pin_vvt = aux[1];
    c->pin_boost = aux[2];
    c->pin_alt = aux[3];
    c->pin_fp = aux[4];
    c->pin_mainrly = aux[5];
    c->pin_ac = aux[6];
    c->pin_fan = aux[7];
    c->pin_cel = aux[8];
    c->pin_ls7 = aux[9];
    c->pin_tach = aux[CE_NAUX_PINS];
}

void ce_cfg_defaults_keep_board(ce_cfg *c)
{
    keep_board(c, 1);
}

int ce_cfg_preset(ce_cfg *c, int preset)
{
    if (preset < 1 || preset > CE_NPRESETS)
        return 0;
    keep_board(c, 0);
    switch (preset) {
    case CE_PRESET_NA6:
        break;
    case CE_PRESET_NA8_94:
        na8(c);
        break;
    case CE_PRESET_NA8_96:
        na8(c);
        c->out_vvt = CE_FN_O2H;
        c->tach_on = 1;
        break;
    case CE_PRESET_NB1:
        nb(c);
        c->inj_flow = 256;
        break;
    case CE_PRESET_NB2_EARLY:
    case CE_PRESET_NB2:
        nb(c);
        c->inj_flow = 265;
        c->fps_comp = 1;              /* returnless: 400 kPa above atmosphere */
        c->fps_ref = 4000;
        c->fps_rail = 4000;
        c->out_vvt = CE_FN_VVT;
        c->vvt_on = 1;
        if (preset == CE_PRESET_NB2) {
            c->out_mainrly = CE_FN_MAIN;
            c->ign_sense = 1;
        }
        break;
    default:
        break;
    }
    c->year_preset = (p_u8)preset;    /* kept: a refused tune falls back to this car */
    return 1;
}
