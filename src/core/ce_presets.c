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
#include "ce_p2_chips.h"
#include "ce_p2_boards.h"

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

/* what every preset is, whatever engine the board's own defaults name (an alphaX Gold's are for eight
   cylinders): rusEFI's setMiata* set the same fields */
static void miata(ce_cfg *c)
{
    static const p_u8 order[4] = { 1, 3, 4, 2 };

    c->cylinders = 4;
    memset(c->firing_order, 0, sizeof(c->firing_order));
    memcpy(c->firing_order, order, sizeof(order));
    c->displacement_cc = 1597;
    c->inj_mode = CE_INJ_BATCH;
    c->ign_mode = CE_IGN_WASTED;
}

/* the board's smart chip settings (the chips area: chip selects, SPI devices, modes, currents) and its switches (the
   boards area's pull-up bits): board data, which rusEFI's setBoardDefaultConfiguration applies again under every engine
   preset. Saved as their bytes and bits (kb_hw: every scalar of the chips area, every bit of both areas). */
#define KB_SAVE_(name, ty, off, u, s, lo, hi, d, o) memcpy(hw->b + n, &c->name, sizeof(c->name)); n += sizeof(c->name);
#define KB_LOAD_(name, ty, off, u, s, lo, hi, d, o) memcpy(&c->name, hw->b + n, sizeof(c->name)); n += sizeof(c->name);
#define KB_SIZE_(name, ty, off, u, s, lo, hi, d, o) + sizeof(((ce_cfg *)0)->name)
#define KB_BIT_(name, byte, bit, off, on, since) CE_BI_##name,

static const unsigned kb_bits[] = { CE_P2_CHIPS_BITS(KB_BIT_) CE_P2_BOARDS_BITS(KB_BIT_) 0 };
#define KB_NBITS (sizeof(kb_bits) / sizeof(kb_bits[0]) - 1u)

typedef struct kb_hw {
    unsigned char b[0 CE_P2_CHIPS_SCALARS(KB_SIZE_)];
    unsigned char bit[KB_NBITS];
} kb_hw;

static void kb_save(const ce_cfg *c, kb_hw *hw)
{
    size_t n = 0;
    unsigned i;

    CE_P2_CHIPS_SCALARS(KB_SAVE_)
    for (i = 0; i < KB_NBITS; i++)
        hw->bit[i] = (unsigned char)((c->cbits[kb_bits[i] >> 5] >> (kb_bits[i] & 31u)) & 1u);
}

static void kb_load(ce_cfg *c, const kb_hw *hw)
{
    size_t n = 0;
    unsigned i;

    CE_P2_CHIPS_SCALARS(KB_LOAD_)
    for (i = 0; i < KB_NBITS; i++)
        ce_cfg_bit_set(c, kb_bits[i], hw->bit[i]);
}

/* the year preset's reset, in the order of rusEFI's resetConfigurationExt: the factory tune, then the board (board: its
   hook, as rusEFI's setBoardDefaultConfiguration runs before every engine preset), then the car. The board's pins and
   calibration are kept as the tune has them. Everything else the hook sets (the chips area, the board switch bits, its
   sensors) goes back to the board's own values, so a user's edit of them is undone as in rusEFI; with no hook the
   chips area and the switch bits are kept as they are. */
static void keep_board(ce_cfg *c, void (*board)(ce_cfg *))
{
    /* what the board, not the engine, decides: the output assignment, the analog front
       end (reference, divider, battery divider), the thermistor tables for the board's
       pull-ups, the MAP and TPS calibration of the board's sensors */
    p_u8 inj[CE_MAXCYL], ign[CE_MAXCYL], aux[CE_NAUX_PINS + 1];
    p_u16 vref = c->vref, an_div = c->an_div, vbat_div = c->vbat_div;
    p_u16 map_v0 = c->map_v0, map_v1 = c->map_v1, map_p0 = c->map_p0, map_p1 = c->map_p1;
    p_u16 tps_v0 = c->tps_v0, tps_v1 = c->tps_v1;
    p_s16 clt_mv[16], clt_t[16], iat_mv[16], iat_t[16];
    kb_hw hw;
    float clt_pu = c->clt_bias_resistor, iat_pu = c->iat_bias_resistor;   /* the board's pull-ups, the sensor layer's copy */
    float at1_pu = c->auxTempSensor1_bias_resistor, at2_pu = c->auxTempSensor2_bias_resistor;

    memcpy(inj, c->inj_pin, sizeof(inj));
    memcpy(ign, c->ign_pin, sizeof(ign));
    memcpy(clt_mv, c->clt_mv, sizeof(clt_mv));
    memcpy(clt_t, c->clt_t, sizeof(clt_t));
    memcpy(iat_mv, c->iat_mv, sizeof(iat_mv));
    memcpy(iat_t, c->iat_t, sizeof(iat_t));
    ce_cfg_aux_pins(c, aux);
    aux[CE_NAUX_PINS] = c->pin_tach;
    kb_save(c, &hw);
    ce_cfg_defaults(c);
    if (board)
        board(c);                     /* its sensors and switches; the car comes after it */
    else
        kb_load(c, &hw);
    c->vref = vref;
    c->an_div = an_div;
    c->vbat_div = vbat_div;
    c->map_v0 = map_v0;
    c->map_v1 = map_v1;
    c->map_p0 = map_p0;
    c->map_p1 = map_p1;
    c->tps_v0 = tps_v0;
    c->tps_v1 = tps_v1;
    memcpy(c->clt_mv, clt_mv, sizeof(clt_mv));
    memcpy(c->clt_t, clt_t, sizeof(clt_t));
    memcpy(c->iat_mv, iat_mv, sizeof(iat_mv));
    memcpy(c->iat_t, iat_t, sizeof(iat_t));
    c->clt_bias_resistor = clt_pu;
    c->iat_bias_resistor = iat_pu;
    c->auxTempSensor1_bias_resistor = at1_pu;
    c->auxTempSensor2_bias_resistor = at2_pu;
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

int ce_cfg_preset(ce_cfg *c, int preset)
{
    return ce_cfg_preset_board(c, preset, 0);
}

int ce_cfg_preset_board(ce_cfg *c, int preset, void (*board)(ce_cfg *))
{
    if (preset < 1 || preset > CE_NPRESETS)
        return 0;
    keep_board(c, board);
    miata(c);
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
