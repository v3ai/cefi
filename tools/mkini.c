/* mkini.c - writes the TunerStudio .ini from a template and the tune layout.
 *
 * Copies the template (argv[1]) to stdout, replacing these tokens:
 *   @SIGNATURE@  the firmware signature (ce_version.h)
 *   @LUASIZE@    CE_PAGE3_SIZE - 1: the luaScript string, one byte short of the page so
 *                TunerStudio never writes the last byte, which stays the terminator
 *   @OCHSIZE@    CE_OCH_SIZE
 *   @OFFSET:name@ the page offset of the tune field name
 *   @COMPOSITE_PACKET_SIZE@  CE_TL_PACKET (bytes of one tooth / composite logger entry)
 * and these whole lines:
 *   @PAGETABLE@  nPages, pageSize, pageIdentifier and the per-page commands of [Constants], from the page
 *                table (ce_pagetab.c): the pages that have a size, by ascending identifier (rusEFI's
 *                TSProjectConsumer rule), so a page the firmware does not have is not in the .ini
 *   @PAGE:<n>@   `page = <ordinal>` for the page with internal index n (CE_PG_*); the ordinal is computed
 *   @CONSTANTS@  one line per page-1 field of ce_cfg_fields
 *   @CONSTANTS2@ one line per page-2 field (offsets within page 2)
 *   @CONSTANTS4@ one line per page-4 field (rusEFI page4_s: offsets within page 4, the TunerStudio page)
 *   @SETTINGS@   the settings dialogs, one per group of page-1 scalars (by name prefix),
 *                then one per page-2 area (ce_p2_areas) that has scalars
 *   @SETMENU@    a menu entry per settings dialog
 *   @OUTPUTS@    the output channels (CE_OCH_FIELDS) and the status / input bits
 *   @DATALOG@    a datalog entry per output channel
 *   @ELEMENTS:name@ the elements of a one-dimensional page-2 array as numbered scalars (name1 .. nameN, at
 *                the same bytes, noMsqSave: the .msq holds the array once), as rusEFI's .ini has them for
 *                what its config calls "iterate"; the dialogs of such a field name one element
 * With -h and no template, writes the generated constants header src/core/ce_cfg_gen.h
 * instead (CE_N_ / CE_ROWS_ / CE_COLS_ / CE_LO_ / CE_HI_ / CE_RESTART_ per field: element
 * counts, limits as raw counts, 1 for a restart field), so the core can check its bounds at
 * compile time. It is committed; ./build.sh test regenerates it and compares.
 * With -l N before the template, the .ini is for a firmware whose Lua script page has N bytes (a board
 * with BOARD_LUA_SIZE: @SIGNATURE@, @LUASIZE@ and pageSize follow); without it, CE_PAGE3_SIZE.
 * The page layout and the channel block therefore exist in one place only:
 * CE_CFG_SCALARS / CE_CFG_ARRAYS and CE_OCH_FIELDS. Universal C (C89). */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_version.h"
#include "ce_tt.h"
#include "ce_pagetab.h"
#include "ce_tlog.h"

static long lua_size = CE_PAGE3_SIZE;             /* -l: the script page of the board the .ini is for */

/* ---------------------------------------------------------------- constants */

/* number of quoted options in a bit-field option list */
static int count_opts(const char *s)
{
    int n = 0, inq = 0;
    for (; *s; s++)
        if (*s == '"') {
            if (!inq)
                n++;
            inq = !inq;
        }
    return n;
}

static void constants(FILE *o, int page)
{
    int i, bits, n;

    for (i = 0; i < ce_cfg_nfields; i++) {
        const ce_field *f = &ce_cfg_fields[i];
        if (f->page != page || ce_field_readonly(i))   /* the revision stamps are the firmware's: not in the .ini, not in a .msq */
            continue;
        if (f->ty == CE_T_BIT) {
            /* one bit of a byte, as rusEFI writes its bit members */
            fprintf(o, "   %-16s = bits, U08, %4d, [%d:%d], %s\n", f->name, f->offset, f->bit, f->bit,
                    f->opts);
        } else if (f->rows && strcmp(f->units, "ASCII") == 0) {
            /* rusEFI's strings (gppwm_note_t, vin_number_t): one constant per row, numbered from 1
               when there are several (scriptSettingName1 .. 8); the row length is the string's */
            for (n = 0; n < f->rows; n++) {
                char nm[64];

                if (f->rows > 1)
                    sprintf(nm, "%s%d", f->name, n + 1);
                else
                    sprintf(nm, "%s", f->name);
                fprintf(o, "   %-16s = string, ASCII, %4d, %d\n", nm, f->offset + n * f->cols, f->cols);
            }
        } else if (f->rows) {
            fprintf(o, "   %-16s = array, %s, %4d, ", f->name, f->type, f->offset);
            if (f->cols > 1)
                fprintf(o, "[%dx%d]", f->cols, f->rows);
            else
                fprintf(o, "[%d]", f->rows);
            fprintf(o, ", \"%s\", %s, 0, %s, %s, %d\n", f->units, f->scale, f->lo, f->hi,
                    f->digits);
        } else if (strcmp(f->opts, CE_OPTS_TT) == 0) {
            /* the rusEFI trigger types by number, with rusEFI's names (ce_tt.c) */
            fprintf(o, "   %-16s = bits, %s, %4d, [0:6]", f->name, f->type, f->offset);
            for (n = 0; n < 128; n++)
                fprintf(o, ", \"%s\"", n < CE_TT_COUNT && ce_tt_name(n)[0] ? ce_tt_name(n) : "INVALID");
            fputc('\n', o);
        } else if (f->opts[0]) {
            n = count_opts(f->opts);
            for (bits = 1; (1 << bits) < n; bits++)
                ;
            fprintf(o, "   %-16s = bits, %s, %4d, [0:%d], %s", f->name, f->type, f->offset,
                    bits - 1, f->opts);
            /* TunerStudio wants 2^bits options: the rest are invalid */
            for (; n < (1 << bits); n++)
                fputs(", \"INVALID\"", o);
            fputc('\n', o);
        } else {
            int tr = CE_FIELD_TRANSLATE(f);

            if (tr) {                   /* limits of a translated field are the user's (raw limits + translate) */
                fprintf(o, "   %-16s = scalar, %s, %4d, \"%s\", %s, %d, %d, %d, %d\n", f->name,
                        f->type, f->offset, f->units, f->scale, tr, atoi(f->lo) + tr, atoi(f->hi) + tr,
                        f->digits);
            } else {
                fprintf(o, "   %-16s = scalar, %s, %4d, \"%s\", %s, 0, %s, %s, %d\n", f->name,
                        f->type, f->offset, f->units, f->scale, f->lo, f->hi, f->digits);
            }
        }
    }
}

/* the elements of a 1-D array as numbered scalars (the same bytes), for dialogs */
static int elements(FILE *o, const char *name, size_t n)
{
    int i, k;

    for (i = 0; i < ce_cfg_nfields; i++) {
        const ce_field *f = &ce_cfg_fields[i];

        if (strlen(f->name) != n || memcmp(f->name, name, n) != 0)
            continue;
        if (f->rows < 1 || f->cols > 1 || f->ty == CE_T_BIT)
            return 0;
        for (k = 0; k < f->rows; k++) {
            char nm[64];

            sprintf(nm, "%s%d", f->name, k + 1);
            fprintf(o, "   %-16s = scalar, %s, %4d, \"%s\", %s, 0, %s, %s, %d, noMsqSave\n", nm, f->type,
                    f->offset + k * ce_type_size(f->type), f->units, f->scale, f->lo, f->hi, f->digits);
        }
        return 1;
    }
    return 0;
}

/* ---------------------------------------------------------------- the page table */

/* the page lists of [Constants], one entry per page that has a size, in ascending identifier order */
static void pagetable(FILE *o)
{
    static const struct { const char *key, *cmd; } lists[] = {
        { "pageReadCommand",   "R%2i%2o%2c" },
        { "pageChunkWrite",    "C%2i%2o%2c%v" },
        { "crc32CheckCommand", "k%2i%2o%2c" }
    };
    int w, k, first;

    fprintf(o, "   nPages                = %d\n", ce_page_count());
    fputs("   pageSize              = ", o);
    for (w = 0, first = 1; w < CE_TS_NPAGES; w++)
        if (ce_page_table[w].size != 0u) {
            fprintf(o, "%s%lu", first ? "" : ", ", ce_page_table[w].pg == CE_PG_LUA ? (unsigned long)lua_size : (unsigned long)ce_page_table[w].size);
            first = 0;
        }
    fputs("\n   pageIdentifier        = ", o);
    for (w = 0, first = 1; w < CE_TS_NPAGES; w++)
        if (ce_page_table[w].size != 0u) {
            fprintf(o, "%s\"\\x%02x\\x%02x\"", first ? "" : ", ", ce_page_table[w].wire & 0xFFu,
                    ce_page_table[w].wire >> 8);
            first = 0;
        }
    fputc('\n', o);
    for (k = 0; k < 3; k++) {
        fprintf(o, "   %-22s= ", lists[k].key);
        for (w = 0, first = 1; w < CE_TS_NPAGES; w++)
            if (ce_page_table[w].size != 0u) {
                fprintf(o, "%s\"%s\"", first ? "" : ", ", lists[k].cmd);
                first = 0;
            }
        fputc('\n', o);
        if (k == 1) {                      /* the burn command sits between the write and the CRC, as before */
            fprintf(o, "   %-22s= ", "burnCommand");
            for (w = 0, first = 1; w < CE_TS_NPAGES; w++)
                if (ce_page_table[w].size != 0u) {
                    fprintf(o, "%s\"%s\"", first ? "" : ", ", ce_page_table[w].burn);
                    first = 0;
                }
            fputc('\n', o);
        }
    }
}

/* ---------------------------------------------------------------- generated constants */

/* the type's own limits, so a stated limit never exceeds what the stored type holds */
static void type_limits(int ty, p_s64 *lo, p_s64 *hi)
{
    switch (ty) {
    case CE_T_U08: *lo = 0; *hi = 255; break;
    case CE_T_S08: *lo = -128; *hi = 127; break;
    case CE_T_U16: *lo = 0; *hi = 65535L; break;
    case CE_T_S16: *lo = -32768L; *hi = 32767L; break;
    default:       *lo = 0; *hi = 2147483647L; break;     /* U32: a count above is not a value */
    }
}

static void gen_int(FILE *o, const char *what, const char *name, p_s64 v)
{
    long l = (long)v;
    fprintf(o, "#define %s_%s (%ld%s)\n", what, name, l, l > 32767L || l < -32768L ? "L" : "");
}

/* a decimal limit as a float literal: "5" -> (5.0f), "-0.5" -> (-0.5f) */
static void gen_flt(FILE *o, const char *what, const char *name, const char *dec)
{
    fprintf(o, "#define %s_%s (%s%sf)\n", what, name, dec, strchr(dec, '.') ? "" : ".0");
}

static void gen_header(FILE *o)
{
    int i;
    p_s64 tlo, thi, lo, hi, sm;
    ce_range r;

    fputs("/* ce_cfg_gen.h - generated by `mkini -h` from the tune layout: do not edit.\n"
          " * Per field: CE_N_ (elements), CE_ROWS_, CE_COLS_, CE_LO_ and CE_HI_ (the limits as raw\n"
          " * counts, or as float literals for an F32 field; none for a field without limits),\n"
          " * CE_RESTART_ (1 for a restart field). Regenerate with ./build.sh ini; ./build.sh test\n"
          " * fails when this file is stale. */\n"
          "#ifndef CE_CFG_GEN_H\n#define CE_CFG_GEN_H\n\n", o);
    for (i = 0; i < ce_cfg_nfields; i++) {
        const ce_field *f = &ce_cfg_fields[i];
        gen_int(o, "CE_N", f->name, ce_field_count(f));
        gen_int(o, "CE_ROWS", f->name, f->rows ? f->rows : 1);
        gen_int(o, "CE_COLS", f->name, f->rows ? f->cols : 1);
        ce_field_range(f, &r);
        if (r.on && r.f32) {
            gen_flt(o, "CE_LO", f->name, f->lo);
            gen_flt(o, "CE_HI", f->name, f->hi);
        } else if (r.on) {
            type_limits(f->ty, &tlo, &thi);
            sm = r.sm;
            /* raw * sm in [lm, hm]: raw in [ceil(lm / sm), floor(hm / sm)] */
            lo = r.lm >= 0 ? (r.lm + sm - 1) / sm : -((-r.lm) / sm);
            hi = r.hm >= 0 ? r.hm / sm : -((-r.hm + sm - 1) / sm);
            if (lo < tlo)
                lo = tlo;
            if (hi > thi)
                hi = thi;
            gen_int(o, "CE_LO", f->name, lo);
            gen_int(o, "CE_HI", f->name, hi);
        }
        gen_int(o, "CE_RESTART", f->name, ce_field_restart(i));
        fputc('\n', o);
    }
    fputs("#endif /* CE_CFG_GEN_H */\n", o);
}

/* ---------------------------------------------------------------- settings dialogs */

typedef struct group {
    const char *id, *title;
    const char *prefix[12];
} group;

/* first match wins; the last group takes everything else */
static const group groups[] = {
    { "setOutputs", "Output pin functions", { "out_", 0 } },
    { "setLimits",  "Limits and protections", { "rev_", "soft_", "boost_cut", "lamp_", "lam_prot",
                                                "max_dwell", 0 } },
    { "setIdle",    "Idle", { "idle_", 0 } },
    { "setVvt",     "VVT (NB2)", { "vvt_", 0 } },
    { "setBoost",   "Boost", { "boost_", 0 } },
    { "setAlt",     "Alternator (NB)", { "alt_", 0 } },
    { "setLambda",  "Lambda and closed-loop fuel", { "stft_", "lam_", "lambda_src", "wbo_", 0 } },
    { "setDfco",    "Overrun fuel cut", { "dfco_", 0 } },
    { "setLaunch",  "Launch and no-lift shift", { "launch_", "nls_", 0 } },
    { "setN2o",     "Nitrous", { "n2o_", 0 } },
    { "setKnock",   "Knock", { "knock_", 0 } },
    { "setGp",      "Generic PWM outputs", { "gp1_", "gp2_", 0 } },
    { "setAcFan",   "A/C and fans", { "ac_", "fan", 0 } },
    { "setSensors", "Sensors and inputs", { "aux1_", "aux2_", "aux3_", "map_", "tps_", "vss_",
                                            "flex_", "clutch_", 0 } },
    { "setComms",   "CAN and SD logging", { "can_", "sd_log", 0 } },
    { "setFuelModels", "Fuel models: charge temperature, wall wetting, injector, WOT, baro",
      { "tchg_", "iat_fuel", "ww_", "inj_nl", "inj_ford", "inj_poly", "wot_", "ve_idle", "crank_tps", "baro_corr" } },
    { "setEngine",  "Engine, trigger and injection", { 0 } }
};
#define NGROUPS ((int)(sizeof(groups) / sizeof(groups[0])))

static int group_of(const char *name)
{
    int g, k;
    for (g = 0; g < NGROUPS - 1; g++)
        for (k = 0; groups[g].prefix[k]; k++)
            if (strncmp(name, groups[g].prefix[k], strlen(groups[g].prefix[k])) == 0)
                return g;
    return NGROUPS - 1;
}

/* shown, not editable: written by the firmware (the page layout, the last year button) */
static int read_only(const char *name)
{
    return strcmp(name, "tune_layout") == 0 || strcmp(name, "year_preset") == 0 ||
           strcmp(name, "tune2_layout") == 0;
}

/* page-1 fields a page-2 field replaced (rev 21 fan thresholds): kept in the layout and migrated by the loader,
   not shown */
static int retired_ui(const char *name)
{
    return strcmp(name, "fan_on") == 0 || strcmp(name, "fan_off") == 0 || strcmp(name, "fan2_on") == 0 ||
           strcmp(name, "fan2_off") == 0;
}

/* the page-2 area a field's offset is in, -1 if none */
static int area_of(const ce_field *f)
{
    int a;
    for (a = 0; a < CE_P2_NAREAS; a++)
        if (f->offset >= ce_p2_areas[a].off && f->offset < ce_p2_areas[a].off + ce_p2_areas[a].size)
            return a;
    return -1;
}

static int area_has_scalars(int a)
{
    int i;
    for (i = ce_cfg_nfields1; i < ce_cfg_nfields; i++)
        if (!ce_cfg_fields[i].rows && !ce_field_readonly(i) && area_of(&ce_cfg_fields[i]) == a)
            return 1;
    return 0;
}

static void settings(FILE *o)
{
    int g, i, a;
    for (g = 0; g < NGROUPS; g++) {
        fprintf(o, "   dialog = %s, \"%s\"\n", groups[g].id, groups[g].title);
        for (i = 0; i < ce_cfg_nfields1; i++)
            if (!ce_cfg_fields[i].rows && !ce_field_readonly(i) && !retired_ui(ce_cfg_fields[i].name) &&
                group_of(ce_cfg_fields[i].name) == g)
                fprintf(o, "      field = \"%s\", %s%s\n", ce_cfg_fields[i].name,
                        ce_cfg_fields[i].name, read_only(ce_cfg_fields[i].name) ? ", { 0 }" : "");
    }
    /* page 2: a dialog per area, in page order */
    for (a = 0; a < CE_P2_NAREAS; a++) {
        if (!area_has_scalars(a))
            continue;
        fprintf(o, "   dialog = setP2%s, \"%s\"\n", ce_p2_areas[a].id, ce_p2_areas[a].title);
        for (i = ce_cfg_nfields1; i < ce_cfg_nfields; i++)
            if (!ce_cfg_fields[i].rows && !ce_field_readonly(i) && area_of(&ce_cfg_fields[i]) == a)
                fprintf(o, "      field = \"%s\", %s%s\n", ce_cfg_fields[i].name,
                        ce_cfg_fields[i].name, read_only(ce_cfg_fields[i].name) ? ", { 0 }" : "");
    }
}

static void setmenu(FILE *o)
{
    int g, a;
    for (g = 0; g < NGROUPS; g++)
        fprintf(o, "      subMenu = %s, \"%s\"\n", groups[g].id, groups[g].title);
    for (a = 0; a < CE_P2_NAREAS; a++)
        if (area_has_scalars(a))
            fprintf(o, "      subMenu = setP2%s, \"%s\"\n", ce_p2_areas[a].id, ce_p2_areas[a].title);
}

/* ---------------------------------------------------------------- output channels */

static const char *const st_bits[32] = {
    "cranking", "running", "revLimit", "fanOn", "pumpOn", "driversOn", "accelEnr", "cltFail",
    "mapFail", "tuneBad", "defaults", "hseFail", "iatFail", "tpsFail", "dfcoOn", "stftOn",
    "idleClosed", "vvtOn", "launchOn", "n2oOn", "acOn", "fan2On", "lambdaCut", "overboost",
    "keyOn", "flexFail", "knockNow", "lambdaOk", "logging", "canOn", "sparkCut", "benchOn"
};
/* bit 3 is not an input: the tooth logger's "buffer ready" flag (ce_tlog.h CE_IN_TOOTHLOG), set when the block is read */
static const char *const in_bits[4] = { "acSwitch", "clutchSwitch", "n2oSwitch", "toothLogReady" };
/* flag bytes of the diagnostics (ce_p2_knock.h knockFlags, ce_p2_ign2.h burstFlags, ce_p2_prot.h misfireFlags) */
static const struct { const char *ch; const char *bits[14]; int n; } flag_bytes[] = {
    { "knockFlags", { "hasKnockRecently", "hasKnockRetardNow" }, 2 },
    { "burstFlags", { "isBurstKnockActive", 0 }, 1 },
    { "misfireFlags", { "misfireDetectionActive", "misfireLatched" }, 2 },
    { "ignFlags", { "isSecondIgnitionTableActive", "rotationalIdleEngaged", "rotationalIdleTooLowClt", "rotationalIdleTpsTooHigh" }, 4 },
    { "idleFlags", { "isCranking", "isIacTableForCoasting", "needReset", "isInDeadZone", "isBadTps", "looksLikeRunning",
                     "looksLikeCoasting", "looksLikeCrankToIdle", "isIdleCoasting", "isIdleClosedLoop", "isIdling",
                     "mightResetPid", "shouldResetPid", "wasResetPid" }, 14 },
    { "boostFlags", { "isPlantValid", "isNotClosedLoop", "isTpsInvalid", "isZeroRpm", "isBelowClosedLoopThreshold",
                      "rpmTooLow", "tpsTooLow", "mapTooLow", "isBoostControlled" }, 9 },
    { "vvlFlags", { "isVvlTpsCondition", "isVvlCltCondition", "isVvlMapCondition", "isVvlAfrCondition",
                    "isVvlRpmCondition", "isVvlCondition" }, 6 }
};
/* the trigio flags byte (ce_p2_trigio.h): the cams' input levels and the trigger scope's "buffer ready" (the platform's) */
static const char *const tio_bits[5] = { "vvtChannel1", "vvtChannel2", "vvtChannel3", "vvtChannel4", "triggerScopeReady" };

static void outputs(FILE *o)
{
    int i, k;
    for (i = 0; i < ce_och_nfields; i++) {
        const ce_och_field *f = &ce_och_fields[i];
        fprintf(o, "   %-12s = scalar, %s, %3d, \"%s\", %s, 0\n", f->name, f->type, f->offset,
                f->units, f->scale);
        if (strcmp(f->name, "status") == 0)
            for (k = 0; k < 32; k++)
                fprintf(o, "   %-12s = bits,   %s, %3d, [%d:%d]\n", st_bits[k], f->type,
                        f->offset, k, k);
        if (strcmp(f->name, "inputs") == 0)
            for (k = 0; k < 4; k++)
                fprintf(o, "   %-12s = bits,   %s, %3d, [%d:%d]\n", in_bits[k], f->type,
                        f->offset, k, k);
        for (k = 0; k < (int)(sizeof(flag_bytes) / sizeof(flag_bytes[0])); k++)
            if (strcmp(f->name, flag_bytes[k].ch) == 0) {
                int j;
                for (j = 0; j < flag_bytes[k].n; j++)
                    fprintf(o, "   %-12s = bits,   %s, %3d, [%d:%d]\n", flag_bytes[k].bits[j], f->type,
                            f->offset, j, j);
            }
        if (strcmp(f->name, "trigioFlags") == 0)
            for (k = 0; k < 5; k++)
                fprintf(o, "   %-12s = bits,   %s, %3d, [%d:%d]\n", tio_bits[k], f->type,
                        f->offset, k, k);
    }
}

static void datalog(FILE *o)
{
    int i;
    for (i = 0; i < ce_och_nfields; i++) {
        const ce_och_field *f = &ce_och_fields[i];
        if (f->digits > 0)
            fprintf(o, "   entry = %-12s, \"%s\", float, \"%%.%df\"\n", f->name, f->name, f->digits);
        else
            fprintf(o, "   entry = %-12s, \"%s\", int,   \"%%d\"\n", f->name, f->name);
    }
}

/* ---------------------------------------------------------------- template */

/* writes line, replacing inline tokens; returns 0 on an unknown token */
static int line_out(FILE *o, const char *s, long lineno)
{
    const char *at, *end;
    size_t n;

    while ((at = strchr(s, '@')) != 0 && (end = strchr(at + 1, '@')) != 0) {
        fwrite(s, 1, (size_t)(at - s), o);
        n = (size_t)(end - at - 1);
        if (n == 9 && memcmp(at + 1, "SIGNATURE", n) == 0)
            fprintf(o, "%s%ld%s", CE_SIGNATURE_A, lua_size, CE_SIGNATURE_B);
        else if (n == 6 && memcmp(at + 1, "PAGE:", 5) == 0 && at[6] >= '0' && at[6] <= '9') {
            int ord = ce_page_ordinal(at[6] - '0');
            if (ord < 0) {
                fprintf(stderr, "mkini: line %ld: page %c is not in this firmware\n", lineno, at[6]);
                return 0;
            }
            fprintf(o, "page = %d", ord + 1);
        }
        else if (n == 7 && memcmp(at + 1, "LUASIZE", n) == 0)
            fprintf(o, "%ld", lua_size - 1);
        else if (n == 21 && memcmp(at + 1, "COMPOSITE_PACKET_SIZE", n) == 0)
            fprintf(o, "%d", CE_TL_PACKET);
        else if (n == 7 && memcmp(at + 1, "OCHSIZE", n) == 0)
            fprintf(o, "%d", CE_OCH_SIZE);
        else if (n > 7 && memcmp(at + 1, "OFFSET:", 7) == 0) {
            /* @OFFSET:name@ - the page offset of a tune field */
            int k, found = 0;
            for (k = 0; k < ce_cfg_nfields; k++)
                if (strlen(ce_cfg_fields[k].name) == n - 7 &&
                    memcmp(ce_cfg_fields[k].name, at + 8, n - 7) == 0) {
                    fprintf(o, "%d", ce_cfg_fields[k].offset);
                    found = 1;
                    break;
                }
            if (!found) {
                fprintf(stderr, "mkini: line %ld: unknown field\n", lineno);
                return 0;
            }
        }
        else {
            fprintf(stderr, "mkini: line %ld: unknown token\n", lineno);
            return 0;
        }
        s = end + 1;
    }
    fputs(s, o);
    return 1;
}

int main(int argc, char **argv)
{
    char buf[1024];
    FILE *in;
    long lineno = 0;
    int ok = 1;

    if (argc == 2 && strcmp(argv[1], "-s") == 0) {
        /* every field and the tune revision that added it, for tests/ini_test.sh */
        int k;
        for (k = 0; k < ce_cfg_nfields; k++)
            printf("%s %d\n", ce_cfg_fields[k].name, ce_field_since(k));
        return fflush(stdout) != 0 || ferror(stdout) ? 1 : 0;
    }
    if (argc == 2 && strcmp(argv[1], "-h") == 0) {
        gen_header(stdout);
        return fflush(stdout) != 0 || ferror(stdout) ? 1 : 0;
    }
    if (argc == 4 && strcmp(argv[1], "-l") == 0) {
        lua_size = atol(argv[2]);
        if (lua_size < (long)CE_PAGE3_SIZE || lua_size > 65532L || lua_size % 4 != 0) {
            fputs("mkini: -l: the script page is CE_PAGE3_SIZE to 65532 bytes, a multiple of 4\n", stderr);
            return 2;
        }
        argv += 2;
        argc -= 2;
    }
    if (argc != 2) {
        fputs("usage: mkini [-l script_page_bytes] template.ini.in > out.ini\n       mkini -h > src/core/ce_cfg_gen.h\n       mkini -s   (field names and tune revisions)\n", stderr);
        return 2;
    }
    in = fopen(argv[1], "r");
    if (!in) {
        fprintf(stderr, "mkini: cannot open %s\n", argv[1]);
        return 1;
    }
    while (ok && fgets(buf, (int)sizeof(buf), in)) {
        lineno++;
        if (strncmp(buf, "@PAGETABLE@", 11) == 0)
            pagetable(stdout);
        else if (strncmp(buf, "@CONSTANTS@", 11) == 0)
            constants(stdout, 0);
        else if (strncmp(buf, "@CONSTANTS2@", 12) == 0)
            constants(stdout, 1);
        else if (strncmp(buf, "@CONSTANTS4@", 12) == 0)
            constants(stdout, 3);
        else if (strncmp(buf, "@SETTINGS@", 10) == 0)
            settings(stdout);
        else if (strncmp(buf, "@SETMENU@", 9) == 0)
            setmenu(stdout);
        else if (strncmp(buf, "@OUTPUTS@", 9) == 0)
            outputs(stdout);
        else if (strncmp(buf, "@DATALOG@", 9) == 0)
            datalog(stdout);
        else if (strncmp(buf, "@ELEMENTS:", 10) == 0) {
            char *e = strchr(buf + 10, '@');

            if (e == NULL || !elements(stdout, buf + 10, (size_t)(e - (buf + 10)))) {
                fprintf(stderr, "mkini: line %ld: @ELEMENTS: wants a one-dimensional array field\n", lineno);
                ok = 0;
            }
        }
        else
            ok = line_out(stdout, buf, lineno);
    }
    fclose(in);
    if (fflush(stdout) != 0 || ferror(stdout))
        ok = 0;
    return ok ? 0 : 1;
}
