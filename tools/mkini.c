/* mkini.c - writes the TunerStudio .ini from a template and the tune layout.
 *
 * Copies the template (argv[1]) to stdout, replacing these tokens:
 *   @SIGNATURE@  the firmware signature (ce_version.h)
 *   @PAGESIZE@   CE_PAGE_SIZE (page 1)
 *   @PAGESIZE2@  CE_PAGE2_SIZE (page 2)
 *   @OCHSIZE@    CE_OCH_SIZE
 *   @OFFSET:name@ the page offset of the tune field name
 * and these whole lines:
 *   @CONSTANTS@  one line per page-1 field of ce_cfg_fields
 *   @CONSTANTS2@ one line per page-2 field (offsets within page 2)
 *   @SETTINGS@   the settings dialogs, one per group of page-1 scalars (by name prefix),
 *                then one per page-2 area (ce_p2_areas) that has scalars
 *   @SETMENU@    a menu entry per settings dialog
 *   @OUTPUTS@    the output channels (CE_OCH_FIELDS) and the status / input bits
 *   @DATALOG@    a datalog entry per output channel
 * The page layout and the channel block therefore exist in one place only:
 * CE_CFG_SCALARS / CE_CFG_ARRAYS and CE_OCH_FIELDS. Universal C (C89). */
#include <stdio.h>
#include <string.h>
#include "ce_cfg.h"
#include "ce_engine.h"
#include "ce_version.h"
#include "ce_tt.h"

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
        if (f->page != page)
            continue;
        if (f->rows) {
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
            fprintf(o, "   %-16s = scalar, %s, %4d, \"%s\", %s, 0, %s, %s, %d\n", f->name,
                    f->type, f->offset, f->units, f->scale, f->lo, f->hi, f->digits);
        }
    }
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
        if (!ce_cfg_fields[i].rows && area_of(&ce_cfg_fields[i]) == a)
            return 1;
    return 0;
}

static void settings(FILE *o)
{
    int g, i, a;
    for (g = 0; g < NGROUPS; g++) {
        fprintf(o, "   dialog = %s, \"%s\"\n", groups[g].id, groups[g].title);
        for (i = 0; i < ce_cfg_nfields1; i++)
            if (!ce_cfg_fields[i].rows && group_of(ce_cfg_fields[i].name) == g)
                fprintf(o, "      field = \"%s\", %s%s\n", ce_cfg_fields[i].name,
                        ce_cfg_fields[i].name, read_only(ce_cfg_fields[i].name) ? ", { 0 }" : "");
    }
    /* page 2: a dialog per area, in page order */
    for (a = 0; a < CE_P2_NAREAS; a++) {
        if (!area_has_scalars(a))
            continue;
        fprintf(o, "   dialog = setP2%s, \"%s\"\n", ce_p2_areas[a].id, ce_p2_areas[a].title);
        for (i = ce_cfg_nfields1; i < ce_cfg_nfields; i++)
            if (!ce_cfg_fields[i].rows && area_of(&ce_cfg_fields[i]) == a)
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
static const char *const in_bits[3] = { "acSwitch", "clutchSwitch", "n2oSwitch" };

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
            for (k = 0; k < 3; k++)
                fprintf(o, "   %-12s = bits,   %s, %3d, [%d:%d]\n", in_bits[k], f->type,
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
            fputs(CE_SIGNATURE, o);
        else if (n == 8 && memcmp(at + 1, "PAGESIZE", n) == 0)
            fprintf(o, "%d", CE_PAGE_SIZE);
        else if (n == 9 && memcmp(at + 1, "PAGESIZE2", n) == 0)
            fprintf(o, "%d", CE_PAGE2_SIZE);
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

    if (argc != 2) {
        fputs("usage: mkini template.ini.in > out.ini\n", stderr);
        return 2;
    }
    in = fopen(argv[1], "r");
    if (!in) {
        fprintf(stderr, "mkini: cannot open %s\n", argv[1]);
        return 1;
    }
    while (ok && fgets(buf, (int)sizeof(buf), in)) {
        lineno++;
        if (strncmp(buf, "@CONSTANTS@", 11) == 0)
            constants(stdout, 0);
        else if (strncmp(buf, "@CONSTANTS2@", 12) == 0)
            constants(stdout, 1);
        else if (strncmp(buf, "@SETTINGS@", 10) == 0)
            settings(stdout);
        else if (strncmp(buf, "@SETMENU@", 9) == 0)
            setmenu(stdout);
        else if (strncmp(buf, "@OUTPUTS@", 9) == 0)
            outputs(stdout);
        else if (strncmp(buf, "@DATALOG@", 9) == 0)
            datalog(stdout);
        else
            ok = line_out(stdout, buf, lineno);
    }
    fclose(in);
    if (fflush(stdout) != 0 || ferror(stdout))
        ok = 0;
    return ok ? 0 : 1;
}
