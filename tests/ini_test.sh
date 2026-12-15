#!/bin/sh
# ini_test.sh - checks the TunerStudio project definition (run by ./build.sh test).
#
# 1. ini/cefi.ini is exactly what tools/mkini makes from tools/cefi.ini.in and the tune
#    layout (nobody edited the generated file, or forgot to regenerate it).
# 2. Every name the .ini refers to exists: the channel of every gauge, indicator,
#    readout, graph line, datalog entry, VE Analyze / warm-up analyze channel and filter;
#    the tables and curves of the analyzers and tools; the constants of curves, tables,
#    dialogs, the restart list and the help text; the panels and sub-menus.
# 3. The status-bit masks the analyzers filter on are the bits they name; the warm-up
#    analyzer drops after-start / acceleration enrichment (accelPct above 0).
# 4. No name is defined twice (constants, PC variables, channels, gauges, tables, curves,
#    dialogs), and a defaultValue has as many values as its array has cells.
# The checker is POSIX awk (no length(array), no ^); it knows no TunerStudio built-ins
# but timeNow.
cd "$(dirname "$0")/.." || exit 1

T=build/ini_test
CORE=$(ls src/core/*.c)
mkdir -p "$T"
fail=0

${CC:-cc} -std=c89 -O1 -Isrc/core tools/mkini.c $CORE -o "$T/mkini" || { echo "FAIL ini: mkini does not build"; exit 1; }
"$T/mkini" tools/cefi.ini.in > "$T/cefi.ini" || { echo "FAIL ini: mkini failed"; exit 1; }
if cmp -s "$T/cefi.ini" ini/cefi.ini; then :; else
    echo "FAIL ini: ini/cefi.ini is not what tools/mkini makes (run ./build.sh ini)"
    fail=$((fail + 1))
fi

# 1b. the .ini of a board with another script page (mkini -l N: BOARD_LUA_SIZE) is the one a firmware built
#     with that size has: the same signature, page size and string length
if ${CC:-cc} -std=c89 -O0 -DCE_PAGE3_SIZE=48000 -Isrc/core tools/mkini.c $CORE -o "$T/mkini48" &&
   "$T/mkini48" tools/cefi.ini.in > "$T/a48.ini" && "$T/mkini" -l 48000 tools/cefi.ini.in > "$T/b48.ini" &&
   cmp -s "$T/a48.ini" "$T/b48.ini" && grep -q 'string, *ASCII, *0, *47999' "$T/b48.ini" &&
   [ "$(diff "$T/cefi.ini" "$T/b48.ini" | grep -c '^>')" -le 4 ]; then :; else
    echo "FAIL ini: mkini -l 48000 is not the .ini of a firmware with that script page"
    fail=$((fail + 1))
fi

# 5. requiresPowerCycle is exactly the set of restart fields of the tune (CE_RESTART_x (1) in
#    src/core/ce_cfg_gen.h: ce_tune applies an edit with the engine stopped) plus the boot-only
#    can_on and sd_log. The out_* function selectors are read live and must not be listed.
sed -n 's/^#define CE_RESTART_\([A-Za-z0-9_]*\) (1).*/\1/p' src/core/ce_cfg_gen.h > "$T/rpc.want"
printf 'can_on\nsd_log\n' >> "$T/rpc.want"
sort -u "$T/rpc.want" > "$T/rpc.want.s"
sed -n 's/^   requiresPowerCycle *= *\([A-Za-z0-9_]*\).*/\1/p' tools/cefi.ini.in | sort > "$T/rpc.have"
if [ -s "$T/rpc.want.s" ] && cmp -s "$T/rpc.want.s" "$T/rpc.have"; then :; else
    echo "FAIL ini: requiresPowerCycle differs from the restart fields of ce_cfg_gen.h:"
    diff "$T/rpc.want.s" "$T/rpc.have" | head
    fail=$((fail + 1))
fi

# 6. tune revisions: tests/tune_fields_rev<N>.txt is the field set at revision N. Revision 0 is the
#    rusefi-port firmware's; a field that is not in the snapshot before it must carry its revision
#    (a SINCE list or a BIT row), and the set at N is the fields with revision <= N plus the fields
#    retired later (tests/tune_fields_retired.txt, "name revision-of-retirement").
"$T/mkini" -s > "$T/fields.since" || { echo "FAIL ini: mkini -s failed"; fail=$((fail + 1)); }
nrev=$(sed -n 's/^#define CE_TUNE_REV \([0-9]*\).*/\1/p' src/core/ce_cfg.h)
n=0
while [ "$n" -le "${nrev:-0}" ]; do
    f=tests/tune_fields_rev$n.txt
    if [ ! -f "$f" ]; then
        echo "FAIL ini: $f is missing (the field set at tune revision $n)"
        fail=$((fail + 1))
    else
        {
            awk -v n="$n" '$2 + 0 <= n + 0 { print $1 }' "$T/fields.since"
            awk -v n="$n" '$2 + 0 > n + 0 { print $1 }' tests/tune_fields_retired.txt
        } | sort -u > "$T/rev.want"
        sort "$f" > "$T/rev.have"
        if ! cmp -s "$T/rev.want" "$T/rev.have"; then
            echo "FAIL ini: $f differs from the fields of revision $n:"
            diff "$T/rev.want" "$T/rev.have" | head
            fail=$((fail + 1))
        fi
    fi
    n=$((n + 1))
done
if awk -v m="${nrev:-0}" '$2 + 0 > m + 0 { print "FAIL ini: " $1 " has a revision above CE_TUNE_REV"; bad = 1 } END { exit bad ? 0 : 1 }' "$T/fields.since"; then
    fail=$((fail + 1))
fi

# 7. the second tables (cefi's page = 4 since the LTFT page, step 8) are rusEFI's page4_s: every constant of rusEFI's "page = 4"
#    (tests/fixtures/rusefi_page4.ini, from 4185dc5), same name, type, offset and shape; the scale,
#    units and limits too where rusEFI writes plain numbers. Two inputs are pin numbers here, as numbers
#    (rusEFI lists its pin names): same offset and type, a scalar for bits.
sed -n '/^page = 4/,/^page = 5/p' "$T/cefi.ini" | grep -v '^page' > "$T/p4.cefi"
if awk -F, '
function trim(x) { sub(/^[ \t]+/, "", x); sub(/[ \t\r]+$/, "", x); return x }
function kv(line,   n, a, k) { n = index(line, "="); return trim(substr(line, 1, n - 1)) }
FNR == NR { line = $0; if (line ~ /^[ \t]*$/) next; nm = kv(line); body = substr(line, index(line, "=") + 1)
            nf = split(body, a, ","); for (k = 1; k <= nf; k++) r[nm, k] = trim(a[k]); rn[nm] = nf
            rexpr[nm] = (body ~ /\{/); next }
{ line = $0; if (line ~ /^[ \t]*$/ || line ~ /^[ \t]*;/) next; nm = kv(line); body = substr(line, index(line, "=") + 1)
  nf = split(body, a, ","); for (k = 1; k <= nf; k++) c[nm, k] = trim(a[k]); cn[nm] = nf; seen[nm] = 1 }
END {
    for (nm in rn) {
        if (!(nm in seen)) { print "FAIL ini: second tables: " nm " is not in the .ini"; bad++; continue }
        pin = (nm == "secondVeTableInput" || nm == "secondIgnitionTableInput")
        if (r[nm, 1] != c[nm, 1] && !(pin && r[nm, 1] == "bits" && c[nm, 1] == "scalar")) { print "FAIL ini: " nm " kind " c[nm, 1] " want " r[nm, 1]; bad++ }
        if (r[nm, 2] != c[nm, 2]) { print "FAIL ini: " nm " type " c[nm, 2] " want " r[nm, 2]; bad++ }
        if (r[nm, 3] != c[nm, 3]) { print "FAIL ini: " nm " offset " c[nm, 3] " want " r[nm, 3]; bad++ }
        if (r[nm, 1] == "array" && r[nm, 4] != c[nm, 4]) { print "FAIL ini: " nm " shape " c[nm, 4] " want " r[nm, 4]; bad++ }
        if (r[nm, 1] == "array" && !rexpr[nm])
            for (k = 5; k <= 10; k++)
                if (r[nm, k] != c[nm, k]) { print "FAIL ini: " nm " field " k ": " c[nm, k] " want " r[nm, k]; bad++ }
        if (r[nm, 1] == "bits" && !pin && r[nm, 4] != c[nm, 4]) { print "FAIL ini: " nm " bits " c[nm, 4] " want " r[nm, 4]; bad++ }
        n++
    }
    for (nm in seen) if (!(nm in rn)) { print "FAIL ini: second tables: " nm " is not in rusEFI page4_s"; bad++ }
    if (n != 19) { print "FAIL ini: " n " constants of page4_s compared, want 19"; bad++ }
    exit bad > 0
}' tests/fixtures/rusefi_page4.ini "$T/p4.cefi"; then :; else
    fail=$((fail + 1))
fi

# 8. the blend instances: 14 of them, 188 bytes apart in rusEFI's order, each member at its blend_table_s
#    offset (tests/fixtures/rusefi_blend_table_s.txt)
awk '
FNR == NR { if ($0 !~ /^#/ && NF == 2) off[$1] = $2; next }
/^   [A-Za-z0-9]*Blends[0-9]_[A-Za-z]* *= *(array|bits)/ {
    split($0, a, ","); nm = $1; i = index(nm, "Blends"); inst = substr(nm, 1, i + 5) substr(nm, i + 6, 1)
    mem = substr(nm, i + 8); o = a[3] + 0
    if (!(inst in base)) { base[inst] = -1 }
    n++
    ord[inst] = ord[inst] "," mem ":" o
    seenm[inst, mem] = o
}
END {
    split("ignBlends1 ignBlends2 ignBlends3 ignBlends4 veBlends1 veBlends2 veBlends3 veBlends4 boostOpenLoopBlends1 boostOpenLoopBlends2 boostClosedLoopBlends1 boostClosedLoopBlends2 targetAfrBlends1 targetAfrBlends2", want, " ")
    for (k = 1; k <= 14; k++) {
        inst = want[k]; b = seenm[inst, "table"]
        if (b == "") { print "FAIL ini: blend instance " inst " missing"; bad++; continue }
        if (b != (k - 1) * off["size"] + seenm["ignBlends1", "table"]) { print "FAIL ini: " inst " starts at " b ", not 188 after the one before"; bad++ }
        for (m in off) if (m != "size" && seenm[inst, m] != b + off[m]) { print "FAIL ini: " inst "_" m " at " seenm[inst, m] ", want " b + off[m]; bad++ }
    }
    if (n != 98) { print "FAIL ini: " n " blend constants, want 98"; bad++ }
    exit bad > 0
}' tests/fixtures/rusefi_blend_table_s.txt "$T/cefi.ini" || fail=$((fail + 1))

# 9. every page of the page table has a size and an ordinal in the .ini, in ascending identifier order,
#    and the ordinals of `page = N` are 1..nPages in file order
np=$(sed -n 's/^   nPages *= *//p' "$T/cefi.ini")
nsz=$(sed -n 's/^   pageSize *= *//p' "$T/cefi.ini" | tr ',' '\n' | grep -c .)
nid=$(sed -n 's/^   pageIdentifier *= *//p' "$T/cefi.ini" | tr ',' '\n' | grep -c .)
npg=$(grep -c '^page = ' "$T/cefi.ini")
if [ "$np" = "$nsz" ] && [ "$np" = "$nid" ] && [ "$np" = "$npg" ]; then :; else
    echo "FAIL ini: nPages $np, pageSize $nsz, pageIdentifier $nid, page = $npg do not agree"
    fail=$((fail + 1))
fi
if [ "$(grep '^page = ' "$T/cefi.ini" | tr -d 'page= \n')" = "$(seq 1 "$np" | tr -d '\n')" ]; then :; else
    echo "FAIL ini: the page = N sections are not numbered 1 .. nPages in order"
    fail=$((fail + 1))
fi

awk '
function strip(s,    i, c, q, r) {   # drop a ; comment that is outside quotes
    q = 0; r = ""
    for (i = 1; i <= length(s); i++) {
        c = substr(s, i, 1)
        if (c == "\"") q = !q
        if (c == ";" && !q) break
        r = r c
    }
    return r
}
function trim(s) { sub(/^[ \t]+/, "", s); sub(/[ \t\r]+$/, "", s); return s }
function bad(m) { print "FAIL ini line " NR ": " m; nbad++ }
function need(set, name, what) {
    if (!(name in set)) bad(what " \"" name "\" does not exist")
}
# every identifier of an expression must be a channel or constant
function expr(e, what,    t, id) {
    gsub(/"[^"]*"/, " ", e)
    gsub(/[0-9]+\.[0-9]+|0x[0-9A-Fa-f]+/, " ", e)
    while (match(e, /[A-Za-z_][A-Za-z0-9_]*/)) {
        id = substr(e, RSTART, RLENGTH)
        e = substr(e, RSTART + RLENGTH)
        if (id == "timeNow") continue
        if (!(id in och) && !(id in con)) bad(what ": \"" id "\" is no channel or constant")
    }
}
function def(set, name, what) {
    if (name in set) bad(what " \"" name "\" is defined twice")
}
function pow2(k,    r) { r = 1; while (k-- > 0) r = r * 2; return r }
function ref(set, name, what) { pend[++np] = name; pwhat[np] = what; pset[np] = set; pline[np] = NR }
{
    line = trim(strip($0))
    if (line == "") next
    if (line ~ /^\[/) { sec = line; next }
    key = line; sub(/[ \t]*=.*/, "", key)
    val = line; sub(/^[^=]*=[ \t]*/, "", val)
    n = split(val, f, /,/)
    for (i = 1; i <= n; i++) f[i] = trim(f[i])
}
sec == "[Constants]" && line ~ /= *(scalar|array|bits|string) *,/ {
    def(con, key, "constant"); con[key] = 1
    if (f[1] == "array") {
        sz = val; sub(/^[^\[]*\[/, "", sz); sub(/\].*/, "", sz)
        if (sz ~ /x/) { split(sz, dm, /x/); sz = dm[1] * dm[2] }
        asize[key] = sz + 0
    }
    next
}
sec == "[PcVariables]" && line ~ /= *(scalar|array|bits|string) *,/ {
    def(con, key, "PC variable"); con[key] = 1; pcv[key] = 1
    if (f[1] == "array") { sz = val; sub(/^[^\[]*\[/, "", sz); sub(/\].*/, "", sz); asize[key] = sz + 0 }
    next
}
sec == "[OutputChannels]" {
    if (line ~ /^(ochGetCommand|ochBlockSize)/) next
    def(och, key, "output channel"); och[key] = 1
    if (line ~ /= *bits *,/) {
        b = val; sub(/.*\[/, "", b); sub(/:.*/, "", b); bitidx[key] = b + 0
    } else if (val ~ /^\{/) { exprs[++ne] = val; eline[ne] = NR }
    next
}
sec == "[TableEditor]" || sec == "[CurveEditor]" {
    if (key == "table") { def(tab, f[1], "table"); tab[f[1]] = 1; tabs[++nt] = f[1] }
    if (key == "curve") { def(cur, f[1], "curve"); cur[f[1]] = 1 }
    if (key == "xBins" || key == "yBins" || key == "zBins") {
        ref("con", f[1], key)
        if (f[2] != "" && sec == "[TableEditor]") ref("och", f[2], key " channel")
        if (f[2] != "" && sec == "[CurveEditor]" && key != "yBins") ref("och", f[2], key " channel")
    }
    if (key == "gauge") ref("gauge", f[1], "curve gauge")
    next
}
sec == "[UserDefined]" {
    if (key == "dialog" || key == "indicatorPanel" || key == "readoutPanel") { def(dlg, f[1], "dialog / panel"); dlg[f[1]] = 1 }
    if (key == "field" && n >= 2) ref("con", f[2], "dialog field")
    if (key == "panel") ref("panel", f[1], "panel")
    if (key == "commandButton") ref("cmd", f[n], "command button")
    if (key == "readout") ref("gauge", f[1], "readout")
    if (key == "graphLine") ref("och", f[1], "graph line")
    if (key == "indicator") { sub(/^[^{]*/, "", val); ind = val; sub(/\}.*/, "}", ind); expr(ind, "indicator") }
    next
}
sec == "[ControllerCommands]" { def(cmd, key, "command"); cmd[key] = 1; next }
sec == "[GaugeConfigurations]" {
    if (key == "gaugeCategory") next
    def(gau, key, "gauge"); gau[key] = 1; ngau++
    # gaugeName = channel, "title", "units", lo, hi, ... (expressions in braces are checked as such)
    ref("och", f[1], "gauge " key " channel")
    rest = val; sub(/^[^,]*,/, "", rest); gsub(/"[^"]*"/, " ", rest)
    if (rest ~ /\{/) expr(rest, "gauge " key)
    if (n != 11) bad("gauge " key " has " n " fields, want 11")
    next
}
sec == "[FrontPage]" {
    if (key ~ /^gauge[0-9]+$/) ref("gauge", f[1], "front page gauge")
    if (key == "indicator") { ind = val; sub(/\}.*/, "}", ind); expr(ind, "front page indicator") }
    next
}
sec == "[Datalog]" { if (key == "entry") ref("och", f[1], "datalog entry"); next }
sec == "[Menu]" {
    if (key == "subMenu" && f[1] != "std_separator") ref("menu", f[1], "sub-menu")
    next
}
sec == "[VeAnalyze]" || sec == "[WueAnalyze]" {
    if (key == "veAnalyzeMap") { ref("tab", f[1], "VE analyze table"); ref("tab", f[2], "VE analyze target"); ref("och", f[3], "VE analyze lambda channel"); ref("och", f[4], "VE analyze ego channel"); expr(f[5], "VE analyze condition") }
    if (key == "wueAnalyzeMap") { ref("cur", f[1], "WUE curve"); ref("cur", f[2], "WUE offset curve"); ref("tab", f[3], "WUE target"); ref("och", f[4], "WUE measured channel"); ref("och", f[5], "WUE coolant channel"); ref("och", f[6], "WUE channel"); ref("och", f[7], "WUE ego channel"); expr(f[8], "WUE condition") }
    if (key == "lambdaTargetTables") ref("tab", f[1], "lambda target table")
    if (key == "filter" && f[1] != "std_Custom" && f[1] != "std_DeadLambda") {
        ref("och", f[3], "filter " f[1] " channel")
        if (f[3] == "status" && f[4] == "&") { mask[f[1]] = f[5] + 0 }
        if (sec == "[WueAnalyze]" && f[3] == "accelPct" && f[4] == ">" && f[5] + 0 == 0) asefilter = 1
    }
    next
}
sec == "[Tools]" { if (key == "addTool") ref("tab", f[3], "tool table"); next }
sec == "[KeyActions]" { if (key == "showPanel") ref("panel", f[2], "key action panel"); next }
sec == "[EventTriggers]" { if (key == "triggeredPageRefresh") expr(f[2], "page refresh"); next }
sec == "[ConstantsExtensions]" {
    if (key == "requiresPowerCycle") ref("con", val, "requiresPowerCycle")
    if (key == "defaultValue") {
        ref("con", f[1], "defaultValue")
        dv[++ndv] = f[1]; dvline[ndv] = NR
        cnt = split(f[2], dvv, " ")
        dvn[ndv] = cnt
    }
    next
}
sec == "[SettingContextHelp]" { ref("con", key, "help text"); nhelp++; next }
END {
    for (i = 1; i <= ne; i++) { NR = eline[i]; expr(exprs[i], "output channel expression") }
    for (i = 1; i <= np; i++) {
        NR = pline[i]; s = pset[i]; nm = pend[i]
        if (s == "con") need(con, nm, pwhat[i])
        else if (s == "och") need(och, nm, pwhat[i])
        else if (s == "gauge") need(gau, nm, pwhat[i])
        else if (s == "tab") need(tab, nm, pwhat[i])
        else if (s == "cur") need(cur, nm, pwhat[i])
        else if (s == "cmd") need(cmd, nm, pwhat[i])
        else if (s == "panel") { if (!(nm in dlg) && !(nm in tab) && !(nm in cur)) bad(pwhat[i] " \"" nm "\" is no dialog, table or curve") }
        else if (s == "menu") { if (!(nm in dlg) && !(nm in tab) && !(nm in cur) && nm != "main") bad(pwhat[i] " \"" nm "\" is no dialog, table or curve") }
    }
    # the analyzer filters name a status bit by its mask
    if (!("accelEnr" in bitidx) || !("dfcoOn" in bitidx)) { print "FAIL ini: status bits accelEnr / dfcoOn missing"; nbad++ }
    else {
        if (("accelFilter" in mask) && mask["accelFilter"] != pow2(bitidx["accelEnr"])) { print "FAIL ini: accelFilter mask " mask["accelFilter"] " is not bit accelEnr"; nbad++ }
        if (("overrunFilter" in mask) && mask["overrunFilter"] != pow2(bitidx["dfcoOn"])) { print "FAIL ini: overrunFilter mask " mask["overrunFilter"] " is not bit dfcoOn"; nbad++ }
    }
    if (!("accelFilter" in mask) || !("overrunFilter" in mask)) { print "FAIL ini: analyzer status filters missing"; nbad++ }
    if (nhelp < 10) { print "FAIL ini: help text missing"; nbad++ }
    if (!asefilter) { print "FAIL ini: the warm-up analyzer has no after-start / accel enrichment filter (accelPct > 0)"; nbad++ }
    for (i = 1; i <= ndv; i++)
        if ((dv[i] in asize) && dvn[i] != asize[dv[i]]) { NR = dvline[i]; bad("defaultValue of " dv[i] " has " dvn[i] " values, the array has " asize[dv[i]] " cells") }
    if (ngau < 30) { print "FAIL ini: too few gauges"; nbad++ }
    printf "ini: %d gauges, %d references checked, %d help texts, %d problems\n", ngau, np, nhelp, nbad + 0
    exit nbad > 0
}' "$T/cefi.ini" || fail=$((fail + 1))

if [ "$fail" -eq 0 ]; then echo "ini_test: all passed"; else echo "ini_test: FAILED"; exit 1; fi
