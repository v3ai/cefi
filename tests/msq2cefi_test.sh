#!/bin/sh
# msq2cefi_test.sh - tests for tools/msq2cefi.c (run by ./build.sh test).
# Converts tests/fixtures/rusefi_small.msq and a few inline cases, checks key values in
# the cefi .msq and the report, and feeds the tool damaged input (also under the address
# and undefined-behaviour sanitizers when gcc is available).
cd "$(dirname "$0")/.." || exit 1

TOOL=build/msq2cefi
SAN=build/msq2cefi_san
T=build/msq2cefi_test
FIX=tests/fixtures/rusefi_small.msq
CORE=$(ls src/core/*.c)
pass=0
fail=0

[ -x "$TOOL" ] || { echo "msq2cefi_test: $TOOL not built (./build.sh tools)" >&2; exit 1; }
rm -rf "$T"
mkdir -p "$T"

ok() { pass=$((pass + 1)); }
bad() { fail=$((fail + 1)); echo "FAIL msq2cefi: $1"; }

eq() {  # label got want
    if [ "$2" = "$3" ]; then ok; else bad "$1: got '$2', want '$3'"; fi
}

# the text of constant $2 in msq $1 (a scalar or a bit option, quotes removed)
val() {
    sed -n "s|.*<constant [^>]*name=\"$2\"[^>]*>\(.*\)</constant>.*|\1|p" "$1" | head -1 | tr -d '"'
}

# element $3 (0-based) of the array constant $2 in msq $1
elem() {
    awk -v n="name=\"$2\"" -v i="$3" '
        index($0, n) { f = 1; next }
        f && /<\/constant>/ { exit }
        f { for (k = 1; k <= NF; k++) a[c++] = $k }
        END { print a[i] }' "$1"
}

# the array constant, all values on one line
arr() {
    awk -v n="name=\"$2\"" '
        index($0, n) { f = 1; next }
        f && /<\/constant>/ { exit }
        f { for (k = 1; k <= NF; k++) printf "%s ", $k }' "$1" | sed 's/ $//'
}

report_has() {  # label file pattern
    if grep -q -- "$3" "$2"; then ok; else bad "$1: report lacks '$3'"; fi
}

run() {  # in out rep -> status in $rc
    "$TOOL" "$1" "$2" > "$3" 2>&1
    rc=$?
}

# ---------------------------------------------------------------- the main fixture

run $FIX $T/small.msq $T/small.rep
eq "fixture status" "$rc" 0
M=$T/small.msq

# every constant of ini/cefi.ini's page, and nothing else, with the ini's signature
# (gear_num is an alias of the first ten bytes of cyl_num, the x axis of the gear ratio curve: no field of its own;
# noMsqSave constants, such as wue_target_afr, are views of other bytes)
sed -n '/^page = 1/,/^\[/p' ini/cefi.ini | grep -v noMsqSave | sed -n 's/^   \([a-zA-Z0-9_]*\) *= *\(scalar\|array\|bits\|string\).*/\1/p' | grep -v '^gear_num$' | sort > $T/ini.names
sed -n 's/.*<constant [^>]*name="\([^"]*\)".*/\1/p' $M | sort > $T/out.names
if cmp -s $T/ini.names $T/out.names; then ok; else bad "the .msq constants differ from ini/cefi.ini"; fi
[ -s $T/ini.names ] && ok || bad "no constants read from ini/cefi.ini"
sig=$(sed -n 's/^   signature *= *"\(.*\)"/\1/p' ini/cefi.ini | head -1)
eq "signature" "$(sed -n 's/.*signature="\([^"]*\)".*/\1/p' $M)" "$sig"

# scalars
eq displacement_cc "$(val $M displacement_cc)" 1800
eq cylinders "$(val $M cylinders)" 4
eq trigger_type "$(val $M trigger_type)" "missing-tooth wheel (N-M)"
eq trig_teeth "$(val $M trig_teeth)" 36
eq trig_missing "$(val $M trig_missing)" 1
eq trigger_offset "$(val $M trigger_offset)" -20.0
eq ign_mode "$(val $M ign_mode)" "coil on plug"
eq inj_mode "$(val $M inj_mode)" sequential
eq inj_flow "$(val $M inj_flow)" 330
eq stoich "$(val $M stoich)" 14.70
eq rev_limit_clamped "$(val $M rev_limit)" 12000
eq rev_hyst "$(val $M rev_hyst)" 100
eq crank_rpm "$(val $M crank_rpm)" 400
eq crank_advance "$(val $M crank_advance)" 8.0
eq crank_dwell "$(val $M crank_dwell)" 5.00
eq map_p0 "$(val $M map_p0)" 10.0
eq map_p1 "$(val $M map_p1)" 260.0
eq map_v1 "$(val $M map_v1)" 5.000
eq tps_v0 "$(val $M tps_v0)" 0.489
eq tps_v1 "$(val $M tps_v1)" 4.399
eq fan_on "$(val $M fanOnTemperature)" 95
eq fan_off "$(val $M fanOffTemperature)" 90
eq idle_mode "$(val $M idle_mode)" "closed loop"
eq idle_hz "$(val $M idle_hz)" 200
eq idle_window "$(val $M idle_window)" 250
eq load_mode "$(val $M load_mode)" "speed density (MAP)"

# lists
eq firing_order "$(arr $M firing_order)" "1 3 4 2 0 0 0 0 0 0 0 0"
eq dead_first "$(elem $M dead 0)" 3.000
eq dead_bins_first "$(elem $M dead_bins 0)" 6.00
eq dead_bins_last "$(elem $M dead_bins 7)" 16.00
eq clt_rev_off "$(arr $M clt_rev)" "12000 12000 12000 12000 12000 12000 12000 12000"

# VE: a 4 (rpm) x 3 (load) table becomes 16 x 16 by interpolation; 250 % is clamped to 200
eq ve_rpm_first "$(elem $M ve_rpm 0)" 1000
eq ve_rpm_5 "$(elem $M ve_rpm 5)" 2000
eq ve_rpm_last "$(elem $M ve_rpm 15)" 4000
eq ve_map_first "$(elem $M ve_map 0)" 20.0
eq ve_map_last "$(elem $M ve_map 15)" 100.0
eq ve_0_0 "$(elem $M ve 0)" 40.0
eq ve_0_1 "$(elem $M ve 1)" 42.0
eq ve_0_5 "$(elem $M ve 5)" 50.0
eq ve_0_15 "$(elem $M ve 15)" 70.0
eq ve_15_0 "$(elem $M ve 240)" 50.0
eq ve_15_5 "$(elem $M ve 245)" 60.0
eq ve_15_15 "$(elem $M ve 255)" 200.0

# ignition 2 x 2 -> 16 x 16
eq ign_rpm_last "$(elem $M ign_rpm 15)" 6000
eq ign_map_first "$(elem $M ign_map 0)" 30.0
eq ign_0_0 "$(elem $M ign 0)" 10.0
eq ign_0_15 "$(elem $M ign 15)" 30.0
eq ign_15_0 "$(elem $M ign 240)" 5.0
eq ign_15_15 "$(elem $M ign 255)" 25.0

# AFR table -> lambda by the stoichiometric ratio, 2 x 2 -> 8 x 8
eq lam_rpm_last "$(elem $M lam_rpm 7)" 6000
eq lambda_0 "$(elem $M lambda 0)" 1.000
eq lambda_63 "$(elem $M lambda 63)" 0.800

# thermistor: the curve passes through the three given points (5 V pull-up)
eq clt_t_20C "$(elem $M clt_t 11)" 20.0
eq clt_mv_20C "$(elem $M clt_mv 11)" 2.505
eq clt_mv_m20C "$(elem $M clt_mv 14)" 4.392

# warm-up ratio -> percent, 4 points -> 8
eq wue_bins_first "$(elem $M wue_bins 0)" -40.0
eq wue_bins_last "$(elem $M wue_bins 7)" 80.0
eq wue_first "$(elem $M wue 0)" 180.0
eq wue_last "$(elem $M wue 7)" 100.0

# cranking: 20 mg x 2.0 at 330 cc/min and 740 g/L -> 9.83 ms
eq crank_bins_first "$(elem $M crank_bins 0)" -20.0
eq crank_pw_first "$(elem $M crank_pw 0)" 9.83

# dwell: 3 ms times the battery correction at cefi's bins (6, 12 and 16 V)
eq dwell_6V "$(elem $M dwell 0)" 4.50
eq dwell_12V "$(elem $M dwell 3)" 3.00
eq dwell_16V "$(elem $M dwell 7)" 1.50

# the report
report_has report "$T/small.rep" "MAPPED"
report_has report "$T/small.rep" "veTable\[4x3\] *-> ve\[16x16\]"
report_has report "$T/small.rep" "CLAMPED"
report_has report "$T/small.rep" "rev_limit: 25000 -> 12000"
report_has report "$T/small.rep" "ve\[[0-9]*\]: .* -> 200"
report_has report "$T/small.rep" "wall-wetting"
report_has report "$T/small.rep" "pin assignments"
report_has report "$T/small.rep" "tune check accepts"

# ---------------------------------------------------------------- other cases

# an unsupported trigger, 6 cylinders, alpha-N, mass-flow injectors, a MAP table whose
# axis does not match, a fixed MAP sensor
cat > $T/other.msq <<'EOF'
<msq><page number="0">
<constant name="cylindersCount">6.0</constant>
<constant name="firingOrder">"1-5-3-6-2-4"</constant>
<constant name="trigger_type">"Honda K 12+1"</constant>
<constant name="fuelAlgorithm">"Alpha-N"</constant>
<constant name="ignOverrideMode">"MAP"</constant>
<constant name="injectorFlowAsMassFlow">"grams per second"</constant>
<constant name="injector_flow">5.0</constant>
<constant name="map_sensor_type">"MPX4100"</constant>
<constant cols="1" name="veRpmBins" rows="2">1000 5000</constant>
<constant cols="1" name="veLoadBins" rows="2">0 100</constant>
<constant cols="2" name="veTable" rows="2">50 60 70 80</constant>
<constant cols="1" name="ignitionRpmBins" rows="2">1000 5000</constant>
<constant cols="1" name="ignitionLoadBins" rows="2">0 100</constant>
<constant cols="2" name="ignitionTable" rows="2">10 12 14 16</constant>
</page></msq>
EOF
run $T/other.msq $T/other.out $T/other.rep
eq "other status" "$rc" 0
O=$T/other.out
eq other_cylinders "$(val $O cylinders)" 6
eq other_firing "$(arr $O firing_order)" "1 5 3 6 2 4 0 0 0 0 0 0"
eq other_trigger "$(val $O trigger_type)" "rusEFI trigger (see trig_rusefi)"
eq other_trig_rusefi "$(val $O trig_rusefi)" TT_HONDA_K_CRANK_12_1
eq other_trig_rf_cam "$(val $O trig_rf_cam)" "crank (one turn per revolution)"
eq other_load "$(val $O load_mode)" "alpha-N (TPS)"
eq other_flow "$(val $O inj_flow)" 405
eq other_map_p0 "$(val $O map_p0)" 14.3
eq other_ve_first "$(elem $O ve 0)" 50.0
eq other_ve_last "$(elem $O ve 255)" 80.0
report_has other "$T/other.rep" "honda k 12+1"
report_has other "$T/other.rep" 'ignitionTable: its load axis is MAP'
report_has other "$T/other.rep" 'cylinders 5..6 have no injector'

# a tune cefi's own check rejects: written anyway, status 2
cat > $T/bad.msq <<'EOF'
<msq><page><constant name="cylindersCount">3.0</constant>
<constant name="firingOrder">"1-2-3"</constant>
<constant name="ignitionMode">"Wasted Spark"</constant></page></msq>
EOF
run $T/bad.msq $T/bad.out $T/bad.rep
eq "rejected tune status" "$rc" 2
[ -s $T/bad.out ] && ok || bad "rejected tune was not written"
report_has rejected "$T/bad.rep" 'wasted spark needs an even number'

# twoStroke as rusEFI writes it (bit twoStroke,"Two Stroke","Four Stroke"): a copy of
# rusEFI's own simulator_tune.msq, which has "Four Stroke", is carried over as the tune's twoStroke bit;
# the second run edits it to "Two Stroke": the bit is set and the tune is checked as a two-stroke (the
# simulator's trigger, ignition and injection modes do not fit one: refused, as the check says)
SIM=tests/fixtures/rusefi_simulator_tune.msq
run $SIM $T/sim4.out $T/sim4.rep
eq "twoStroke Four Stroke" "$(val $T/sim4.out twoStroke)" "Four Stroke"
# every option constant of rusEFI's simulator tune that cefi has comes out with the same label; the exceptions are
# the analog inputs and pins ("Disabled" / "NONE" is cefi's "none"; the lists are the board's) and the trigger
# (cefi's own name for the 60-2 wheel)
awk '
FNR == 1 { f++ }
/<constant name="[^"]*"[^>]*>"[^"]*"<\/constant>/ {
    n = $0; sub(/.*<constant name="/, "", n); sub(/".*/, "", n)
    v = $0; sub(/^[^>]*>"/, "", v); sub(/"<\/constant>.*/, "", v)
    if (f == 1) a[n] = v; else b[n] = v
}
END {
    for (n in b) if (n in a) {
        c++
        if (a[n] == b[n] || n == "trigger_type") continue
        if ((a[n] == "Disabled" || a[n] == "NONE") && b[n] == "none") continue
        if (a[n] == "no" && b[n] == "off" || a[n] == "yes" && b[n] == "on") continue
        print "  " n ": \"" a[n] "\" -> \"" b[n] "\""
    }
    print c " labels"
}' $SIM $T/sim4.out > $T/sim4.lbl
eq "simulator tune labels" "$(grep -c '^  ' $T/sim4.lbl)" 0
[ "$(sed -n 's/ labels$//p' $T/sim4.lbl)" -ge 300 ] || bad "simulator tune labels: $(tail -1 $T/sim4.lbl)"
# the 32-bit fields, all four bytes: rusEFI's UART speeds are above 65535 (115200 read back as 49664 once)
eq "uartConsoleSerialSpeed" "$(val $T/sim4.out uartConsoleSerialSpeed)" 115200
eq "tunerStudioSerialSpeed" "$(val $T/sim4.out tunerStudioSerialSpeed)" 38400
# and the secondary UART's pins, PC10 and PC11 there
eq "binarySerialTxPin" "$(val $T/sim4.out binarySerialTxPin)" 43
eq "binarySerialRxPin" "$(val $T/sim4.out binarySerialRxPin)" 44
eq "UART speeds without a constant" "$(val $M uartConsoleSerialSpeed) $(val $M tunerStudioSerialSpeed)" "115200 38400"
uart() {  # speed speed count txpin rxpin (the pins as the file has them)
    printf '<msq><page><constant name="uartConsoleSerialSpeed">%s</constant><constant name="tunerStudioSerialSpeed">%s</constant><constant name="benchTestCount">%s</constant><constant name="binarySerialTxPin">%s</constant><constant name="binarySerialRxPin">%s</constant></page></msq>\n' "$@" > $T/uart.msq
    run $T/uart.msq $T/uart.out $T/uart.rep
}
uart 921600 65536 9999999 '"NONE"' '"NONE"'
eq "uart status" "$rc" 0
eq "921600 baud" "$(val $T/uart.out uartConsoleSerialSpeed)" 921600
eq "65536 baud" "$(val $T/uart.out tunerStudioSerialSpeed)" 65536
eq "benchTestCount 9999999" "$(val $T/uart.out benchTestCount)" 9999999
eq "no secondary UART" "$(val $T/uart.out binarySerialTxPin) $(val $T/uart.out binarySerialRxPin)" "0 0"
uart 2000000 0 1 '"PA0"' '"PI15"'
eq "baud clamped" "$(val $T/uart.out uartConsoleSerialSpeed) $(val $T/uart.out tunerStudioSerialSpeed)" "1000000 0"
report_has "baud clamped" "$T/uart.rep" 'uartConsoleSerialSpeed: 2e+06 -> 1e+06'
eq "first and last pin" "$(val $T/uart.out binarySerialTxPin) $(val $T/uart.out binarySerialRxPin)" "1 144"
uart 0 0 1 49 '"D5 - Serial"'
eq "pin by number, name unknown" "$(val $T/uart.out binarySerialTxPin) $(val $T/uart.out binarySerialRxPin)" "49 44"
report_has "pin name unknown" "$T/uart.rep" 'not carried over: binarySerialRxPin'
uart 0 0 1 '"PC16"' '"PC1x"'
eq "pins that are none" "$(val $T/uart.out binarySerialTxPin) $(val $T/uart.out binarySerialRxPin)" "43 44"
# what the tool wrote, read back
run $T/sim4.out $T/simb.out $T/simb.rep
eq "UART fields read back" "$(val $T/simb.out uartConsoleSerialSpeed) $(val $T/simb.out tunerStudioSerialSpeed) $(val $T/simb.out binarySerialTxPin) $(val $T/simb.out binarySerialRxPin)" "115200 38400 43 44"
sed 's|name="twoStroke">"Four Stroke"|name="twoStroke">"Two Stroke"|' $SIM > $T/sim2.msq
cmp -s $SIM $T/sim2.msq && bad "twoStroke: the simulator tune was not edited"
run $T/sim2.msq $T/sim2.out $T/sim2.rep
eq "twoStroke Two Stroke status" "$rc" 2
report_has "twoStroke Two Stroke" "$T/sim2.rep" 'two-stroke'

# cylinderBankSelect: rusEFI shows bank 1 or 2 (translate 1, limits 1..2) over a stored 0 or 1; the .ini says so,
# the importer reads the shown value (a bank 1 is stored 0, a bank 2 is stored 1; a value outside 1..2 is clamped)
eq "cylinderBankSelect1 ini" "$(sed -n 's/^   cylinderBankSelect1 *= *//p' ini/cefi.ini)" 'scalar, U08, 6058, "", 1, 1, 1, 2, 0'
bank() {
    printf '<msq><page><constant name="cylinderBankSelect1">%s</constant><constant name="cylinderBankSelect2">%s</constant></page></msq>\n' "$1" "$2" > $T/bank.msq
    run $T/bank.msq $T/bank.out $T/bank.rep
}
bank 1 2
eq "bank status" "$rc" 0
eq "bank 1 shown" "$(val $T/bank.out cylinderBankSelect1)" 1
eq "bank 2 shown" "$(val $T/bank.out cylinderBankSelect2)" 2
bank 0 3
eq "bank 0 clamped" "$(val $T/bank.out cylinderBankSelect1)" 1
eq "bank 3 clamped" "$(val $T/bank.out cylinderBankSelect2)" 2
report_has "bank clamp note" "$T/bank.rep" 'cylinderBankSelect'

# rusEFI trigger types: cefi's own decoder where it has one, rusEFI's shape and decoder
# (trigger_type "rusEFI trigger", trig_rusefi = the rusEFI number) for the rest, and
# neither for a shape cefi refuses. trig() <name> <extra constants> converts a one-line
# tune into $T/trig.out / $T/trig.rep.
trig() {
    printf '<msq><page><constant name="trigger_type">"%s"</constant>%s</page></msq>\n' "$1" "$2" > $T/trig.msq
    run $T/trig.msq $T/trig.out $T/trig.rep
}
trig "GM_7X" '<constant name="globalTriggerAngleOffset">-12.5</constant>'
eq "GM 7X status" "$rc" 0
eq "GM 7X type" "$(val $T/trig.out trigger_type)" "rusEFI trigger (see trig_rusefi)"
eq "GM 7X number" "$(val $T/trig.out trig_rusefi)" TT_GM_7X
eq "GM 7X offset" "$(val $T/trig.out trigger_offset)" 12.5
report_has "GM 7X" $T/trig.rep "rusEFI's own shape and decoder"
trig "36_2_2_2" '<constant name="vvtMode1">"Single Tooth"</constant>'
eq "36-2-2-2 status" "$rc" 0
eq "36-2-2-2 number" "$(val $T/trig.out trig_rusefi)" TT_36_2_2_2
eq "36-2-2-2 no cam" "$(val $T/trig.out trig_cam)" "none (wasted spark, batch fuel)"
report_has "36-2-2-2" $T/trig.rep "no cam input was carried over"
trig "Mitsu 4G63 Crank" ''
eq "4G63 crank status" "$rc" 0
eq "4G63 crank kept" "$(val $T/trig.out trigger_type)" "Miata NA CAS (1990-97)"
report_has "4G63 crank" $T/trig.rep "needs a cam input"
# cam inputs (rusEFI vvtMode, camInputs, vvtOffsets, ...): carried over to vvt_cam_* for
# a trigger on rusEFI's decoder
CAM1='<constant name="camInputs1">"C7 - CAM Hall/Digital"</constant>'
trig "Mitsu 4G63 Crank" "$CAM1"'<constant name="vvtMode1">"Mitsubishi 4G63"</constant><constant name="vvtOffsets1">-12.5</constant><constant name="camInputs2">"NONE"</constant><constant name="engineSyncCam">"Intake First Bank"</constant><constant name="invertCamVVTSignal">"Falling"</constant><constant name="maxCamPhaseResolveRpm">2000.0</constant>'
eq "4G63 crank + cam status" "$rc" 0
eq "4G63 crank + cam type" "$(val $T/trig.out trigger_type)" "rusEFI trigger (see trig_rusefi)"
eq "4G63 crank + cam number" "$(val $T/trig.out trig_rusefi)" TT_MITSU_4G63_CRANK
eq "4G63 crank + cam mode" "$(val $T/trig.out vvt_cam_mode1)" "4G63"
eq "4G63 crank + cam in1" "$(val $T/trig.out vvt_cam_in1)" "on"
eq "4G63 crank + cam in2" "$(val $T/trig.out vvt_cam_in2)" "off"
eq "4G63 crank + cam offset" "$(val $T/trig.out vvt_cam_off1)" "-12.5"
eq "4G63 crank + cam sync" "$(val $T/trig.out vvt_cam_sync)" "bank 1 intake"
eq "4G63 crank + cam invert" "$(val $T/trig.out vvt_cam_inv)" "invert intake cams"
eq "4G63 crank + cam max rpm" "$(val $T/trig.out vvt_cam_maxrpm)" "2000"
report_has "4G63 crank + cam" $T/trig.rep "vvt_cam_mode1"
trig "36_2_2_2" "$CAM1"'<constant name="vvtMode1">"Single Tooth"</constant><constant name="vvtOffsets1">40.0</constant><constant name="overrideVvtTriggerGaps">"yes"</constant><constant name="gapVvtTrackingLengthOverride">1</constant><constant name="triggerVVTGapOverrideFrom1">0.5</constant><constant name="triggerVVTGapOverrideTo1">1.5</constant>'
eq "36-2-2-2 + cam status" "$rc" 0
eq "36-2-2-2 + cam number" "$(val $T/trig.out trig_rusefi)" TT_36_2_2_2
eq "36-2-2-2 + cam mode" "$(val $T/trig.out vvt_cam_mode1)" "single tooth"
eq "36-2-2-2 + cam in1" "$(val $T/trig.out vvt_cam_in1)" "on"
eq "36-2-2-2 + cam offset" "$(val $T/trig.out vvt_cam_off1)" "40.0"
eq "36-2-2-2 + cam gap on" "$(val $T/trig.out vvt_cam_gap_on)" "on"
eq "36-2-2-2 + cam gap n" "$(val $T/trig.out vvt_cam_gap_n)" "1"
eq "36-2-2-2 + cam gap from" "$(val $T/trig.out vvt_cam_gfrom1)" "0.500"
eq "36-2-2-2 + cam gap to" "$(val $T/trig.out vvt_cam_gto1)" "1.500"
# a 60-2 with a one-tooth cam stays on cefi's wheel decoder; with another cam shape it
# goes to rusEFI's, cam and all
trig "60-2" "$CAM1"'<constant name="vvtMode1">"Single Tooth"</constant>'
eq "60-2 + tooth native" "$(val $T/trig.out trigger_type)" "missing-tooth wheel (N-M)"
eq "60-2 + tooth trig_cam" "$(val $T/trig.out trig_cam)" "one tooth per cycle"
trig "60-2" "$CAM1"'<constant name="vvtMode1">"Nissan VQ"</constant>'
eq "60-2 + VQ status" "$rc" 0
eq "60-2 + VQ type" "$(val $T/trig.out trigger_type)" "rusEFI trigger (see trig_rusefi)"
eq "60-2 + VQ number" "$(val $T/trig.out trig_rusefi)" TT_TOOTHED_WHEEL_60_2
eq "60-2 + VQ mode" "$(val $T/trig.out vvt_cam_mode1)" "Nissan VQ"
# cam inputs 2-4 need pins of their own: a board that has only the cam channel (the
# default build) drops them with a note, and refuses an engine sync cam on one
trig "36_2_2_2" "$CAM1"'<constant name="camInputs2">"C7 - CAM Hall/Digital"</constant><constant name="vvtMode1">"Single Tooth"</constant><constant name="vvtMode2">"Single Tooth"</constant>'
eq "1-cam board: two cams status" "$rc" 0
eq "1-cam board: in1 kept" "$(val $T/trig.out vvt_cam_in1)" "on"
eq "1-cam board: in2 dropped" "$(val $T/trig.out vvt_cam_in2)" "off"
report_has "1-cam board: dropped" $T/trig.rep "no pin for cam input 2"
trig "Mitsu 4G63 Crank" '<constant name="camInputs2">"C7 - CAM Hall/Digital"</constant><constant name="vvtMode1">"Mitsubishi 4G63"</constant><constant name="engineSyncCam">"Exhaust First Bank"</constant>'
eq "1-cam board: sync cam 2 type" "$(val $T/trig.out trigger_type)" "Miata NA CAS (1990-97)"
report_has "1-cam board: sync cam 2" $T/trig.rep "needs a cam input"
TOOL=build/msq2cefi_4cam
[ -x "$TOOL" ] || { echo "msq2cefi_test: $TOOL not built (./build.sh tools)" >&2; exit 1; }
# a board with PIN_CAM2..4: a second cam input is carried over with its mode
trig "36_2_2_2" "$CAM1"'<constant name="camInputs2">"C7 - CAM Hall/Digital"</constant><constant name="vvtMode1">"Single Tooth"</constant><constant name="vvtMode2">"Single Tooth"</constant>'
eq "36-2-2-2 two cams status" "$rc" 0
eq "36-2-2-2 two cams number" "$(val $T/trig.out trig_rusefi)" TT_36_2_2_2
eq "36-2-2-2 two cams in1" "$(val $T/trig.out vvt_cam_in1)" "on"
eq "36-2-2-2 two cams in2" "$(val $T/trig.out vvt_cam_in2)" "on"
eq "36-2-2-2 two cams mode2" "$(val $T/trig.out vvt_cam_mode2)" "single tooth"
# a connected cam input with no VVT mode is not carried over, with the reason
trig "36_2_2_2" "$CAM1"'<constant name="camInputs2">"C7 - CAM Hall/Digital"</constant><constant name="vvtMode1">"Single Tooth"</constant>'
eq "36-2-2-2 cam without mode status" "$rc" 0
eq "36-2-2-2 cam without mode number" "$(val $T/trig.out trig_rusefi)" TT_36_2_2_2
eq "36-2-2-2 cam without mode in1" "$(val $T/trig.out vvt_cam_in1)" "off"
report_has "36-2-2-2 cam without mode" $T/trig.rep "a cam input needs a VVT cam mode"
# a symmetrical crank takes the cam inputs of either bank for its engine phase
trig "Mitsu 4G63 Crank" "$CAM1"'<constant name="camInputs3">"C7 - CAM Hall/Digital"</constant><constant name="vvtMode1">"Mitsubishi 4G63"</constant>'
eq "4G63 two cams type" "$(val $T/trig.out trigger_type)" "rusEFI trigger (see trig_rusefi)"
eq "4G63 two cams in3" "$(val $T/trig.out vvt_cam_in3)" "on"
TOOL=build/msq2cefi
# the Miata NB keeps cefi's own decoder and cam phase
trig "Miata NB" "$CAM1"'<constant name="vvtMode1">"Miata NB2"</constant>'
eq "NB2 native" "$(val $T/trig.out trigger_type)" "Miata NB crank+cam (1999-2005)"
eq "NB2 no library cam" "$(val $T/trig.out vvt_cam_in1)" "off"
trig "Mazda SOHC 4" ''
eq "SOHC 4 kept" "$(val $T/trig.out trigger_type)" "Miata NA CAS (1990-97)"
report_has "SOHC 4" $T/trig.rep "no single sync tooth"
trig "INVALID" ''
eq "INVALID kept" "$(val $T/trig.out trigger_type)" "Miata NA CAS (1990-97)"
report_has "INVALID" $T/trig.rep "not a rusEFI trigger type"
trig "custom toothed wheel" '<constant name="trigger_customTotalToothCount">36.0</constant><constant name="trigger_customSkippedToothCount">4.0</constant><constant name="skippedWheelOnCam">"On camshaft"</constant>'
eq "36-4 status" "$rc" 0
eq "36-4 number" "$(val $T/trig.out trig_rusefi)" TT_TOOTHED_WHEEL
eq "36-4 teeth" "$(val $T/trig.out trig_rf_teeth)" 36
eq "36-4 skipped" "$(val $T/trig.out trig_rf_skip)" 4
eq "36-4 on cam" "$(val $T/trig.out trig_rf_cam)" "cam (one turn per cycle)"
trig "custom toothed wheel" '<constant name="trigger_customTotalToothCount">12.0</constant><constant name="trigger_customSkippedToothCount">1.0</constant>'
eq "12-1 native" "$(val $T/trig.out trigger_type)" "missing-tooth wheel (N-M)"
eq "12-1 teeth" "$(val $T/trig.out trig_teeth)" 12
trig "36-1" '<constant name="skippedWheelOnCam">"On camshaft"</constant><constant name="vvtMode1">"Single Tooth"</constant>'
eq "36-1 cam native" "$(val $T/trig.out trigger_type)" "missing-tooth wheel (N-M)"
eq "36-1 cam wheel" "$(val $T/trig.out trig_on_cam)" "cam (one turn per cycle)"
eq "36-1 cam no cam tooth" "$(val $T/trig.out trig_cam)" "none (wasted spark, batch fuel)"
trig "Miata NB" ''
eq "NB native" "$(val $T/trig.out trigger_type)" "Miata NB crank+cam (1999-2005)"
trig "Subaru 7+6" '<constant name="cylindersCount">4.0</constant><constant name="firingOrder">"1-3-2-4"</constant><constant name="ignitionMode">"Individual Coils"</constant><constant name="injectionMode">"Sequential"</constant>'
eq "Subaru 7+6 status" "$rc" 0
eq "Subaru 7+6 number" "$(val $T/trig.out trig_rusefi)" TT_SUBARU_7_6
eq "Subaru 7+6 COP" "$(val $T/trig.out ign_mode)" "coil on plug"

# firing order that does not fit the cylinder count
cat > $T/fo.msq <<'EOF'
<msq><page><constant name="cylindersCount">4.0</constant>
<constant name="firingOrder">"1-2-3-4-5-6"</constant></page></msq>
EOF
run $T/fo.msq $T/fo.out $T/fo.rep
eq "firing mismatch status" "$rc" 2
eq fo_kept "$(arr $T/fo.out firing_order)" "1 3 4 2 0 0 0 0 0 0 0 0"
report_has firing "$T/fo.rep" 'lists 6 cylinders for a 4-cylinder'
report_has firing_check "$T/fo.rep" 'CHECK: firing_order had to be guessed'

# no usable order for 6 cylinders: one is written, flagged with status 2
cat > $T/fo6.msq <<'EOF'
<msq><page><constant name="cylindersCount">6.0</constant>
<constant name="firingOrder">"1-3-4-2"</constant></page></msq>
EOF
run $T/fo6.msq $T/fo6.out $T/fo6.rep
eq "firing guessed status" "$rc" 2
eq fo6_written "$(arr $T/fo6.out firing_order)" "1 2 3 4 5 6 0 0 0 0 0 0"

# a flow that is not a flow is not carried over (cefi's factory flow is 212 cc/min)
cat > $T/flow.msq <<'EOF'
<msq><page><constant name="injector_flow">-5</constant></page></msq>
EOF
run $T/flow.msq $T/flow.out $T/flow.rep
eq "bad flow status" "$rc" 0
eq flow_kept "$(val $T/flow.out inj_flow)" 212
report_has flow "$T/flow.rep" 'is not a flow'

# six pages, in the order of rusEFI's page identifiers: the .msq has page 0 (4096, settings 1), page 1 (256, the
# tooth log scatter offsets, no constants: noMsqSave), page 2 (2048, the LTFT trims, no constants: noMsqSave), page 3
# (1268, the second tables, rusEFI's page4_s), page 4 (8192, the Lua script) and page 5 (26624, settings 2), the
# 0-based positions in the .ini's page list, with the constants of its page = 1 .. page = 6 sections
eq "msq nPages" "$(sed -n 's/.*nPages="\([0-9]*\)".*/\1/p' $M)" 6
eq "msq page sizes" "$(sed -n 's/.*<page number="\([0-9]*\)" size="\([0-9]*\)".*/\1:\2/p' $M | tr '\n' ' ')" "0:4096 1:256 2:2048 3:1268 4:8192 5:26624 "
eq "ini nPages" "$(sed -n 's/^   nPages *= *//p' ini/cefi.ini)" 6
eq "ini pageSize" "$(sed -n 's/^   pageSize *= *//p' ini/cefi.ini)" "4096, 256, 2048, 1268, 8192, 26624"
sed -n '/^page = 6/,/^\[/p' ini/cefi.ini | grep -v noMsqSave | sed -n 's/^   \([A-Za-z0-9_]*\) *= *\(scalar\|array\|bits\|string\).*/\1/p' | sort > $T/ini2.names
sed -n '/<page number="5"/,/<\/page>/p' $M | sed -n 's/.*<constant [^>]*name="\([^"]*\)".*/\1/p' | sort > $T/out2.names
[ -s $T/ini2.names ] && ok || bad "no page 2 constants in ini/cefi.ini"
if cmp -s $T/ini2.names $T/out2.names; then ok; else bad "the .msq page 5 constants differ from the ini's page = 6"; fi
sed -n '/^page = 4/,/^page = 5/p' ini/cefi.ini | sed -n 's/^   \([A-Za-z0-9_]*\) *= *\(scalar\|array\|bits\).*/\1/p' | sort > $T/ini4.names
sed -n '/<page number="3"/,/<\/page>/p' $M | sed -n 's/.*<constant [^>]*name="\([^"]*\)".*/\1/p' | sort > $T/out4.names
[ -s $T/ini4.names ] && ok || bad "no page 4 constants in ini/cefi.ini"
if cmp -s $T/ini4.names $T/out4.names; then ok; else bad "the .msq page 3 constants differ from the ini's page = 4 (the second tables)"; fi
eq "default second table" "$(elem $M secondVeTable 17)" "$(elem $M ve 17)"
eq "second tables are rusEFI's names" "$(grep -c 'name="torqueTable"' $M)" 1
eq "default blend parameter" "$(val $M ignBlends1_blendParameter)" Zero
eq "default blend bin" "$(elem $M ignBlends1_blendBins 3)" 42.9
eq "default blend rpm" "$(elem $M veBlends4_rpmBins 5)" 5000

# the .ini's multi-page declarations, as TunerStudio reads them: an identifier, a read, write,
# burn and CRC command per page, the page sizes, and the output channel block size
eq "ini pageIdentifier" "$(sed -n 's/^   pageIdentifier *= *//p' ini/cefi.ini)" '"\x00\x00", "\x00\x01", "\x00\x02", "\x00\x03", "\x00\x04", "\x00\x05"'
# the identifier bytes as the .ini writes them are what TunerStudio sends: drive the protocol
# with them (R, C, k, B on both pages)
ids=$(sed -n 's/^   pageIdentifier *= *//p' ini/cefi.ini | sed 's/"//g; s/, */ /g; s/\\x//g')
if ${CC:-cc} -std=c89 -Isrc/core tests/tools/tsid_check.c $CORE -o $T/tsid_check 2>$T/tsid.log; then
    eq "ts with the ini's page identifiers ($ids)" "$($T/tsid_check $ids)" ok
else
    bad "tsid_check did not build: $(head -3 $T/tsid.log)"
fi
eq "ini pageReadCommand" "$(sed -n 's/^   pageReadCommand *= *//p' ini/cefi.ini)" '"R%2i%2o%2c", "R%2i%2o%2c", "R%2i%2o%2c", "R%2i%2o%2c", "R%2i%2o%2c", "R%2i%2o%2c"'
eq "ini pageChunkWrite" "$(sed -n 's/^   pageChunkWrite *= *//p' ini/cefi.ini)" '"C%2i%2o%2c%v", "C%2i%2o%2c%v", "C%2i%2o%2c%v", "C%2i%2o%2c%v", "C%2i%2o%2c%v", "C%2i%2o%2c%v"'
eq "ini burnCommand" "$(sed -n 's/^   burnCommand *= *//p' ini/cefi.ini)" '"B%2i", "", "", "B%2i", "B%2i", "B%2i"'
eq "ini crc32CheckCommand" "$(sed -n 's/^   crc32CheckCommand *= *//p' ini/cefi.ini)" '"k%2i%2o%2c", "k%2i%2o%2c", "k%2i%2o%2c", "k%2i%2o%2c", "k%2i%2o%2c", "k%2i%2o%2c"'
eq "ini pages" "$(grep -c '^page = ' ini/cefi.ini)" 6
eq "ini page 4 is the Lua script" "$(sed -n '/^page = 5/,/^\[/p' ini/cefi.ini | grep -c '^   luaScript  *= string, ASCII, 0, 8191')" 1
eq "ini ochBlockSize" "$(sed -n 's/^   ochBlockSize *= *//p' ini/cefi.ini)" 1664
eq "ini page 2 field" "$(sed -n '/^page = 6/,/^\[/p' ini/cefi.ini | grep -c '^   ignBlends1_blendBins  *= array, S16, 20642,')" 1
eq "ini page 2 dialog" "$(grep -c '^   dialog = setP2blend' ini/cefi.ini)" 1
eq "ini page 2 menu" "$(grep -c 'subMenu = setP2blend' ini/cefi.ini)" 1
# no page-2 field is declared in the page = 1 section or the other way round
eq "ini page 1 has no page-2 field" "$(sed -n '/^page = 1/,/^page = 2/p' ini/cefi.ini | grep -c '^   \(ignBlends\|secondVe\)')" 0
# the .ini is what ./build.sh ini writes
if ${CC:-cc} -std=c89 -Isrc/core tools/mkini.c $CORE -o $T/mkini 2>/dev/null; then
    $T/mkini tools/cefi.ini.in | cmp -s - ini/cefi.ini && ok || bad "ini/cefi.ini is not current (./build.sh ini)"
else
    bad "tools/mkini.c did not build"
fi

# a page-2 field in the input is carried over, with the field's limits (the blend bins are +-3200,
# the blend table +-100)
cat > $T/p2.msq <<'EOF'
<msq><page><constant name="ignBlends1_blendParameter">"TPS"</constant>
<constant name="ignBlends1_blendBins" rows="8" cols="1">
 -10.0
 0.0
 30.0
 500.0
 600.0
 700.0
 3000.0
 5000.0
</constant>
<constant name="ignBlends1_table" rows="8" cols="8">
 1 2 3 4 5 6 7 8
 9 10 11 12 13 14 15 16
 1 2 3 4 5 6 7 8
 1 2 3 4 5 6 7 8
 1 2 3 4 5 6 7 8
 1 2 3 4 5 6 7 8
 1 2 3 4 5 6 7 8
 1 2 3 4 5 6 7 250
</constant></page></msq>
EOF
run $T/p2.msq $T/p2.out $T/p2.rep
eq "page 2 status" "$rc" 0

# a cefi .msq of before rev 19 has the retired wbo_idx: it becomes canWbo1_reId, unless the file names that
cat > $T/wbo.msq <<'EOF'
<msq><page><constant name="wbo_idx">3</constant></page></msq>
EOF
run $T/wbo.msq $T/wbo.out $T/wbo.rep
eq "wbo_idx status" "$rc" 0
eq wbo_idx_migrated "$(val $T/wbo.out canWbo1_reId)" "ID4 0x196/197"
cat > $T/wbo2.msq <<'EOF'
<msq><page><constant name="wbo_idx">3</constant><constant name="canWbo1_reId">"ID6 0x19A/19B"</constant></page></msq>
EOF
run $T/wbo2.msq $T/wbo2.out $T/wbo2.rep
eq wbo_idx_new_wins "$(val $T/wbo2.out canWbo1_reId)" "ID6 0x19A/19B"
# a cefi .msq of before rev 21 has the retired fan_on, fan_off, fan2_on and fan2_off (0.1 C): whole degrees in the
# page-2 constants, unless the file names those
cat > $T/fan.msq <<'EOF'
<msq><page><constant name="fan_on" units="C">85.4</constant><constant name="fan_off" units="C">80.5</constant><constant name="fan2_on">99.9</constant><constant name="fan2_off">-3.0</constant></page></msq>
EOF
run $T/fan.msq $T/fan.out $T/fan.rep
eq "fan_on status" "$rc" 0
eq fan_on_migrated "$(val $T/fan.out fanOnTemperature)" 85
eq fan_off_migrated "$(val $T/fan.out fanOffTemperature)" 81
eq fan2_on_migrated "$(val $T/fan.out fan2OnTemperature)" 100
eq fan2_off_clamped "$(val $T/fan.out fan2OffTemperature)" -3
cat > $T/fan2.msq <<'EOF'
<msq><page><constant name="fan_on">85.0</constant><constant name="fanOnTemperature" units="C">91</constant></page></msq>
EOF
run $T/fan2.msq $T/fan2.out $T/fan2.rep
eq fan_new_wins "$(val $T/fan2.out fanOnTemperature)" 91

# a rusEFI .msq in imperial units (useMetricOnInterface off): F to C, mph to km/h, psi to kPa, arrays too
cat > $T/imp.msq <<'EOF'
<msq><page>
<constant name="fanOnTemperature" units="F">203</constant>
<constant name="fan2OffTemperature" units="deg F">176</constant>
<constant name="maxAcClt" units="F">212</constant>
<constant name="disableFan1AtSpeed" units="mph">62</constant>
<constant name="disableFan1AtSpeedHysteresis" units="mph">10</constant>
<constant name="maxAcPressure" units="psi">300</constant>
<constant name="minAcPressure" units="psi">10</constant>
<constant name="acPressureEnableHyst" units="psi">5</constant>
<constant name="fan1TempBins" rows="8" cols="1" units="F">
 176 185 194 203 212 221 230 239
</constant>
</page></msq>
EOF
run $T/imp.msq $T/imp.out $T/imp.rep
eq "imperial status" "$rc" 0
eq imp_fan_on "$(val $T/imp.out fanOnTemperature)" 95
eq imp_fan2_off "$(val $T/imp.out fan2OffTemperature)" 80
eq imp_max_ac_clt "$(val $T/imp.out maxAcClt)" 100
eq imp_fan_speed "$(val $T/imp.out disableFan1AtSpeed)" 100
eq imp_fan_speed_hyst "$(val $T/imp.out disableFan1AtSpeedHysteresis)" 16
eq imp_max_ac_pressure "$(val $T/imp.out maxAcPressure)" 2068
eq imp_min_ac_pressure "$(val $T/imp.out minAcPressure)" 69
eq imp_ac_hyst "$(val $T/imp.out acPressureEnableHyst)" 34.5
eq imp_fan_bins "$(arr $T/imp.out fan1TempBins)" "80 85 90 95 100 105 110 115"
eq p2_param "$(val $T/p2.out ignBlends1_blendParameter)" TPS
eq p2_bins "$(arr $T/p2.out ignBlends1_blendBins)" "-10.0 0.0 30.0 500.0 600.0 700.0 3000.0 3200.0"
eq p2_tab_last "$(elem $T/p2.out ignBlends1_table 63)" 100.0
eq p2_tab_mid "$(elem $T/p2.out ignBlends1_table 9)" 10.0
report_has p2 "$T/p2.rep" 'ignBlends1_blendBins'
report_has p2 "$T/p2.rep" 'ignBlends1_table'
# page 1 is untouched by it
eq p2_p1 "$(val $T/p2.out displacement_cc)" 1597

# a BIT field takes its two labels and true / false; a bit of the same byte is not disturbed; the second tables
# and the blend bins carry over by rusEFI's names; the revision stamps are never imported
cat > $T/bit.msq <<'EOF'
<msq><page><constant name="useLinearCltSensor">"true"</constant>
<constant name="enableAemXSeries">"yes"</constant>
<constant name="allowIdenticalPps">"false"</constant>
<constant name="useLinearIatSensor">"yes"</constant>
<constant name="gearDetectionUseOutputShaftSpeed">"Output Shaft Speed"</constant>
<constant name="secondVeBlendBins" rows="8" cols="1"> 0 10 20 30 40 50 60 70 </constant>
<constant name="torqueTable" rows="6" cols="6"> 10 20 30 40 50 60 10 20 30 40 50 60 10 20 30 40 50 60 10 20 30 40 50 60 10 20 30 40 50 60 10 20 30 40 50 60 </constant>
<constant name="tune2_rev">77</constant>
<constant name="tune1_rev">77</constant></page></msq>
EOF
run $T/bit.msq $T/bit.out $T/bit.rep
eq "bit status" "$rc" 0
eq bit_true "$(val $T/bit.out useLinearCltSensor)" on
eq bit_label "$(val $T/bit.out enableAemXSeries)" yes
eq bit_false "$(val $T/bit.out allowIdenticalPps)" no
eq bit_synonym "$(val $T/bit.out useLinearIatSensor)" on
eq bit_label2 "$(val $T/bit.out gearDetectionUseOutputShaftSpeed)" "Output Shaft Speed"
eq bit_untouched "$(val $T/bit.out useFordRedundantTps)" no
eq p4_bins "$(arr $T/bit.out secondVeBlendBins)" "0.0 10.0 20.0 30.0 40.0 50.0 60.0 70.0"
eq p4_torque "$(elem $T/bit.out torqueTable 5)" 60
report_has bit "$T/bit.rep" 'secondVeBlendBins'
eq bit_no_stamp "$(grep -c 'name="tune[12]_rev"' $T/bit.out)" 0

# the sensor fields carry rusEFI's names: numbers are carried as they are (a thermistor point in F
# is converted), lists by their option name
cat > $T/sens.msq <<'EOF'
<msq><page><constant name="oilPressure_v1" units="volts">0.6</constant>
<constant name="oilPressure_value2" units="kPa">500.25</constant>
<constant name="oilTempSensor_tempC_1" units="deg F">32</constant>
<constant name="oilTempSensor_resistance_1">9500</constant>
<constant name="oilTempSensor_bias_resistor">2700</constant>
<constant name="baroSensor_type">"MPX4100"</constant>
<constant name="afr_type">"AEM"</constant>
<constant name="tpsMax" units="V">4.65</constant>
<constant name="ppsExpAverageAlpha" units="percent">98</constant>
<constant name="baroSensor_highValue" units="psi">14.5</constant>
<constant name="fuelLevelValues" rows="8" cols="1">
 0 10 20 30 40 50 60 70
</constant></page></msq>
EOF
run $T/sens.msq $T/sens.out $T/sens.rep
eq "sens status" "$rc" 0
eq sens_oil_v1 "$(val $T/sens.out oilPressure_v1)" 0.60
eq sens_oil_v2 "$(val $T/sens.out oilPressure_value2)" 500.25
eq sens_t1 "$(val $T/sens.out oilTempSensor_tempC_1)" 0.0
eq sens_res "$(val $T/sens.out oilTempSensor_resistance_1)" 9500.0
eq sens_bias "$(val $T/sens.out oilTempSensor_bias_resistor)" 2700.0
eq sens_baro "$(val $T/sens.out baroSensor_type)" MPX4100
eq sens_afr "$(val $T/sens.out afr_type)" AEM
eq sens_tps "$(val $T/sens.out tpsMax)" 4.65
eq sens_pps "$(val $T/sens.out ppsExpAverageAlpha)" 0.9800
eq sens_psi "$(val $T/sens.out baroSensor_highValue)" 99.97
eq sens_fl "$(arr $T/sens.out fuelLevelValues)" "0 10 20 30 40 50 60 70"
eq sens_off "$(val $T/sens.out sens_en)" off
report_has sens "$T/sens.rep" 'oilPressure_v1'

# the Lua script text goes to page 3 (rusEFI's luaScript, on a TunerStudio page of its own)
cat > $T/lua.msq <<'EOF'
<msq><page><constant name="luaScript">"function onTick()
  if 1 &lt; 2 then print('x') end
end
"</constant></page></msq>
EOF
run $T/lua.msq $T/lua.out $T/lua.rep
eq "lua status" "$rc" 0
eq "lua page 4" "$(sed -n '/<page number="4"/,/<\/page>/p' $T/lua.out | grep -c 'name="luaScript">function onTick()')" 1
eq "lua entity" "$(grep -c "if 1 &lt; 2 then print('x') end" $T/lua.out)" 1
report_has lua "$T/lua.rep" 'luaScript.*page 3'
eq "lua default empty" "$(grep -c 'name="luaScript"></constant>' $T/p2.out)" 1
# string constants (names, VIN) are unescaped on import and escaped again on output
cat > $T/str.msq <<'EOF'
<msq><page><constant name="scriptSettingName1">"A&amp;B &lt;x&gt;"</constant>
<constant name="vinNumber">"V&amp;N"</constant></page></msq>
EOF
run $T/str.msq $T/str.out $T/str.rep
eq "str status" "$rc" 0
eq "str name roundtrip" "$(grep -c 'name="scriptSettingName1">A&amp;B &lt;x&gt;</constant>' $T/str.out)" 1
eq "str vin roundtrip" "$(grep -c 'name="vinNumber">V&amp;N</constant>' $T/str.out)" 1

# a script longer than page 3 (8191 bytes) is not carried over: page 3 stays empty and the report warns
{
    printf '<msq><page><constant name="luaScript">'
    i=0
    while [ $i -lt 600 ]; do printf 'local aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa = %d\n' $i; i=$((i + 1)); done
    printf '</constant></page></msq>\n'
} > $T/lualong.msq
run $T/lualong.msq $T/lualong.out $T/lualong.rep
eq "lua long status" "$rc" 0
report_has lualong "$T/lualong.rep" 'WARNING luaScript.*NOT carried over'
eq "lua long empty" "$(grep -c 'name="luaScript"></constant>' $T/lualong.out)" 1
{
    printf '<msq><page><constant name="luaScript">'
    i=0
    while [ $i -lt 9000 ]; do printf 'x'; i=$((i + 1)); done
    printf '</constant></page></msq>\n'
} > $T/lualong2.msq
run $T/lualong2.msq $T/lualong2.out $T/lualong2.rep
report_has lualong2 "$T/lualong2.rep" 'NOT carried over'
eq "lua long2 empty" "$(grep -c 'name="luaScript"></constant>' $T/lualong2.out)" 1

# the output never overwrites the input
cp $FIX $T/same.msq
"$TOOL" $T/same.msq $T/same.msq > $T/same.rep 2>&1
eq "same path status" "$?" 64
cmp -s $FIX $T/same.msq && ok || bad "input was overwritten"

# non-numbers and entities are tolerated; defaults stay
cat > $T/nan.msq <<'EOF'
<msq><page><constant name="rpmHardLimit">abc</constant>
<constant name="rpmHardLimitHyst">nan</constant>
<constant name="cranking_rpm">inf</constant>
<constant name="map_sensor_type">&quot;Custom&quot;</constant>
<constant name="displacement">&#49;.&#x38;</constant></page></msq>
EOF
run $T/nan.msq $T/nan.out $T/nan.rep
eq "non-number status" "$rc" 0
eq nan_rev_limit "$(val $T/nan.out rev_limit)" 7200
eq nan_crank_rpm "$(val $T/nan.out crank_rpm)" 400
eq nan_displacement "$(val $T/nan.out displacement_cc)" 1800

# the fuel models: charge temperature, IAT correction, wall wetting, injector
# non-linearity, WOT enrichment, idle VE, cranking TPS multiplier
cat > $T/fm.msq <<'EOF'
<msq><page number="0">
<constant name="tChargeMode">"Air Mass Interpolation"</constant>
<constant name="tChargeMinRpmMinTps">0.25</constant>
<constant name="tChargeMaxRpmMaxTps">0.9</constant>
<constant name="tChargeAirCoefMin">0.098</constant>
<constant name="tChargeAirCoefMax">0.902</constant>
<constant name="tChargeAirFlowMax">153.6</constant>
<constant name="tChargeAirIncrLimit">1.0</constant>
<constant name="tChargeAirDecrLimit">12.5</constant>
<constant cols="1" name="tchargeBins" rows="4">0 100 200 400</constant>
<constant cols="1" name="tchargeValues" rows="4">0.1 0.5 0.8 0.9</constant>
<constant cols="1" name="iatFuelCorrBins" rows="4" units="C">-40 0 40 80</constant>
<constant cols="1" name="iatFuelCorr" rows="4">1.1 1.05 1.0 0.95</constant>
<constant name="wwaeTau">0.4</constant>
<constant name="wwaeBeta">0.3</constant>
<constant name="complexWallModel">"Advanced (tables)"</constant>
<constant cols="1" name="wwCltBins" rows="8" units="C">-40 -20 0 20 40 60 80 100</constant>
<constant cols="1" name="wwTauCltValues" rows="8">1.45 1.3 1.17 1.05 0.9 0.82 0.75 0.7</constant>
<constant cols="1" name="wwBetaCltValues" rows="8">0.73 0.66 0.57 0.46 0.38 0.31 0.24 0.19</constant>
<constant cols="1" name="wwMapBins" rows="8" units="kPa">10 20 30 40 50 60 70 80</constant>
<constant cols="1" name="wwTauMapValues" rows="8">0.38 0.55 0.69 0.86 0.9 0.95 0.97 1.0</constant>
<constant cols="1" name="wwBetaMapValues" rows="8">0.21 0.4 0.6 0.79 0.85 0.9 0.95 1.0</constant>
<constant name="injectorNonlinearMode">"Ford (dual slope)"</constant>
<constant name="applyNonlinearBelowPulse">1.5</constant>
<constant name="fordInjectorSmallPulseSlope">3.562</constant>
<constant name="fordInjectorSmallPulseBreakPoint">6.27</constant>
<constant cols="1" name="injectorCorrectionPolynomial" rows="8">0.1 -0.05 0.001 0 0 0 0 5</constant>
<constant name="useEngineStateMachine">"enabled"</constant>
<constant name="smWotTpsThreshold">85</constant>
<constant name="wotEnrichmentEnabled">"enabled"</constant>
<constant cols="1" name="wotEnrichmentTimeBins" rows="8">0 2 4 6 8 10 20 30</constant>
<constant cols="1" name="wotEnrichmentAfrAdder" rows="8">0 -0.2 -0.4 -0.6 -0.8 -1 -1.5 -2</constant>
<constant name="useSeparateVeForIdle">"enabled"</constant>
<constant cols="1" name="idleVeRpmBins" rows="4">600 800 1000 1200</constant>
<constant cols="1" name="idleVeLoadBins" rows="4">20 30 40 60</constant>
<constant cols="4" name="idleVeTable" rows="4">40 41 42 43 44 45 46 47 48 49 50 51 52 53 54 55</constant>
<constant cols="1" name="crankingTpsBins" rows="8">0 14 29 43 57 71 86 100</constant>
<constant cols="1" name="crankingTpsCoef" rows="8">1 1 1.1 1.2 1.3 1.4 1.5 1.6</constant>
<constant name="baroSensor_hwChannel">"PC0"</constant>
<constant cols="1" name="baroCorrPressureBins" rows="4" units="kPa">75 85 95 105</constant>
<constant cols="1" name="baroCorrRpmBins" rows="4">650 800 3750 7000</constant>
<constant cols="4" name="baroCorrTable" rows="4">1.13 1.13 1.13 1.13 1.081 1.081 1.081 1.081 1.032 1.032 1.032 1.032 0.982 0.982 0.982 0.982</constant>
</page></msq>
EOF
run $T/fm.msq $T/fm.out $T/fm.rep
eq "fuel models status" "$rc" 0
F=$T/fm.out
eq fm_tchg_mode "$(val $F tchg_mode)" "air flow interpolation"
eq fm_tchg_k_500_0 "$(val $F tchg_k_500_0)" 0.250
eq fm_tchg_k_8000_100 "$(val $F tchg_k_8000_100)" 0.900
eq fm_tchg_coef_min "$(val $F tchg_coef_min)" 0.098
eq fm_tchg_flow_max "$(val $F tchg_flow_max)" 153.6
eq fm_tchg_decr "$(val $F tchg_decr)" 12.5
eq fm_tchg_bins_last "$(elem $F tchg_bins 7)" 400
eq fm_tchg_vals_first "$(elem $F tchg_vals 0)" 0.10
eq fm_tchg_vals_last "$(elem $F tchg_vals 7)" 0.90
eq fm_iat_fuel_on "$(val $F iat_fuel_on)" on
eq fm_iat_fuel_first "$(elem $F iat_fuel 0)" 110.0
eq fm_iat_fuel_last "$(elem $F iat_fuel 7)" 95.0
eq fm_ww_tau "$(val $F ww_tau)" 0.40
eq fm_ww_beta "$(val $F ww_beta)" 0.30
eq fm_ww_complex "$(val $F ww_complex)" "advanced (tables)"
eq fm_ww_clt_bins "$(arr $F ww_clt_bins)" "-40.0 -20.0 0.0 20.0 40.0 60.0 80.0 100.0"
eq fm_ww_tau_clt_0 "$(elem $F ww_tau_clt 0)" 1.45
eq fm_ww_beta_clt_7 "$(elem $F ww_beta_clt 7)" 0.19
eq fm_ww_map_bins_7 "$(elem $F ww_map_bins 7)" 80
eq fm_ww_beta_map_0 "$(elem $F ww_beta_map 0)" 0.21
eq fm_inj_nl_mode "$(val $F inj_nl_mode)" "Ford (dual slope)"
eq fm_inj_nl_below "$(val $F inj_nl_below)" 1.500
eq fm_inj_ford_slope "$(val $F inj_ford_slope)" 3.562
eq fm_inj_ford_bp "$(val $F inj_ford_bp)" 6.270
eq fm_inj_poly1 "$(val $F inj_poly1)" -0.0500
eq fm_inj_poly2 "$(val $F inj_poly2)" 0.0010
eq fm_inj_poly7_clamped "$(val $F inj_poly7)" 3.2767
eq fm_wot_on "$(val $F wot_on)" on
eq fm_wot_tps "$(val $F wot_tps)" 85.0
eq fm_wot_time_last "$(elem $F wot_time 7)" 30.0
eq fm_wot_afr_last "$(elem $F wot_afr 7)" -2.00
eq fm_ve_idle_on "$(val $F ve_idle_on)" on
eq fm_ve_idle_rpm "$(arr $F ve_idle_rpm)" "600 800 1000 1200"
eq fm_ve_idle_first "$(elem $F ve_idle 0)" 40.0
eq fm_ve_idle_last "$(elem $F ve_idle 15)" 55.0
eq fm_crank_tps_on "$(val $F crank_tps_on)" on
eq fm_crank_tps_last "$(elem $F crank_tps 7)" 1.60
eq fm_baro_corr_on "$(val $F baro_corr_on)" on
eq fm_baro_corr_kpa "$(arr $F baro_corr_kpa)" "75 85 95 105"
eq fm_baro_corr_rpm "$(arr $F baro_corr_rpm)" "650 800 3750 7000"
eq fm_baro_corr_first "$(elem $F baro_corr 0)" 1.130
eq fm_baro_corr_last "$(elem $F baro_corr 15)" 0.982
report_has fm "$T/fm.rep" "wall-wetting fuel model (wwae\*): carried over and on"
report_has fm "$T/fm.rep" "inj_poly7: 5 -> 3.2767"
report_has fm "$T/fm.rep" "tune check accepts"
# the engine state machine off: rusEFI ignores the WOT enrichment, so cefi does too
sed 's/"enabled"<\/constant>/"disabled"<\/constant>/' $T/fm.msq > $T/fm2.msq
run $T/fm2.msq $T/fm2.out $T/fm2.rep
eq "fm2 status" "$rc" 0
eq fm2_wot_on "$(val $T/fm2.out wot_on)" off
eq fm2_ve_idle_on "$(val $T/fm2.out ve_idle_on)" off
eq fm2_baro_corr_on "$(val $T/fm2.out baro_corr_on)" on
# no barometric sensor: rusEFI ignores the baro table, so cefi does too
grep -v baroSensor_hwChannel $T/fm.msq > $T/fm3.msq
run $T/fm3.msq $T/fm3.out $T/fm3.rep
eq "fm3 status" "$rc" 0
eq fm3_baro_corr_on "$(val $T/fm3.out baro_corr_on)" off
report_has fm3 "$T/fm3.rep" "baroCorrTable: rusEFI applies it only with a barometric sensor"

# output to stdout, report to stderr
"$TOOL" $FIX - > $T/stdout.msq 2> $T/stdout.rep
eq "stdout status" "$?" 0
eq "stdout starts with xml" "$(head -c 5 $T/stdout.msq)" "<?xml"
report_has stdout "$T/stdout.rep" 'MAPPED'

# usage and file errors
"$TOOL" > /dev/null 2>&1
eq "no arguments" "$?" 64
"$TOOL" $FIX > /dev/null 2>&1
eq "one argument" "$?" 64
"$TOOL" --pullup 99 $FIX $T/x.msq > /dev/null 2>&1
eq "bad pullup" "$?" 64
"$TOOL" $T/does-not-exist.msq $T/x.msq > /dev/null 2>&1
eq "missing input" "$?" 1
"$TOOL" $FIX $T/no-such-dir/x.msq > /dev/null 2>&1
eq "unwritable output" "$?" 1

# 3.3 V pull-up changes the thermistor curve
"$TOOL" --pullup 3.3 $FIX $T/p33.msq > /dev/null 2>&1
eq "pullup 3.3 clt_mv at 20 C" "$(elem $T/p33.msq clt_mv 11)" 1.653

# ---------------------------------------------------------------- damaged input

BIN=$TOOL
if command -v gcc > /dev/null 2>&1; then
    # shellcheck disable=SC2086
    if gcc -std=c99 -g -O1 -fsanitize=address,undefined -fno-sanitize-recover=all -Isrc/core \
        tools/msq2cefi.c $CORE -o $SAN -lm 2> $T/san.log; then
        BIN=$SAN
    else
        echo "msq2cefi_test: sanitizer build failed, using the plain tool"
        cat $T/san.log
    fi
fi

# ---------------------------------------------------------------- MAP averaging and gears (step 4b)

printf '<msq><constant name="isMapAveragingEnabled">"disabled"</constant><constant name="measureMapOnlyInOneCylinder">"yes"</constant><constant name="mapMinBufferLength">4</constant><constant name="mapExpAverageAlpha">0.5</constant><constant cols="1" rows="8" name="map_samplingAngle">90 91 92 93 94 95 96 97</constant><constant name="totalGearsCount">3</constant><constant name="gearRatio1">3.5</constant><constant name="gearRatio2">2</constant><constant name="gearRatio3">1.3</constant><constant name="finalGearRatio">3.9</constant><constant name="gearDetectionUseOutputShaftSpeed">"Output Shaft Speed"</constant><constant name="clutchDownPin">"C13"</constant></msq>' > $T/s4b.msq
run $T/s4b.msq $T/s4b.out $T/s4b.rep
eq "step 4b status" "$rc" 0
eq "isMapAveragingEnabled" "$(val $T/s4b.out isMapAveragingEnabled)" disabled
eq "measureMapOnlyInOneCylinder" "$(val $T/s4b.out measureMapOnlyInOneCylinder)" yes
eq "mapMinBufferLength" "$(val $T/s4b.out mapMinBufferLength)" 4
eq "mapExpAverageAlpha" "$(val $T/s4b.out mapExpAverageAlpha)" 0.500
eq "map_samplingAngle" "$(elem $T/s4b.out map_samplingAngle 0)" 90.00
eq "totalGearsCount" "$(val $T/s4b.out totalGearsCount)" 3
eq "gearRatio (gearRatio1..3)" "$(arr $T/s4b.out gearRatio | cut -d' ' -f1-3)" "3.50 2.00 1.30"
eq "finalGearRatio" "$(val $T/s4b.out finalGearRatio)" 3.90
eq "gearDetectionUseOutputShaftSpeed" "$(val $T/s4b.out gearDetectionUseOutputShaftSpeed)" "Output Shaft Speed"
eq "clutchDownPin (assigned)" "$(val $T/s4b.out clutchDownPin)" "clutch switch"
report_has "gearRatio mapped" $T/s4b.rep "gearRatio3"

D=$T/damaged
mkdir -p $D
: > $D/empty.msq
printf 'not xml at all\n' > $D/text.msq
printf '<msq></msq>' > $D/noconst.msq
printf '<msq><constant name="veTable' > $D/cut-attr.msq
printf '<msq><constant name="veTable" rows="3" cols="3">1 2 3' > $D/cut-text.msq
printf '<msq><!-- never closed <constant name="a">1</constant>' > $D/cut-comment.msq
printf '<msq><![CDATA[ never closed <constant name="a">1</constant>' > $D/cut-cdata.msq
printf '<msq><constant name="a">1</constant><constant' > $D/cut-tag.msq
printf '<msq><constant name="a"><constant name="b">1</constant></constant></msq>' > $D/nested.msq
printf '<msq><constant name=a>1</constant><constant name="b" rows=>2</constant></msq>' > $D/noquote.msq
printf '<msq><constant name="veTable" rows="99999999999" cols="-1">1 2 3</constant></msq>' > $D/bigdims.msq
printf '<msq><constant name="veTable" rows="99999" cols="99999">1 2 3</constant></msq>' > $D/bigdims2.msq
printf '<msq><constant name="veTable" rows="2" cols="2">1 2 x 4</constant><constant name="veRpmBins" rows="2" cols="1">1 nan</constant></msq>' > $D/nonnum.msq
printf '<msq><constant name="a">&#99999999999;&bogus;&&#;&#x;&amp</constant></msq>' > $D/entity.msq
printf '<msq><constant name="veRpmBins" rows="2" cols="1">5 5</constant><constant name="veLoadBins" rows="2" cols="1">9 1</constant><constant name="veTable" rows="2" cols="2">1 2 3 4</constant></msq>' > $D/unsorted.msq
printf '<msq><constant name="veRpmBins" rows="1" cols="1">500</constant><constant name="veLoadBins" rows="1" cols="1">50</constant><constant name="veTable" rows="1" cols="1">80</constant></msq>' > $D/onepoint.msq
printf '<msq><constant name="cylindersCount">1e999</constant><constant name="displacement">-1e308</constant><constant name="rpmHardLimit">99999999999999999999</constant></msq>' > $D/huge.msq
printf '<msq><constant name="clt_tempC_1">1</constant><constant name="clt_tempC_2">1</constant><constant name="clt_tempC_3">1</constant><constant name="clt_resistance_1">5</constant><constant name="clt_resistance_2">5</constant><constant name="clt_resistance_3">5</constant><constant name="clt_bias_resistor">1</constant></msq>' > $D/thermdeg.msq
awk 'BEGIN { printf "<msq><constant name=\""; for (i = 0; i < 300000; i++) printf "a"; print "\">1</constant></msq>" }' > $D/longname.msq
awk 'BEGIN { for (i = 0; i < 200000; i++) printf "<"; print "" }' > $D/lt.msq
awk 'BEGIN { printf "<msq>"; for (i = 0; i < 30000; i++) printf "<constant name=\"c%d\">1</constant>", i; print "</msq>" }' > $D/many.msq
awk 'BEGIN { printf "<msq><constant name=\"veTable\" rows=\"300\" cols=\"300\">"; for (i = 0; i < 90000; i++) printf "%d ", i; print "</constant></msq>" }' > $D/bigtable.msq
head -c 20000 /dev/urandom > $D/random.msq 2> /dev/null
# the fixture cut at assorted places
for n in 1 9 60 400 1500 2500 4000 5200; do
    head -c $n $FIX > $D/trunc$n.msq
done
# the fixture with one byte after another replaced
sed 's/</\&/g' $FIX > $D/noangle.msq
sed 's/"/ /g' $FIX > $D/noquotes.msq
sed 's/>/ /g' $FIX > $D/nogt.msq

for f in $D/*.msq; do
    timeout 300 "$BIN" "$f" $T/dam.out > $T/dam.log 2>&1
    rc=$?
    case $rc in
        0|1|2) ok ;;
        *) bad "damaged input $(basename "$f"): status $rc"; tail -3 $T/dam.log ;;
    esac
done
for f in empty text noconst; do
    "$BIN" $D/$f.msq $T/dam.out > /dev/null 2>&1
    eq "no constants ($f)" "$?" 1
done
# the sanitizer build must also pass every fixture case above
for f in $FIX $T/other.msq $T/bad.msq $T/fo.msq $T/nan.msq; do
    "$BIN" "$f" $T/dam.out > $T/dam.log 2>&1
    rc=$?
    case $rc in
        0|2) ok ;;
        *) bad "$(basename "$f") under $(basename "$BIN"): status $rc"; tail -5 $T/dam.log ;;
    esac
done

echo "msq2cefi: $pass passed, $fail failed"
[ "$fail" -eq 0 ]
