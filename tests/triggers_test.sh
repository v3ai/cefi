#!/bin/sh
# triggers_test.sh - the trigger library against rusEFI (run by ./build.sh test).
#
# tests/fixtures/rusefi_triggers.txt is the file rusEFI's own unit test writes,
# unit_tests/tests/trigger/test_all_triggers.cpp, built from rusefi/rusefi 4185dc5 (the
# commit docs/PORTING.md names) and run with
#     cd unit_tests && make && build/rusefi_test --gtest_filter='*AllTriggers*'
# (all 103 trigger types passed). For each trigger type: the shape's settings, its sync
# point, the angle of every event from the sync point, and the gap ratio the decoder saw
# at each event while finding the sync point. It is kept byte for byte as rusEFI wrote it.
#
# build/trigdump writes the same file from cefi's translation (ce_tw, ce_tws_*, ce_tdec).
# They must be identical. A difference names the first trigger type that differs.
cd "$(dirname "$0")/.." || exit 1

TOOL=build/trigdump
FIX=tests/fixtures/rusefi_triggers.txt
OUT=build/triggers.txt

[ -x "$TOOL" ] || { echo "triggers_test: $TOOL not built (./build.sh tools)" >&2; exit 1; }
"$TOOL" > "$OUT" || { echo "FAIL triggers: $TOOL failed" >&2; exit 1; }
if cmp -s "$FIX" "$OUT"; then
    echo "triggers: $(grep -c '^TRIGGERTYPE' "$OUT") trigger types identical to rusEFI's"
    exit 0
fi
# the first difference, with its trigger type
line=$(cmp "$FIX" "$OUT" 2>/dev/null | sed -n 's/.* line \([0-9]*\).*/\1/p')
[ -n "$line" ] || line=$(($(wc -l < "$FIX") + 1))
type=$(head -n "$line" "$FIX" | grep '^TRIGGERTYPE' | tail -1)
echo "FAIL triggers: differs from rusEFI at line $line ($type)"
echo "  rusEFI: $(sed -n "${line}p" "$FIX")"
echo "  cefi:   $(sed -n "${line}p" "$OUT")"
exit 1
