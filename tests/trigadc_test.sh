#!/bin/sh
# trigadc_test.sh - rusEFI's ADC trigger input test on cefi's detector (run by ./build.sh test).
#
# build/trigadc (tests/trigadc) replays a real VR sensor recording, tests/fixtures/trigadc/
# trigger_adc_real1.csv, copied from rusEFI unit_tests/tests/trigger/resources at 4185dc5,
# through ce_tadc the way rusEFI's unit_tests/tests/trigger/test_trigger_input_adc.cpp does,
# into the trigger path of tests/capture, and checks what that test asserts.
cd "$(dirname "$0")/.." || exit 1

TOOL=build/trigadc
[ -x "$TOOL" ] || { echo "trigadc_test: $TOOL not built (./build.sh tools)" >&2; exit 1; }
"$TOOL" tests/fixtures/trigadc
