#!/bin/sh
# captures_test.sh - rusEFI's real-engine trigger capture tests on cefi's trigger library
# (run by ./build.sh test).
#
# build/trigcap (tests/capture) replays the logic-analyzer captures of
# tests/fixtures/captures, copied from rusEFI unit_tests/tests/trigger/resources at 4185dc5,
# through ce_tdec the way rusEFI's unit tests replay them, and checks what those tests
# (unit_tests/tests/trigger/test_real_*.cpp) assert at the decoder level, with their values.
# `build/trigcap trace NAME` prints one scenario line by line, for a comparison with rusEFI.
cd "$(dirname "$0")/.." || exit 1

TOOL=build/trigcap
[ -x "$TOOL" ] || { echo "captures_test: $TOOL not built (./build.sh tools)" >&2; exit 1; }
"$TOOL" tests/fixtures/captures
