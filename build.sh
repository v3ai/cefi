#!/bin/sh
# build.sh - the whole build. POSIX sh; needs only a C compiler.
#
#   ./build.sh fw        firmware for one board (arm-none-eabi-gcc), BOARD=name,
#                        default miata-ecus; boards are src/boards/<name>/board.h
#                        -> build/fw/<board>/cefi.elf .bin .hex. A board for another MCU
#                        family has a file src/boards/<name>/plat (src/plat/stm32f7: the
#                        STM32F76x/F77x, Cortex-M7; a second line "f746" there: the
#                        STM32F74x/F75x); the default platform is src/plat/stm32f4. QEMU has
#                        no F7 machine: an F7 image is checked by its own tables (f7check)
#   ./build.sh boards    firmware for every board
#   ./build.sh stim      the trigger stimulator firmware (STM32F407 Discovery), see
#                        docs/BENCH.md -> build/fw/stim/stim.elf .bin .hex
#   ./build.sh stimboot  boot the stim image in QEMU (netduinoplus2) and check it runs (the
#                        monitor dump is retried after 2, 8 and 20 s; STIMBOOT_WAIT=n: one dump after n s)
#   ./build.sh test      engine core + tests on this computer (cc), run them, then
#                        build the tools and run their tests (tests/msq2cefi_test.sh,
#                        tests/ini_test.sh: the .ini is current and every name in it exists;
#                        tests/triggers_test.sh: every trigger shape against rusEFI's;
#                        tests/captures_test.sh: rusEFI's real-engine capture tests)
#   ./build.sh strict    the universal-C check: core + tests under gcc and clang,
#                        -std=c89 c99 c11 c17 c2x, every warning an error
#   ./build.sh armtest   the same tests built for the Cortex-M4 and run in QEMU
#                        (qemu-system-arm, semihosting); the output digest must
#                        match the host run
#   ./build.sh armtest7  the same tests for the Cortex-M7 (the STM32F7 core, double-precision-
#                        capable FPv5 as on the F76x) on QEMU mps2-an500: QEMU has no STM32F7
#                        machine; the digest must match the host run
#   ./build.sh bench     instructions per trigger tooth (12 cyl COP/seq, 60-2, 8000 rpm;
#                        cefi's decoders against rusEFI's shapes) on the Cortex-M4 in
#                        QEMU (tools/bench.c)
#   ./build.sh ini       regenerate ini/cefi.ini and src/core/ce_cfg_gen.h from the tune layout (cc)
#   ./build.sh tools     host tools (cc): build/msq2cefi, the rusEFI .msq importer;
#                        build/trigdump, every trigger shape as rusEFI's triggers.txt;
#                        build/trigcap, rusEFI's trigger capture tests (tests/capture)
#   ./build.sh all       test, tools and their tests, strict, every board's fw, the stim
#                        fw and its QEMU boot, armtest, armtest7
#   ./build.sh clean
#
# Env: BENCH_OPT (optimisation flag for bench, default -O2), CC (host compiler, default cc), CROSS (default arm-none-eabi-), JOBS, BOARD,
# WBO_IMAGE (optional wideband controller binary to build in, see wbo_image below),
# LUA=0 (leave Lua scripting out of the host and Cortex-M4 tests; src/lua). Every firmware has Lua.
# If arm-none-eabi-gcc is not on PATH, the Arm GNU Toolchain unpacked under
# ~/.local/opt/arm-gnu-toolchain-*/ is used.
set -e
cd "$(dirname "$0")"

CC=${CC:-cc}
CROSS=${CROSS:-arm-none-eabi-}
WARN="-Wall -Wextra -pedantic-errors -Werror -Wconversion -Wsign-conversion -Wshadow \
-Wformat=2 -Wcast-align -Wstrict-prototypes -Wmissing-prototypes"
# the engine core and its tests: float rules of docs/PORTING.md (host tools may use double)
CWARN="$WARN -Wfloat-equal -Wdouble-promotion"
# no fused multiply-add anywhere: the host and the Cortex-M4 must round alike (docs/PORTING.md)
FPFLAGS="-ffp-contract=off"
BOARD=${BOARD:-miata-ecus}
# cam inputs the board wires (CE_BOARD_CAM_INPUTS): 1 (the cam channel) plus one per PIN_CAM2..4
cam_inputs() {
    n=1
    for k in 2 3 4; do
        grep -q "^#define PIN_CAM$k[[:space:]]" "src/boards/$1/board.h" && n=$k
    done
    # a cam input must have a real pin, the inputs must be contiguous (PIN_CAM3 needs
    # PIN_CAM2), and no two trigger/frequency inputs may share an EXTI line number: the
    # platform routes one port per line, and an input that lost its line would never see an
    # edge although the tune accepts it
    awk -v board="$1" '
        /^#define PIN_(CRANK|CAM|CAM2|CAM3|CAM4|VSS|FLEX)[ \t]/ {
            name = $2
            if ($0 !~ /\{[ \t]*GPIO[A-K][ \t]*,[ \t]*[0-9]+[ \t]*\}/) {
                if (name ~ /^PIN_CAM[234]$/) {
                    print "build.sh: board " board ": " name " is not a pin { GPIOx, n }" > "/dev/stderr"
                    bad = 1
                }
                next
            }
            line = $0
            sub(/.*,[ \t]*/, "", line)
            sub(/[ \t]*\}.*/, "", line)
            if (line in used) {
                print "build.sh: board " board ": " name " and " used[line] " share EXTI line " line > "/dev/stderr"
                bad = 1
            }
            used[line] = name
            have[name] = 1
        }
        END {
            if (have["PIN_CAM3"] && !have["PIN_CAM2"]) { print "build.sh: board " board ": PIN_CAM3 needs PIN_CAM2" > "/dev/stderr"; bad = 1 }
            if (have["PIN_CAM4"] && !have["PIN_CAM3"]) { print "build.sh: board " board ": PIN_CAM4 needs PIN_CAM3" > "/dev/stderr"; bad = 1 }
            exit bad
        }' "src/boards/$1/board.h" || exit 1
    echo $n
}
# the smart chips a board has (src/core/ce_chips.h): the board header's #define CE_CHIPS_N_TLE9104 / CE_CHIPS_HAVE_* lines
# as -D options for every firmware translation unit, so the core, the platform and the budget link size struct ce_chips
# alike (ce_chips.h also renames ce_chips_init by the configuration, so a mismatch fails to link). A board that defines
# none gets no option: the headers' default (every chip) is then the layout everywhere. One that defines some gets all
# five (the rest at the header's defaults).
chips_defs() {
    awk '
    function val(name) { return (name in v) ? v[name] : d[name] }
    BEGIN { d["CE_CHIPS_N_TLE9104"] = 4; d["CE_CHIPS_HAVE_TLE8888"] = 1; d["CE_CHIPS_HAVE_MC33810"] = 1
            d["CE_CHIPS_HAVE_L9779"] = 1; d["CE_CHIPS_HAVE_TLE6240"] = 1 }
    $1 == "#define" && ($2 in d) && $3 ~ /^[0-9]$/ { v[$2] = $3; any = 1 }
    END { if (any) for (n in d) printf " -D%s=%s", n, val(n) }' "src/boards/$1/board.h"
}
# the size of the Lua script page: a board with the RAM has rusEFI's LUA_SCRIPT_SIZE for it (board.h: #define
# BOARD_LUA_SIZE 48000), the others the default of ce_cfg.h. Prints nothing for the default.
lua_page() {
    awk '$1 == "#define" && $2 == "BOARD_LUA_SIZE" && $3 ~ /^[0-9]+$/ { print $3 }' "src/boards/$1/board.h"
}
CORE=$(ls src/core/*.c)
# the host tests run with all four cam inputs wired (a board with PIN_CAM2..4); the one-input rule
# is tested through ce_tcam_cfg.board_inputs and by the importer test (build/msq2cefi)
TESTDEF="-DCE_BOARD_CAM_INPUTS=4"
TESTS=$(ls tests/*.c)
# rusEFI's real-engine trigger capture tests (host program build/trigcap, stdio)
CAPTURE=$(ls tests/capture/*.c)

# Lua scripting (src/lua): the Lua 5.4 interpreter as standard C (src/lua/l*.c, built with
# its own warning set LWARN, see lua_objs) and cefi's runtime and bindings
# (src/lua/ce_lua*.c, built like the core). LUA=0 leaves it all out of the host tests and
# the Cortex-M4 test; the firmware always has it (the heap is what the linker script leaves).
LUA=${LUA:-1}
LUA_STD="-DLUA_USE_C89 -DLUA_USE_JUMPTABLE=0"
if [ "$LUA" = 1 ]; then
    LUAFLAGS="-DCE_LUA $LUA_STD -Isrc/lua"
    LUA_CE=$(ls src/lua/ce_lua*.c)
    LUA_LIB=$(ls src/lua/l*.c)
else
    LUAFLAGS=""
    LUA_CE=""
    LUA_LIB=""
fi
# the interpreter is C89 and pedantic, but not held to -Wconversion: it is not cefi's code
LWARN="-Wall -Wextra -pedantic-errors -Werror"

# lua_objs <compiler> <dir> <flags>: the interpreter's objects in <dir>
lua_objs() {
    mkdir -p "$2"
    rm -f "$2"/*.o
    for f in $LUA_LIB; do
        # shellcheck disable=SC2086
        $1 -std=c89 $LUA_STD $LWARN $FPFLAGS $3 -Isrc/lua -c "$f" -o "$2/$(basename "$f" .c).o"
    done
}

find_cross() {
    if command -v "${CROSS}gcc" >/dev/null 2>&1; then
        return 0
    fi
    for d in "$HOME"/.local/opt/arm-gnu-toolchain-*/bin; do
        if [ -x "$d/${CROSS}gcc" ]; then
            PATH="$d:$PATH"
            export PATH
            return 0
        fi
    done
    echo "build.sh: ${CROSS}gcc not found (install the Arm GNU Toolchain, see README)" >&2
    exit 1
}

# The generated constants header src/core/ce_cfg_gen.h (tools/mkini -h) is committed; it must be
# what the tune layout produces now. Regenerate it with ./build.sh ini.
gen_check() {
    mkdir -p build/host
    # shellcheck disable=SC2086
    $CC -std=c89 -O1 $WARN -Isrc/core tools/mkini.c $CORE -o build/host/mkini
    ./build/host/mkini -h > build/host/ce_cfg_gen.h
    if ! cmp -s build/host/ce_cfg_gen.h src/core/ce_cfg_gen.h; then
        echo "gen_check: src/core/ce_cfg_gen.h is stale; run ./build.sh ini and commit it" >&2
        exit 1
    fi
    echo "gen_check: src/core/ce_cfg_gen.h is current"
    sh tools/restart_lint.sh
}

host_test() {
    gen_check
    mkdir -p build/host
    LUAOBJ=
    if [ "$LUA" = 1 ]; then
        lua_objs "$CC" build/host/lua "-O2 -g"
        LUAOBJ=$(ls build/host/lua/*.o)
    fi
    # shellcheck disable=SC2086
    $CC -std=c89 -O2 -g $CWARN $FPFLAGS -Isrc/core $TESTDEF $LUAFLAGS $CORE $TESTS $LUA_CE $LUAOBJ -o build/host/cefi_test -lm
    # the exit status of the test binary must reach set -e (a pipe would hide it)
    st=0
    ./build/host/cefi_test > build/host/test.out 2>&1 || st=$?
    cat build/host/test.out
    [ $st = 0 ] || { echo "host_test: cefi_test exited with $st" >&2; exit 1; }
}

strict() {
    for c in gcc clang; do
        command -v $c >/dev/null 2>&1 || { echo "strict: $c not found, skipped"; continue; }
        for s in c89 c99 c11 c17 c2x; do
            # shellcheck disable=SC2086
            $c -std=$s $CWARN -Isrc/core $TESTDEF $LUAFLAGS -fsyntax-only $CORE $TESTS $LUA_CE
            # the interpreter: standard C under its own warning set (no -Wconversion)
            # shellcheck disable=SC2086
            [ -z "$LUA_LIB" ] || $c -std=$s $LUA_STD $LWARN -Isrc/lua -fsyntax-only $LUA_LIB
            # shellcheck disable=SC2086
            $c -std=$s $CWARN -Isrc/core -Itests/capture -fsyntax-only $CAPTURE tests/trigadc/trigadc.c
            printf '%s ' "$c/$s"
        done
    done
    echo
    # C95 headers and trigraphs, which -std=c89 does not reject (UNIVERSAL_C.md 13.5)
    if grep -nE '#[[:space:]]*include[[:space:]]*<(iso646|wchar|wctype)\.h>|\?\?[=(/)'"'"'<!>-]' \
        src/core/*.[ch] tests/*.[ch] tests/capture/*.[ch] tests/trigadc/*.c; then
        echo "strict: non-universal construct found" >&2
        exit 1
    fi
    # sanitizers on the host run
    if command -v gcc >/dev/null 2>&1; then
        mkdir -p build/host
        # the interpreter is not cefi's code: it divides by zero on purpose (Lua's float semantics), so it is built
        # without float-divide-by-zero; cefi's own code and tests have it
        LUASAN=
        if [ "$LUA" = 1 ]; then
            lua_objs gcc build/host/lua_san "-O1 -g -fsanitize=undefined,address -fno-sanitize-recover=all"
            LUASAN=$(ls build/host/lua_san/*.o)
        fi
        # shellcheck disable=SC2086
        gcc -std=c89 -O1 -g $FPFLAGS -fsanitize=undefined,float-divide-by-zero,address -fno-sanitize-recover=all \
            -Isrc/core $TESTDEF $LUAFLAGS $CORE $TESTS $LUA_CE $LUASAN -o build/host/cefi_test_san -lm
        st=0
        ./build/host/cefi_test_san > build/host/san.out 2>&1 || st=$?
        tail -2 build/host/san.out
        [ $st = 0 ] || { echo "strict: sanitizer run failed with $st" >&2; tail -20 build/host/san.out >&2; exit 1; }
        # shellcheck disable=SC2086
        gcc -std=c89 -O1 -g $FPFLAGS -fsanitize=undefined,float-divide-by-zero,address -fno-sanitize-recover=all \
            -Isrc/core -Itests/capture $CAPTURE $CORE -o build/host/trigcap_san
        ./build/host/trigcap_san
    fi
    echo "strict: ok"
}

ARMFLAGS="-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard $FPFLAGS \
-ffunction-sections -fdata-sections"
# the Cortex-M7 boards (src/boards/<name>/plat): the F76x/F77x have the double-precision-capable
# FPv5 (fpv5-d16, as rusEFI's stm32f7 hw_ports.mk builds them), the F74x/F75x only the single-
# precision one (fpv5-sp-d16). The core is single precision either way (UNIVERSAL_C.md); f7check
# refuses any double-precision instruction in an F7 image.
ARMFLAGS_M7="-mcpu=cortex-m7 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard $FPFLAGS \
-ffunction-sections -fdata-sections"
ARMFLAGS_M7D="-mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard $FPFLAGS \
-ffunction-sections -fdata-sections"

# The on-board wideband controller's firmware (a binary for its STM32F103, e.g. the
# rusEFI wideband project built for this board), linked in for the "flash wideband"
# button. A board that has one ships it as src/boards/<board>/wbo_f103.bin, checked
# against the sha256 in wbo_f103.txt; WBO_IMAGE=<file> builds another in, WBO_IMAGE=none
# none. Without an image the button answers "out of range".
wbo_image() {
    out=$FW/wbo_image.c
    if [ -z "${WBO_IMAGE:-}" ] && [ -f "src/boards/$BOARD/wbo_f103.bin" ]; then
        WBO_IMAGE=src/boards/$BOARD/wbo_f103.bin
        want=$(sed -n 's/^sha256: *//p' "src/boards/$BOARD/wbo_f103.txt")
        got=$(sha256sum "$WBO_IMAGE" 2>/dev/null || shasum -a 256 "$WBO_IMAGE")
        if [ "${got%% *}" != "$want" ]; then
            echo "build.sh: $WBO_IMAGE does not match the sha256 in wbo_f103.txt" >&2
            exit 1
        fi
    fi
    [ "${WBO_IMAGE:-}" = none ] && WBO_IMAGE=
    {
        echo '/* generated by build.sh */'
        if [ -n "${WBO_IMAGE:-}" ]; then
            if [ ! -f "$WBO_IMAGE" ]; then
                echo "build.sh: WBO_IMAGE=$WBO_IMAGE not found" >&2
                exit 1
            fi
            echo 'const unsigned char wbo_image[] = {'
            od -An -v -tu1 "$WBO_IMAGE" | sed 's/[0-9][0-9]*/&,/g'
            echo '};'
            echo "const unsigned long wbo_image_len = $(wc -c < "$WBO_IMAGE")u;"
        else
            echo 'const unsigned char wbo_image[1] = { 0 };'
            echo 'const unsigned long wbo_image_len = 0u;'
        fi
    } > "$out"
}

firmware() {
    find_cross
    [ -f "src/boards/$BOARD/board.h" ] || {
        echo "fw: no board '$BOARD' (boards: $(ls src/boards | tr '\n' ' '))" >&2
        exit 1
    }
    NCAM=$(cam_inputs "$BOARD") || exit 1
    CHIPSDEF=$(chips_defs "$BOARD")
    FW=build/fw/$BOARD
    rm -rf "$FW"
    mkdir -p "$FW"
    # the platform of the board: STM32F4 unless the board directory says otherwise
    # (a file "plat" holding the src/plat directory name, and on a second line the variant)
    PLATNAME=stm32f4
    [ -f "src/boards/$BOARD/plat" ] && PLATNAME=$(sed -n '1p' "src/boards/$BOARD/plat")
    PLAT=src/plat/$PLATNAME
    [ -d "$PLAT" ] || { echo "fw: board $BOARD wants platform '$PLATNAME', no $PLAT" >&2; exit 1; }
    ARMFLAGS_KEEP=$ARMFLAGS
    MCUDEF=
    LDSCRIPT=$PLAT/stm32f405vg.ld
    IRQS="EXTI0 EXTI1 EXTI2 EXTI3 EXTI4 EXTI9_5 EXTI15_10 TIM2 CAN1_RX0 CAN2_RX0"
    # the Lua heap the two linker regions must add up to (ce_lua_heap_min; docs/TUNE_LAYOUT.md, "RAM"):
    # 55296 for an 8270-byte script, the measured need of a full 8192-byte page 3
    LUAMIN=55296
    HEAPNAMES="SRAM CCM"
    if [ "$PLATNAME" = stm32f7 ]; then
        ARMFLAGS=$ARMFLAGS_M7D
        LDSCRIPT=$PLAT/stm32f767.ld
        # the STM32F74x/F75x (single-precision FPU, 320 KB RAM): the second line of plat
        if [ -f "src/boards/$BOARD/plat" ] && [ "$(sed -n '2p' "src/boards/$BOARD/plat")" = f746 ]; then
            ARMFLAGS=$ARMFLAGS_M7
            MCUDEF=-DSTM32F746xx
            LDSCRIPT=$PLAT/stm32f746.ld
        fi
        HEAPNAMES="SRAM DTCM"
    fi
    # the board's script page, for every unit of the firmware (and the .ini below); it needs more heap, about 4.77
    # bytes for each script byte beyond the 8 KB page (the measured 55296 for 8270 bytes is 15.5 KB + 4.77 a byte)
    LUAPAGE=$(lua_page "$BOARD")
    if [ -n "$LUAPAGE" ]; then
        ARMFLAGS="$ARMFLAGS -DCE_PAGE3_SIZE=$LUAPAGE"
        LUAMIN=$((LUAMIN + (LUAPAGE - 8192) * 477 / 100))
    fi
    # CE_CB_BUSES 2: the F405 has two CAN controllers (the bus layer's queue is 32 frames a bus, 896 bytes: a third bus is for boards that have one)
    # The core is universal C; the platform files are the isolated, chip-specific
    # part (UNIVERSAL_C.md section 11) and are built as C99 for the register
    # access idioms, still with every warning an error.
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c89 $ARMFLAGS -Os -g $CWARN -Isrc/core -I$PLAT -DCE_BOARD_RAM -DCE_CB_BUSES=2 -DCE_BOARD_CAM_INPUTS="$NCAM" $CHIPSDEF -c $CORE
    # Lua scripting is part of every firmware (rusEFI's is): the runtime like the core, the
    # interpreter with its own warning set; its heap is what the linker script leaves over
    # (stm32f405vg.ld: two regions, as rusEFI's lua_heap.cpp), the script is page 3.
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c89 $ARMFLAGS -Os -g $CWARN $LUA_STD -DCE_LUA -DCE_LUA_HALT -DCE_BOARD_RAM -DCE_CB_BUSES=2 -Isrc/core -I$PLAT -Isrc/lua \
        -c $(ls src/lua/ce_lua*.c)
    LUA_LIB=$(ls src/lua/l*.c)
    LUA_FWFLAGS="$LUA_STD -DCE_LUA -DCE_CB_BUSES=2 -Isrc/lua"
    lua_objs "${CROSS}gcc" "$FW/lua" "$ARMFLAGS -Os -g"
    LFW_LIB=$(ls "$FW"/lua/*.o)
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -g -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes \
        $MCUDEF -Isrc/core -I"src/boards/$BOARD" -I$PLAT $LUA_FWFLAGS $CHIPSDEF -c $PLAT/*.c src/plat/stm32common/main.c
    mv ./*.o "$FW"/
    # No libm in the core, the Lua runtime or the platform (docs/UNIVERSAL_C.md): only the interpreter's
    # own objects (the Lua math library, $FW/lua) may use it, which is why -lm is on the link line.
    lm=$(${CROSS}nm "$FW"/*.o | awk '$1 == "U" && $2 ~ /^(sin|cos|tan|asin|acos|atan|atan2|sinh|cosh|tanh|pow|exp|exp2|expm1|log|log2|log10|log1p|sqrt|cbrt|floor|ceil|round|trunc|fmod|fabs|hypot|ldexp|frexp|modf|__errno)f?$/ { print $2 }' | sort -u | tr '\n' ' ')
    if [ -n "$lm" ]; then
        echo "build.sh: libm in the core, the runtime or the platform: $lm" >&2
        exit 1
    fi
    wbo_image
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -c "$FW/wbo_image.c" -o "$FW/wbo_image.o"
    # shellcheck disable=SC2086
    ${CROSS}gcc $ARMFLAGS -nostartfiles --specs=nano.specs --specs=nosys.specs \
        -T "$LDSCRIPT" -Wl,--gc-sections -Wl,-Map="$FW/cefi.map" \
        -Wl,--defsym=ce_lua_heap_min=$LUAMIN \
        "$FW"/*.o $LFW_LIB -o "$FW/cefi.elf" -lm
    # The firmware has a fixed heap and no operating system: nothing may reach newlib's malloc
    # (an unbounded _sbrk heap that grows toward the stack) or its stdio, which float formatting
    # through printf would pull in.
    bad=$(${CROSS}nm "$FW/cefi.elf" | awk '$3 ~ /^(malloc|_malloc_r|free|_free_r|realloc|_sbrk|_sbrk_r|_write|_read|_dtoa_r|_vfprintf_r|_svfprintf_r|_printf_float)$/ { print $3 }' | tr '\n' ' ')
    if [ -n "$bad" ]; then
        echo "build.sh: the firmware links the C library's heap or stdio: $bad" >&2
        exit 1
    fi
    # The merged firmware must still link: link this one once more with the measured RAM of every
    # unmerged branch, and of every library no platform instances yet, as a stand-in (docs/TUNE_LAYOUT.md,
    # "RAM", has the table; the sizes are measured on the ARM build). It checks that, with everything merged, the
    # stack reserve and the margin still fit and the two Lua heap regions add up to the 55296 bytes
    # that an 8270-byte script needs (ce_lua_heap_min, stm32f405vg.ld). When a branch merges, its
    # real objects replace its stand-in: delete that branch's line, and not before. Lua is merged:
    # its runtime and heap regions are real in every link. The tune itself is real; sa_cfg_growth grows it to
    # CE_CFG_RAM_MAX, the most a tune may declare.
    mkdir -p "$FW/budget"
    cat > "$FW/budget/standin.c" <<'EOF'
#include "ce_cfg.h"
#include "ce_cfg2.h"
/* the smart chips: the board's (CE_CHIPS_* from its board.h, passed as -D by build.sh like the core and platform get them)
   or, for a board that declares none, a conservative upper bound: the largest reduced configuration, TLE8888 + MC33810 +
   TLE6240 (848 bytes), is at least as big as any single real F4 board's set (microRusEFI's TLE8888 472, four TLE9104
   808, an L9779 832). It is not a real board (rusEFI's Subaru EG33 is an F7 board with two MC33810, a TLE6240 and an
   MC33972). */
#ifndef CE_CHIPS_N_TLE9104
#define CE_CHIPS_N_TLE9104 0
#define CE_CHIPS_HAVE_TLE8888 1
#define CE_CHIPS_HAVE_MC33810 1
#define CE_CHIPS_HAVE_L9779 0
#define CE_CHIPS_HAVE_TLE6240 1
#endif
#include "ce_chips.h"
#include "ce_act.h"
#include "ce_igx.h"
#include "ce_boostx.h"
#include "ce_idlex.h"
#include "ce_vvtx.h"
#include "ce_ignidle_out.h"
#include "ce_fuelout.h"
#include "ce_etb.h"
#include "ce_thrm.h"
#include "ce_pt2001.h"
#include "ce_gdi.h"
#include "ce_hpfp.h"
#include "ce_logan.h"
#include "ce_tadc.h"
#include "ce_temu.h"
#include "ce_tcomp.h"
#include "ce_tscope.h"
#include "ce_wchart.h"
#include "ce_ts.h"
#include "ce_mlg.h"
#include "ce_sdm.h"
#include "ce_sdw.h"
#include "ce_wbsd.h"
#include "board_ram.h"
#define CCM __attribute__((section(".ccm"), aligned(8)))
/* the platform's cap on the tune (board_ram.h; the F405's is CE_CFG_RAM_MAX, the plan gives the F7/H7/AT32 24576) */
#ifndef CE_PLAT_CFG_RAM_MAX
#define CE_PLAT_CFG_RAM_MAX CE_CFG_RAM_MAX
#endif
/* the one tune (cfg, CE_RAM_CPU: the F405's CCM, the F7's and H7's DTCM) grown to the cap (the worst case a tune may declare) */
unsigned char sa_cfg_growth[CE_PLAT_CFG_RAM_MAX - sizeof(ce_cfg)] CE_RAM_CPU __attribute__((aligned(4)));
/* the libraries no platform instances yet: their real state objects, so each link measures them as they are now */
struct { ce_igx igx; ce_bx bx; ce_ix ix; ce_vx vx[4]; ce_vl vl[2]; ce_ignidle_out out; } sa_ignidle;
struct { ce_limp limp; ce_launch launch; ce_trq trq; ce_nos nos; ce_als als; ce_dfco dfco; ce_stft stft; ce_lmon lmon; ce_roll roll;
         ce_stage stage; ce_inj_model inj[2]; ce_injev ev[CE_MAXCYL]; } sa_fuel2;    /* ce_ltft and its trims are the platform's since step 8 */
struct { ce_accel accel; ce_fuelout out; ce_pmap pmap; ce_accel_cfg accel_view; ce_crank_cfg crank_view; ce_inj_cfg inj_view; } sa_transient;
struct { ce_etbs etbs; ce_etb_env env; ce_thr thr; ce_mfi mfi; } sa_etb;             /* its sensors are the sensor layer's since step 9a */
cea_rt sa_act;                              /* the actuator libraries' state (step 9d): the real object; a stand-in for the platform's cea_rt until the platform instances it and sets ce_engine.act */
ce_chips sa_chips;                          /* the board's smart chips, or the conservative bound above: the real object sized by the macros above (no firmware board declares chips yet) */
struct { ce_pt2001 pt; ce_gdi_status status; ce_hpfp hpfp; ce_gdi_out out; ce_gdi_comms comms; ce_gdi_tx tx; ce_gdi_lag lag; } sa_gdi;
struct { ce_logan logan; ce_tadc tadc; ce_temu temu; ce_tcomp tcomp; ce_tscope scope; } sa_trigio;
ce_wchart sa_sniffer;                       /* the engine sniffer (WAVE_LOGGING_SIZE 5000), a buffer of its own as on rusEFI's F4 */
/* the SD card as rusEFI's F4 has it, less the simple logger it replaces (`logger`, which is in the link): the manager with its
   file system, the writer of the one mode the card is in (sdLoggerMode: MLG, tooth log or DTC freeze frame; rusEFI shares them in a
   union too, mmc_card.cpp "resources"), and the wideband update from a file, which can run beside a log */
struct sd_all {
    ce_sdm sdm;
    ce_dtc_past past;                       /* the past codes it keeps in a file */
    union {
        struct { ce_sdw_log log; ce_mlg_rec rec; unsigned char buf[CE_SDW_PIECE]; } mlg;
        ce_sdw_tooth tooth;
        struct { ce_dtcm dtcm; ce_sdw_dtc w; } dtc;
    } writer;
    ce_wbsd wbsd;
};
unsigned char sa_sd[sizeof(struct sd_all) - sizeof(ce_log)];
/* steps 10a to 10c, integrated on their branches and not merged here: what each adds to the linked firmware (but for sa_xd), from its .elf
   against this base's (nm; docs/TUNE_LAYOUT.md, "RAM"). Each goes when its step merges. */
unsigned char sa_xd[4276];                  /* 10a: ce_extdev, the external devices: the size of the object, which no firmware instances there yet (its platform side, ce_xd_io, is not written and not counted) */
unsigned char sa_xd_ccm[180] CCM;           /* 10a: the tune's hold with 96 ranges 128, the sensor layer 52 */
unsigned char sa_blt[96];                   /* 10b: the wideband update over CAN */
unsigned char sa_tscan[sizeof(ce_ts) + 756 + 64 + 4];      /* 10b: TunerStudio over CAN (BOARD_TS_CAN, rusEFI's EFI_CAN_SERIAL, on wherever there is
                                                                  CAN): a protocol object, its ce_tscan 756, the buffer between them 64 + 4 */
unsigned char sa_console[4988];             /* 10b: the log of 32 lines 4928, errors 1048, dyno 280, other statics 4, less what its ce_con saves (2080 to 808) */
unsigned char sa_console_ccm[8] CCM;        /* 10b: in eng */
unsigned char sa_conn[1244];                /* 10c: the USB drives */
#ifdef SA_TS_UART1
unsigned char sa_uart[sizeof(ce_ts) + 932]; /* 10c: the TunerStudio UART: its channel (a protocol object and 416), the DMA ring 512, 4 */
unsigned char sa_uart_ccm[212] CCM;         /* 10c: the Bluetooth setup */
#endif
unsigned char sa_caches[3000];              /* the libraries' derived caches (computed values only, rule R4; the libraries' run-time state has its own rows) */
EOF
    KEEP=sa_cfg_growth,sa_ignidle,sa_fuel2,sa_transient,sa_etb
    KEEP=$KEEP,sa_act,sa_chips,sa_xd,sa_xd_ccm,sa_gdi,sa_trigio,sa_sniffer,sa_sd,sa_blt,sa_tscan,sa_console,sa_console_ccm,sa_conn,sa_caches
    # the boards that get the TunerStudio UART with step 10c (BOARD_TS_UART1 in their board.h there)
    SADEF=
    case $BOARD in proteus-f4*) SADEF=-DSA_TS_UART1; KEEP=$KEEP,sa_uart,sa_uart_ccm ;; esac
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os $MCUDEF -Isrc/core -I$PLAT $CHIPSDEF $SADEF -c "$FW/budget/standin.c" -o "$FW/budget/standin.o"
    U=
    for sym in $(echo "$KEEP" | tr , ' '); do U="$U -Wl,-u,$sym"; done
    # shellcheck disable=SC2086
    ${CROSS}gcc $ARMFLAGS -nostartfiles --specs=nano.specs --specs=nosys.specs \
        -T "$LDSCRIPT" -Wl,--gc-sections -Wl,--defsym=ce_lua_heap_min=$LUAMIN \
        -Wl,-Map="$FW/budget/budget.map" $U \
        "$FW"/*.o $LFW_LIB "$FW/budget/standin.o" -lm -o "$FW/budget/budget.elf" || {
        echo "build.sh: the merged firmware does not fit the RAM (docs/TUNE_LAYOUT.md, \"RAM\")" >&2
        exit 1
    }
    # what is left for Lua in the merged firmware (region 0: the F405's SRAM, the F7's SRAM1+2; region 1: the CCM, the DTCM)
    lh=$(${CROSS}nm "$FW/budget/budget.elf" | awk '
        $3 == "__lua_ram_base" { rb = strtonum("0x" $1) } $3 == "__lua_ram_end" { re = strtonum("0x" $1) }
        $3 == "__lua_ccm_base" { cb = strtonum("0x" $1) } $3 == "__lua_ccm_end" { ce = strtonum("0x" $1) }
        END { printf "%d %d", re - rb, ce - cb }' 2>/dev/null) || lh=
    [ -z "$lh" ] || echo "budget: Lua heap with every branch merged: ${HEAPNAMES% *} ${lh% *} + ${HEAPNAMES#* } ${lh#* } bytes (the least allowed: $LUAMIN)"
    # startup.c gives these handlers weak defaults (the stim firmware needs none of
    # them); the engine firmware must define each, or an edge would hang it there
    dh=$(${CROSS}nm "$FW/cefi.elf" | awk '$3 == "Default_Handler" { print $1 }')
    for h in $IRQS; do
        a=$(${CROSS}nm "$FW/cefi.elf" | awk -v n="${h}_IRQHandler" '$3 == n { print $1 }')
        if [ -z "$a" ] || [ "$a" = "$dh" ]; then
            echo "build.sh: ${h}_IRQHandler is not defined in the engine firmware" >&2
            exit 1
        fi
    done
    ${CROSS}objcopy -O binary "$FW/cefi.elf" "$FW/cefi.bin"
    ${CROSS}objcopy -O ihex "$FW/cefi.elf" "$FW/cefi.hex"
    ${CROSS}size "$FW/cefi.elf"
    # TunerStudio's file for a board whose script page has another size (ini/cefi.ini is every other board's):
    # the signature names the page sizes, so TunerStudio refuses the wrong one
    if [ -n "$LUAPAGE" ]; then
        mkini_tool
        ./build/host/mkini -l "$LUAPAGE" tools/cefi.ini.in > "$FW/cefi.ini"
    fi
    # QEMU has no STM32F7 machine, so for an F7 board check the image by its own tables
    if [ "$PLATNAME" = stm32f7 ]; then f7check; fi
    ARMFLAGS=$ARMFLAGS_KEEP
    echo "firmware: $FW/cefi.bin (board $BOARD, flash at 0x08000000)"
}

# The image of an STM32F7 board, read back from the .bin: the first words are the
# initial stack pointer (top of the linker script's RAM) and 125 vectors, each either
# 0 (reserved) or an odd (Thumb) address inside the 768 KB code area at 0x08000000, the
# Reset vector is Reset_Handler, and the binary fits that area (the tune sectors lie above
# it, flash_geom.h). The core, the Lua runtime and the platform are single precision: no
# double-precision FPU instruction (any .f64 mnemonic) and no call of the compiler's double
# helpers may be in their objects. Only the interpreter's own files ($FW/lua) and the C library's
# math behind them may use double, as on the F4 (docs/UNIVERSAL_C.md).
f7check() {
    est=$(${CROSS}nm "$FW/cefi.elf" | awk '$3 == "_estack" { print $1 }')
    rst=$(${CROSS}nm "$FW/cefi.elf" | awk '$3 == "Reset_Handler" { print $1 }')
    n=0
    bad=0
    for w in $(od -An -v -tx4 -w4 -N504 "$FW/cefi.bin"); do
        v=$((0x$w))
        if [ $n -eq 0 ]; then
            [ "$v" -eq $((0x$est)) ] || { echo "f7check: initial SP $w is not _estack $est" >&2; bad=1; }
        elif [ $n -eq 1 ]; then
            [ "$v" -eq $((0x$rst | 1)) ] || { echo "f7check: reset vector $w is not Reset_Handler" >&2; bad=1; }
        elif [ "$v" -ne 0 ]; then
            if [ $((v & 1)) -eq 0 ] || [ $((v & ~1)) -lt $((0x08000000)) ] ||
               [ $((v & ~1)) -ge $((0x08000000 + 768 * 1024)) ]; then
                echo "f7check: vector $n is $w" >&2
                bad=1
            fi
        fi
        n=$((n + 1))
    done
    [ $n -eq 126 ] || { echo "f7check: only $n vector words" >&2; bad=1; }
    [ "$(wc -c < "$FW/cefi.bin")" -le $((768 * 1024)) ] || { echo "f7check: image over 768 KB" >&2; bad=1; }
    if ${CROSS}objdump -d "$FW"/*.o | grep -qE '^[[:space:]]*[0-9a-f]+:.*[[:space:]]v[a-z0-9]*(\.[a-z0-9]+)*\.f64'; then
        echo "f7check: double-precision instructions in the core, the runtime or the platform" >&2
        bad=1
    fi
    dbl=$(${CROSS}nm "$FW"/*.o | awk '$1 == "U" && $2 ~ /^(__aeabi_[a-z]+2d|__aeabi_c?d[a-z0-9]+|__[a-z]+df[0-9]|__[a-z]+df)$/ { print $2 }' | sort -u | tr '\n' ' ')
    [ -z "$dbl" ] || { echo "f7check: double-precision helpers called by the core, the runtime or the platform: $dbl" >&2; bad=1; }
    [ $bad -eq 0 ] || exit 1
    echo "f7check: $n vectors, SP $est, reset $rst, image fits, no double precision in the core, the runtime and the platform"
}

# The trigger stimulator: portable pattern code from the core, plus the F4 start-up,
# clock and USB code shared with the engine firmware; its own main and board header.
stim() {
    find_cross
    FW=build/fw/stim
    PLAT=src/plat/stm32f4
    rm -rf "$FW"
    mkdir -p "$FW"
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c89 $ARMFLAGS -Os -g $CWARN -Isrc/core -c \
        src/core/ce_stim.c src/core/ce_math.c src/core/p_util.c
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -g -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes \
        -Isrc/core -Isrc/plat/stim -I$PLAT -DUSB_PRODUCT='"cefi trigger stimulator"' \
        -c $PLAT/startup.c $PLAT/clock.c $PLAT/usb.c src/plat/stim/main.c
    mv ./*.o "$FW"/
    # shellcheck disable=SC2086
    ${CROSS}gcc $ARMFLAGS -nostartfiles --specs=nano.specs --specs=nosys.specs \
        -T $PLAT/stm32f405vg.ld -Wl,--gc-sections -Wl,-Map="$FW/stim.map" \
        "$FW"/*.o -o "$FW/stim.elf"
    ${CROSS}objcopy -O binary "$FW/stim.elf" "$FW/stim.bin"
    ${CROSS}objcopy -O ihex "$FW/stim.elf" "$FW/stim.hex"
    ${CROSS}size "$FW/stim.elf"
    echo "stim: $FW/stim.bin (STM32F407 Discovery, flash at 0x08000000)"
}

# every board, each in its own run of this script: one that fails does not hide the others; boards_ok fails at the end
BOARDS_BAD=
all_boards() {
    for b in $(ls src/boards); do
        # shared pin-name headers (src/boards/hellen, shared) are not boards
        [ -f "src/boards/$b/board.h" ] || continue
        BOARD=$b sh "$0" fw || BOARDS_BAD="$BOARDS_BAD $b"
    done
}
boards_ok() {
    [ -z "$BOARDS_BAD" ] || { echo "build.sh: boards that failed:$BOARDS_BAD" >&2; exit 1; }
}

armtest() {
    find_cross
    command -v qemu-system-arm >/dev/null 2>&1 || { echo "armtest: qemu-system-arm not found" >&2; exit 1; }
    mkdir -p build/armtest
    LUAOBJ=
    if [ "$LUA" = 1 ]; then
        lua_objs "${CROSS}gcc" build/armtest/lua "$ARMFLAGS -O2 -g"
        LUAOBJ=$(ls build/armtest/lua/*.o)
    fi
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c89 $ARMFLAGS -O2 -g -Isrc/core $TESTDEF -Itests $LUAFLAGS \
        -nostartfiles --specs=rdimon.specs -T src/plat/qemu/mps2.ld \
        -DFUZZ_TUNES=20 src/plat/qemu/start.c $CORE $TESTS $LUA_CE $LUAOBJ -o build/armtest/cefi_test.elf -lm -lrdimon
    qemu-system-arm -M mps2-an386 -nographic -monitor none -serial none \
        -semihosting-config enable=on,target=native \
        -kernel build/armtest/cefi_test.elf | tee build/armtest/test.out
    [ -f build/host/test.out ] || host_test >/dev/null
    h=$(grep '^digest' build/host/test.out)
    a=$(grep '^digest' build/armtest/test.out)
    # a CHECK that fails only on the M4 does not change the digest: require 0 failed too
    # (the pass counts differ, FUZZ_TUNES differs)
    if ! grep -q ' 0 failed' build/armtest/test.out; then
        echo "armtest: the Cortex-M4 run has failed checks" >&2
        exit 1
    fi
    if [ "$h" = "$a" ]; then
        echo "armtest: Cortex-M4 output identical to the host ($a)"
    else
        echo "armtest: host '$h' differs from Cortex-M4 '$a'" >&2
        exit 1
    fi
}

# The same tests built for the Cortex-M7 of the STM32F7 (the double-precision-capable FPv5 of the
# F76x, as those boards are built) and run in QEMU's mps2-an500 (Cortex-M7). QEMU has no STM32F7
# machine, so this checks the core on the M7 instruction set and FPU, not the F7 peripherals:
# the digest must equal the host's, so the single-precision results are the same on that CPU.
armtest7() {
    find_cross
    command -v qemu-system-arm >/dev/null 2>&1 || { echo "armtest7: qemu-system-arm not found" >&2; exit 1; }
    mkdir -p build/armtest7
    LUAOBJ=
    if [ "$LUA" = 1 ]; then
        lua_objs "${CROSS}gcc" build/armtest7/lua "$ARMFLAGS_M7D -O2 -g"
        LUAOBJ=$(ls build/armtest7/lua/*.o)
    fi
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c89 $ARMFLAGS_M7D -O2 -g -Isrc/core $TESTDEF -Itests $LUAFLAGS \
        -nostartfiles --specs=rdimon.specs -T src/plat/qemu/mps2.ld -Wl,--defsym=ce_psram=0x60000000 \
        -DFUZZ_TUNES=20 src/plat/qemu/start.c $CORE $TESTS $LUA_CE $LUAOBJ -o build/armtest7/cefi_test.elf -lm -lrdimon
    qemu-system-arm -M mps2-an500 -nographic -monitor none -serial none \
        -semihosting-config enable=on,target=native \
        -kernel build/armtest7/cefi_test.elf | tee build/armtest7/test.out
    [ -f build/host/test.out ] || host_test >/dev/null
    h=$(grep '^digest' build/host/test.out)
    a=$(grep '^digest' build/armtest7/test.out)
    # a CHECK that fails only on the M7 does not change the digest: require 0 failed too
    if ! grep -q ' 0 failed' build/armtest7/test.out; then
        echo "armtest7: the Cortex-M7 run has failed checks" >&2
        exit 1
    fi
    if [ "$h" = "$a" ]; then
        echo "armtest7: Cortex-M7 output identical to the host ($a)"
    else
        echo "armtest7: host '$h' differs from Cortex-M7 '$a'" >&2
        exit 1
    fi
}

bench() {
    find_cross
    command -v qemu-system-arm >/dev/null 2>&1 || { echo "bench: qemu-system-arm not found" >&2; exit 1; }
    mkdir -p build/bench
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c99 $ARMFLAGS ${BENCH_OPT:--O2} -g -Isrc/core \
        -nostartfiles --specs=rdimon.specs -T src/plat/qemu/mps2.ld \
        src/plat/qemu/start.c $CORE tools/bench.c -o build/bench/bench.elf -lrdimon
    # -icount shift=0: one instruction is one nanosecond of virtual time
    qemu-system-arm -M mps2-an386 -nographic -monitor none -serial none -icount shift=0 \
        -semihosting-config enable=on,target=native \
        -kernel build/bench/bench.elf
}

# Boot the stim image on QEMU's STM32F405 machine (netduinoplus2) and read it back through
# the monitor: the player's state was initialised (main ran past start-up and the clock)
# and the CPU is inside main, not in the fault handler. QEMU forces the no-crystal path,
# so USB and the commands cannot be tried, and it does not model GPIO or the timer
# compare interrupt, so no edges can be seen: see docs/BENCH.md.
# The monitor dump is taken after 2 s and, until the player state shows in it, again after 8 s and 20 s
# (a new QEMU run each). STIMBOOT_WAIT=n means a single dump after n s (raise it on a loaded machine).
stimboot() {
    find_cross
    command -v qemu-system-arm >/dev/null 2>&1 || { echo "stimboot: qemu-system-arm not found" >&2; exit 1; }
    [ -f build/fw/stim/stim.elf ] || stim
    elf=build/fw/stim/stim.elf
    st=$(${CROSS}nm $elf | awk '$3 == "st" { print $1 }')
    lo=$(${CROSS}nm $elf | awk '$3 == "main" { print $1 }')
    hi=$(${CROSS}nm $elf | awk '$3 == "Default_Handler" { print $1 }')
    # How long the image needs to start depends on the machine's load: the monitor dump is taken
    # after 2 s, and again after 8 s and 20 s (a new QEMU run each) until the player state
    # (0x312d3633) is in it. STIMBOOT_WAIT=n overrides: one dump after n seconds.
    for w in ${STIMBOOT_WAIT:-2 8 20}; do
        out=$( (sleep "$w"; echo "xp /32wx 0x$st"; echo "info registers"; echo quit) |
            timeout 60 qemu-system-arm -M netduinoplus2 -kernel $elf -nographic -serial none \
                -monitor stdio 2>&1 | sed 's/\x1b\[[0-9;]*[A-Za-z]//g' ) || true
        if echo "$out" | grep -aq '0x312d3633'; then
            break
        fi
        echo "stimboot: player state not there after ${w} s" >&2
    done
    echo "$out" | grep -a '^0000' | tail -8
    echo "$out" | grep -aq '0x312d3633' || { echo "stimboot: player state not initialised" >&2; exit 1; }
    echo "$out" | grep -aq '0x00001770' || { echo "stimboot: default rpm missing" >&2; exit 1; }
    pc=$(echo "$out" | grep -ao 'R15=[0-9a-f]*' | head -1 | cut -d= -f2)
    [ -n "$pc" ] || { echo "stimboot: no register dump" >&2; exit 1; }
    if [ $((0x$pc)) -ge $((0x$lo & ~1)) ] && [ $((0x$pc)) -lt $((0x$hi)) ]; then
        echo "stimboot: stim image running in main (pc $pc), player initialised"
    else
        echo "stimboot: pc $pc outside main ($lo..$hi)" >&2
        exit 1
    fi
}

# tools/mkini.c, compiled once a run
mkini_tool() {
    [ -n "${MKINI_DONE:-}" ] && return 0
    mkdir -p build/host
    # shellcheck disable=SC2086
    $CC -std=c89 -O1 $WARN -Isrc/core tools/mkini.c $CORE \
        -o build/host/mkini
    MKINI_DONE=1
}

ini() {
    mkdir -p build/host ini
    mkini_tool
    ./build/host/mkini tools/cefi.ini.in > ini/cefi.ini
    ./build/host/mkini -h > src/core/ce_cfg_gen.h
    echo "ini: ini/cefi.ini src/core/ce_cfg_gen.h"
}

tools() {
    NCAM=$(cam_inputs "$BOARD") || exit 1
    LUAPAGE=$(lua_page "$BOARD")
    mkdir -p build
    # C99 host tool: standard library only, plus the tune layout from the core
    # shellcheck disable=SC2086
    $CC -std=c99 -O2 -g $WARN -Isrc/core ${LUAPAGE:+-DCE_PAGE3_SIZE=$LUAPAGE} -DCE_BOARD_CAM_INPUTS="$NCAM" tools/msq2cefi.c $CORE -o build/msq2cefi -lm
    # the same for a board with all four cam inputs (the test of the importer's cam 2-4 path)
    # shellcheck disable=SC2086
    $CC -std=c99 -O2 -g $WARN -Isrc/core -DCE_BOARD_CAM_INPUTS=4 tools/msq2cefi.c $CORE -o build/msq2cefi_4cam -lm
    # the trigger library's output in the format of rusEFI's triggers.txt (core float rules)
    # shellcheck disable=SC2086
    $CC -std=c89 -O2 -g $CWARN $FPFLAGS -Isrc/core tools/trigdump.c $CORE -o build/trigdump
    # rusEFI's trigger capture tests on cefi's trigger library (core float rules)
    # shellcheck disable=SC2086
    $CC -std=c89 -O2 -g $CWARN $FPFLAGS -Isrc/core -Itests/capture $CAPTURE $CORE -o build/trigcap
    # rusEFI's ADC trigger input test (the detector, the trigger path of tests/capture)
    # shellcheck disable=SC2086
    $CC -std=c89 -O2 -g $CWARN $FPFLAGS -Isrc/core -Itests/capture tests/trigadc/trigadc.c \
        tests/capture/cap.c $CORE -o build/trigadc
    echo "tools: build/msq2cefi build/trigdump build/trigcap build/trigadc"
}

tools_test() {
    tools
    CC=$CC sh tests/msq2cefi_test.sh
    CC=$CC sh tests/ini_test.sh
    sh tests/triggers_test.sh
    sh tests/captures_test.sh
    sh tests/trigadc_test.sh
}

case ${1:-fw} in
    fw)      firmware ;;
    boards)  all_boards; boards_ok ;;
    stim)    stim ;;
    stimboot) stimboot ;;
    test)    host_test; tools_test ;;
    strict)  strict ;;
    armtest) armtest ;;
    armtest7) armtest7 ;;
    bench)   bench ;;
    ini)     ini ;;
    tools)   tools ;;
    all)     host_test; tools_test; strict; all_boards; stim; stimboot; armtest; armtest7; boards_ok ;;
    clean)   rm -rf build ;;
    *)       sed -n '2,38p' "$0"; exit 1 ;;
esac
