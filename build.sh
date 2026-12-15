#!/bin/sh
# build.sh - the whole build. POSIX sh; needs only a C compiler.
#
#   ./build.sh fw        firmware for one board (arm-none-eabi-gcc), BOARD=name,
#                        default miata-ecus; boards are src/boards/<name>/board.h
#                        -> build/fw/<board>/cefi.elf .bin .hex. A board for another MCU
#                        family has a file src/boards/<name>/plat: src/plat/stm32f7 (the
#                        STM32F76x/F77x, Cortex-M7; a second line "f746" there: the
#                        STM32F74x/F75x), src/plat/stm32h7 (the STM32H743, Cortex-M7; a second
#                        line "h723" there: the STM32H723) or src/plat/at32f435 (the Artery
#                        AT32F435/437); the default platform is src/plat/stm32f4. QEMU has no F7
#                        or H7 machine: an F7 image is checked by its own tables (f7check). The
#                        vector table and the size of an F4 or AT32 image are checked (tools/vtcheck.c)
#   ./build.sh boards    firmware for every board
#   BLT=1 ./build.sh fw  the same firmware linked behind the bootloader (from 0x08008000, H7 0x08020000,
#                        signed with its size and CRC): build/fw/<board>-blt/cefi.bin
#   ./build.sh blt       the OpenBLT-protocol bootloader (USB and CAN, src/plat/blt) for one
#                        board, the application behind it, the two joined for a first
#                        flash (build/fw/<board>-blt/cefi_full.bin) -> build/fw/blt-<board>/
#   ./build.sh bltboot   boot that in QEMU (netduinoplus2): the bootloader checks the
#                        application and jumps to it; stays when asked or when the image is bad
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
#   ./build.sh ethcheck  compile the Ethernet link (BOARD_ETH, eth.c) that no board uses yet
#   ./build.sh uart2check compile the secondary TunerStudio UART (BOARD_TS_UART2) that no board uses yet
#   ./build.sh wificheck compile the WiFi module SPI glue (BOARD_WIFI_SPI, winc.c), unused too
#   ./build.sh ini       regenerate ini/cefi.ini and src/core/ce_cfg_gen.h from the tune layout (cc)
#   ./build.sh tools     host tools (cc): build/msq2cefi, the rusEFI .msq importer;
#                        build/trigdump, every trigger shape as rusEFI's triggers.txt;
#                        build/trigcap, rusEFI's trigger capture tests (tests/capture)
#   ./build.sh all       test, tools and their tests, strict, every board's fw, the checks of the
#                        links no board uses yet (ethcheck, uart2check, wificheck), the stim
#                        fw and its QEMU boot, the bootloader with the application behind it and
#                        their QEMU boot (an F4 board's; an F7, an H7 and an AT32 board's bootloader
#                        and application are linked and checked by their tables), armtest, armtest7
#   ./build.sh clean
#
# Env: STIMBOOT_WAIT, BLTBOOT_WAIT (seconds the QEMU boot checks wait: raise on a loaded machine)
# Env: BENCH_OPT (optimisation flag for bench, default -O2), CC (host compiler, default cc), CROSS (default arm-none-eabi-), JOBS, BOARD,
# WBO_IMAGE (optional wideband controller binary to build in, see wbo_image below), WBO_CAN_IMAGE (the wideband controller's image for the update over CAN),
# BLT=1 (fw: link behind the bootloader), FW_DEFS (fw: more -D flags for the platform files, e.g. -DBOARD_ETH),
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
# the F4's console (ce_con.h, ce_logc.h): a pool of 32 text lines (rusEFI 64) and 48 commands. Every file that
# sees the structures gets them: the core and the platform. The F7 and the H7 have the RAM for the core's own sizes: 64 lines
# (rusEFI's EFI_LOG_LINE_BUFFER_COUNT) and 128 commands
CONDEF="-DCE_LOGC_LINES=32 -DCE_CON_MAX_ACTIONS=48"
CONDEF_F7=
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
# precision one (fpv5-sp-d16), and the STM32H7 boards are built with the single-precision one as
# well (the double-precision unit is not used). The core is single precision either way (UNIVERSAL_C.md); f7check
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
    # the wideband controller's image for the update over CAN (its CAN bootloader takes the
    # application only, no bootloader: rusEFI's build_wideband_noboot): WBO_CAN_IMAGE=<file>
    out=$FW/wbo_can_image.c
    {
        echo '/* generated by build.sh */'
        if [ -n "${WBO_CAN_IMAGE:-}" ]; then
            if [ ! -f "$WBO_CAN_IMAGE" ]; then
                echo "build.sh: WBO_CAN_IMAGE=$WBO_CAN_IMAGE not found" >&2
                exit 1
            fi
            echo 'const unsigned char wbo_can_image[] = {'
            od -An -v -tu1 "$WBO_CAN_IMAGE" | sed 's/[0-9][0-9]*/&,/g'
            echo '};'
            echo "const unsigned long wbo_can_image_len = $(wc -c < "$WBO_CAN_IMAGE")u;"
        else
            echo 'const unsigned char wbo_can_image[1] = { 0 };'
            echo 'const unsigned long wbo_can_image_len = 0u;'
        fi
    } > "$out"
}

# The TunerStudio .ini (ini/cefi.ini, or the board's own: $1), packed sector by sector, as a C array built in for the USB
# drive (ce_rdisk serves it as a read-only FAT volume and unpacks with ce_secz). Packing needs
# the host compiler, as the .ini generator does: tools/mksecz.c.
ini_image() {
    mkdir -p build/host
    $CC -std=c99 -O1 -Isrc/core tools/mksecz.c src/core/ce_secz.c src/core/ce_math.c \
        src/core/p_util.c -o build/host/mksecz
    ./build/host/mksecz -c ini_image "${1:-ini/cefi.ini}" "$FW/ini_image.c"
}

firmware() {
    find_cross
    [ -f "src/boards/$BOARD/board.h" ] || {
        echo "fw: no board '$BOARD' (boards: $(ls src/boards | tr '\n' ' '))" >&2
        exit 1
    }
    NCAM=$(cam_inputs "$BOARD") || exit 1
    FW=build/fw/$BOARD
    # the platform of the board: STM32F4 unless the board directory says otherwise
    # (a file "plat" holding the src/plat directory name, and on a second line the variant)
    PLATNAME=stm32f4
    [ -f "src/boards/$BOARD/plat" ] && PLATNAME=$(sed -n '1p' "src/boards/$BOARD/plat")
    PLAT=src/plat/$PLATNAME
    [ -d "$PLAT" ] || { echo "fw: board $BOARD wants platform '$PLATNAME', no $PLAT" >&2; exit 1; }
    ARMFLAGS_KEEP=$ARMFLAGS
    MCUDEF=
    LDSCRIPT=$PLAT/stm32f405vg.ld
    BLTMCU=f4
    BLTBASE=0x08008000              # the application behind the bootloader (its 32 KB; 128 KB on the H7)
    IRQS="EXTI0 EXTI1 EXTI2 EXTI3 EXTI4 EXTI9_5 EXTI15_10 TIM2 CAN1_RX0 CAN2_RX0"
    # the Lua heap the two linker regions must add up to (ce_lua_heap_min; docs/TUNE_LAYOUT.md, "RAM"):
    # 55296 for an 8270-byte script, the measured need of a full 8192-byte page 3
    LUAMIN=55296
    HEAPNAMES="SRAM CCM"
    PLATCON=$CONDEF
    if [ "$PLATNAME" = stm32f7 ]; then
        ARMFLAGS=$ARMFLAGS_M7D
        LDSCRIPT=$PLAT/stm32f767.ld
        BLTMCU=f7
        # the STM32F74x/F75x (single-precision FPU, 320 KB RAM): the second line of plat
        if [ -f "src/boards/$BOARD/plat" ] && [ "$(sed -n '2p' "src/boards/$BOARD/plat")" = f746 ]; then
            ARMFLAGS=$ARMFLAGS_M7
            MCUDEF=-DSTM32F746xx
            LDSCRIPT=$PLAT/stm32f746.ld
        fi
        HEAPNAMES="SRAM DTCM"
        PLATCON=$CONDEF_F7
    fi
    if [ "$PLATNAME" = stm32h7 ]; then
        ARMFLAGS=$ARMFLAGS_M7
        LDSCRIPT=$PLAT/stm32h743.ld
        BLTMCU=h7
        # the STM32H723 (one 1 MB flash bank, other USB and RAM): the second line of plat
        if [ -f "src/boards/$BOARD/plat" ] && [ "$(sed -n '2p' "src/boards/$BOARD/plat")" = h723 ]; then
            MCUDEF=-DSTM32H723xx
            LDSCRIPT=$PLAT/stm32h723.ld
        fi
        BLTBASE=0x08020000
        IRQS="EXTI0 EXTI1 EXTI2 EXTI3 EXTI4 EXTI9_5 EXTI15_10 TIM2 FDCAN1_IT0 FDCAN2_IT0"
        HEAPNAMES="AXI DTCM"
        PLATCON=$CONDEF_F7
    fi
    # the image check (tools/vtcheck.c) on the F4 and the AT32: the vector table's interrupts (startup.c), the top
    # of the RAM from 0x20000000, and the code area, which ends where the tune's flash sectors start (the F4: 10 and 11)
    NVEC=
    RAMTOP=
    LIMIT=
    LDFLAGS_PLAT=
    if [ "$PLATNAME" = stm32f4 ] || [ "$PLATNAME" = at32f435 ]; then
        mkdir -p build
        # shellcheck disable=SC2086
        $CC -std=c89 -O1 $WARN -Isrc/core tools/vtcheck.c src/core/ce_at32.c -o build/vtcheck
        NVEC=82
        RAMTOP=131072
        LIMIT=786432
    fi
    if [ "$PLATNAME" = at32f435 ]; then
        LDSCRIPT=$PLAT/at32f435.ld
        HEAPNAMES="SRAM gap"             # region 1: the SRAM a build behind the bootloader skips below .noinit (at32f435.ld)
        IRQS="$IRQS DMA2_Channel1"
        NVEC=115
        RAMTOP=393216
        PLATCON=$CONDEF_F7               # 384 KB of SRAM: the console as on the F7 and H7 (rusEFI's 64 lines)
        # the tune is the last 2 x 128 KB of the part's flash, BOARD_FLASH_KB in board.h
        kb=$(printf '#include "board.h"\nBOARD_FLASH_KB\n' | $CC -E -P -I"src/boards/$BOARD" - | tail -1 | tr -dc '0-9')
        [ -n "$kb" ] || { echo "fw: board $BOARD has no BOARD_FLASH_KB" >&2; exit 1; }
        LIMIT=$(./build/vtcheck limit "$kb" 262144)
        LDFLAGS_PLAT="-Wl,--defsym=__code_limit=$LIMIT"
        BLTMCU=at32
    fi
    CHIPSDEF="$(chips_defs "$BOARD") $PLATCON"
    # the board's script page, for every unit of the firmware (and the .ini below); it needs more heap, about 4.77
    # bytes for each script byte beyond the 8 KB page (the measured 55296 for 8270 bytes is 15.5 KB + 4.77 a byte)
    LUAPAGE=$(lua_page "$BOARD")
    if [ -n "$LUAPAGE" ]; then
        ARMFLAGS="$ARMFLAGS -DCE_PAGE3_SIZE=$LUAPAGE"
        LUAMIN=$((LUAMIN + (LUAPAGE - 8192) * 477 / 100))
    fi
    # the platform's files and the shared main loop; the F4's shared.c only behind the bootloader
    PLATSRC="$(ls $PLAT/*.c | grep -v /shared.c$) src/plat/stm32common/main.c"
    BLTDEF=
    BLTLD=
    if [ "${BLT:-}" = 1 ]; then
        # behind the bootloader: linked at its end, with the RAM it shares (the F4's shared.c, the other MCUs'
        # src/plat/blt/blt_shared.c)
        FW=build/fw/$BOARD-blt
        if [ "$BLTMCU" = f4 ]; then
            PLATSRC="$PLATSRC $PLAT/shared.c"
        else
            PLATSRC="$PLATSRC src/plat/blt/blt_shared.c"
        fi
        BLTDEF="-DCE_BLT_APP=1 -Isrc/plat/blt"
        BLTLD=-Wl,--defsym=HAS_BOOTLOADER=1
    fi
    rm -rf "$FW"
    mkdir -p "$FW"
    # CE_CB_BUSES 2: the F405 has two CAN controllers, the H743 two FDCANs, the AT32F435 two (the bus layer's queue is 32 frames a bus, 896 bytes: a third bus is for boards that have one)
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
        $MCUDEF $BLTDEF -Isrc/core -I"src/boards/$BOARD" -I$PLAT $LUA_FWFLAGS $CHIPSDEF ${FW_DEFS:-} -c $PLATSRC
    mv ./*.o "$FW"/
    # TunerStudio over CAN: no board sets BOARD_TS_CAN yet, so compile that path of main.c once
    # (with and without the bootloader) to keep it building; the objects are not linked
    for d in "" -DCE_BLT_APP=1; do
        # shellcheck disable=SC2086
        ${CROSS}gcc -std=c99 $ARMFLAGS -Os -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes \
            $MCUDEF $d -DBOARD_TS_CAN=1 -Isrc/core -Isrc/plat/blt -I"src/boards/$BOARD" -I$PLAT $LUA_FWFLAGS $CHIPSDEF \
            -c src/plat/stm32common/main.c -o "$FW/tscan_check.chk"
    done
    rm -f "$FW/tscan_check.chk"
    # No libm in the core, the Lua runtime or the platform (docs/UNIVERSAL_C.md): only the interpreter's
    # own objects (the Lua math library, $FW/lua) may use it, which is why -lm is on the link line.
    lm=$(${CROSS}nm "$FW"/*.o | awk '$1 == "U" && $2 ~ /^(sin|cos|tan|asin|acos|atan|atan2|sinh|cosh|tanh|pow|exp|exp2|expm1|log|log2|log10|log1p|sqrt|cbrt|floor|ceil|round|trunc|fmod|fabs|hypot|ldexp|frexp|modf|__errno)f?$/ { print $2 }' | sort -u | tr '\n' ' ')
    if [ -n "$lm" ]; then
        echo "build.sh: libm in the core, the runtime or the platform: $lm" >&2
        exit 1
    fi
    wbo_image
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -c "$FW/wbo_image.c" -o "$FW/wbo_image.o"
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -c "$FW/wbo_can_image.c" -o "$FW/wbo_can_image.o"
    # TunerStudio's file for a board whose script page has another size (ini/cefi.ini is every other board's):
    # the signature names the page sizes, so TunerStudio refuses the wrong one. It is the one on the USB drive.
    INI=ini/cefi.ini
    if [ -n "$LUAPAGE" ]; then
        mkini_tool
        ./build/host/mkini -l "$LUAPAGE" tools/cefi.ini.in > "$FW/cefi.ini"
        INI=$FW/cefi.ini
    fi
    ini_image "$INI"
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -c "$FW/ini_image.c" -o "$FW/ini_image.o"
    # shellcheck disable=SC2086
    ${CROSS}gcc $ARMFLAGS -nostartfiles --specs=nano.specs --specs=nosys.specs \
        -T "$LDSCRIPT" $BLTLD -Wl,--gc-sections -Wl,-Map="$FW/cefi.map" \
        -Wl,--defsym=ce_lua_heap_min=$LUAMIN $LDFLAGS_PLAT \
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
    # stack reserve and the margin still fit and the two Lua heap regions add up to ce_lua_heap_min: the 55296 bytes
    # that an 8270-byte script needs, more for a board with a bigger script page (LUAMIN above). When a branch merges, its
    # real objects replace its stand-in: delete that branch's line, and not before. Lua is merged:
    # its runtime and heap regions are real in every link, and so are the smart chips on the boards
    # that have them (the platform's chips.c). The tune itself is real; sa_cfg_growth grows it to
    # CE_CFG_RAM_MAX, the most a tune may declare.
    mkdir -p "$FW/budget"
    cat > "$FW/budget/standin.c" <<'EOF'
#include "ce_cfg.h"
#include "ce_cfg2.h"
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
#include "ce_tscan.h"
#include "ce_mlg.h"
#include "ce_sdm.h"
#include "ce_sdw.h"
#include "ce_wbsd.h"
#include "ce_extdev.h"
#include "board_ram.h"
#define CCM __attribute__((section(".ccm"), aligned(8)))
/* the platform's cap on the tune (board_ram.h; the F405's is CE_CFG_RAM_MAX, the plan gives the F7/H7/AT32 24576) */
#ifndef CE_PLAT_CFG_RAM_MAX
#define CE_PLAT_CFG_RAM_MAX CE_CFG_RAM_MAX
#endif
/* the one tune (cfg, CE_RAM_CPU: the F405's CCM, the F7's and H7's DTCM, the AT32's SRAM) grown to the cap (the worst case a tune may declare) */
unsigned char sa_cfg_growth[CE_PLAT_CFG_RAM_MAX - sizeof(ce_cfg)] CE_RAM_CPU __attribute__((aligned(4)));
/* the libraries no platform instances yet: their real state objects, so each link measures them as they are now */
struct { ce_igx igx; ce_bx bx; ce_ix ix; ce_vx vx[4]; ce_vl vl[2]; ce_ignidle_out out; } sa_ignidle;
struct { ce_limp limp; ce_launch launch; ce_trq trq; ce_nos nos; ce_als als; ce_dfco dfco; ce_stft stft; ce_lmon lmon; ce_roll roll;
         ce_stage stage; ce_inj_model inj[2]; ce_injev ev[CE_MAXCYL]; } sa_fuel2;    /* ce_ltft and its trims are the platform's since step 8 */
struct { ce_accel accel; ce_fuelout out; ce_pmap pmap; ce_accel_cfg accel_view; ce_crank_cfg crank_view; ce_inj_cfg inj_view; } sa_transient;
struct { ce_etbs etbs; ce_etb_env env; ce_thr thr; ce_mfi mfi; } sa_etb;             /* its sensors are the sensor layer's since step 9a */
cea_rt sa_act;                              /* the actuator libraries' state (step 9d): the real object; a stand-in for the platform's cea_rt until the platform instances it and sets ce_engine.act */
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
ce_extdev sa_xd;                            /* 10a: the external devices, the real object, as a board with any of them instances it (its platform side, ce_xd_io, is
                                               a const call table that no firmware writes yet) */
/* 10b: TunerStudio over CAN (BOARD_TS_CAN, rusEFI's EFI_CAN_SERIAL, on wherever there is CAN; off on the boards so far): the real
   objects, its protocol object and the ISO-TP channel, as a board with BOARD_TS_CAN links them */
struct { ce_ts ts; ce_tscan can; } sa_tscan;
unsigned char sa_caches[3000];              /* the libraries' derived caches (computed values only, rule R4; the libraries' run-time state has its own rows) */
EOF
    KEEP=sa_cfg_growth,sa_ignidle,sa_fuel2,sa_transient,sa_etb
    KEEP=$KEEP,sa_act,sa_xd,sa_gdi,sa_trigio,sa_sniffer,sa_sd,sa_tscan,sa_caches
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os $MCUDEF -Isrc/core -I$PLAT $CHIPSDEF -c "$FW/budget/standin.c" -o "$FW/budget/standin.o"
    U=
    for sym in $(echo "$KEEP" | tr , ' '); do U="$U -Wl,-u,$sym"; done
    # shellcheck disable=SC2086
    ${CROSS}gcc $ARMFLAGS -nostartfiles --specs=nano.specs --specs=nosys.specs \
        -T "$LDSCRIPT" $BLTLD -Wl,--gc-sections -Wl,--defsym=ce_lua_heap_min=$LUAMIN $LDFLAGS_PLAT \
        -Wl,-Map="$FW/budget/budget.map" $U \
        "$FW"/*.o $LFW_LIB "$FW/budget/standin.o" -lm -o "$FW/budget/budget.elf" || {
        echo "build.sh: the merged firmware does not fit the RAM (docs/TUNE_LAYOUT.md, \"RAM\")" >&2
        exit 1
    }
    # what is left for Lua in the merged firmware (region 0: the F405's SRAM, the F7's SRAM1+2, the AT32's SRAM; region 1: the CCM, the DTCM,
    # on the AT32 the SRAM below .noinit that a build behind the bootloader skips)
    lh=$(${CROSS}nm "$FW/budget/budget.elf" | awk '
        $3 == "__lua_ram_base" { rb = strtonum("0x" $1) } $3 == "__lua_ram_end" { re = strtonum("0x" $1) }
        $3 == "__lua_ccm_base" { cb = strtonum("0x" $1) } $3 == "__lua_ccm_end" { ce = strtonum("0x" $1) }
        END { printf "%d %d", re - rb, ce - cb }' 2>/dev/null) || lh=
    [ -z "$lh" ] || echo "budget: Lua heap with every branch merged: ${HEAPNAMES% *} ${lh% *} + ${HEAPNAMES#* } ${lh#* } bytes (the least allowed: $LUAMIN)"
    # startup.c gives these handlers weak defaults (the stim firmware needs none of
    # them); the engine firmware must define each, or an edge would hang it there
    dh=$(${CROSS}nm "$FW/cefi.elf" | awk '$3 == "Default_Handler" { print $1 }')
    for h in $(for i in $IRQS; do echo "${i}_IRQ"; done) HardFault_; do
        a=$(${CROSS}nm "$FW/cefi.elf" | awk -v n="${h}Handler" '$3 == n { print $1 }')
        if [ -z "$a" ] || [ "$a" = "$dh" ]; then
            echo "build.sh: ${h}Handler is not defined in the engine firmware" >&2
            exit 1
        fi
    done
    ${CROSS}objcopy -O binary "$FW/cefi.elf" "$FW/cefi.bin"
    # QEMU has no STM32F7 machine, so for an F7 board check the image by its own tables (before the signature goes
    # into the reserved vectors)
    if [ "$PLATNAME" = stm32f7 ]; then f7check; fi
    # the H7's hand-over to the ST ROM (behind the bootloader that is the bootloader's, checked by blt)
    if [ "$PLATNAME" = stm32h7 ] && [ "${BLT:-}" != 1 ]; then dfuvtor "$FW/cefi.elf" 0x1ff09800 || exit 1; fi
    if [ "${BLT:-}" = 1 ]; then
        # the bootloader runs an image only if its size and CRC-32 are in the vector table
        bltsum_tool
        build/bltsum "$FW/cefi.bin" "$FW/cefi.signed"
        mv "$FW/cefi.signed" "$FW/cefi.bin"
        ${CROSS}objcopy -I binary -O ihex --change-addresses $BLTBASE "$FW/cefi.bin" "$FW/cefi.hex"
        build/bltsum -c "$FW/cefi.bin"
        ${CROSS}size "$FW/cefi.elf"
        echo "firmware: $FW/cefi.bin (board $BOARD, behind the bootloader: flash at $BLTBASE)"
        ARMFLAGS=$ARMFLAGS_KEEP
        return 0
    fi
    ${CROSS}objcopy -O ihex "$FW/cefi.elf" "$FW/cefi.hex"
    ${CROSS}size "$FW/cefi.elf"
    ARMFLAGS=$ARMFLAGS_KEEP
    # the vector table: the stack at the top of the RAM, every handler a Thumb address inside the
    # image, the image below the tune's flash sectors (the F4 and the AT32)
    if [ -n "$NVEC" ]; then
        ISR=$(${CROSS}size -A "$FW/cefi.elf" | awk '$1 == ".isr_vector" { print $2 }')
        ./build/vtcheck bin "$FW/cefi.bin" $NVEC 0x20000000 $RAMTOP "$LIMIT" "$ISR" || exit 1
    fi
    echo "firmware: $FW/cefi.bin (board $BOARD, flash at 0x08000000)"
}

# bltsum: signs an application image (size and CRC-32 in its vector table) for the
# bootloader, and checks one. The bootloader's own check (ce_blt.c), as a host tool.
bltsum_tool() {
    mkdir -p build
    # shellcheck disable=SC2086
    $CC -std=c89 -O1 $CWARN -Isrc/core tools/bltsum.c src/core/ce_blt.c src/core/ce_math.c \
        -o build/bltsum
}

# The bootloader (src/plat/blt): OpenBLT's protocol over USB and CAN, in the first 32 KB of
# flash (the H7's first sector, 128 KB), for the board's pins and crystal. Then the application behind it (BLT=1) and the
# two joined into one image to flash first (DFU: dfu-util -a 0 -s 0x08000000 -D ...).
blt() {
    find_cross
    [ -f "src/boards/$BOARD/board.h" ] || {
        echo "blt: no board '$BOARD' (boards: $(ls src/boards | tr '\n' ' '))" >&2
        exit 1
    }
    FW=build/fw/blt-$BOARD
    PLATNAME=stm32f4
    [ -f "src/boards/$BOARD/plat" ] && PLATNAME=$(sed -n '1p' "src/boards/$BOARD/plat")
    PLAT=src/plat/$PLATNAME
    BARM=$ARMFLAGS
    BMCU=
    BLD=
    BSIZE=32768                     # the bootloader's flash: 32 KB, the H7's sector 0 128 KB
    rm -rf "$FW"
    mkdir -p "$FW"
    # the protocol code is the universal core's; the chip-specific parts are platform code. The
    # bootloader's USB device is the plain serial port (no drives: USB_NO_MSC, as the stimulator's)
    case $PLATNAME in
    stm32f4)
        # shellcheck disable=SC2086
        ${CROSS}gcc -std=c89 $BARM -Os -g $CWARN -Isrc/core -c \
            src/core/ce_blt.c src/core/ce_math.c src/core/p_util.c
        # shellcheck disable=SC2086
        ${CROSS}gcc -std=c99 $BARM -Os -g -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes \
            -Isrc/core -I"src/boards/$BOARD" -I$PLAT -Isrc/plat/blt \
            -DUSB_PRODUCT='"cefi bootloader"' -DUSB_NO_MSC \
            -c $PLAT/startup.c $PLAT/clock.c $PLAT/usb.c $PLAT/shared.c \
            src/plat/blt/main.c src/plat/blt/flash.c
        BLD=src/plat/blt/blt.ld
        ;;
    stm32f7)
        # the generic loop (blt_loop.c) with the F7's flash, reset and jump glue (src/plat/blt/f7); the start-up,
        # clock and USB code are the application's platform files, as on the F4
        BARM=$ARMFLAGS_M7D
        BLD=src/plat/blt/f7/blt.ld
        if [ "$(sed -n '2p' "src/boards/$BOARD/plat")" = f746 ]; then
            BARM=$ARMFLAGS_M7
            BMCU=-DSTM32F746xx
            BLD="$BLD -Wl,--defsym=STM32F746=1"
        fi
        # shellcheck disable=SC2086
        ${CROSS}gcc -std=c89 $BARM -Os -g $CWARN -Isrc/core -c \
            src/core/ce_blt.c src/core/ce_math.c src/core/p_util.c src/core/ce_bltgeom.c src/core/ce_bltflash.c
        # shellcheck disable=SC2086
        ${CROSS}gcc -std=c99 $BARM -Os -g -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes \
            $BMCU -Isrc/core -I"src/boards/$BOARD" -I$PLAT -Isrc/plat/blt -Isrc/plat/blt/f7 \
            -DUSB_PRODUCT='"cefi bootloader"' -DUSB_NO_MSC \
            -c $PLAT/startup.c $PLAT/clock.c $PLAT/usb.c src/plat/blt/blt_loop.c src/plat/blt/blt_shared.c \
            src/plat/blt/f7/blt_mcu.c src/plat/blt/f7/flash.c src/plat/blt/blt_bxcan.c
        ;;
    stm32h7)
        # the generic loop with the H7's flash (256-bit words, two banks), reset, jump and polled FDCAN glue
        # (src/plat/blt/h7); start-up, clock and USB are the application's platform files. The bootloader is
        # flash sector 0, 128 KB (rusEFI's FlashGetUserProgOffset() on the H7)
        BARM=$ARMFLAGS_M7
        BLD=src/plat/blt/h7/blt.ld
        BSIZE=131072
        if [ "$(sed -n '2p' "src/boards/$BOARD/plat")" = h723 ]; then
            echo "blt: no bootloader for the STM32H723 (src/plat/blt/h7 has the H743's flash and RAM)" >&2
            exit 1
        fi
        # shellcheck disable=SC2086
        ${CROSS}gcc -std=c89 $BARM -Os -g $CWARN -Isrc/core -c \
            src/core/ce_blt.c src/core/ce_math.c src/core/p_util.c src/core/ce_bltgeom.c src/core/ce_bltflash.c \
            src/core/ce_h7.c
        # shellcheck disable=SC2086
        ${CROSS}gcc -std=c99 $BARM -Os -g -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes \
            -Isrc/core -I"src/boards/$BOARD" -I$PLAT -Isrc/plat/blt -Isrc/plat/blt/h7 \
            -DUSB_PRODUCT='"cefi bootloader"' -DUSB_NO_MSC \
            -c $PLAT/startup.c $PLAT/clock.c $PLAT/usb.c src/plat/blt/blt_loop.c src/plat/blt/blt_shared.c \
            src/plat/blt/h7/blt_mcu.c src/plat/blt/h7/flash.c src/plat/blt/h7/blt_fdcan.c
        ;;
    at32f435)
        # the generic loop with the AT32's flash (4-byte words, 2 or 4 KB sectors, two banks on the larger parts),
        # reset and jump glue (src/plat/blt/at32) and the bxCAN of blt_bxcan.c; start-up, clock and USB are the
        # application's platform files, as on the F7. rusEFI has no bootloader for the AT32: the F4/F7 layout
        BARM=$ARMFLAGS
        BLD=src/plat/blt/at32/blt.ld
        # shellcheck disable=SC2086
        ${CROSS}gcc -std=c89 $BARM -Os -g $CWARN -Isrc/core -c \
            src/core/ce_blt.c src/core/ce_math.c src/core/p_util.c src/core/ce_bltgeom.c src/core/ce_bltflash.c \
            src/core/ce_at32.c
        # shellcheck disable=SC2086
        ${CROSS}gcc -std=c99 $BARM -Os -g -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes \
            -Isrc/core -I"src/boards/$BOARD" -I$PLAT -Isrc/plat/blt -Isrc/plat/blt/at32 \
            -DUSB_PRODUCT='"cefi bootloader"' -DUSB_NO_MSC \
            -c $PLAT/startup.c $PLAT/clock.c $PLAT/usb.c src/plat/blt/blt_loop.c src/plat/blt/blt_shared.c \
            src/plat/blt/at32/blt_mcu.c src/plat/blt/at32/flash.c src/plat/blt/blt_bxcan.c
        ;;
    *)
        echo "blt: no bootloader for platform $PLATNAME" >&2
        exit 1
        ;;
    esac
    mv ./*.o "$FW"/
    # shellcheck disable=SC2086
    ${CROSS}gcc $BARM -nostartfiles --specs=nano.specs --specs=nosys.specs \
        -T $BLD -Wl,--gc-sections -Wl,-Map="$FW/blt.map" \
        "$FW"/*.o -o "$FW/blt.elf"
    ${CROSS}objcopy -O binary "$FW/blt.elf" "$FW/blt.bin"
    ${CROSS}objcopy -O ihex "$FW/blt.elf" "$FW/blt.hex"
    ${CROSS}size "$FW/blt.elf"
    if [ "$PLATNAME" = stm32f7 ]; then
        dfuvtor "$FW/blt.elf" 0x1ff00000 || exit 1
        echo "blt: the ROM hand-over sets VTOR"
    fi
    if [ "$PLATNAME" = stm32h7 ]; then
        dfuvtor "$FW/blt.elf" 0x1ff09800 || exit 1
        echo "blt: the ROM hand-over sets VTOR"
    fi
    # the application, linked behind it (0x08008000, the H7's 0x08020000) and signed
    ( BLT=1; export BLT; firmware )
    APP=build/fw/$BOARD-blt
    # the full image: the bootloader padded with 0xFF to its size, the application after it
    cp "$FW/blt.bin" "$APP/cefi_full.bin"
    sz=$(wc -c < "$FW/blt.bin")
    if [ "$sz" -gt "$BSIZE" ]; then
        echo "blt: the bootloader is $sz bytes, over its $BSIZE" >&2
        exit 1
    fi
    dd if=/dev/zero bs=1 count=$((BSIZE - sz)) 2>/dev/null | tr '\0' '\377' >> "$APP/cefi_full.bin"
    cat "$APP/cefi.bin" >> "$APP/cefi_full.bin"
    ${CROSS}objcopy -I binary -O ihex "$APP/cefi_full.bin" "$APP/cefi_full.hex"
    echo "blt: $FW/blt.bin ($sz bytes of $BSIZE), $APP/cefi_full.bin (bootloader + application at 0x08000000)"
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
    dfuvtor "$FW/cefi.elf" 0x1ff00000 || bad=1
    [ $bad -eq 0 ] || exit 1
    echo "f7check: $n vectors, SP $est, reset $rst, image fits, no double precision in the core, the runtime and the platform, DFU sets VTOR"
}

# The F7's and the H7's hand-over to the ST ROM bootloader (hw_dfu_check, in an engine image or the cefi
# bootloader), read from its disassembly: before the stack pointer is loaded ("msr MSP") the
# ROM's vector table ($2: 0x1ff00000 on the F7, 0x1ff09800 on the H743) goes into SCB_VTOR (0xE000ED08, stored with the 0xD08 offset from
# 0xE000E000 or through a literal 0xE000ED08), then dsb, as rusEFI's stm32f7/dfu_init.h. The
# VTOR at reset is BOOT_ADD0's (cefi's table): without this the ROM's USB interrupts land there.
dfuvtor() {
    ${CROSS}objdump -d --disassemble=hw_dfu_check "$1" | sed -n '/<hw_dfu_check>:/,$p' > "$1.dfu"
    lit=0
    grep -q '\.word[[:space:]]*0xe000ed08' "$1.dfu" && lit=1
    if ! grep -q "\\.word[[:space:]]*$2" "$1.dfu" ||
       ! awk -v lit="$lit" '
            /[[:space:]]str(\.w)?[[:space:]]/ && (/0xd08/ || lit) { st = 1 }
            /[[:space:]]dsb[[:space:]]/ && st { db = 1 }
            /[[:space:]]msr[[:space:]]+MSP/ { ok = db; exit }
            END { exit !ok }' "$1.dfu"; then
        echo "dfuvtor: $1: hw_dfu_check does not set SCB_VTOR to the ROM ($2) before the jump" >&2
        return 1
    fi
    rm -f "$1.dfu"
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
        -Isrc/core -Isrc/plat/stim -I$PLAT -DUSB_PRODUCT='"cefi trigger stimulator"' -DUSB_NO_MSC \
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

# Boot the bootloader and the application behind it on QEMU's STM32F405 machine
# (netduinoplus2), the way stimboot does. QEMU has no USB, no bxCAN and its flash is
# read-only, so what is checked is the part the chip does by itself: the reset into the
# bootloader, its decision, the image check and the jump. Three runs, the CPU's program
# counter read from the monitor after 25 s (QEMU reads the clock registers slowly: the
# bootloader needs about 10 s of wall time to get to its main loop; BLTBOOT_WAIT=n) (QEMU has no reset flags, so a reset loop is
# not seen here: tests/test_blt.c covers it):
#   a signed application      -> running in the application (0x08008000..0x080C0000)
#   unsigned application      -> stays in the bootloader (the image check refuses it)
#   signed, boot requested    -> stays in the bootloader, and the request is cleared
# The shared parameters (16 bytes at 0x20000000) are preloaded with the loader device.
bltboot() {
    find_cross
    command -v qemu-system-arm >/dev/null 2>&1 || { echo "bltboot: qemu-system-arm not found" >&2; exit 1; }
    [ -f "build/fw/blt-$BOARD/blt.elf" ] && [ -f "build/fw/$BOARD-blt/cefi.bin" ] || blt
    B=build/fw/blt-$BOARD/blt.elf
    A=build/fw/$BOARD-blt/cefi.bin
    U=build/fw/$BOARD-blt/cefi_unsigned.bin
    ${CROSS}objcopy -O binary "build/fw/$BOARD-blt/cefi.elf" "$U"
    # shared parameters: id CAFEBABE, data[0] = 1, checksum 0xFCBF
    REQ="-device loader,addr=0x20000000,data=0x00000001CAFEBABE,data-len=8 \
-device loader,addr=0x20000008,data=0xFCBF000000000000,data-len=8"
    bltboot_run "$A" ""        "app"      app
    bltboot_run "$U" ""        "unsigned" boot
    bltboot_run "$A" "$REQ"    "request"  boot
    echo "bltboot: the bootloader jumps to a signed application and stays otherwise"
}

# bltboot_run image shared-params-args name expected(app|boot)
bltboot_run() {
    # shellcheck disable=SC2086
    out=$( (sleep ${BLTBOOT_WAIT:-25}; echo "info registers"; echo "xp /4wx 0x20000000"; echo quit) |
        timeout $((${BLTBOOT_WAIT:-25} + 60)) qemu-system-arm -M netduinoplus2 -kernel "$B" \
            -device loader,file="$1",addr=0x08008000,force-raw=on $2 \
            -nographic -serial none -monitor stdio 2>&1 | sed 's/\x1b\[[0-9;]*[A-Za-z]//g' ) || true
    pc=$(echo "$out" | grep -ao 'R15=[0-9a-f]*' | head -1 | cut -d= -f2)
    [ -n "$pc" ] || { echo "bltboot: $3: no register dump" >&2; echo "$out" >&2; exit 1; }
    where=boot
    if [ $((0x$pc)) -ge $((0x08008000)) ] && [ $((0x$pc)) -lt $((0x080C0000)) ]; then
        where=app
    fi
    echo "bltboot: $3: pc $pc ($where), shared: $(echo "$out" | grep -ao '^0*20000000: .*' | head -1)"
    if [ "$where" != "$4" ]; then
        echo "bltboot: $3: expected the CPU in the $4, it is in the $where" >&2
        exit 1
    fi
    # a boot request is cleared by the bootloader that honours it
    if [ "$3" = request ]; then
        echo "$out" | grep -aq '^0*20000000: 0xcafebabe 0x00000000' || {
            echo "bltboot: the boot request was not cleared" >&2
            exit 1
        }
    fi
}

# The Ethernet link (BOARD_ETH: eth.c, ce_net) is compiled by no board of this tree yet; this
# compiles main.c and eth.c with it on, so it cannot rot. Build a firmware with it using
# FW_DEFS=-DBOARD_ETH ./build.sh fw.
ethcheck() {
    find_cross
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes \
        -DCE_BOARD_RAM -DCE_CB_BUSES=2 -Isrc/core -I"src/boards/$BOARD" -Isrc/plat/stm32f4 -Isrc/lua -DBOARD_ETH -fsyntax-only \
        src/plat/stm32common/main.c src/plat/stm32f4/eth.c
    echo "ethcheck: ok"
}

# The secondary TunerStudio UART (BOARD_TS_UART2: tsuart.c, the tune's pins, Bluetooth on it) is
# defined by no board yet; this compiles it on every board, so it cannot rot (a board without
# BOARD_TS_UART1 has only the secondary, proteus-f4 both channels). The STM32F4 boards only: the
# F7 platform has no TunerStudio UART (src/plat/stm32f7/tsuart.h, as rusEFI's F7 builds).
uart2check() {
    find_cross
    for b in $(ls src/boards); do
        [ -f "src/boards/$b/board.h" ] || continue    # src/boards/shared: pin-name headers, not a board
        [ ! -f "src/boards/$b/plat" ] || [ "$(sed -n 1p "src/boards/$b/plat")" = stm32f4 ] || continue
        ${CROSS}gcc -std=c99 $ARMFLAGS -Os -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes \
            -DCE_BOARD_RAM -DCE_CB_BUSES=2 -Isrc/core -I"src/boards/$b" -Isrc/plat/stm32f4 -Isrc/lua \
            -DBOARD_TS_UART2=3u -fsyntax-only \
            src/plat/stm32f4/tsuart.c src/plat/stm32common/main.c
    done
    echo "uart2check: ok"
}

# The WiFi module's SPI glue (winc.c, BOARD_WIFI_SPI) is used by no board of this tree yet;
# this compiles it for SPI1, SPI2 and SPI3 with made-up pins so it cannot rot.
wificheck() {
    find_cross
    for s in 1 2 3; do
        ${CROSS}gcc -std=c99 $ARMFLAGS -Os -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes \
            -Isrc/core -I"src/boards/$BOARD" -Isrc/plat/stm32f4 -DBOARD_WIFI_SPI=$s \
            '-DPIN_WIFI_SCK={0x40020400u,3}' '-DPIN_WIFI_MISO={0x40020400u,4}' \
            '-DPIN_WIFI_MOSI={0x40020400u,5}' '-DPIN_WIFI_CS={0x40020400u,6}' \
            '-DPIN_WIFI_RESET={0x40020400u,7}' '-DPIN_WIFI_IRQ={0x40020400u,8}' \
            -fsyntax-only src/plat/stm32f4/winc.c
    done
    echo "wificheck: ok"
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
    CC=$CC sh tests/rdisk_test.sh
}

case ${1:-fw} in
    fw)      firmware ;;
    boards)  all_boards; boards_ok ;;
    blt)     blt ;;
    bltboot) bltboot ;;
    ethcheck) ethcheck ;;
    uart2check) uart2check ;;
    wificheck) wificheck ;;
    stim)    stim ;;
    stimboot) stimboot ;;
    test)    host_test; tools_test ;;
    strict)  strict ;;
    armtest) armtest ;;
    armtest7) armtest7 ;;
    bench)   bench ;;
    ini)     ini ;;
    tools)   tools ;;
    all)     host_test; tools_test; strict; all_boards; ethcheck; uart2check; wificheck; stim; stimboot; blt; bltboot
             ( BOARD=proteus-f7; blt ); ( BOARD=proteus-h7; blt ); ( BOARD=at_start_f435; blt ); armtest; armtest7; boards_ok ;;
    clean)   rm -rf build ;;
    *)       sed -n '2,62p' "$0"; exit 1 ;;
esac
