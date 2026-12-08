#!/bin/sh
# build.sh - the whole build. POSIX sh; needs only a C compiler.
#
#   ./build.sh fw        firmware for one board (arm-none-eabi-gcc), BOARD=name,
#                        default miata-ecus; boards are src/boards/<name>/board.h
#                        -> build/fw/<board>/cefi.elf .bin .hex
#   ./build.sh boards    firmware for every board
#   ./build.sh stim      the trigger stimulator firmware (STM32F407 Discovery), see
#                        docs/BENCH.md -> build/fw/stim/stim.elf .bin .hex
#   ./build.sh stimboot  boot the stim image in QEMU (netduinoplus2) and check it runs
#   ./build.sh test      engine core + tests on this computer (cc), run them, then
#                        build the tools and run their tests (tests/msq2cefi_test.sh,
#                        tests/triggers_test.sh: every trigger shape against rusEFI's;
#                        tests/captures_test.sh: rusEFI's real-engine capture tests)
#   ./build.sh strict    the universal-C check: core + tests under gcc and clang,
#                        -std=c89 c99 c11 c17 c2x, every warning an error
#   ./build.sh armtest   the same tests built for the Cortex-M4 and run in QEMU
#                        (qemu-system-arm, semihosting); the output digest must
#                        match the host run
#   ./build.sh bench     instructions per trigger tooth (12 cyl COP/seq, 60-2, 8000 rpm;
#                        cefi's decoders against rusEFI's shapes) on the Cortex-M4 in
#                        QEMU (tools/bench.c)
#   ./build.sh ini       regenerate ini/cefi.ini from the tune layout (cc)
#   ./build.sh tools     host tools (cc): build/msq2cefi, the rusEFI .msq importer;
#                        build/trigdump, every trigger shape as rusEFI's triggers.txt;
#                        build/trigcap, rusEFI's trigger capture tests (tests/capture)
#   ./build.sh all       test, tools and their tests, strict, every board's fw, the stim
#                        fw and its QEMU boot, armtest
#   ./build.sh clean
#
# Env: BENCH_OPT (optimisation flag for bench, default -O2), CC (host compiler, default cc), CROSS (default arm-none-eabi-), JOBS, BOARD,
# WBO_IMAGE (optional wideband controller binary to build in, see wbo_image below),
# LUA=0 (leave Lua scripting out of the host and Cortex-M4 tests; src/lua), LUA_FW=1 (build
# it into the firmware), LUA_HEAP (its heap in bytes, default 49152), LUA_SCRIPT (the script
# file built into the firmware).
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
CORE=$(ls src/core/*.c)
TESTS=$(ls tests/*.c)
# rusEFI's real-engine trigger capture tests (host program build/trigcap, stdio)
CAPTURE=$(ls tests/capture/*.c)

# Lua scripting (src/lua): the Lua 5.4 interpreter as standard C (src/lua/l*.c, built with
# its own warning set LWARN, see lua_objs) and cefi's runtime and bindings
# (src/lua/ce_lua*.c, built like the core). LUA=0 leaves it all out of the host tests and
# the Cortex-M4 test; LUA_FW=1 builds it into the firmware (LUA_HEAP bytes of heap).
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

host_test() {
    mkdir -p build/host
    LUAOBJ=
    if [ "$LUA" = 1 ]; then
        lua_objs "$CC" build/host/lua "-O2 -g"
        LUAOBJ=$(ls build/host/lua/*.o)
    fi
    # shellcheck disable=SC2086
    $CC -std=c89 -O2 -g $CWARN $FPFLAGS -Isrc/core $LUAFLAGS $CORE $TESTS $LUA_CE $LUAOBJ -o build/host/cefi_test -lm
    ./build/host/cefi_test | tee build/host/test.out
}

strict() {
    for c in gcc clang; do
        command -v $c >/dev/null 2>&1 || { echo "strict: $c not found, skipped"; continue; }
        for s in c89 c99 c11 c17 c2x; do
            # shellcheck disable=SC2086
            $c -std=$s $CWARN -Isrc/core $LUAFLAGS -fsyntax-only $CORE $TESTS $LUA_CE
            # the interpreter: standard C under its own warning set (no -Wconversion)
            # shellcheck disable=SC2086
            [ -z "$LUA_LIB" ] || $c -std=$s $LUA_STD $LWARN -Isrc/lua -fsyntax-only $LUA_LIB
            # shellcheck disable=SC2086
            $c -std=$s $CWARN -Isrc/core -Itests/capture -fsyntax-only $CAPTURE
            printf '%s ' "$c/$s"
        done
    done
    echo
    # C95 headers and trigraphs, which -std=c89 does not reject (UNIVERSAL_C.md 13.5)
    if grep -nE '#[[:space:]]*include[[:space:]]*<(iso646|wchar|wctype)\.h>|\?\?[=(/)'"'"'<!>-]' \
        src/core/*.[ch] tests/*.[ch] tests/capture/*.[ch]; then
        echo "strict: non-universal construct found" >&2
        exit 1
    fi
    # sanitizers on the host run
    if command -v gcc >/dev/null 2>&1; then
        mkdir -p build/host
        # shellcheck disable=SC2086
        gcc -std=c89 -O1 -g $FPFLAGS -fsanitize=undefined,address -fno-sanitize-recover=all \
            -Isrc/core $LUAFLAGS $CORE $TESTS $LUA_CE $LUA_LIB -o build/host/cefi_test_san -lm
        ./build/host/cefi_test_san | tail -2
        # shellcheck disable=SC2086
        gcc -std=c89 -O1 -g $FPFLAGS -fsanitize=undefined,address -fno-sanitize-recover=all \
            -Isrc/core -Itests/capture $CAPTURE $CORE -o build/host/trigcap_san
        ./build/host/trigcap_san
    fi
    echo "strict: ok"
}

ARMFLAGS="-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard $FPFLAGS \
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

# The script built into a Lua firmware (LUA_FW=1): the file LUA_SCRIPT, or none. Until the
# tune has a script page, this is where a script comes from.
lua_script() {
    {
        echo '/* generated by build.sh */'
        echo 'const char ce_lua_script[] = {'
        if [ -n "${LUA_SCRIPT:-}" ]; then
            od -An -v -tu1 "$LUA_SCRIPT" | sed 's/[0-9][0-9]*/&,/g'
        fi
        echo '0 };'
    } > "$1"
}

firmware() {
    find_cross
    [ -f "src/boards/$BOARD/board.h" ] || {
        echo "fw: no board '$BOARD' (boards: $(ls src/boards | tr '\n' ' '))" >&2
        exit 1
    }
    FW=build/fw/$BOARD
    if [ "${LUA_FW:-0}" = 1 ]; then FW=$FW-lua; fi
    rm -rf "$FW"
    mkdir -p "$FW"
    PLAT=src/plat/stm32f4
    # The core is universal C; the platform files are the isolated, chip-specific
    # part (UNIVERSAL_C.md section 11) and are built as C99 for the register
    # access idioms, still with every warning an error.
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c89 $ARMFLAGS -Os -g $CWARN -Isrc/core -c $CORE
    LFW_PLAT=; LFW_LIB=; LFW_LD=
    if [ "${LUA_FW:-0}" = 1 ]; then
        # Lua scripting: the runtime like the core, the interpreter with its own warning
        # set; LUA_HEAP bytes of heap (CCM RAM); the script is the file LUA_SCRIPT, built in
        # shellcheck disable=SC2086
        ${CROSS}gcc -std=c89 $ARMFLAGS -Os -g $CWARN $LUA_STD -DCE_LUA -DCE_LUA_HALT -Isrc/core -Isrc/lua \
            -c $(ls src/lua/ce_lua*.c)
        LUA_LIB=$(ls src/lua/l*.c)
        lua_objs "${CROSS}gcc" "$FW/lua" "$ARMFLAGS -Os -g"
        LFW_LIB=$(ls "$FW"/lua/*.o)
        lua_script "$FW/lua_script.c"
        ${CROSS}gcc -std=c99 $ARMFLAGS -Os -c "$FW/lua_script.c" -o "$FW/lua_script.o"
        LFW_PLAT="-DCE_LUA_FW -DLUA_HEAP=${LUA_HEAP:-49152} -Isrc/lua"
        # no float printf: ce_lua_fmt.c formats the numbers (bounded, no heap)
        LFW_LD="-lm -Wl,--defsym=ce_stack_min=49152"   # 48 KB of stack: see src/lua/README.md
    fi
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -g -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes \
        -Isrc/core -I"src/boards/$BOARD" -I$PLAT $LFW_PLAT -c $PLAT/*.c
    mv ./*.o "$FW"/
    wbo_image
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -c "$FW/wbo_image.c" -o "$FW/wbo_image.o"
    # shellcheck disable=SC2086
    ${CROSS}gcc $ARMFLAGS -nostartfiles --specs=nano.specs --specs=nosys.specs \
        -T $PLAT/stm32f405vg.ld -Wl,--gc-sections -Wl,-Map="$FW/cefi.map" \
        "$FW"/*.o $LFW_LIB -o "$FW/cefi.elf" $LFW_LD
    # The Lua firmware has a fixed heap and no operating system: nothing may reach newlib's
    # malloc (an unbounded _sbrk heap that grows toward the stack) or its stdio, which
    # float formatting through printf would pull in.
    if [ "${LUA_FW:-0}" = 1 ]; then
        bad=$(${CROSS}nm "$FW/cefi.elf" | awk '$3 ~ /^(malloc|_malloc_r|free|_free_r|realloc|_sbrk|_sbrk_r|_write|_read|_dtoa_r|_vfprintf_r|_svfprintf_r|_printf_float)$/ { print $3 }' | tr '\n' ' ')
        if [ -n "$bad" ]; then
            echo "build.sh: the Lua firmware links the C library's heap or stdio: $bad" >&2
            exit 1
        fi
    fi
    # startup.c gives these handlers weak defaults (the stim firmware needs none of
    # them); the engine firmware must define each, or an edge would hang it there
    dh=$(${CROSS}nm "$FW/cefi.elf" | awk '$3 == "Default_Handler" { print $1 }')
    for h in EXTI0 EXTI1 EXTI2 EXTI3 EXTI4 EXTI9_5 EXTI15_10 TIM2 CAN1_RX0 CAN2_RX0; do
        a=$(${CROSS}nm "$FW/cefi.elf" | awk -v n="${h}_IRQHandler" '$3 == n { print $1 }')
        if [ -z "$a" ] || [ "$a" = "$dh" ]; then
            echo "build.sh: ${h}_IRQHandler is not defined in the engine firmware" >&2
            exit 1
        fi
    done
    ${CROSS}objcopy -O binary "$FW/cefi.elf" "$FW/cefi.bin"
    ${CROSS}objcopy -O ihex "$FW/cefi.elf" "$FW/cefi.hex"
    ${CROSS}size "$FW/cefi.elf"
    echo "firmware: $FW/cefi.bin (board $BOARD, flash at 0x08000000)"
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

all_boards() {
    for b in $(ls src/boards); do
        BOARD=$b
        firmware
    done
}

# one firmware with Lua built in (it has the check that the C library's heap and stdio stay out)
lua_firmware() {
    (BOARD=miata-ecus LUA_FW=1 firmware)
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
    ${CROSS}gcc -std=c89 $ARMFLAGS -O2 -g -Isrc/core -Itests $LUAFLAGS \
        -nostartfiles --specs=rdimon.specs -T src/plat/qemu/mps2.ld \
        src/plat/qemu/start.c $CORE $TESTS $LUA_CE $LUAOBJ -o build/armtest/cefi_test.elf -lm -lrdimon
    qemu-system-arm -M mps2-an386 -nographic -monitor none -serial none \
        -semihosting-config enable=on,target=native \
        -kernel build/armtest/cefi_test.elf | tee build/armtest/test.out
    [ -f build/host/test.out ] || host_test >/dev/null
    h=$(grep '^digest' build/host/test.out)
    a=$(grep '^digest' build/armtest/test.out)
    if [ "$h" = "$a" ]; then
        echo "armtest: Cortex-M4 output identical to the host ($a)"
    else
        echo "armtest: host '$h' differs from Cortex-M4 '$a'" >&2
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
stimboot() {
    find_cross
    command -v qemu-system-arm >/dev/null 2>&1 || { echo "stimboot: qemu-system-arm not found" >&2; exit 1; }
    [ -f build/fw/stim/stim.elf ] || stim
    elf=build/fw/stim/stim.elf
    st=$(${CROSS}nm $elf | awk '$3 == "st" { print $1 }')
    lo=$(${CROSS}nm $elf | awk '$3 == "main" { print $1 }')
    hi=$(${CROSS}nm $elf | awk '$3 == "Default_Handler" { print $1 }')
    out=$( (sleep 2; echo "xp /32wx 0x$st"; echo "info registers"; echo quit) |
        timeout 30 qemu-system-arm -M netduinoplus2 -kernel $elf -nographic -serial none \
            -monitor stdio 2>&1 | sed 's/\x1b\[[0-9;]*[A-Za-z]//g' ) || true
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

ini() {
    mkdir -p build/host ini
    # shellcheck disable=SC2086
    $CC -std=c89 -O1 $WARN -Isrc/core tools/mkini.c $CORE \
        -o build/host/mkini
    ./build/host/mkini tools/cefi.ini.in > ini/cefi.ini
    echo "ini: ini/cefi.ini"
}

tools() {
    mkdir -p build
    # C99 host tool: standard library only, plus the tune layout from the core
    # shellcheck disable=SC2086
    $CC -std=c99 -O2 -g $WARN -Isrc/core tools/msq2cefi.c $CORE -o build/msq2cefi -lm
    # the trigger library's output in the format of rusEFI's triggers.txt (core float rules)
    # shellcheck disable=SC2086
    $CC -std=c89 -O2 -g $CWARN $FPFLAGS -Isrc/core tools/trigdump.c $CORE -o build/trigdump
    # rusEFI's trigger capture tests on cefi's trigger library (core float rules)
    # shellcheck disable=SC2086
    $CC -std=c89 -O2 -g $CWARN $FPFLAGS -Isrc/core -Itests/capture $CAPTURE $CORE -o build/trigcap
    echo "tools: build/msq2cefi build/trigdump build/trigcap"
}

tools_test() {
    tools
    CC=$CC sh tests/msq2cefi_test.sh
    sh tests/triggers_test.sh
    sh tests/captures_test.sh
}

case ${1:-fw} in
    fw)      firmware ;;
    boards)  all_boards ;;
    stim)    stim ;;
    stimboot) stimboot ;;
    test)    host_test; tools_test ;;
    strict)  strict ;;
    armtest) armtest ;;
    bench)   bench ;;
    ini)     ini ;;
    tools)   tools ;;
    all)     host_test; tools_test; strict; all_boards; lua_firmware; stim; stimboot; armtest ;;
    clean)   rm -rf build ;;
    *)       sed -n '2,31p' "$0"; exit 1 ;;
esac
