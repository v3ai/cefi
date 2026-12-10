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
#   ./build.sh ini       regenerate ini/cefi.ini and src/core/ce_cfg_gen.h from the tune layout (cc)
#   ./build.sh tools     host tools (cc): build/msq2cefi, the rusEFI .msq importer;
#                        build/trigdump, every trigger shape as rusEFI's triggers.txt;
#                        build/trigcap, rusEFI's trigger capture tests (tests/capture)
#   ./build.sh all       test, tools and their tests, strict, every board's fw, the stim
#                        fw and its QEMU boot, armtest
#   ./build.sh clean
#
# Env: BENCH_OPT (optimisation flag for bench, default -O2), CC (host compiler, default cc), CROSS (default arm-none-eabi-), JOBS, BOARD,
# WBO_IMAGE (optional wideband controller binary to build in, see wbo_image below).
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
    # shellcheck disable=SC2086
    $CC -std=c89 -O2 -g $CWARN $FPFLAGS -Isrc/core $CORE $TESTS -o build/host/cefi_test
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
            $c -std=$s $CWARN -Isrc/core -fsyntax-only $CORE $TESTS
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
            -Isrc/core $CORE $TESTS -o build/host/cefi_test_san
        st=0
        ./build/host/cefi_test_san > build/host/san.out 2>&1 || st=$?
        tail -2 build/host/san.out
        [ $st = 0 ] || { echo "strict: sanitizer run failed with $st" >&2; tail -20 build/host/san.out >&2; exit 1; }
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

firmware() {
    find_cross
    [ -f "src/boards/$BOARD/board.h" ] || {
        echo "fw: no board '$BOARD' (boards: $(ls src/boards | tr '\n' ' '))" >&2
        exit 1
    }
    FW=build/fw/$BOARD
    rm -rf "$FW"
    mkdir -p "$FW"
    PLAT=src/plat/stm32f4
    # The core is universal C; the platform files are the isolated, chip-specific
    # part (UNIVERSAL_C.md section 11) and are built as C99 for the register
    # access idioms, still with every warning an error.
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c89 $ARMFLAGS -Os -g $CWARN -Isrc/core -c $CORE
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -g -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes \
        -Isrc/core -I"src/boards/$BOARD" -I$PLAT -c $PLAT/*.c
    mv ./*.o "$FW"/
    wbo_image
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -c "$FW/wbo_image.c" -o "$FW/wbo_image.o"
    # shellcheck disable=SC2086
    ${CROSS}gcc $ARMFLAGS -nostartfiles --specs=nano.specs --specs=nosys.specs \
        -T $PLAT/stm32f405vg.ld -Wl,--gc-sections -Wl,-Map="$FW/cefi.map" \
        "$FW"/*.o -o "$FW/cefi.elf"
    # The merged firmware must still link: link this one once more with the measured RAM of
    # every in-flight branch as stand-ins (docs/TUNE_LAYOUT.md, "RAM", has the table). Needs
    # the "less than the stack reserve" ASSERT and the 64 KB CCM region of the linker script.
    # When a branch merges, its real bss replaces its stand-in: delete that line. The Lua
    # merge links the real Lua with LUA_FW=1 (LUA_HEAP=18432, ce_stack_min=36864), which
    # drops the two Lua stand-ins here and keeps the rest of the check.
    mkdir -p "$FW/budget"
    : > "$FW/budget/standin.c"
    KEEP=sa_cfg_growth,sa_diag_sram,sa_plan_sram,sa_tslog_sram,sa_tslog_tlog
    if [ "${LUA_FW:-0}" != 1 ]; then
        KEEP=$KEEP,sa_lua_sram,sa_lua_heap
        cat >> "$FW/budget/standin.c" <<'EOF'
unsigned char sa_lua_sram[6880];     /* port-lua: SRAM bss above its base */
unsigned char sa_lua_heap[18432] __attribute__((section(".ccm"), aligned(8)));   /* LUA_HEAP */
EOF
    fi
    cat >> "$FW/budget/standin.c" <<'EOF'
unsigned char sa_tslog_sram[6060];   /* port-tslog: +22300 bss; the tooth log goes to the CCM, halved to 8120
                                        (the sensor layer's real 8.1 KB, sens_rt in main.c, took the rest) */
unsigned char sa_tslog_tlog[8120] __attribute__((section(".ccm"), aligned(8)));
unsigned char sa_diag_sram[5000];    /* port-diag: ce_trig grows by 5000 */
unsigned char sa_plan_sram[8192];    /* etb + can + candash + chips run-time state (estimate) */
#include "ce_cfg.h"
#include "ce_cfg2.h"
/* the one tune (cfg, in the CCM) grown to CE_CFG_RAM_MAX (the worst case a tune may declare) */
unsigned char sa_cfg_growth[CE_CFG_RAM_MAX - sizeof(ce_cfg)] __attribute__((section(".ccm"), aligned(4)));
EOF
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -Isrc/core -c "$FW/budget/standin.c" -o "$FW/budget/standin.o"
    U=
    for sym in $(echo "$KEEP" | tr , ' '); do U="$U -Wl,-u,$sym"; done
    # shellcheck disable=SC2086
    ${CROSS}gcc $ARMFLAGS -nostartfiles --specs=nano.specs --specs=nosys.specs \
        -T $PLAT/stm32f405vg.ld -Wl,--gc-sections -Wl,--defsym=ce_stack_min=36864 $U \
        "$FW"/*.o "$FW/budget/standin.o" -o "$FW/budget/budget.elf" || {
        echo "build.sh: the merged firmware does not fit the RAM (docs/TUNE_LAYOUT.md, \"RAM\")" >&2
        exit 1
    }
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

armtest() {
    find_cross
    command -v qemu-system-arm >/dev/null 2>&1 || { echo "armtest: qemu-system-arm not found" >&2; exit 1; }
    mkdir -p build/armtest
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c89 $ARMFLAGS -O2 -g -Isrc/core -Itests \
        -nostartfiles --specs=rdimon.specs -T src/plat/qemu/mps2.ld \
        -DFUZZ_TUNES=20 src/plat/qemu/start.c $CORE $TESTS -o build/armtest/cefi_test.elf -lrdimon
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
    out=$( (sleep ${STIMBOOT_WAIT:-2}; echo "xp /32wx 0x$st"; echo "info registers"; echo quit) |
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
    ./build/host/mkini -h > src/core/ce_cfg_gen.h
    echo "ini: ini/cefi.ini src/core/ce_cfg_gen.h"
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
    all)     host_test; tools_test; strict; all_boards; stim; stimboot; armtest ;;
    clean)   rm -rf build ;;
    *)       sed -n '2,28p' "$0"; exit 1 ;;
esac
