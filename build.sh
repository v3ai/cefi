#!/bin/sh
# build.sh - the whole build. POSIX sh; needs only a C compiler.
#
#   ./build.sh fw        firmware for the miata-ecus board (arm-none-eabi-gcc)
#                        -> build/fw/cefi.elf .bin .hex
#   ./build.sh test      engine core + tests on this computer (cc), run them
#   ./build.sh strict    the universal-C check: core + tests under gcc and clang,
#                        -std=c89 c99 c11 c17 c2x, every warning an error
#   ./build.sh armtest   the same tests built for the Cortex-M4 and run in QEMU
#                        (qemu-system-arm, semihosting); the output digest must
#                        match the host run
#   ./build.sh ini       regenerate ini/cefi.ini from the tune layout (cc)
#   ./build.sh all       test, strict, fw, armtest
#   ./build.sh clean
#
# Env: CC (host compiler, default cc), CROSS (default arm-none-eabi-), JOBS.
# If arm-none-eabi-gcc is not on PATH, the Arm GNU Toolchain unpacked under
# ~/.local/opt/arm-gnu-toolchain-*/ is used.
set -e
cd "$(dirname "$0")"

CC=${CC:-cc}
CROSS=${CROSS:-arm-none-eabi-}
WARN="-Wall -Wextra -pedantic-errors -Werror -Wconversion -Wsign-conversion -Wshadow \
-Wformat=2 -Wcast-align -Wstrict-prototypes -Wmissing-prototypes"
CORE=$(ls src/core/*.c)
TESTS=$(ls tests/*.c)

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
    # shellcheck disable=SC2086
    $CC -std=c89 -O2 -g $WARN -Isrc/core $CORE $TESTS -o build/host/cefi_test
    ./build/host/cefi_test | tee build/host/test.out
}

strict() {
    for c in gcc clang; do
        command -v $c >/dev/null 2>&1 || { echo "strict: $c not found, skipped"; continue; }
        for s in c89 c99 c11 c17 c2x; do
            # shellcheck disable=SC2086
            $c -std=$s $WARN -Isrc/core -fsyntax-only $CORE $TESTS
            printf '%s ' "$c/$s"
        done
    done
    echo
    # C95 headers and trigraphs, which -std=c89 does not reject (UNIVERSAL_C.md 13.5)
    if grep -nE '#[[:space:]]*include[[:space:]]*<(iso646|wchar|wctype)\.h>|\?\?[=(/)'"'"'<!>-]' \
        src/core/*.[ch] tests/*.[ch]; then
        echo "strict: non-universal construct found" >&2
        exit 1
    fi
    # sanitizers on the host run
    if command -v gcc >/dev/null 2>&1; then
        mkdir -p build/host
        # shellcheck disable=SC2086
        gcc -std=c89 -O1 -g -fsanitize=undefined,address -fno-sanitize-recover=all \
            -Isrc/core $CORE $TESTS -o build/host/cefi_test_san
        ./build/host/cefi_test_san | tail -2
    fi
    echo "strict: ok"
}

ARMFLAGS="-mcpu=cortex-m4 -mthumb -mfloat-abi=soft -ffunction-sections -fdata-sections"

firmware() {
    find_cross
    mkdir -p build/fw
    PLAT=src/plat/stm32f4
    # The core is universal C; the platform files are the isolated, chip-specific
    # part (UNIVERSAL_C.md section 11) and are built as C99 for the register
    # access idioms, still with every warning an error.
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c89 $ARMFLAGS -Os -g $WARN -Isrc/core -c $CORE
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -g -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes \
        -Isrc/core -I$PLAT -c $PLAT/*.c
    mv ./*.o build/fw/
    # shellcheck disable=SC2086
    ${CROSS}gcc $ARMFLAGS -nostartfiles --specs=nano.specs --specs=nosys.specs \
        -T $PLAT/stm32f405vg.ld -Wl,--gc-sections -Wl,-Map=build/fw/cefi.map \
        build/fw/*.o -o build/fw/cefi.elf
    ${CROSS}objcopy -O binary build/fw/cefi.elf build/fw/cefi.bin
    ${CROSS}objcopy -O ihex build/fw/cefi.elf build/fw/cefi.hex
    ${CROSS}size build/fw/cefi.elf
    echo "firmware: build/fw/cefi.bin (flash at 0x08000000)"
}

armtest() {
    find_cross
    command -v qemu-system-arm >/dev/null 2>&1 || { echo "armtest: qemu-system-arm not found" >&2; exit 1; }
    mkdir -p build/armtest
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c89 $ARMFLAGS -O2 -g -Isrc/core -Itests \
        -nostartfiles --specs=rdimon.specs -T src/plat/qemu/mps2.ld \
        src/plat/qemu/start.c $CORE $TESTS -o build/armtest/cefi_test.elf -lrdimon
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

ini() {
    mkdir -p build/host ini
    # shellcheck disable=SC2086
    $CC -std=c89 -O1 $WARN -Isrc/core tools/mkini.c src/core/ce_cfg.c src/core/ce_math.c \
        src/core/p_util.c -o build/host/mkini
    ./build/host/mkini tools/cefi.ini.in > ini/cefi.ini
    echo "ini: ini/cefi.ini"
}

case ${1:-fw} in
    fw)      firmware ;;
    test)    host_test ;;
    strict)  strict ;;
    armtest) armtest ;;
    ini)     ini ;;
    all)     host_test; strict; firmware; armtest ;;
    clean)   rm -rf build ;;
    *)       sed -n '2,20p' "$0"; exit 1 ;;
esac
