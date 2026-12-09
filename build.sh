#!/bin/sh
# build.sh - the whole build. POSIX sh; needs only a C compiler.
#
#   ./build.sh fw        firmware for one board (arm-none-eabi-gcc), BOARD=name,
#                        default miata-ecus; boards are src/boards/<name>/board.h
#                        -> build/fw/<board>/cefi.elf .bin .hex
#   ./build.sh boards    firmware for every board
#   BLT=1 ./build.sh fw  the same firmware linked behind the bootloader (from 0x08008000,
#                        signed with its size and CRC): build/fw/<board>-blt/cefi.bin
#   ./build.sh blt       the OpenBLT-protocol bootloader (USB and CAN, src/plat/blt) for one
#                        board, the application behind it, the two joined for a first
#                        flash (build/fw/<board>-blt/cefi_full.bin) -> build/fw/blt-<board>/
#   ./build.sh bltboot   boot that in QEMU (netduinoplus2): the bootloader checks the
#                        application and jumps to it; stays when asked or when the image is bad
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
#                        fw and its QEMU boot, the bootloader with the application behind it and
#                        their QEMU boot, armtest
#   ./build.sh clean
#
# Env: STIMBOOT_WAIT, BLTBOOT_WAIT (seconds the QEMU boot checks wait: raise on a loaded machine)
# Env: BENCH_OPT (optimisation flag for bench, default -O2), CC (host compiler, default cc), CROSS (default arm-none-eabi-), JOBS, BOARD,
# WBO_IMAGE (optional wideband controller binary to build in, see wbo_image below), WBO_CAN_IMAGE (the wideband controller's image for the update over CAN),
# BLT=1 (fw: link behind the bootloader).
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

host_test() {
    mkdir -p build/host
    # shellcheck disable=SC2086
    $CC -std=c89 -O2 -g $CWARN $FPFLAGS -Isrc/core $CORE $TESTS -o build/host/cefi_test
    ./build/host/cefi_test | tee build/host/test.out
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

firmware() {
    find_cross
    [ -f "src/boards/$BOARD/board.h" ] || {
        echo "fw: no board '$BOARD' (boards: $(ls src/boards | tr '\n' ' '))" >&2
        exit 1
    }
    FW=build/fw/$BOARD
    PLAT=src/plat/stm32f4
    PLATSRC=$(ls $PLAT/*.c | grep -v /shared.c$)
    BLTDEF=
    BLTLD=
    if [ "${BLT:-}" = 1 ]; then
        # behind the bootloader: linked at its end, with the RAM it shares (shared.c)
        FW=build/fw/$BOARD-blt
        PLATSRC=$(ls $PLAT/*.c)
        BLTDEF=-DCE_BLT_APP=1
        BLTLD=-Wl,--defsym=HAS_BOOTLOADER=1
    fi
    rm -rf "$FW"
    mkdir -p "$FW"
    # The core is universal C; the platform files are the isolated, chip-specific
    # part (UNIVERSAL_C.md section 11) and are built as C99 for the register
    # access idioms, still with every warning an error.
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c89 $ARMFLAGS -Os -g $CWARN -Isrc/core -c $CORE
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -g -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes \
        $BLTDEF -Isrc/core -I"src/boards/$BOARD" -I$PLAT -c $PLATSRC
    mv ./*.o "$FW"/
    wbo_image
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -c "$FW/wbo_image.c" -o "$FW/wbo_image.o"
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -c "$FW/wbo_can_image.c" -o "$FW/wbo_can_image.o"
    # shellcheck disable=SC2086
    ${CROSS}gcc $ARMFLAGS -nostartfiles --specs=nano.specs --specs=nosys.specs \
        -T $PLAT/stm32f405vg.ld $BLTLD -Wl,--gc-sections -Wl,-Map="$FW/cefi.map" \
        "$FW"/*.o -o "$FW/cefi.elf"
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
    if [ "${BLT:-}" = 1 ]; then
        # the bootloader runs an image only if its size and CRC-32 are in the vector table
        bltsum_tool
        build/bltsum "$FW/cefi.bin" "$FW/cefi.signed"
        mv "$FW/cefi.signed" "$FW/cefi.bin"
        ${CROSS}objcopy -I binary -O ihex --change-addresses 0x08008000 "$FW/cefi.bin" "$FW/cefi.hex"
        build/bltsum -c "$FW/cefi.bin"
        ${CROSS}size "$FW/cefi.elf"
        echo "firmware: $FW/cefi.bin (board $BOARD, behind the bootloader: flash at 0x08008000)"
        return 0
    fi
    ${CROSS}objcopy -O ihex "$FW/cefi.elf" "$FW/cefi.hex"
    ${CROSS}size "$FW/cefi.elf"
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
# flash, for the board's pins and crystal. Then the application behind it (BLT=1) and the
# two joined into one image to flash first (DFU: dfu-util -a 0 -s 0x08000000 -D ...).
blt() {
    find_cross
    [ -f "src/boards/$BOARD/board.h" ] || {
        echo "blt: no board '$BOARD' (boards: $(ls src/boards | tr '\n' ' '))" >&2
        exit 1
    }
    FW=build/fw/blt-$BOARD
    PLAT=src/plat/stm32f4
    rm -rf "$FW"
    mkdir -p "$FW"
    # the protocol code is the universal core's; the chip-specific parts are platform code
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c89 $ARMFLAGS -Os -g $CWARN -Isrc/core -c \
        src/core/ce_blt.c src/core/ce_math.c src/core/p_util.c
    # shellcheck disable=SC2086
    ${CROSS}gcc -std=c99 $ARMFLAGS -Os -g -Wall -Wextra -Werror -Wshadow -Wstrict-prototypes \
        -Isrc/core -I"src/boards/$BOARD" -I$PLAT -Isrc/plat/blt \
        -DUSB_PRODUCT='"cefi bootloader"' \
        -c $PLAT/startup.c $PLAT/clock.c $PLAT/usb.c $PLAT/shared.c \
        src/plat/blt/main.c src/plat/blt/flash.c
    mv ./*.o "$FW"/
    # shellcheck disable=SC2086
    ${CROSS}gcc $ARMFLAGS -nostartfiles --specs=nano.specs --specs=nosys.specs \
        -T src/plat/blt/blt.ld -Wl,--gc-sections -Wl,-Map="$FW/blt.map" \
        "$FW"/*.o -o "$FW/blt.elf"
    ${CROSS}objcopy -O binary "$FW/blt.elf" "$FW/blt.bin"
    ${CROSS}objcopy -O ihex "$FW/blt.elf" "$FW/blt.hex"
    ${CROSS}size "$FW/blt.elf"
    # the application, linked at 0x08008000 and signed
    ( BLT=1; export BLT; firmware )
    APP=build/fw/$BOARD-blt
    # the full image: the bootloader padded with 0xFF to 32 KB, the application after it
    cp "$FW/blt.bin" "$APP/cefi_full.bin"
    sz=$(wc -c < "$FW/blt.bin")
    if [ "$sz" -gt 32768 ]; then
        echo "blt: the bootloader is $sz bytes, over its 32 KB" >&2
        exit 1
    fi
    dd if=/dev/zero bs=1 count=$((32768 - sz)) 2>/dev/null | tr '\0' '\377' >> "$APP/cefi_full.bin"
    cat "$APP/cefi.bin" >> "$APP/cefi_full.bin"
    ${CROSS}objcopy -I binary -O ihex "$APP/cefi_full.bin" "$APP/cefi_full.hex"
    echo "blt: $FW/blt.bin ($sz bytes of 32768), $APP/cefi_full.bin (bootloader + application at 0x08000000)"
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

# Boot the bootloader and the application behind it on QEMU's STM32F405 machine
# (netduinoplus2), the way stimboot does. QEMU has no USB, no bxCAN and its flash is
# read-only, so what is checked is the part the chip does by itself: the reset into the
# bootloader, its decision, the image check and the jump. Three runs, the CPU's program
# counter read from the monitor after 25 s (QEMU reads the clock registers slowly: the
# bootloader needs about 10 s of wall time to get to its main loop; BLTBOOT_WAIT=n) (QEMU has no reset flags, so a reset loop is
# not seen here: tests/test_blt.c covers it):
#   a signed application      -> running in the application (0x08008000..0x080E0000)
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
    if [ $((0x$pc)) -ge $((0x08008000)) ] && [ $((0x$pc)) -lt $((0x080E0000)) ]; then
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
        timeout $((${STIMBOOT_WAIT:-2} + 28)) qemu-system-arm -M netduinoplus2 -kernel $elf -nographic -serial none \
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
    blt)     blt ;;
    bltboot) bltboot ;;
    stim)    stim ;;
    stimboot) stimboot ;;
    test)    host_test; tools_test ;;
    strict)  strict ;;
    armtest) armtest ;;
    bench)   bench ;;
    ini)     ini ;;
    tools)   tools ;;
    all)     host_test; tools_test; strict; all_boards; stim; stimboot; blt; bltboot; armtest ;;
    clean)   rm -rf build ;;
    *)       sed -n '2,47p' "$0"; exit 1 ;;
esac
