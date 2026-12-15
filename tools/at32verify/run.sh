#!/bin/sh
# Checks the registers and bit positions src/plat/at32f435 uses against the AT32F4xx
# header in rusEFI's ChibiOS tree (the register map rusEFI runs on AT32F435 hardware).
# Not part of build.sh: it needs a rusEFI checkout, arm-none-eabi-gcc and qemu-system-arm.
#
#   RUSEFI=/path/to/rusefi sh tools/at32verify/run.sh
#
# art.c / art2.c list the registers and bits by the vendor header's names, mine.c / mine2.c
# the same by the names and numbers cefi's code uses; main.c compares them, running on the
# Cortex-M4 under QEMU (only addresses are computed, no register is read or written).
# Prints "checked N, 0 problems" twice when everything agrees.
set -e
: "${RUSEFI:?set RUSEFI to a rusEFI checkout}"
R=$(cd "$(dirname "$0")/../.." && pwd)
V=$R/tools/at32verify
E=$RUSEFI/firmware/ChibiOS/os/common/ext
OUT=${OUT:-$R/build/at32verify}
F="-std=gnu99 -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -O1"
mkdir -p "$OUT"
cd "$OUT"
arm-none-eabi-gcc $F -DAT32F435xx -I"$E/Artery/AT32F4xx" -I"$E/ARM/CMSIS/Core/Include" -I"$V" -c "$V/art.c" -o art.o
arm-none-eabi-gcc $F -DAT32F435xx -I"$E/Artery/AT32F4xx" -I"$E/ARM/CMSIS/Core/Include" -I"$V" -c "$V/art2.c" -o art2.o
arm-none-eabi-gcc $F -I"$R/src/plat/at32f435" -I"$V" -c "$V/mine.c" -o mine.o
arm-none-eabi-gcc $F -I"$V" -c "$V/mine2.c" -o mine2.o
arm-none-eabi-gcc $F -I"$V" -c "$V/main.c" -o main.o
arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -nostartfiles --specs=rdimon.specs \
    -T "$R/src/plat/qemu/mps2.ld" "$R/src/plat/qemu/start.c" art.o art2.o mine.o mine2.o main.o -o v.elf -lrdimon
timeout 60 qemu-system-arm -M mps2-an386 -nographic -monitor none -serial none \
    -semihosting-config enable=on,target=native -kernel v.elf
