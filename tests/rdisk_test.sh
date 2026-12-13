#!/bin/sh
# rdisk_test.sh - the USB ramdisk volume (ce_rdisk) written out by tools/mkrdisk.c must be
# a file system dosfstools accepts, and mdir/mtools (when present) must list and extract
# the files unchanged. Skipped, with a message, where fsck.fat is not installed.
set -e
cd "$(dirname "$0")/.."
CC=${CC:-cc}
mkdir -p build/host
$CC -std=c99 -O1 -Wall -Wextra -Werror -Isrc/core tools/mkrdisk.c src/core/ce_rdisk.c \
    src/core/ce_math.c src/core/p_util.c -o build/host/mkrdisk
./build/host/mkrdisk build/host/rdisk.img ini/cefi.ini README.md
fsck=$(command -v fsck.fat || command -v dosfsck || echo /usr/sbin/fsck.fat)
if [ ! -x "$fsck" ]; then
    echo "rdisk_test: fsck.fat not found, image not checked"
    exit 0
fi
"$fsck" -n -v build/host/rdisk.img > build/host/rdisk.fsck 2>&1 || {
    cat build/host/rdisk.fsck
    echo "rdisk_test: fsck.fat rejects the image" >&2
    exit 1
}
grep -q "12 bit entries" build/host/rdisk.fsck || { cat build/host/rdisk.fsck; echo "rdisk_test: not FAT12" >&2; exit 1; }
if command -v mcopy >/dev/null 2>&1; then
    mcopy -n -i build/host/rdisk.img ::CEFI.INI build/host/rdisk.ini.out
    cmp build/host/rdisk.ini.out ini/cefi.ini
fi
echo "rdisk_test: ok (fsck.fat accepts the image)"
