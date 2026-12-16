#!/bin/sh
# Build the OTA bootloader demo: bootloader + app v1 (in slot A) carrying
# app v2, as one ELF. Needs clang, lld, llvm-objcopy/llvm-nm and python3.
set -eu
cd "$(dirname "$0")"
B=build
mkdir -p "$B"
OUT=../../embsim-cli/tests/fixtures
CFLAGS="--target=riscv32-unknown-elf -march=rv32imc -mabi=ilp32 -nostdlib -ffreestanding -fuse-ld=lld -Wl,--no-relax -O2 -I. -I../common -Wall -Wextra -Werror"
entry() { llvm-nm "$1" | awk '$3 == "_start" { print "0x" $1 }'; }
app() { # version slot-origin output-image [extra flags]
    sed "s/@ORIGIN@/$(printf '0x%08x' $(($2 + 0x100)))/" slot.ld.in > "$B/slot$1.ld"
    clang $CFLAGS -Wl,-T,"$B/slot$1.ld" -DVERSION="$1" $4 -o "$B/app_v$1.elf" ../common/crt0.S app.c
    llvm-objcopy -O binary "$B/app_v$1.elf" "$B/app_v$1.bin"
    python3 mkimage.py "$B/app_v$1.bin" "$1" "$(entry "$B/app_v$1.elf")" "$3"
}
app 2 0x08020000 "$B/v2.img" ""
app 1 0x08010000 "$B/v1.img" "-DUPDATE_IMG=\"$B/v2.img\""
printf '.section .slot_a, "a"\n.incbin "%s"\n' "$B/v1.img" > "$B/slot_a.S"
clang $CFLAGS -Wl,-T,boot.ld -o "$OUT/ota_boot.elf" ../common/crt0.S boot.c "$B/slot_a.S"
echo "built $OUT/ota_boot.elf"
