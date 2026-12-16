#!/bin/sh
# Build the FreeRTOS demo against the upstream kernel (MIT licence), pinned
# to a known commit. Usage: firmware/freertos/build.sh [kernel-dir]
set -eu
cd "$(dirname "$0")"
REV=c47de1b5fa835d94dca33d393ff0cd9a24fa4945
K=${1:-.kernel}
if [ ! -d "$K" ]; then
    git clone -q https://github.com/FreeRTOS/FreeRTOS-Kernel.git "$K"
    git -C "$K" checkout -q "$REV"
fi
P=$K/portable/GCC/RISC-V
OUT=../../embsim-cli/tests/fixtures
clang --target=riscv32-unknown-elf -march=rv32imac -mabi=ilp32 -nostdlib -ffreestanding \
    -fuse-ld=lld -Wl,-T,../link.ld -Wl,--no-relax -O2 \
    -I. -Ilibc -I../common -I"$K/include" -I"$P" -I"$P/chip_specific_extensions/RV32I_CLINT_no_extensions" \
    -o "$OUT/freertos.elf" \
    ../common/crt0.S main.c "$P/port.c" "$P/portASM.S" \
    "$K/tasks.c" "$K/queue.c" "$K/list.c" "$K/timers.c" "$K/portable/MemMang/heap_4.c"
echo "built $OUT/freertos.elf"
