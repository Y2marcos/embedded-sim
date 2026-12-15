#!/bin/sh
# Rebuild the test firmware fixtures with LLVM (clang >= 14 with the RISC-V target).
set -eu
cd "$(dirname "$0")"
OUT=../sim-cli/tests/fixtures
mkdir -p "$OUT"
CFLAGS="--target=riscv32-unknown-elf -march=rv32imc -mabi=ilp32 -nostdlib -ffreestanding -fuse-ld=lld -Wl,-T,link.ld -Wl,--no-relax -Icommon -Wall -Wextra -Werror"
clang $CFLAGS -march=rv32i -o "$OUT/hello_asm.elf" hello/hello.S
clang $CFLAGS -O2 -o "$OUT/hello_c.elf" hello/crt0.S hello/hello_c.c
for t in irq/irq_nested watchdog/watchdog dma/dma flash/ota flash/flash_exec; do
    clang $CFLAGS -O2 -o "$OUT/$(basename $t).elf" common/crt0.S $t.c
done
clang $CFLAGS -march=rv32imac -O2 -o "$OUT/atomics.elf" common/crt0.S atomics/atomics.c
ls "$OUT"
