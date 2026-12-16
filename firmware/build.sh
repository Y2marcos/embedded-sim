#!/bin/sh
# Rebuild the test firmware fixtures with LLVM (clang >= 14 with the RISC-V target).
set -eu
cd "$(dirname "$0")"
OUT=../embsim-cli/tests/fixtures
# Debug info (for coverage line mapping) with paths relative to the repo.
DEBUG="-g -fdebug-prefix-map=$(pwd)=firmware"
mkdir -p "$OUT"
CFLAGS="--target=riscv32-unknown-elf -march=rv32imc -mabi=ilp32 -nostdlib -ffreestanding -fuse-ld=lld -Wl,-T,link.ld -Wl,--no-relax -Icommon -Wall -Wextra -Werror"
clang $CFLAGS -march=rv32i -o "$OUT/hello_asm.elf" hello/hello.S
clang $CFLAGS -O2 -o "$OUT/hello_c.elf" hello/crt0.S hello/hello_c.c
clang $CFLAGS -O2 $DEBUG -o "$OUT/logger.elf" common/crt0.S sensors/logger.c
for t in irq/irq_nested irq/plic_priority sensors/sensors watchdog/watchdog dma/dma flash/ota flash/flash_exec; do
    clang $CFLAGS -O2 -o "$OUT/$(basename $t).elf" common/crt0.S $t.c
done
clang $CFLAGS -march=rv32imac -O2 -o "$OUT/atomics.elf" common/crt0.S atomics/atomics.c
clang $CFLAGS -O2 -DPING -o "$OUT/link_ping.elf" common/crt0.S link/node.c
clang $CFLAGS -O2 -DPONG -o "$OUT/link_pong.elf" common/crt0.S link/node.c
clang $CFLAGS -O2 -o "$OUT/bench.elf" common/crt0.S bench/bench.c
clang $CFLAGS -O2 $DEBUG -o "$OUT/fuzz_target.elf" common/crt0.S fuzz/target.c
clang $CFLAGS -march=rv32imafdc -mabi=ilp32d -O2 $DEBUG -ffp-contract=off -fno-math-errno -o "$OUT/fpu.elf" common/crt0.S fpu/fpu.c
ls "$OUT"
