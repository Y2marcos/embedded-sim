# Needs clang and lld with the RISC-V target (clang >= 14).
# When you copy this directory elsewhere, also copy firmware/common/board.h,
# firmware/common/crt0.S and firmware/link.ld and point COMMON/LDSCRIPT at them.
COMMON   ?= ../../firmware/common
LDSCRIPT ?= ../../firmware/link.ld
ifeq ($(origin CC),default)
CC := clang
endif
CFLAGS   := --target=riscv32-unknown-elf -march=rv32imac -mabi=ilp32 -O2 -g \
            -nostdlib -ffreestanding -fuse-ld=lld -Wl,-T,$(LDSCRIPT) -Wl,--no-relax \
            -I$(COMMON) -Wall -Wextra -Werror

blinky.elf: main.c $(COMMON)/crt0.S $(COMMON)/board.h $(LDSCRIPT)
	$(CC) $(CFLAGS) -o $@ $(COMMON)/crt0.S main.c

run: blinky.elf
	cargo run --release -q -p embsim-cli -- run blinky.elf --gpio 1=1@3000000 --gpio 1=0@3100000

clean:
	rm -f blinky.elf

.PHONY: run clean
