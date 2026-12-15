# embsim: deterministic RISC-V embedded system simulator

Runs unmodified bare-metal **RV32IMC** ELF firmware on a virtual MCU board.
All timing comes from a virtual cycle counter, so every run of the same
image is bit-for-bit identical.

## Status

| Phase | Scope | State |
|-------|-------|-------|
| 1 | Workspace, RV32IMC decoder + decode cache, SystemBus, SRAM, UART0, ELF loader, CLI | done |
| 2 | Event scheduler, CLINT, WFI fast-forward, DMA, IWDG | planned |
| 3 | NOR flash physics, TOML fault injection | planned |
| 4 | CoW snapshots, reverse execution, GDB RSP server | planned |

## Workspace

| Crate | Contents |
|-------|----------|
| `sim-core` | `Cpu` (RV32IMC, M-mode CSRs, precise traps), `decode` (compressed instructions expanded to base ops), `DecodeCache` (halfword-indexed, range invalidation), `BusDevice` / `SystemBus`, `Machine` run loop. `no_std` + `alloc` with `--no-default-features` (builds for `riscv32imc-unknown-none-elf`). |
| `sim-peripherals` | `Sram` (4 KiB dirty-page bitmap), `Uart` (16-byte FIFOs, baud timing, IRQ), read-only `Flash` array, reference `Board`. |
| `sim-debug` | Placeholder for the Phase 4 GDB server. |
| `sim-cli` | `embsim` binary, ELF loader (`object`), traced run loop. |

## Memory map

| Region | Base | Size |
|--------|------|------|
| Flash | `0x0800_0000` | 512 KiB (read-only from the bus until Phase 3) |
| SRAM | `0x2000_0000` | 128 KiB |
| UART0 | `0x4000_0000` | 4 KiB window, IRQ 1 (register map in `sim-peripherals/src/uart.rs`) |

## Usage

```sh
cargo run --release -p sim-cli -- run sim-cli/tests/fixtures/hello_c.elf
cargo run --release -p sim-cli -- run firmware.elf --trace --max-cycles 1000000
```

Firmware ends the run by executing `wfi` with `mie = 0` (nothing could ever
wake it). Exit codes: 0 halted, 2 cycle limit, 3 lockup (fetch fault at the
trap vector), 1 usage/load error.

`firmware/` holds the test firmware sources; `firmware/build.sh` rebuilds the
fixtures with clang + lld.

## Design notes

* **Decode cache coherence.** `SystemBus` logs the address range of every
  write (CPU stores, loader, later DMA), and `Cpu::step` invalidates the
  matching cache slots before the next fetch, so self-modifying code works
  without `fence.i`.
* **No panics on bad firmware.** Unmapped, misaligned and protected accesses
  become `LoadAccessFault` / `StoreAccessFault` / `*AddressMisaligned`
  traps; undecodable or reserved encodings become `IllegalInstruction`.
* **No allocation in the hot loop.** Enforced by `sim-cli/tests/no_alloc.rs`
  with a counting global allocator.
* **Timing model.** 1 cycle per instruction, 2 for loads/stores and taken
  branches/jumps, 3 for `mul*`, 34 for `div*`/`rem*`, 3 for trap entry/`mret`.
