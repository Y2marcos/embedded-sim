# embsim: deterministic RISC-V embedded system simulator

Runs unmodified bare-metal **RV32IMC** ELF firmware on a virtual MCU board.
All timing comes from a virtual cycle counter, so every run of the same
image is bit-for-bit identical.

## Status

| Phase | Scope | State |
|-------|-------|-------|
| 1 | Workspace, RV32IMC decoder + decode cache, SystemBus, SRAM, UART0, ELF loader, CLI | done |
| 2 | Event scheduler, CLINT, PLIC, WFI fast-forward, DMA, IWDG | done |
| 3 | NOR flash physics, TOML fault injection | planned |
| 4 | CoW snapshots, reverse execution, GDB RSP server | planned |

## Workspace

| Crate | Contents |
|-------|----------|
| `sim-core` | `Cpu` (RV32IMC, M-mode CSRs, precise traps and interrupts), `decode` (compressed instructions expanded to base ops), `DecodeCache` (halfword-indexed, range invalidation), `BusDevice` / `SystemBus`, `VirtualClock` (BinaryHeap event scheduler), `Machine` run loop with `wfi` fast-forward and cold reset. `no_std` + `alloc` with `--no-default-features` (builds for `riscv32imc-unknown-none-elf`). |
| `sim-peripherals` | `Sram` (4 KiB dirty-page bitmap), `Uart` (16-byte FIFOs, baud timing, IRQ, scripted RX), `Clint`, `Plic`, `Dma` (4 channels, bus master, flow control), `Iwdg`, read-only `Flash` array, reference `Board`. |
| `sim-debug` | Placeholder for the Phase 4 GDB server. |
| `sim-cli` | `embsim` binary, ELF loader (`object`), traced run loop. |

## Memory map

| Region | Base | Size |
|--------|------|------|
| Flash | `0x0800_0000` | 512 KiB (read-only from the bus until Phase 3) |
| SRAM | `0x2000_0000` | 128 KiB |
| CLINT | `0x0200_0000` | 64 KiB (`msip`, `mtimecmp` at `+0x4000`, `mtime` at `+0xBFF8`) |
| PLIC | `0x0C00_0000` | 64 MiB (sources 1..31, one M-mode context) |
| UART0 | `0x4000_0000` | 4 KiB, PLIC source 1 |
| DMA | `0x4000_1000` | 4 KiB, PLIC source 2 |
| IWDG | `0x4000_2000` | 4 KiB, cold reset on underflow |

Register maps are documented at the top of each device's source file.

## Usage

```sh
cargo run --release -p sim-cli -- run sim-cli/tests/fixtures/hello_c.elf
cargo run --release -p sim-cli -- run firmware.elf --trace --max-cycles 1000000
```

Firmware ends the run by sleeping in `wfi` when no device has any future
event that could wake it (for example `wfi` with `mie = 0` and no watchdog
running). Exit codes: 0 halted, 2 cycle limit, 3 lockup (fetch fault at the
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
* **Event-driven devices.** Each device reports its next deadline
  (`BusDevice::next_event`) to the `VirtualClock` heap. Devices are ticked
  only when due or when accessed, and a sleeping hart jumps straight to the
  next deadline. Ties are ordered by scheduling sequence, so runs are
  reproducible.
* **Interrupts.** CLINT drives `MSIP`/`MTIP`, the PLIC drives `MEIP` from
  level-sensitive device lines with priority/threshold arbitration and
  claim/complete. Priority between causes follows the privileged spec
  (MEI > MSI > MTI); nesting works by re-enabling `mstatus.MIE` in a handler.
* **Timing model.** 1 cycle per instruction, 2 for loads/stores and taken
  branches/jumps, 3 for `mul*`, 34 for `div*`/`rem*`, 3 for trap entry/`mret`.
