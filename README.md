# embsim: deterministic RISC-V embedded system simulator

[![CI](https://github.com/Y2marcos/embedded-sim/actions/workflows/ci.yml/badge.svg)](https://github.com/Y2marcos/embedded-sim/actions/workflows/ci.yml)

Runs unmodified bare-metal **RV32IMAFDC** ELF firmware on a virtual MCU board,
including stock FreeRTOS and Zephyr kernels, at about 150 MIPS on one host
core.
All timing comes from a virtual cycle counter, so every run of the same
image is bit-for-bit identical.

## Status

| Phase | Scope | State |
|-------|-------|-------|
| 1 | Workspace, RV32IMC decoder + decode cache, SystemBus, SRAM, UART0, ELF loader, CLI | done |
| 2 | Event scheduler, CLINT, PLIC, WFI fast-forward, DMA, IWDG | done |
| 3 | NOR flash physics, TOML fault injection | done |
| 4 | CoW snapshots, deterministic replay, GDB RSP server with reverse execution | done |
| + | A extension and Zicntr counters (FreeRTOS runs), UART socket links between boards, read/access watchpoints, OTA bootloader demo, VS Code setup, CI and benchmark | done |
| 3rd round | 4x faster interpreter, Zephyr board support, GPIO/SPI/I2C with sensor models, ns16550 UART1, lockstep multi-board mesh, user guide, examples, release packaging | done |
| 4th round | F/D floating point, record/replay of sensor input, profiling and LCOV coverage, coverage-guided fuzzer with fault injection, browser debugger with a rewindable timeline | done |

New here? Start with the [user guide](docs/guide.md) and the
[firmware template](examples/template/).

## Workspace

| Crate | Contents |
|-------|----------|
| `embsim-core` | `Cpu` (RV32IMAC, M-mode CSRs, `cycle`/`time`/`instret` counters, precise traps and interrupts), `decode` (compressed instructions expanded to base ops), `DecodeCache` (halfword-indexed, range invalidation), `BusDevice` / `SystemBus`, `VirtualClock` (BinaryHeap event scheduler), `Machine` run loop with `wfi` fast-forward and cold reset. `no_std` + `alloc` with `--no-default-features` (builds for `riscv32imc-unknown-none-elf`). |
| `embsim-peripherals` | `Sram` (4 KiB dirty-page bitmap), `Uart` (16-byte FIFOs, baud timing, IRQ, scripted RX), `Clint`, `Plic`, `Dma` (4 channels, bus master, flow control), `Iwdg`, NOR `Flash` controller, `SysCtl` (reset cause), `Gpio`, `Spi` + accelerometer, `I2c` + temperature sensor and EEPROM, `Ns16550` (UART1), `faults` (TOML scripts + injector), `mesh` (lockstep multi-board), reference `Board`. |
| `embsim-debug` | GDB remote serial protocol server: breakpoints, write/read/access watchpoints, registers and memory, single step, reverse step/continue, `monitor rewind`/`fault brownout`/`stats`. |
| `embsim-cli` | `embsim` binary, ELF loader (`object`), traced run loop. |

## Memory map

| Region | Base | Size |
|--------|------|------|
| Flash | `0x0800_0000` | 512 KiB NOR array, 4 KiB sectors |
| Flash controller | `0x0808_0000` | 4 KiB, PLIC source 3 |
| SRAM | `0x2000_0000` | 128 KiB |
| CLINT | `0x0200_0000` | 64 KiB (`msip`, `mtimecmp` at `+0x4000`, `mtime` at `+0xBFF8`) |
| PLIC | `0x0C00_0000` | 64 MiB (sources 1..31, one M-mode context; 32..1023 read as zero) |
| UART0 | `0x4000_0000` | 4 KiB, PLIC source 1 |
| DMA | `0x4000_1000` | 4 KiB, PLIC source 2 |
| IWDG | `0x4000_2000` | 4 KiB, cold reset on underflow |
| GPIO | `0x4000_3000` | 4 KiB, 32 pins, PLIC source 4 |
| SYSCTL | `0x4000_4000` | 4 KiB, reset cause and software reset |
| SPI0 | `0x4000_5000` | 4 KiB, accelerometer on CS0, PLIC source 5 |
| I2C0 | `0x4000_6000` | 4 KiB, temperature sensor `0x48`, EEPROM `0x50`, PLIC source 6 |
| UART1 (ns16550) | `0x4000_7000` | 4 KiB, registers 4 bytes apart, PLIC source 7 |
| Fault injector | `0x4000_F000` | only mapped when a fault script is installed |

Register maps are documented at the top of each device's source file.

## Usage

```sh
cargo run --release -p embsim-cli -- run embsim-cli/tests/fixtures/hello_c.elf
cargo run --release -p embsim-cli -- run firmware.elf --trace --max-cycles 1000000
```

Firmware ends the run by sleeping in `wfi` when no device has any future
event that could wake it (for example `wfi` with `mie = 0` and no watchdog
running). Exit codes: 0 halted, 2 cycle limit, 3 lockup (fetch fault at the
trap vector), 1 usage/load error.

Fault injection:

```sh
cargo run --release -p embsim-cli -- run embsim-cli/tests/fixtures/ota.elf \
    --fault-script firmware/faults/erase_brownout.toml
```

See `embsim-peripherals/src/faults.rs` for the script format (brownout at a
cycle or at a fraction of the Nth flash program/erase, bit flips at a cycle).

Debugging with GDB (any RISC-V capable GDB, e.g. `gdb-multiarch`):

```sh
cargo run --release -p embsim-cli -- run embsim-cli/tests/fixtures/hello_c.elf --gdb --gdb-port 3333
gdb-multiarch embsim-cli/tests/fixtures/hello_c.elf \
    -ex 'set architecture riscv:rv32' -ex 'target remote :3333'
```

Inside GDB, `break`, `stepi`, `continue`, `reverse-stepi` and
`reverse-continue` work as usual, as do `watch`, `rwatch` and `awatch`
(write, read and access watchpoints; write watchpoints also catch DMA).
Monitor commands:

| Command | Effect |
|---------|--------|
| `monitor rewind <cycles>` | Go back that many virtual cycles (then `maint flush register-cache`). |
| `monitor fault brownout` | Cut power now: flash operations abort, the board cold-resets. |
| `monitor stats` | Cycles, timeline position, IPC, host MIPS, interrupt/exception/reset counters, snapshot memory. |

The debugger records its own interventions (memory and register writes,
brownouts) with their timeline position and replays them when you go back
and forward again, so the replayed run is the one you saw.

Linking two boards over UART0 (Unix domain sockets): one side listens, the
other connects. UART0 output also goes to each process's stdout.

```sh
embsim run embsim-cli/tests/fixtures/link_pong.elf --uart-listen /tmp/uart.sock --uart-log pong.rxlog &
embsim run embsim-cli/tests/fixtures/link_ping.elf --uart-socket /tmp/uart.sock
# Reproduce the pong board's run alone, bit for bit, from what it received:
embsim run embsim-cli/tests/fixtures/link_pong.elf --uart-replay pong.rxlog
```

Received bytes reach UART0 at the current virtual cycle, at the UART's baud
rate. A board asleep with nothing else to wake it waits for its peer instead
of halting. Host I/O timing makes a linked run itself non-deterministic, which
is what `--uart-log` / `--uart-replay` are for.

OTA bootloader demo (`firmware/ota_boot/`): a bootloader boots the newest
valid image of two flash slots; app v1 installs v2 into slot B (payload, then
header, commit word last) and resets. Cut the power while the commit word is
being programmed and watch it fall back to v1 and finish the update:

```sh
embsim run embsim-cli/tests/fixtures/ota_boot.elf --fault-script firmware/faults/ota_boot_commit.toml
```

`embsim-cli/tests/ota_boot.rs` sweeps the power cut across the sector erase and
every stage of programming; every run must end in v2 without bricking.

FreeRTOS: `firmware/freertos/` builds the upstream kernel (pinned commit,
`RV32I_CLINT_no_extensions` port) with tasks, a queue, a mutex and a software
timer; it runs unmodified (`embsim-cli/tests/fixtures/freertos.elf`).

GPIO and sensors (`firmware/sensors/`): drive an input pin at a virtual
cycle with `--gpio PIN=LEVEL@CYCLE` (repeatable). Sensor readings are set by
the host API (`Accelerometer::set`, `TempSensor::set_millicelsius`), never by
host clocks:

```sh
embsim run embsim-cli/tests/fixtures/sensors.elf --gpio 1=1@40000
```

Lockstep mesh: several boards in one process on one virtual clock, UART0s
linked in pairs. A byte sent at cycle `c` arrives at `c + latency`; the
latency is also the lockstep quantum, so the whole mesh replays bit for bit
without logs. Output lines are prefixed with the board number.

```sh
embsim mesh embsim-cli/tests/fixtures/link_ping.elf embsim-cli/tests/fixtures/link_pong.elf --latency 200
embsim mesh a.elf b.elf c.elf d.elf --link 0-1 --link 2-3   # links are point to point
```

Zephyr: `zephyr/` is an out-of-tree board (`embsim_rv32`) and SoC. Build any
Zephyr app for it with the host clang/lld (no Zephyr SDK needed); the console
is the ns16550 UART1:

```sh
west build -b embsim_rv32 samples/synchronization -- \
    -DBOARD_ROOT=/path/to/embedded-sim/zephyr -DSOC_ROOT=/path/to/embedded-sim/zephyr \
    -DZEPHYR_TOOLCHAIN_VARIANT=host/llvm -DCONFIG_LLVM_USE_LLD=y
embsim run build/zephyr/zephyr.elf
```

`zephyr/build-samples.sh` rebuilds the checked-in `hello_world`,
`synchronization` and `philosophers` fixtures from a pinned Zephyr commit;
CI checks they come out byte-identical.

VS Code: `.vscode/launch.json` (C/C++ extension + `gdb-multiarch`) starts
`embsim --gdb` through a background task and attaches. Choose the ELF with
`embsim.firmware` in `.vscode/settings.json`. In the Debug Console use
`-exec monitor stats`, `-exec monitor rewind 10000`, `-exec reverse-stepi`.
The tasks `embsim: run Zephyr sample` and `embsim: Zephyr tests` (Terminal >
Run Task) run the Zephyr fixtures and their tests.

Benchmark: `cargo bench -p embsim-cli --bench mips` prints host MIPS for a
compute kernel (with and without snapshots), FreeRTOS and the atomics test;
CI publishes the table in the job summary. On one core of the development
container:

| Workload | Before round 3 | Now |
|----------|---------------:|----:|
| compute | 37 | 148 |
| compute + snapshots | 25 | 144 |
| FreeRTOS | 19 | 72 |
| atomics | 18 | 50 |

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
* **No allocation in the hot loop.** Enforced by `embsim-cli/tests/no_alloc.rs`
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
* **NOR flash.** Programming ANDs into the array, only erases set bits, and
  program/erase take virtual time. While busy the array is unreadable, so
  code executing from flash stalls (the stall is fast-forwarded to the
  completion event). A brownout mid-operation leaves each affected bit
  flipped with probability `elapsed / duration`, from a seeded PRNG, so
  corruption is reproducible. Completed operations invalidate the decode
  cache.
* **Timing model.** 1 cycle per instruction, 2 for loads/stores and taken
  branches/jumps, 3 for `mul*`, 34 for `div*`/`rem*`, 3 for trap entry/`mret`.
* **Snapshots and replay.** RAM and flash are paged (4 KiB); a snapshot
  holds the CPU, CSRs, scheduler and device registers plus a page table of
  `Rc`-shared pages, so each new snapshot copies only the pages written
  since the previous one. `SnapshotRing` takes one every 50k virtual cycles
  (64 kept). Seeking to any step restores the nearest earlier snapshot and
  re-executes; because nothing in the core reads host time, the result is
  bit-for-bit identical (tested across flash operations, brownouts, watchdog
  resets, nested interrupts and DMA). Reverse step/continue search backwards
  segment by segment between snapshots.
* **Breakpoints** are checked against the pc before each step rather than
  patched into memory as `ebreak`, so they work in flash and never change
  the firmware image or the decode cache.
* **Atomics and counters.** `lr.w`/`sc.w` keep a reservation (cleared by
  traps and saved in snapshots); AMOs are a single read-modify-write on the
  bus and report store/AMO faults. `time`/`timeh` read the CLINT's `mtime`;
  the hpm counters, `mcountinhibit` and `mstatush` read as zero.
* **Fast path.** `Machine::run` executes bursts of instructions back to
  back while no device needs servicing: SRAM and flash reads are marked
  passive so they do not dirty the bus, and `SystemBus::advance` returns a
  cached interrupt state when nothing changed and no deadline is due. The
  debugger and `--trace` still use single `step()`s, and the golden outputs
  of every fixture (cycles, instructions, UART bytes) are unchanged.
* **Tracing** (`--trace`) steps exactly like an untraced run (tested for
  every fixture) and also logs interrupts, sleep fast-forwards and resets.
