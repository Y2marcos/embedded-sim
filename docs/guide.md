# embsim user guide

embsim runs RISC-V microcontroller firmware (RV32IMAC, machine mode) on a
virtual board. Time comes only from a virtual cycle counter, so a run of the
same image with the same inputs is identical every time: same output, same
cycle counts, same interrupts at the same instructions. This guide covers
installing it, writing firmware for the board, the devices, the command
line, debugging, multi-board runs, fault injection and Zephyr.

Contents:

1. [Install](#install)
2. [First run](#first-run)
3. [Writing firmware](#writing-firmware)
4. [The board](#the-board)
5. [Command line](#command-line)
6. [Debugging with GDB and VS Code](#debugging)
7. [Inputs, sensors and GPIO](#inputs-sensors-and-gpio)
8. [Several boards](#several-boards)
9. [Fault injection](#fault-injection)
10. [FreeRTOS](#freertos)
11. [Zephyr](#zephyr)
12. [Record and replay real sensor data](#record-and-replay)
13. [Profiling and coverage](#profiling-and-coverage)
14. [Fuzzing](#fuzzing)
15. [Browser debugger](#browser-debugger)
16. [Floating point](#floating-point)
17. [Using embsim as a library](#library)
18. [Troubleshooting](#troubleshooting)

## Install

You need Rust 1.85 or newer.

```sh
git clone https://github.com/Y2marcos/embedded-sim
cd embedded-sim
cargo install --path embsim-cli     # installs the `embsim` binary
```

Or run it in place with `cargo run --release -p embsim-cli -- <args>`. Release
builds matter: a debug build is about 20 times slower.

To build firmware you need clang and lld with the RISC-V target (any LLVM
from 14 on; `apt install clang lld` on Debian/Ubuntu). A GDB that knows
RISC-V (`gdb-multiarch`, or `riscv64-unknown-elf-gdb`) is needed only for
debugging.

## First run

```sh
embsim run embsim-cli/tests/fixtures/hello_c.elf
```

```
[embsim] loaded embsim-cli/tests/fixtures/hello_c.elf (entry 0x08000000)
HELLO
fib(30)=832040
...
[embsim] halted (asleep in wfi, nothing left to wake it) at 0x...; ... cycles, ...
```

Lines starting with `[embsim]` go to stderr; everything the firmware prints
on its UARTs goes to stdout, so `embsim run fw.elf > out.txt` captures just
the firmware's output.

A run ends when:

| Exit code | Why |
|-----------|-----|
| 0 | The firmware is asleep in `wfi` and nothing can wake it (for example interrupts disabled and no watchdog running). This is how firmware says "done". |
| 2 | `--max-cycles` was reached (default 100,000,000). RTOS kernels that idle forever end this way. |
| 3 | Lockup: a trap happened and the trap vector itself could not be fetched. |
| 1 | Bad arguments, unreadable ELF, or a load error. |

## Writing firmware

[`examples/template/`](../examples/template/) is a complete starting point:
a timer interrupt blinks an LED on GPIO pin 0, a button on pin 1 raises an
external interrupt, and the program prints over UART0 and halts.

```sh
cd examples/template
make
embsim run blinky.elf --gpio 1=1@3000000 --gpio 1=0@3100000
```

```
template: hello from embsim
template: 10 blinks, 1 button press(es), mtime=10007417
```

The pieces:

* **`firmware/link.ld`**: code and read-only data in flash at `0x0800_0000`
  (the reset vector is the start of flash), data and stack in SRAM at
  `0x2000_0000`.
* **`firmware/common/crt0.S`**: sets the stack and `mtvec`, copies `.data`,
  clears `.bss`, calls `main`, and halts when `main` returns. Its trap entry
  saves the caller-saved registers and calls
  `void trap_handler(uint32_t mcause, uint32_t mepc)`, which you write.
* **`firmware/common/board.h`**: register addresses and small helpers
  (`puts_`, `put_u32`, `mtime`, `set_mtimecmp`, flash programming, CSR
  macros).

Compile flags that matter: `--target=riscv32-unknown-elf -march=rv32imac
-mabi=ilp32 -nostdlib -ffreestanding -fuse-ld=lld -Wl,--no-relax`.
`-march=rv32imc` works too; the core implements I, M, A, C, Zicsr, Zifencei
and Zicntr.

Rust firmware works as well: build for `riscv32imac-unknown-none-elf` with a
linker script that uses the same memory map.

### Timing

Every instruction has a fixed cost: 1 cycle, 2 for loads, stores and taken
branches or jumps, 3 for multiplies, 34 for divides, 3 for trap entry and
`mret`. The CLINT's `mtime` counts CPU cycles (one tick per cycle by
default). The Zephyr board files call this 10 MHz, so 10,000,000 cycles is
one virtual second; for bare-metal code you can pick any convention.

`wfi` is free: when the core sleeps, the simulator jumps straight to the next
device event. A program that sleeps most of the time simulates very fast.

## The board

| Device | Base | IRQ (PLIC source) | Notes |
|--------|------|-------------------|-------|
| Flash | `0x0800_0000` | | 512 KiB NOR, 4 KiB sectors, execute in place |
| Flash controller | `0x0808_0000` | 3 | unlock keys, program, sector erase |
| SRAM | `0x2000_0000` | | 128 KiB |
| CLINT | `0x0200_0000` | (MTIP/MSIP) | `mtimecmp` at `+0x4000`, `mtime` at `+0xBFF8` |
| PLIC | `0x0C00_0000` | (MEIP) | SiFive layout, sources 1..31, one context |
| UART0 | `0x4000_0000` | 1 | simple UART, baud timing, scripted RX |
| DMA | `0x4000_1000` | 2 | 4 channels, memory and peripheral pacing |
| IWDG | `0x4000_2000` | | independent watchdog, cold reset on expiry |
| GPIO | `0x4000_3000` | 4 | 32 pins, edge interrupts |
| SYSCTL | `0x4000_4000` | | reset cause, software reset |
| SPI0 | `0x4000_5000` | 5 | accelerometer on chip select 0 |
| I2C0 | `0x4000_6000` | 6 | temperature sensor at `0x48`, 256-byte EEPROM at `0x50` |
| UART1 | `0x4000_7000` | 7 | 16550-compatible, registers 4 bytes apart |

Every device's register map is a table at the top of its source file in
`embsim-peripherals/src/` (for example `gpio.rs`, `spi.rs`, `i2c.rs`). The
interrupt controller follows the RISC-V privileged spec: set a source's
priority above the threshold and enable it in the PLIC, set `mie.MEIE` and
`mstatus.MIE`, then claim in the handler and write the id back to complete.

Accesses to unmapped addresses, misaligned accesses and undecodable
instructions become the architectural traps (`mcause` 1, 2, 4, 5, 6, 7), never
a simulator crash. `firmware/` has a test program for each device that is a
good reference for driving it.

## Command line

```
embsim run <ELF> [options]
embsim mesh <ELF>... [--link A-B]... [--latency N] [--max-cycles N]
```

`run` options:

| Option | Effect |
|--------|--------|
| `--max-cycles N` | Stop after N virtual cycles. |
| `--trace` | Print every instruction to stderr, plus interrupts, sleeps and resets. The run is otherwise identical. |
| `--gpio PIN=LEVEL@CYCLE` | Drive a GPIO input at a cycle. Repeatable. |
| `--fault-script FILE.toml` | Install brownouts and bit flips (see [Fault injection](#fault-injection)). |
| `--gdb`, `--gdb-port N` | Wait for GDB instead of running (default port 3333). |
| `--uart-listen PATH`, `--uart-socket PATH` | Link UART0 to another embsim process over a Unix socket. |
| `--uart-log FILE`, `--uart-replay FILE` | Record what UART0 received in a linked run, and replay it later without the peer. |
| `--inputs FILE`, `--inputs-csv SOURCE=FILE` | Replay an input trace, or import a CSV sensor log (see [Record and replay](#record-and-replay)). |
| `--input-stream FILE\|-`, `--record-inputs FILE`, `--cpu-hz N`, `--no-pace` | Feed live input lines while running, and save everything received as a replayable trace. |
| `--profile`, `--profile-top N`, `--lcov FILE` | Hot functions and coverage report; LCOV output (see [Profiling](#profiling-and-coverage)). |
| `--web`, `--web-port N` | Open the browser debugger instead of running (default port 8080). |

`embsim fuzz <ELF>` is described in [Fuzzing](#fuzzing).

The run summary on stderr includes host MIPS. Expect around 150 MIPS for
compute-bound code on a recent x86 core, less for interrupt-heavy code.

## Debugging

```sh
embsim run fw.elf --gdb
gdb-multiarch fw.elf -ex 'set architecture riscv:rv32' -ex 'target remote :3333'
```

Breakpoints, `stepi`, `continue`, watchpoints (`watch`, `rwatch`, `awatch`;
write watchpoints also see DMA writes), registers and memory work as usual.
Because the run is deterministic, **reverse execution works**:
`reverse-stepi`, `reverse-continue`, and `monitor rewind <cycles>`.

Monitor commands: `monitor stats` (cycles, IPC, interrupt and reset counts,
snapshot memory), `monitor rewind <cycles>`, `monitor fault brownout` (cut
power now).

**VS Code**: open the repository folder. `.vscode/launch.json` has a
"embsim: debug firmware" configuration (needs the Microsoft C/C++ extension
and `gdb-multiarch`); pick the ELF in `.vscode/settings.json`
(`embsim.firmware`) and press F5. Under Terminal > Run Task you also find
"embsim: run Zephyr sample" and "embsim: Zephyr tests".

## Inputs, sensors and GPIO

Inputs are given at virtual cycles, never read from the host, so runs stay
repeatable.

* **GPIO inputs**: `--gpio 1=1@40000` raises pin 1 at cycle 40,000. From
  Rust, `Gpio::schedule_input(cycle, pin, level)`; every output change is
  available, timestamped, from `Gpio::output_log()`.
* **UART RX**: `Uart::schedule_rx(cycle, bytes)` and
  `Ns16550::schedule_rx(cycle, bytes)`.
* **Sensors**: the accelerometer reads `(0, 0, 1000)` mg and the
  temperature sensor 21.50 °C until changed with `Accelerometer::set(x, y, z)`
  and `TempSensor::set_millicelsius(t)`. Their register maps are in
  `embsim-peripherals/src/sensors.rs`; the parts are generic, not copies of any
  vendor's device.

`firmware/sensors/sensors.c` reads all of them, round-trips the EEPROM and
waits for a button press:

```sh
embsim run embsim-cli/tests/fixtures/sensors.elf --gpio 1=1@40000
```

## Several boards

**In one process, deterministic (`mesh`)**: boards share one virtual clock
and their UART0s are wired in pairs. A byte that leaves one board at cycle
`c` arrives at the other at `c + latency`. The latency is also the lockstep
quantum, so no board can receive a byte in its past, and the mesh replays
exactly.

```sh
embsim mesh embsim-cli/tests/fixtures/link_ping.elf embsim-cli/tests/fixtures/link_pong.elf
embsim mesh a.elf b.elf c.elf d.elf --link 0-1 --link 2-3 --latency 500
```

Each board's output lines are prefixed `[0] `, `[1] `, and so on. The run
ends when every board has halted and no bytes are in flight, or at
`--max-cycles`. From Rust, `embsim_peripherals::mesh::Mesh` gives access to each
board between runs.

**In separate processes (sockets)**: `--uart-listen` / `--uart-socket`
connect two embsim processes, possibly a board and a host tool. This is not
deterministic because host scheduling decides when bytes arrive; record with
`--uart-log` and replay one side exactly with `--uart-replay`.

## Fault injection

A TOML script cuts power or flips bits at chosen moments:

```toml
seed = 42                       # corruption pattern seed (optional)

[[fault]]                       # power cut at an absolute cycle
kind = "brownout"
at_cycle = 150000

[[fault]]                       # power cut half-way through the 2nd sector erase
kind = "brownout"
on = "flash_erase"              # or "flash_program"
occurrence = 2
progress = 0.5

[[fault]]                       # single-event upset in memory
kind = "bitflip"
at_cycle = 2000
address = 0x08070010
bit = 3
```

```sh
embsim run embsim-cli/tests/fixtures/ota.elf --fault-script firmware/faults/erase_brownout.toml
```

A brownout during a flash operation corrupts the affected bits with a
probability that grows with how far the operation got, from a seeded random
generator, so the same script always produces the same corruption. See
`embsim-peripherals/src/faults.rs` for every field, and
`firmware/ota_boot/` plus `embsim-cli/tests/ota_boot.rs` for a bootloader that
is tested against a power cut at every stage of an update.

## FreeRTOS

`firmware/freertos/` builds the upstream kernel (pinned commit, the
`RV32I_CLINT_no_extensions` port) unmodified, with tasks, a queue, a mutex
and a software timer. Copy its `FreeRTOSConfig.h` and build script for your
own FreeRTOS projects; `configMTIME_BASE_ADDRESS` and
`configMTIMECMP_BASE_ADDRESS` point at the CLINT.

## Zephyr

`zephyr/` contains an out-of-tree board, `embsim_rv32`, with its SoC and
devicetree: flash, SRAM, the CLINT machine timer, the PLIC, and UART1 as the
console (Zephyr's stock `ns16550` driver). Zephyr's kernel, scheduler,
timers and printk run unmodified.

One-time setup (no Zephyr SDK needed; your host clang and lld are enough):

```sh
python3 -m venv ~/zephyr-venv && . ~/zephyr-venv/bin/activate
pip install west
west init ~/zephyrproject && cd ~/zephyrproject && west update --narrow -o=--depth=1
pip install -r zephyr/scripts/requirements-base.txt
```

Build and run an application:

```sh
cd ~/zephyrproject/zephyr
west build -b embsim_rv32 samples/synchronization -- \
    -DBOARD_ROOT=/path/to/embedded-sim/zephyr \
    -DSOC_ROOT=/path/to/embedded-sim/zephyr \
    -DZEPHYR_TOOLCHAIN_VARIANT=host/llvm -DCONFIG_LLVM_USE_LLD=y
embsim run build/zephyr/zephyr.elf --max-cycles 50000000
```

```
*** Booting Zephyr OS build ... ***
thread_a: Hello World from cpu 0 on embsim_rv32!
thread_b: Hello World from cpu 0 on embsim_rv32!
...
```

[`examples/zephyr-app/`](../examples/zephyr-app/) is a small application
with a kernel timer, a semaphore, a message queue and a producer thread.

Notes:

* `CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC` is 10,000,000, so `k_msleep(500)` is
  5,000,000 virtual cycles.
* Zephyr idles forever, so its runs end at `--max-cycles` (exit code 2).
  Idle time is fast-forwarded, so long `--max-cycles` values are cheap.
* Tested with the Zephyr commit pinned in `zephyr/build-samples.sh` (4.5
  development). The GCC-based Zephyr SDK should work too; the board then
  uses libgcc instead of the small 64-bit division shim in
  `zephyr/soc/embsim/`.
* There are no Zephyr drivers yet for the GPIO, SPI and I2C blocks; use
  their registers directly, or write a driver against the register maps.

## Record and replay

A small input device (`InputPlayer`, mapped at `0x4000_E000`, invisible to
firmware) applies timestamped stimuli: accelerometer and temperature
readings, GPIO levels and UART0 bytes. An input trace is plain text:

```
# embsim input trace v1
20000 accel 12 -40 1003
40000 temp 23750
60000 gpio 1 1
80000 uart0 "hello\n"
```

```sh
# Import a real sensor log (first column: cycle, time_s, time_ms or time_us)
embsim run fw.elf --inputs-csv accel=walk.csv --inputs-csv temp=room.csv
# Feed lines live from a device bridge (or stdin with -), paced to --cpu-hz,
# and record exactly what the firmware saw
my-sensor-bridge | embsim run fw.elf --input-stream - --record-inputs run.inputs
# Replay it later, bit for bit, as often as needed
embsim run fw.elf --inputs run.inputs
```

Live lines are `accel X Y Z`, `temp MILLIDEGREES`, `gpio PIN LEVEL` or
`uart0 TEXT`, optionally prefixed with a cycle. A live run itself depends on
when lines arrive; the recorded trace does not.

## Profiling and coverage

```sh
embsim run fw.elf --profile            # report on stderr
embsim run fw.elf --lcov fw.info       # genhtml fw.info -o cov/
```

The report lists the hottest functions (cycles, instructions, calls), the
share of instructions executed, functions never entered, and conditional
branches that only ever went one way, with source lines when the ELF has
DWARF line info (`-g`). Cycles spent asleep in `wfi` and in interrupt entry
are reported separately. Profiling does not change the run.

## Fuzzing

```sh
embsim fuzz fw.elf --runs 5000 --budget 500000 --seed 1
```

Each run restores a snapshot (power-on, `--start-cycle` or
`--start-symbol main`), applies a mutated set of inputs and faults
(`--mutate accel,temp,gpio,uart,brownout,flash-brownout,bitflip` or `all`)
and keeps any case that reaches new code (edge hit counts). A crash is an
exception, a lockup, a watchdog reset (unless `--allow-watchdog`) or UART0
output matching `--crash-on TEXT` (default `PANIC`). Crashes are de-duplicated
by location, minimised, checked to reproduce from power-on, and saved in
`--out` (default `fuzz-out/`) as an input trace and a fault script, with the
command that replays them:

```sh
embsim run fw.elf --inputs fuzz-out/fw-crash-12.inputs --fault-script fuzz-out/fw-crash-12.toml
```

The same seed finds the same crashes in the same order. The exit code is 4
when crashes were found. `firmware/fuzz/target.c` has three planted bugs to try
it on.

## Browser debugger

```sh
embsim run fw.elf --web          # then open http://127.0.0.1:8080
```

The page shows the disassembly (click the gutter for a breakpoint),
registers with changes highlighted, CSRs, FP registers, a memory viewer
(type an address, a register name or a symbol), UART0 output and a timeline
of traps, interrupts, resets, UART lines and your own actions. Click or drag
on the timeline, or click an event, to jump to that moment; scroll to zoom.
Keys: `S` step, `B` step back, `C` continue, `P` pause, `R` reverse continue.
**Brownout** cuts power at the current moment and replaces the future.
All other options of `run` (inputs, fault scripts) apply. The server only
answers on localhost and refuses requests from other web sites.

## Floating point

The core implements the F and D extensions (`misa` reports RV32IMAFDC) in
software IEEE 754, bit-exact on every host: all rounding modes, exception
flags, NaN boxing and canonical NaNs. Build with
`-march=rv32imafdc -mabi=ilp32d` and set `mstatus.FS` in startup code
(`firmware/common/crt0.S` does it when `__riscv_flen` is defined); FP
instructions trap as illegal while `FS` is off. GDB sees the FP registers and
`fflags`/`frm`/`fcsr`. RV64 is not supported.

## Library

The crates can be embedded in your own Rust tests:

```rust
use embsim_cli::load_elf;
use embsim_core::RunExit;
use embsim_peripherals::{Board, BoardConfig, Uart};

let mut m = Board::build(BoardConfig { capture_uart: true, ..Default::default() })?;
load_elf(&mut m, &std::fs::read("fw.elf")?)?;
m.bus.device_mut::<Uart>().unwrap().schedule_rx(10_000, b"ping\n");
let exit = m.run(5_000_000);
assert!(matches!(exit, RunExit::WfiHalt { .. }));
let out = m.bus.device_mut::<Uart>().unwrap().captured_string();
```

`embsim-core` builds without `std` (`--no-default-features`, needs `alloc`), so
the CPU and bus can run on embedded hosts too.
`Machine::save_state` / `restore_state` let a test fork a run at any point,
and `embsim_core::snapshot::SnapshotRing` keeps cheap copy-on-write snapshots
for seeking backwards.

## Troubleshooting

* **Nothing printed, run ends at the cycle limit.** Check that the firmware
  enables the UART's transmitter (`UART0_CTRL = UART_TXEN`) and that the
  ELF's entry is the start of flash. `--trace --max-cycles 5000` shows the
  first instructions.
* **Trap loop at a fixed address.** Run with `--trace` and look for the
  `trap:` lines: they give the cause and the faulting address, for example an
  access to a device address that does not exist.
* **The run halts early.** "halted" means the core went to sleep with
  nothing able to wake it: interrupts disabled, or no interrupt source
  enabled. Enable `mie` bits and `mstatus.MIE` before `wfi`.
* **Two runs differ.** They should not. Check for inputs that come from the
  host (socket links); use `mesh` or `--uart-replay` instead, and please
  report anything else as a bug.
