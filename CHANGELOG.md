# Changelog

## 0.1.0 (unreleased)

First release.

### Simulator core
- RV32IMAC core with Zicsr, Zifencei and Zicntr; machine mode; precise
  traps; malformed firmware raises architectural traps, never host panics.
- Halfword-indexed decode cache, kept coherent with every write (CPU, DMA,
  loader, flash), so self-modifying code works.
- Event-driven `VirtualClock`; `wfi` fast-forwards to the next device event.
- Burst execution and a cached interrupt fast path: about 150 MIPS for
  compute-bound code, 4x the first version, with identical cycle counts.
- No heap allocation in the execution loop (enforced by a test).
- `embsim-core` builds `no_std` + `alloc`.

### Board and peripherals
- Flash (NOR physics: program ANDs, timed erase, stall while busy), SRAM,
  CLINT, PLIC, UART0, DMA, IWDG, SYSCTL.
- GPIO with edge interrupts, SPI with an accelerometer, I2C with a
  temperature sensor and an EEPROM; host-set sensor values.
- 16550-compatible UART1.

### Determinism and testing tools
- Copy-on-write snapshots, seeking and deterministic replay.
- TOML fault injection: brownouts at a cycle or partway through a flash
  operation, bit flips; seeded, reproducible corruption.
- Lockstep multi-board `mesh` on one virtual clock.
- UART0 links between processes over Unix sockets, with record/replay.

### Debugging
- GDB remote serial protocol server with breakpoints, watchpoints (write,
  read, access), reverse step and continue, `monitor rewind`, `monitor
  stats`, `monitor fault brownout`.
- `--trace` instruction and event tracing.
- VS Code launch configuration and tasks.

### RTOS support
- FreeRTOS (upstream kernel, unmodified).
- Zephyr: out-of-tree `embsim_rv32` board; builds with host clang/lld.

### Fourth round
- F and D extensions in software IEEE 754 (bit-exact on every host),
  `mstatus.FS`, `fflags`/`frm`/`fcsr`, FP registers in GDB.
- Input traces: replay timestamped sensor, GPIO and UART input; import CSV
  sensor logs; live input streams recorded to a replayable trace.
- `--profile` (hot functions, coverage, one-way branches) and `--lcov`.
- `embsim fuzz`: coverage-guided fuzzing of inputs and faults from
  snapshots, with minimised, verified crash reproducers.
- `--web`: browser debugger with registers, memory, disassembly, UART output
  and a rewindable, clickable timeline.
- Fix: after a debugger intervention (brownout, register write) on a rewound
  timeline, UART output of the new future was suppressed.

### Docs and examples
- User guide (`docs/guide.md`), bare-metal firmware template, Zephyr
  application example.
