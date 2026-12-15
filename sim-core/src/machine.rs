//! A CPU wired to a system bus, with a cycle-bounded run loop.

use crate::bus::{BusFault, SystemBus};
use crate::cpu::{Cpu, StepOutcome};
use crate::trap::Exception;

/// Why [`Machine::run`] returned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RunExit {
    /// The cycle budget was used up.
    CycleLimit,
    /// The hart executed `wfi` with no interrupt enabled in `mie`, so it can
    /// never wake up again. This is the conventional "firmware finished" exit.
    WfiHalt {
        /// pc after the `wfi`.
        pc: u32,
    },
    /// Double fault: instruction fetch failed at the trap vector.
    Lockup {
        /// The faulting pc (= trap vector base).
        pc: u32,
        /// The fetch exception.
        cause: Exception,
    },
}

/// Simple counters kept by the machine.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct MachineStats {
    /// Instructions retired.
    pub retired: u64,
    /// Exceptions taken.
    pub traps: u64,
    /// Cycles lost to bus stalls.
    pub stalls: u64,
    /// Cycles spent asleep in `wfi`.
    pub sleep_cycles: u64,
}

/// CPU + bus.
pub struct Machine {
    /// The hart.
    pub cpu: Cpu,
    /// The system bus and its devices.
    pub bus: SystemBus,
    sleeping: bool,
    stats: MachineStats,
}

impl Machine {
    /// Wire a CPU to a bus.
    pub fn new(cpu: Cpu, bus: SystemBus) -> Self {
        Self {
            cpu,
            bus,
            sleeping: false,
            stats: MachineStats::default(),
        }
    }

    /// Backdoor-load an image (e.g. an ELF segment). Keeps the decode cache coherent.
    pub fn load(&mut self, addr: u32, data: &[u8]) -> Result<(), BusFault> {
        self.bus.load(addr, data)
    }

    /// Whether the hart is asleep in `wfi`.
    pub fn is_sleeping(&self) -> bool {
        self.sleeping
    }

    /// Counters.
    pub fn stats(&self) -> MachineStats {
        self.stats
    }

    /// Cold reset of CPU and devices (virtual time keeps running).
    pub fn reset(&mut self) {
        self.cpu.reset();
        self.bus.reset();
        self.sleeping = false;
    }

    /// Execute one instruction (or one idle cycle while asleep), then tick
    /// every device up to the new cycle count.
    pub fn step(&mut self) -> StepOutcome {
        if self.sleeping {
            // Phase 2 replaces this with event-driven fast-forwarding and
            // wakes the hart when `mip & mie` becomes non-zero.
            if self.cpu.csrs.mip & self.cpu.csrs.mie != 0 {
                self.sleeping = false;
            } else {
                self.cpu.idle(1);
                self.stats.sleep_cycles += 1;
                self.bus.tick(self.cpu.cycles());
                return StepOutcome::Wfi;
            }
        }
        let outcome = self.cpu.step(&mut self.bus);
        match outcome {
            StepOutcome::Retired => self.stats.retired += 1,
            StepOutcome::Wfi => {
                self.stats.retired += 1;
                self.sleeping = true;
            }
            StepOutcome::Trapped(_) => self.stats.traps += 1,
            StepOutcome::Stalled => self.stats.stalls += 1,
            StepOutcome::Lockup(_) => {}
        }
        self.bus.tick(self.cpu.cycles());
        outcome
    }

    /// Run until `max_cycles` total cycles have elapsed, the hart halts in
    /// `wfi` with interrupts disabled, or it locks up.
    pub fn run(&mut self, max_cycles: u64) -> RunExit {
        while self.cpu.cycles() < max_cycles {
            match self.step() {
                StepOutcome::Wfi if self.cpu.csrs.mie == 0 => {
                    return RunExit::WfiHalt { pc: self.cpu.pc };
                }
                StepOutcome::Lockup(cause) => {
                    return RunExit::Lockup {
                        pc: self.cpu.pc,
                        cause,
                    }
                }
                _ => {}
            }
        }
        RunExit::CycleLimit
    }
}
