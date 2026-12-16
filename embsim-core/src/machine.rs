//! A CPU wired to a system bus: the step/run loop, interrupt delivery,
//! `wfi` fast-forwarding and cold reset.

use crate::bus::{BusFault, BusState, ResetCause, SystemBus};
use crate::cpu::{Cpu, CpuState, StepOutcome};
use crate::trap::{interrupt, Exception};

/// Why [`Machine::run`] returned.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RunExit {
    /// The cycle budget was used up.
    CycleLimit,
    /// The hart is asleep in `wfi` and no device has a future event that
    /// could wake it. This is the conventional "firmware finished" exit
    /// (e.g. `wfi` with `mie = 0` and no watchdog running).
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

/// Counters kept by the machine (survive cold resets).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct MachineStats {
    /// Instructions retired.
    pub retired: u64,
    /// Exceptions taken.
    pub traps: u64,
    /// Software interrupts taken.
    pub software_irqs: u64,
    /// Timer interrupts taken.
    pub timer_irqs: u64,
    /// External interrupts taken.
    pub external_irqs: u64,
    /// Cycles lost to bus stalls.
    pub stalls: u64,
    /// Cycles spent asleep in `wfi` (all skipped in fast-forward jumps).
    pub sleep_cycles: u64,
    /// Number of fast-forward jumps.
    pub fast_forwards: u64,
    /// Cold resets (watchdog, brownout, explicit).
    pub cold_resets: u64,
    /// Of which brownouts.
    pub brownouts: u64,
    /// Of which watchdog resets.
    pub watchdog_resets: u64,
}

/// Everything needed to resume a [`Machine`] except bulk memory pages
/// (see [`crate::snapshot`]).
#[derive(Debug)]
pub struct MachineState {
    cpu: CpuState,
    bus: BusState,
    sleeping: bool,
    stats: MachineStats,
    steps: u64,
}

impl MachineState {
    /// Timeline position ([`Machine::steps`]) at capture.
    pub fn steps(&self) -> u64 {
        self.steps
    }
}

/// CPU + bus.
pub struct Machine {
    /// The hart.
    pub cpu: Cpu,
    /// The system bus, its devices and the virtual clock.
    pub bus: SystemBus,
    sleeping: bool,
    stats: MachineStats,
    steps: u64,
}

impl Machine {
    /// Wire a CPU to a bus. The bus clock is synchronised to the CPU.
    pub fn new(cpu: Cpu, mut bus: SystemBus) -> Self {
        let a = bus.advance(cpu.cycles());
        let mut m = Self {
            cpu,
            bus,
            sleeping: false,
            stats: MachineStats::default(),
            steps: 0,
        };
        m.cpu.csrs.mip = a.mip;
        m
    }

    /// Backdoor-load an image (e.g. an ELF segment). Keeps the decode cache coherent.
    pub fn load(&mut self, addr: u32, data: &[u8]) -> Result<(), BusFault> {
        self.bus.load(addr, data)
    }

    /// Current virtual cycle.
    pub fn cycles(&self) -> u64 {
        self.cpu.cycles()
    }

    /// Whether the hart is asleep in `wfi`.
    pub fn is_sleeping(&self) -> bool {
        self.sleeping
    }

    /// Counters.
    pub fn stats(&self) -> MachineStats {
        self.stats
    }

    /// Number of [`Machine::step`] calls so far: the timeline coordinate
    /// used by snapshots and reverse execution.
    pub fn steps(&self) -> u64 {
        self.steps
    }

    /// Capture CPU, scheduling and device state (not bulk memory).
    pub fn save_state(&self) -> MachineState {
        MachineState {
            cpu: self.cpu.save_state(),
            bus: self.bus.save_state(),
            sleeping: self.sleeping,
            stats: self.stats,
            steps: self.steps,
        }
    }

    /// Restore a state captured by [`Machine::save_state`] on this machine.
    pub fn restore_state(&mut self, s: &MachineState) {
        self.cpu.restore_state(&s.cpu);
        self.bus.restore_state(&s.bus);
        self.sleeping = s.sleeping;
        self.stats = s.stats;
        self.steps = s.steps;
    }

    /// External cold reset (reset pin / host): see [`Machine::reset_with`].
    pub fn reset(&mut self) {
        self.reset_with(ResetCause::External);
    }

    /// Cut power now (brownout): any in-flight flash operation is aborted
    /// with partial results, then the board cold-resets.
    pub fn brownout(&mut self) {
        self.reset_with(ResetCause::Brownout);
    }

    /// Cold reset of CPU and devices: registers, CSRs and volatile memory
    /// are cleared, non-volatile memory is kept. Virtual time keeps running.
    pub fn reset_with(&mut self, cause: ResetCause) {
        self.bus.sync_clock(self.cpu.cycles());
        if cause == ResetCause::Brownout {
            self.bus.brownout();
            self.stats.brownouts += 1;
        }
        if cause == ResetCause::Watchdog {
            self.stats.watchdog_resets += 1;
        }
        self.cpu.reset();
        self.bus.reset(cause);
        self.sleeping = false;
        self.stats.cold_resets += 1;
        let a = self.bus.advance(self.cpu.cycles());
        self.cpu.csrs.mip = a.mip;
    }

    fn settle(&mut self, now: u64) {
        let a = self.bus.advance(now);
        self.cpu.csrs.mip = a.mip;
        if let Some(cause) = a.reset {
            self.reset_with(cause);
        }
    }

    /// Execute one instruction (or take one interrupt, or make one
    /// fast-forward jump while asleep), then advance the devices.
    pub fn step(&mut self) -> StepOutcome {
        self.step_until(u64::MAX)
    }

    /// Like [`Machine::step`], but a `wfi` fast-forward never jumps past
    /// `limit`.
    pub fn step_until(&mut self, limit: u64) -> StepOutcome {
        self.steps += 1;
        if self.sleeping && self.bus.has_pending_work() {
            // A host-side change (e.g. scheduled UART input) may have
            // created an event or raised an interrupt line.
            self.settle(self.cpu.cycles());
        }
        if self.sleeping {
            if self.cpu.csrs.mip & self.cpu.csrs.mie != 0 {
                // Wake up. With mstatus.MIE set the interrupt is taken below;
                // otherwise execution simply continues after the wfi.
                self.sleeping = false;
            } else {
                let now = self.cpu.cycles();
                let Some(event) = self.bus.next_event() else {
                    return StepOutcome::Halted;
                };
                let target = event.min(limit).max(now + 1);
                self.cpu.idle(target - now);
                self.stats.sleep_cycles += target - now;
                self.stats.fast_forwards += 1;
                self.settle(target);
                return StepOutcome::Wfi;
            }
        }

        self.bus.sync_clock(self.cpu.cycles());
        let outcome = self.cpu.step(&mut self.bus);
        self.complete(outcome, limit)
    }

    /// Bookkeeping after `Cpu::step`: counters, device settling and the
    /// stall fast-forward.
    #[inline]
    fn complete(&mut self, outcome: StepOutcome, limit: u64) -> StepOutcome {
        match outcome {
            StepOutcome::Retired => self.stats.retired += 1,
            StepOutcome::Wfi => {
                self.stats.retired += 1;
                self.sleeping = true;
            }
            StepOutcome::Interrupt(cause) => match cause {
                interrupt::MACHINE_SOFTWARE => self.stats.software_irqs += 1,
                interrupt::MACHINE_TIMER => self.stats.timer_irqs += 1,
                _ => self.stats.external_irqs += 1,
            },
            StepOutcome::Trapped(_) => self.stats.traps += 1,
            StepOutcome::Stalled => self.stats.stalls += 1,
            StepOutcome::Lockup(_) | StepOutcome::Halted => {}
        }
        let now = self.cpu.cycles();
        self.settle(now);
        if outcome == StepOutcome::Stalled {
            // The bus is busy until some device event (e.g. a flash
            // operation finishing): skip the stalled cycles in one jump.
            if let Some(event) = self.bus.next_event() {
                let target = event.min(limit);
                if target > now {
                    self.cpu.idle(target - now);
                    self.stats.stalls += target - now;
                    self.settle(target);
                }
            }
        }
        outcome
    }

    /// Execute instructions back to back while no device needs attention:
    /// nothing was accessed that must be ticked and no device event is due.
    /// In that state [`Machine::step_until`]'s settle is a no-op, so this is
    /// the same execution with less bookkeeping. Returns at the first step
    /// that needs the full path, with that step's outcome.
    #[inline]
    fn burst(&mut self, limit: u64) -> StepOutcome {
        let horizon = self.bus.next_event().map_or(limit, |e| e.min(limit));
        loop {
            self.steps += 1;
            self.bus.sync_clock(self.cpu.cycles());
            let outcome = self.cpu.step(&mut self.bus);
            if outcome == StepOutcome::Retired
                && self.cpu.cycles() < horizon
                && !self.bus.needs_settle()
            {
                self.stats.retired += 1;
                continue;
            }
            return self.complete(outcome, limit);
        }
    }

    /// Run until `max_cycles` total cycles have elapsed, the hart halts
    /// (asleep with nothing left that could wake it), or it locks up.
    pub fn run(&mut self, max_cycles: u64) -> RunExit {
        while self.cpu.cycles() < max_cycles {
            let fast = !self.sleeping && !self.bus.needs_settle();
            let outcome = if fast {
                self.burst(max_cycles)
            } else {
                self.step_until(max_cycles)
            };
            match outcome {
                StepOutcome::Halted => return RunExit::WfiHalt { pc: self.cpu.pc },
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
