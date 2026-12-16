//! Run loop with optional instruction tracing.

use embsim_core::trap::interrupt;
use embsim_core::{Cpu, Machine, RunExit, StepOutcome};
use std::io::{self, Write};

/// Result of [`run`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RunReport {
    /// Why execution stopped.
    pub exit: RunExit,
    /// Virtual cycles elapsed.
    pub cycles: u64,
    /// Instructions retired since the machine was built (across resets).
    pub instret: u64,
}

fn irq_name(cause: u32) -> &'static str {
    match cause {
        interrupt::MACHINE_SOFTWARE => "software",
        interrupt::MACHINE_TIMER => "timer",
        interrupt::MACHINE_EXTERNAL => "external",
        _ => "?",
    }
}

/// Run `machine` for at most `max_cycles`. When `trace` is given, every
/// executed instruction is written to it as `cycle pc: disassembly`, along
/// with any trap taken.
pub fn run(
    machine: &mut Machine,
    max_cycles: u64,
    trace: Option<&mut dyn Write>,
) -> io::Result<RunReport> {
    let exit = match trace {
        None => machine.run(max_cycles),
        Some(out) => {
            // Same stepping as `Machine::run`, so a traced run takes exactly
            // the same path as an untraced one.
            let exit = loop {
                if machine.cpu.cycles() >= max_cycles {
                    break RunExit::CycleLimit;
                }
                let (pc, cycle, sleeping) =
                    (machine.cpu.pc, machine.cpu.cycles(), machine.is_sleeping());
                let resets = machine.stats().cold_resets;
                if !sleeping && machine.cpu.pending_interrupt().is_none() {
                    match Cpu::peek_instruction(&mut machine.bus, pc) {
                        Some((op, _)) => writeln!(out, "{cycle:>10} {pc:08x}: {op}")?,
                        None => writeln!(out, "{cycle:>10} {pc:08x}: <unreadable>")?,
                    }
                }
                let outcome = machine.step_until(max_cycles);
                let now = machine.cpu.cycles();
                match outcome {
                    StepOutcome::Trapped(e) => {
                        writeln!(out, "{now:>10} trap: {e} -> {:08x}", machine.cpu.pc)?
                    }
                    StepOutcome::Interrupt(cause) => writeln!(
                        out,
                        "{now:>10} interrupt: {} -> {:08x}",
                        irq_name(cause),
                        machine.cpu.pc
                    )?,
                    StepOutcome::Wfi if sleeping => writeln!(
                        out,
                        "{now:>10} sleep: fast-forwarded {} cycles",
                        now - cycle
                    )?,
                    StepOutcome::Halted => break RunExit::WfiHalt { pc: machine.cpu.pc },
                    StepOutcome::Lockup(cause) => {
                        break RunExit::Lockup {
                            pc: machine.cpu.pc,
                            cause,
                        }
                    }
                    _ => {}
                }
                if machine.stats().cold_resets != resets {
                    writeln!(out, "{now:>10} reset -> {:08x}", machine.cpu.pc)?;
                }
            };
            out.flush()?;
            exit
        }
    };
    Ok(RunReport {
        exit,
        cycles: machine.cpu.cycles(),
        instret: machine.stats().retired,
    })
}
