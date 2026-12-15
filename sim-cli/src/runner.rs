//! Run loop with optional instruction tracing.

use sim_core::{Cpu, Machine, RunExit, StepOutcome};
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
        Some(out) => loop {
            if machine.cpu.cycles() >= max_cycles {
                break RunExit::CycleLimit;
            }
            let (pc, cycle, sleeping) =
                (machine.cpu.pc, machine.cpu.cycles(), machine.is_sleeping());
            if !sleeping {
                match Cpu::peek_instruction(&mut machine.bus, pc) {
                    Some((op, _)) => writeln!(out, "{cycle:>10} {pc:08x}: {op}")?,
                    None => writeln!(out, "{cycle:>10} {pc:08x}: <unreadable>")?,
                }
            }
            match machine.step() {
                StepOutcome::Trapped(e) => writeln!(
                    out,
                    "{:>10} trap: {e} -> {:08x}",
                    machine.cpu.cycles(),
                    machine.cpu.pc
                )?,
                StepOutcome::Wfi if machine.cpu.csrs.mie == 0 => {
                    break RunExit::WfiHalt { pc: machine.cpu.pc }
                }
                StepOutcome::Lockup(cause) => {
                    break RunExit::Lockup {
                        pc: machine.cpu.pc,
                        cause,
                    }
                }
                _ => {}
            }
        },
    };
    Ok(RunReport {
        exit,
        cycles: machine.cpu.cycles(),
        instret: machine.stats().retired,
    })
}
