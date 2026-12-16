//! Fault injection: TOML scripts, a scheduling device, and flash triggers.
//!
//! ```toml
//! seed = 42                       # corruption pattern seed (optional)
//!
//! [[fault]]                       # power cut at an absolute cycle
//! kind = "brownout"
//! at_cycle = 150000
//!
//! [[fault]]                       # power cut half-way through the 2nd sector erase
//! kind = "brownout"
//! on = "flash_erase"              # or "flash_program"
//! occurrence = 2
//! progress = 0.5
//!
//! [[fault]]                       # single-event upset in memory
//! kind = "bitflip"
//! at_cycle = 2000
//! address = 0x08070010
//! bit = 3
//! ```
//!
//! Cycle-triggered faults are executed by a [`FaultInjector`] device mapped
//! at [`crate::board::map::FAULT_BASE`] (it schedules itself on the virtual
//! clock, so it fires at the exact cycle and wakes a sleeping hart). Flash
//! operation triggers are armed in the [`Flash`] controller, which cuts
//! power at the requested fraction of that operation. Bit flips go through
//! the bus backdoor, so the decode cache sees them.
//!
//! The injector exposes one read-only register, `COUNT` at offset 0: the
//! number of faults injected so far.

use crate::flash::{BrownoutTrigger, Flash, FlashOpKind};
use embsim_core::bus::MapError;
use embsim_core::{
    AccessWidth, BusDevice, BusFault, BusMaster, Machine, ResetCause, SystemBus, SystemRequest,
};
use serde::Deserialize;
use std::any::Any;

/// Script errors.
#[derive(Debug, thiserror::Error)]
pub enum FaultError {
    /// The TOML did not parse or did not match the schema.
    #[error("invalid fault script: {0}")]
    Parse(#[from] toml::de::Error),
    /// A fault entry is inconsistent.
    #[error("fault #{index}: {reason}")]
    Invalid {
        /// 1-based entry index.
        index: usize,
        /// What is wrong.
        reason: String,
    },
    /// The injector device could not be mapped.
    #[error(transparent)]
    Map(#[from] MapError),
}

/// What happens.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultKind {
    /// Power cut followed by a cold reset.
    Brownout,
    /// Invert one bit of memory.
    BitFlip {
        /// Byte address.
        address: u32,
        /// Bit index 0..=7.
        bit: u8,
    },
}

/// When it happens.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Trigger {
    /// At an absolute virtual cycle.
    AtCycle(u64),
    /// During a flash operation.
    Flash(BrownoutTrigger),
}

/// One scripted fault.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fault {
    /// When.
    pub trigger: Trigger,
    /// What.
    pub kind: FaultKind,
}

/// A parsed fault script.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct FaultScript {
    /// Seed for flash corruption patterns.
    pub seed: Option<u64>,
    /// Faults in file order.
    pub faults: Vec<Fault>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawScript {
    seed: Option<u64>,
    #[serde(default, rename = "fault")]
    faults: Vec<RawFault>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawFault {
    kind: String,
    at_cycle: Option<u64>,
    on: Option<String>,
    occurrence: Option<u64>,
    progress: Option<f64>,
    address: Option<u32>,
    bit: Option<u8>,
}

impl FaultScript {
    /// Parse a TOML script.
    pub fn from_toml(text: &str) -> Result<Self, FaultError> {
        let raw: RawScript = toml::from_str(text)?;
        let mut faults = Vec::with_capacity(raw.faults.len());
        for (i, f) in raw.faults.into_iter().enumerate() {
            let bad = |reason: &str| FaultError::Invalid {
                index: i + 1,
                reason: reason.to_string(),
            };
            let kind = match f.kind.as_str() {
                "brownout" => FaultKind::Brownout,
                "bitflip" => FaultKind::BitFlip {
                    address: f.address.ok_or_else(|| bad("bitflip needs `address`"))?,
                    bit: match f.bit {
                        Some(b) if b < 8 => b,
                        Some(_) => return Err(bad("`bit` must be 0..=7")),
                        None => return Err(bad("bitflip needs `bit`")),
                    },
                },
                other => return Err(bad(&format!("unknown kind `{other}`"))),
            };
            let trigger = match (f.at_cycle, f.on.as_deref()) {
                (Some(c), None) => Trigger::AtCycle(c),
                (None, Some(on)) => {
                    let op = match on {
                        "flash_program" => FlashOpKind::Program,
                        "flash_erase" => FlashOpKind::Erase,
                        other => return Err(bad(&format!("unknown trigger `on = \"{other}\"`"))),
                    };
                    if kind != FaultKind::Brownout {
                        return Err(bad("flash-operation triggers only support brownout"));
                    }
                    let progress = f.progress.unwrap_or(0.5);
                    if !(0.0..1.0).contains(&progress) {
                        return Err(bad("`progress` must be in [0, 1)"));
                    }
                    Trigger::Flash(BrownoutTrigger {
                        kind: op,
                        occurrence: f.occurrence.unwrap_or(1).max(1),
                        progress,
                    })
                }
                (Some(_), Some(_)) => return Err(bad("use either `at_cycle` or `on`, not both")),
                (None, None) => return Err(bad("needs `at_cycle` or `on`")),
            };
            faults.push(Fault { trigger, kind });
        }
        Ok(Self {
            seed: raw.seed,
            faults,
        })
    }

    /// The TOML form (parses back to an equal script).
    pub fn to_toml(&self) -> String {
        use std::fmt::Write as _;
        let mut s = String::new();
        if let Some(seed) = self.seed {
            let _ = writeln!(s, "seed = {seed}");
        }
        for f in &self.faults {
            s.push_str("\n[[fault]]\n");
            match f.kind {
                FaultKind::Brownout => s.push_str("kind = \"brownout\"\n"),
                FaultKind::BitFlip { address, bit } => {
                    let _ = writeln!(
                        s,
                        "kind = \"bitflip\"\naddress = {address:#010x}\nbit = {bit}"
                    );
                }
            }
            match f.trigger {
                Trigger::AtCycle(c) => {
                    let _ = writeln!(s, "at_cycle = {c}");
                }
                Trigger::Flash(t) => {
                    let on = match t.kind {
                        FlashOpKind::Program => "flash_program",
                        FlashOpKind::Erase => "flash_erase",
                    };
                    let _ = writeln!(
                        s,
                        "on = \"{on}\"\noccurrence = {}\nprogress = {:?}",
                        t.occurrence, t.progress
                    );
                }
            }
        }
        s
    }

    /// Install the script on a reference-board machine: arm flash triggers
    /// and map a [`FaultInjector`] for cycle-triggered faults.
    pub fn install(&self, machine: &mut Machine, injector_base: u32) -> Result<(), FaultError> {
        if let Some(flash) = machine.bus.device_mut::<Flash>() {
            if let Some(seed) = self.seed {
                flash.set_seed(seed);
            }
            for f in &self.faults {
                if let Trigger::Flash(t) = f.trigger {
                    flash.arm_brownout(t);
                }
            }
        }
        let mut timed: Vec<(u64, FaultKind)> = self
            .faults
            .iter()
            .filter_map(|f| match f.trigger {
                Trigger::AtCycle(c) => Some((c, f.kind)),
                Trigger::Flash(_) => None,
            })
            .collect();
        if !timed.is_empty() {
            timed.sort_by_key(|&(c, _)| c);
            machine
                .bus
                .map(injector_base, 0x1000, Box::new(FaultInjector::new(timed)))?;
        }
        Ok(())
    }
}

/// Device that fires cycle-triggered faults.
#[derive(Clone)]
pub struct FaultInjector {
    /// Sorted by cycle.
    pending: Vec<(u64, FaultKind)>,
    next: usize,
    fired: u32,
    request: Option<SystemRequest>,
}

impl FaultInjector {
    /// Faults sorted by cycle.
    pub fn new(pending: Vec<(u64, FaultKind)>) -> Self {
        Self {
            pending,
            next: 0,
            fired: 0,
            request: None,
        }
    }

    /// Faults fired so far.
    pub fn fired(&self) -> u32 {
        self.fired
    }

    /// Replace the faults not fired yet with `pending` (any order).
    pub fn replace_pending(&mut self, mut pending: Vec<(u64, FaultKind)>) {
        pending.sort_by_key(|&(c, _)| c);
        self.pending.truncate(self.next);
        self.pending.extend(pending);
    }
}

impl BusDevice for FaultInjector {
    fn read(&mut self, offset: u32, width: AccessWidth) -> Result<u32, BusFault> {
        match offset & !3 {
            0 => Ok(crate::regs::extract(self.fired, offset, width)),
            _ => Err(BusFault::UnmappedAddress(offset)),
        }
    }

    fn write(&mut self, offset: u32, _width: AccessWidth, _value: u32) -> Result<(), BusFault> {
        Err(BusFault::WriteProtected(offset))
    }

    fn tick(&mut self, _current_cycle: u64) -> Option<u32> {
        None
    }

    fn next_event(&self) -> Option<u64> {
        self.pending.get(self.next).map(|&(c, _)| c)
    }

    fn take_system_request(&mut self) -> Option<SystemRequest> {
        self.request.take()
    }

    fn name(&self) -> &'static str {
        "fault-injector"
    }

    /// The schedule is absolute in virtual time and survives resets.
    fn reset(&mut self) {}

    whole_state!();

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }

    fn as_bus_master(&mut self) -> Option<&mut dyn BusMaster> {
        Some(self)
    }
}

impl BusMaster for FaultInjector {
    fn service(&mut self, now: u64, bus: &mut SystemBus) {
        while let Some(&(at, kind)) = self.pending.get(self.next) {
            if at > now {
                break;
            }
            self.next += 1;
            self.fired += 1;
            match kind {
                FaultKind::Brownout => {
                    self.request = Some(SystemRequest::Reset(ResetCause::Brownout));
                    break; // later faults wait until after the reset
                }
                FaultKind::BitFlip { address, bit } => {
                    if let Some(b) = bus.peek(address) {
                        // Ignore unmapped/unpeekable targets: nothing to flip.
                        let _ = bus.load(address, &[b ^ (1 << bit)]);
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn toml_round_trip() {
        let text = "seed = 7\n\
                    [[fault]]\nkind = \"brownout\"\nat_cycle = 10\n\
                    [[fault]]\nkind = \"bitflip\"\nat_cycle = 3\naddress = 0x20000010\nbit = 7\n\
                    [[fault]]\nkind = \"brownout\"\non = \"flash_erase\"\noccurrence = 2\nprogress = 0.25\n";
        let s = super::FaultScript::from_toml(text).expect("parse");
        let again = super::FaultScript::from_toml(&s.to_toml()).expect("reparse");
        assert_eq!(again, s);
    }

    use super::*;

    #[test]
    fn parses_all_forms() {
        let s = FaultScript::from_toml(
            r#"
            seed = 7
            [[fault]]
            kind = "brownout"
            at_cycle = 100
            [[fault]]
            kind = "brownout"
            on = "flash_erase"
            occurrence = 2
            progress = 0.25
            [[fault]]
            kind = "bitflip"
            at_cycle = 5
            address = 0x20000010
            bit = 7
            "#,
        )
        .expect("parse");
        assert_eq!(s.seed, Some(7));
        assert_eq!(
            s.faults[0],
            Fault {
                trigger: Trigger::AtCycle(100),
                kind: FaultKind::Brownout
            }
        );
        assert_eq!(
            s.faults[1].trigger,
            Trigger::Flash(BrownoutTrigger {
                kind: FlashOpKind::Erase,
                occurrence: 2,
                progress: 0.25
            })
        );
        assert_eq!(
            s.faults[2].kind,
            FaultKind::BitFlip {
                address: 0x2000_0010,
                bit: 7
            }
        );
    }

    #[test]
    fn rejects_bad_scripts() {
        for bad in [
            "[[fault]]\nkind = \"meteor\"\nat_cycle = 1",
            "[[fault]]\nkind = \"brownout\"",
            "[[fault]]\nkind = \"bitflip\"\nat_cycle = 1\naddress = 0\nbit = 8",
            "[[fault]]\nkind = \"bitflip\"\non = \"flash_erase\"\naddress = 0\nbit = 1",
            "[[fault]]\nkind = \"brownout\"\non = \"flash_erase\"\nprogress = 1.5",
            "[[fault]]\nkind = \"brownout\"\nat_cycle = 1\ntypo = 2",
        ] {
            assert!(FaultScript::from_toml(bad).is_err(), "should reject: {bad}");
        }
    }
}
