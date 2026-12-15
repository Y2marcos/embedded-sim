//! On-chip flash array.
//!
//! Phase 1: a read-only array (erased state `0xFF`) that the ELF loader fills
//! through the backdoor [`BusDevice::load`]. Bus writes are rejected with
//! [`BusFault::WriteProtected`]. Phase 3 replaces this with the NOR
//! program/erase controller (1→0 programming, sector erase, busy timing,
//! brownout injection).

use crate::mem;
use sim_core::{AccessWidth, BusDevice, BusFault};
use std::any::Any;

/// Erase sector size.
pub const SECTOR_SIZE: u32 = 4096;

/// Read-only flash array.
pub struct Flash {
    mem: Vec<u8>,
}

impl Flash {
    /// `size` bytes of erased flash.
    pub fn new(size: u32) -> Self {
        Self {
            mem: vec![0xFF; size as usize],
        }
    }

    /// Raw contents.
    pub fn as_bytes(&self) -> &[u8] {
        &self.mem
    }
}

impl BusDevice for Flash {
    #[inline]
    fn read(&mut self, offset: u32, width: AccessWidth) -> Result<u32, BusFault> {
        mem::read_le(&self.mem, offset, width)
    }

    fn write(&mut self, offset: u32, _width: AccessWidth, _value: u32) -> Result<(), BusFault> {
        Err(BusFault::WriteProtected(offset))
    }

    fn tick(&mut self, _current_cycle: u64) -> Option<u32> {
        None
    }

    fn name(&self) -> &'static str {
        "flash"
    }

    fn peek(&self, offset: u32) -> Option<u8> {
        self.mem.get(offset as usize).copied()
    }

    fn load(&mut self, offset: u32, data: &[u8]) -> Result<(), BusFault> {
        mem::load(&mut self.mem, offset, data)
    }

    // reset(): flash is non-volatile, nothing to do.

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn erased_readonly_and_loadable() {
        let mut f = Flash::new(SECTOR_SIZE);
        assert_eq!(f.read(0, AccessWidth::Word), Ok(0xFFFF_FFFF));
        assert_eq!(
            f.write(4, AccessWidth::Word, 0),
            Err(BusFault::WriteProtected(4))
        );
        f.load(4, &[0x13, 0, 0, 0]).expect("load");
        assert_eq!(f.read(4, AccessWidth::Word), Ok(0x13));
        f.reset();
        assert_eq!(
            f.read(4, AccessWidth::Word),
            Ok(0x13),
            "flash survives reset"
        );
    }
}
