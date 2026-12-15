//! SRAM with 4 KiB dirty-page tracking (feeds the Phase 4 CoW snapshot engine).

use crate::mem;
use sim_core::{AccessWidth, BusDevice, BusFault};
use std::any::Any;

/// Page size used for dirty tracking.
pub const PAGE_SIZE: u32 = 4096;
const PAGE_SHIFT: u32 = PAGE_SIZE.trailing_zeros();

/// Byte/halfword/word addressable SRAM.
pub struct Sram {
    mem: Vec<u8>,
    /// One bit per 4 KiB page, set on any write since the last [`Sram::clear_dirty`].
    dirty: Vec<u64>,
}

impl Sram {
    /// `size` bytes of zeroed SRAM.
    pub fn new(size: u32) -> Self {
        let pages = size.div_ceil(PAGE_SIZE) as usize;
        Self {
            mem: vec![0; size as usize],
            dirty: vec![0; pages.div_ceil(64)],
        }
    }

    /// Size in bytes.
    pub fn size(&self) -> u32 {
        self.mem.len() as u32
    }

    /// Raw contents.
    pub fn as_bytes(&self) -> &[u8] {
        &self.mem
    }

    /// Number of 4 KiB pages.
    pub fn page_count(&self) -> usize {
        self.mem.len().div_ceil(PAGE_SIZE as usize)
    }

    #[inline]
    fn mark(&mut self, offset: u32, len: u32) {
        if len == 0 {
            return;
        }
        let first = offset >> PAGE_SHIFT;
        let last = (offset + len - 1) >> PAGE_SHIFT;
        for p in first..=last {
            if let Some(w) = self.dirty.get_mut((p / 64) as usize) {
                *w |= 1 << (p % 64);
            }
        }
    }

    /// Whether page `page` was written since the last clear.
    pub fn is_dirty(&self, page: usize) -> bool {
        self.dirty
            .get(page / 64)
            .is_some_and(|w| w & (1 << (page % 64)) != 0)
    }

    /// Indices of dirty pages, ascending.
    pub fn dirty_pages(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.page_count()).filter(|&p| self.is_dirty(p))
    }

    /// Forget all dirty bits (called after a snapshot is taken).
    pub fn clear_dirty(&mut self) {
        self.dirty.iter_mut().for_each(|w| *w = 0);
    }
}

impl BusDevice for Sram {
    #[inline]
    fn read(&mut self, offset: u32, width: AccessWidth) -> Result<u32, BusFault> {
        mem::read_le(&self.mem, offset, width)
    }

    #[inline]
    fn write(&mut self, offset: u32, width: AccessWidth, value: u32) -> Result<(), BusFault> {
        mem::write_le(&mut self.mem, offset, width, value)?;
        self.mark(offset, width.bytes());
        Ok(())
    }

    fn tick(&mut self, _current_cycle: u64) -> Option<u32> {
        None
    }

    fn name(&self) -> &'static str {
        "sram"
    }

    fn peek(&self, offset: u32) -> Option<u8> {
        self.mem.get(offset as usize).copied()
    }

    fn load(&mut self, offset: u32, data: &[u8]) -> Result<(), BusFault> {
        mem::load(&mut self.mem, offset, data)?;
        self.mark(offset, data.len() as u32);
        Ok(())
    }

    /// Cold reset: SRAM contents are lost.
    fn reset(&mut self) {
        self.mem.iter_mut().for_each(|b| *b = 0);
        let n = self.mem.len() as u32;
        self.mark(0, n);
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        Some(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn widths_are_little_endian() {
        let mut s = Sram::new(0x2000);
        s.write(0x10, AccessWidth::Word, 0x1122_3344).expect("w");
        assert_eq!(s.read(0x10, AccessWidth::Byte), Ok(0x44));
        assert_eq!(s.read(0x13, AccessWidth::Byte), Ok(0x11));
        assert_eq!(s.read(0x12, AccessWidth::HalfWord), Ok(0x1122));
        s.write(0x11, AccessWidth::Byte, 0xAA).expect("w");
        assert_eq!(s.read(0x10, AccessWidth::Word), Ok(0x1122_AA44));
        s.write(0x12, AccessWidth::HalfWord, 0xBEEF).expect("w");
        assert_eq!(s.read(0x10, AccessWidth::Word), Ok(0xBEEF_AA44));
    }

    #[test]
    fn out_of_range_is_a_fault_not_a_panic() {
        let mut s = Sram::new(16);
        assert_eq!(
            s.read(14, AccessWidth::Word),
            Err(BusFault::UnmappedAddress(14))
        );
        assert_eq!(
            s.write(16, AccessWidth::Byte, 0),
            Err(BusFault::UnmappedAddress(16))
        );
    }

    #[test]
    fn dirty_pages() {
        let mut s = Sram::new(128 * 1024);
        assert_eq!(s.page_count(), 32);
        assert_eq!(s.dirty_pages().count(), 0);
        s.write(0x1FFC, AccessWidth::Word, 1).expect("w");
        s.write(0x1F000, AccessWidth::Byte, 1).expect("w");
        assert_eq!(s.dirty_pages().collect::<Vec<_>>(), vec![1, 31]);
        s.clear_dirty();
        s.load(0x0FFE, &[1, 2, 3, 4]).expect("load"); // straddles pages 0 and 1
        assert_eq!(s.dirty_pages().collect::<Vec<_>>(), vec![0, 1]);
        s.reset();
        assert_eq!(s.dirty_pages().count(), 32);
        assert_eq!(s.read(0x0FFE, AccessWidth::HalfWord), Ok(0));
    }
}
