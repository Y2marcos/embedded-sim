//! SRAM with 4 KiB dirty-page tracking (feeds the Phase 4 CoW snapshot engine).

use crate::mem;
use embsim_core::{AccessWidth, BusDevice, BusFault, DirtyPages, PagedMemory};
use std::any::Any;

/// Page size used for dirty tracking.
pub const PAGE_SIZE: u32 = 4096;

/// Byte/halfword/word addressable SRAM.
pub struct Sram {
    mem: Vec<u8>,
    /// One bit per 4 KiB page, set on any write since the last [`Sram::clear_dirty`].
    dirty: DirtyPages,
}

impl Sram {
    /// `size` bytes of zeroed SRAM.
    pub fn new(size: u32) -> Self {
        Self {
            mem: vec![0; size as usize],
            dirty: DirtyPages::new(size as usize, PAGE_SIZE as usize),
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
        self.dirty.mark(offset as usize, len as usize);
    }

    /// Whether page `page` was written since the last clear.
    pub fn is_dirty(&self, page: usize) -> bool {
        self.dirty.is_dirty(page)
    }

    /// Indices of dirty pages, ascending.
    pub fn dirty_pages(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.page_count()).filter(|&p| self.is_dirty(p))
    }

    /// Forget all dirty bits (called after a snapshot is taken).
    pub fn clear_dirty(&mut self) {
        self.dirty.clear();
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

    fn passive_reads(&self) -> bool {
        true
    }

    fn passive_writes(&self) -> bool {
        true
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

    fn as_paged_memory(&mut self) -> Option<&mut dyn PagedMemory> {
        Some(self)
    }
}

impl PagedMemory for Sram {
    fn page_size(&self) -> usize {
        PAGE_SIZE as usize
    }
    fn bytes(&self) -> &[u8] {
        &self.mem
    }
    fn bytes_mut(&mut self) -> &mut [u8] {
        &mut self.mem
    }
    fn is_page_dirty(&self, page: usize) -> bool {
        self.dirty.is_dirty(page)
    }
    fn clear_dirty(&mut self) {
        self.dirty.clear();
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
