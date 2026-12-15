//! System bus: device trait, access widths, faults and the MMIO address router.

use alloc::boxed::Box;
use alloc::vec::Vec;
use core::any::Any;

/// Width of a single bus access.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AccessWidth {
    /// 8-bit access.
    Byte = 1,
    /// 16-bit access.
    HalfWord = 2,
    /// 32-bit access.
    Word = 4,
}

impl AccessWidth {
    /// Number of bytes covered by this access.
    #[inline]
    pub const fn bytes(self) -> u32 {
        self as u32
    }

    /// Bit mask selecting the low `bytes() * 8` bits.
    #[inline]
    pub const fn mask(self) -> u32 {
        match self {
            AccessWidth::Byte => 0xFF,
            AccessWidth::HalfWord => 0xFFFF,
            AccessWidth::Word => 0xFFFF_FFFF,
        }
    }
}

/// A fault raised by the bus or a device for a single access.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum BusFault {
    /// No device decodes this address (or the access runs past the end of a region).
    #[error("unmapped address {0:#010x}")]
    UnmappedAddress(u32),
    /// The address is not a multiple of the access width.
    #[error("misaligned {width:?} access at {addr:#010x}")]
    MisalignedAccess {
        /// Faulting address.
        addr: u32,
        /// Width of the attempted access.
        width: AccessWidth,
    },
    /// The device rejects writes at this address.
    #[error("write to protected address {0:#010x}")]
    WriteProtected(u32),
    /// The flash controller is busy with a program/erase operation.
    #[error("flash busy")]
    FlashBusy,
}

/// A memory-mapped device.
///
/// `offset` is relative to the base address the device was mapped at. The
/// [`SystemBus`] guarantees that `offset` is aligned to `width` and that the
/// whole access lies inside the mapped region before calling `read`/`write`.
///
/// Implementations must not allocate in `read`, `write` or `tick`.
pub trait BusDevice {
    /// Perform a read. The returned value is zero-extended to 32 bits.
    fn read(&mut self, offset: u32, width: AccessWidth) -> Result<u32, BusFault>;
    /// Perform a write of the low `width` bytes of `value`.
    fn write(&mut self, offset: u32, width: AccessWidth, value: u32) -> Result<(), BusFault>;
    /// Advance device state to `current_cycle`. Returns a pending IRQ id if the
    /// device asserts its interrupt line.
    fn tick(&mut self, current_cycle: u64) -> Option<u32>;

    /// Human-readable device name (used in memory-map listings and errors).
    fn name(&self) -> &'static str {
        "device"
    }

    /// Side-effect free read used by loaders and debuggers. Devices whose
    /// reads have side effects (FIFOs, clear-on-read registers) should
    /// override this. Default: `None` (not peekable).
    fn peek(&self, _offset: u32) -> Option<u8> {
        None
    }

    /// Backdoor write used by the ELF loader and debugger: bypasses write
    /// protection and device physics. Default: byte-wise [`BusDevice::write`].
    fn load(&mut self, offset: u32, data: &[u8]) -> Result<(), BusFault> {
        for (i, b) in data.iter().enumerate() {
            self.write(offset + i as u32, AccessWidth::Byte, u32::from(*b))?;
        }
        Ok(())
    }

    /// Restore power-on state. Default: no-op.
    fn reset(&mut self) {}

    /// Downcasting hook so boards and tests can reach a concrete device.
    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        None
    }
}

/// Errors raised while building the memory map.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum MapError {
    /// The new region overlaps an existing one.
    #[error("region {name} at {base:#010x}+{size:#x} overlaps {other}")]
    Overlap {
        /// Name of the device being mapped.
        name: &'static str,
        /// Requested base.
        base: u32,
        /// Requested size.
        size: u32,
        /// Name of the device already mapped there.
        other: &'static str,
    },
    /// Zero-sized or address-space-wrapping region.
    #[error("invalid region {name} at {base:#010x}+{size:#x}")]
    InvalidRegion {
        /// Name of the device being mapped.
        name: &'static str,
        /// Requested base.
        base: u32,
        /// Requested size.
        size: u32,
    },
}

struct Region {
    base: u32,
    /// Inclusive end address.
    last: u32,
    device: Box<dyn BusDevice>,
}

/// MMIO address router.
///
/// Regions are kept sorted by base address; lookup checks the most recently
/// hit region first (instruction fetch and stack traffic are very local),
/// then falls back to a binary search. No allocation happens on the access
/// path.
pub struct SystemBus {
    regions: Vec<Region>,
    last_hit: usize,
    /// Level-sensitive IRQ lines asserted during the most recent [`SystemBus::tick`].
    pending_irqs: u64,
    /// Inclusive byte range written since the last [`SystemBus::take_written_range`].
    written: Option<(u32, u32)>,
}

impl Default for SystemBus {
    fn default() -> Self {
        Self::new()
    }
}

impl SystemBus {
    /// An empty bus.
    pub fn new() -> Self {
        Self {
            regions: Vec::new(),
            last_hit: 0,
            pending_irqs: 0,
            written: None,
        }
    }

    /// Map `device` at `[base, base + size)`.
    pub fn map(
        &mut self,
        base: u32,
        size: u32,
        device: Box<dyn BusDevice>,
    ) -> Result<(), MapError> {
        let name = device.name();
        let last = match size.checked_sub(1).and_then(|s| base.checked_add(s)) {
            Some(l) if size > 0 => l,
            _ => return Err(MapError::InvalidRegion { name, base, size }),
        };
        if let Some(r) = self
            .regions
            .iter()
            .find(|r| base <= r.last && r.base <= last)
        {
            return Err(MapError::Overlap {
                name,
                base,
                size,
                other: r.device.name(),
            });
        }
        let idx = self.regions.partition_point(|r| r.base < base);
        self.regions.insert(idx, Region { base, last, device });
        self.last_hit = 0;
        Ok(())
    }

    #[inline]
    fn find(&mut self, addr: u32) -> Option<usize> {
        if let Some(r) = self.regions.get(self.last_hit) {
            if addr >= r.base && addr <= r.last {
                return Some(self.last_hit);
            }
        }
        let idx = self.regions.partition_point(|r| r.base <= addr);
        let i = idx.checked_sub(1)?;
        let r = &self.regions[i];
        if addr <= r.last {
            self.last_hit = i;
            Some(i)
        } else {
            None
        }
    }

    /// Resolve `addr` for an access of `width`, checking alignment and bounds.
    #[inline]
    fn route(&mut self, addr: u32, width: AccessWidth) -> Result<(usize, u32), BusFault> {
        if addr & (width.bytes() - 1) != 0 {
            return Err(BusFault::MisalignedAccess { addr, width });
        }
        let i = self.find(addr).ok_or(BusFault::UnmappedAddress(addr))?;
        let r = &self.regions[i];
        // Aligned accesses never straddle a region whose bounds are aligned,
        // but regions of odd size are legal, so check the tail explicitly.
        if addr + (width.bytes() - 1) > r.last {
            return Err(BusFault::UnmappedAddress(addr));
        }
        Ok((i, addr - r.base))
    }

    /// Read `width` bytes at `addr`.
    #[inline]
    pub fn read(&mut self, addr: u32, width: AccessWidth) -> Result<u32, BusFault> {
        let (i, off) = self.route(addr, width)?;
        self.regions[i]
            .device
            .read(off, width)
            .map(|v| v & width.mask())
    }

    /// Write the low `width` bytes of `value` at `addr`.
    #[inline]
    pub fn write(&mut self, addr: u32, width: AccessWidth, value: u32) -> Result<(), BusFault> {
        let (i, off) = self.route(addr, width)?;
        self.regions[i]
            .device
            .write(off, width, value & width.mask())?;
        self.note_written(addr, addr + (width.bytes() - 1));
        Ok(())
    }

    #[inline]
    fn note_written(&mut self, lo: u32, hi: u32) {
        self.written = Some(match self.written {
            Some((a, b)) => (a.min(lo), b.max(hi)),
            None => (lo, hi),
        });
    }

    /// The inclusive address range written through the bus since the last
    /// call, if any. The CPU uses this to keep its decode cache coherent with
    /// self-modifying code, loader writes and other bus masters.
    #[inline]
    pub fn take_written_range(&mut self) -> Option<(u32, u32)> {
        self.written.take()
    }

    /// Advance every device to `current_cycle` and latch asserted IRQ lines
    /// (ids 0..=63) into [`SystemBus::pending_irqs`].
    pub fn tick(&mut self, current_cycle: u64) -> u64 {
        let mut lines = 0u64;
        for r in &mut self.regions {
            if let Some(id) = r.device.tick(current_cycle) {
                if id < 64 {
                    lines |= 1 << id;
                }
            }
        }
        self.pending_irqs = lines;
        lines
    }

    /// IRQ lines asserted at the last tick (bit `n` = IRQ id `n`).
    pub fn pending_irqs(&self) -> u64 {
        self.pending_irqs
    }

    /// Backdoor-load `data` at `addr` (may span several adjacent regions).
    pub fn load(&mut self, addr: u32, data: &[u8]) -> Result<(), BusFault> {
        if let Some(last) = (data.len() as u32).checked_sub(1) {
            self.note_written(addr, addr.saturating_add(last));
        }
        let mut cur = addr;
        let mut rest = data;
        while !rest.is_empty() {
            let i = self.find(cur).ok_or(BusFault::UnmappedAddress(cur))?;
            let r = &mut self.regions[i];
            let room = (r.last - cur) as usize + 1;
            let n = room.min(rest.len());
            r.device.load(cur - r.base, &rest[..n])?;
            rest = &rest[n..];
            cur = cur.wrapping_add(n as u32);
            if cur == 0 && !rest.is_empty() {
                return Err(BusFault::UnmappedAddress(cur));
            }
        }
        Ok(())
    }

    /// Side-effect-free byte read for debuggers.
    pub fn peek(&mut self, addr: u32) -> Option<u8> {
        let i = self.find(addr)?;
        let r = &self.regions[i];
        r.device.peek(addr - r.base)
    }

    /// Whether `[addr, addr+len)` is fully covered by mapped regions.
    pub fn is_mapped(&mut self, addr: u32, len: u32) -> bool {
        if len == 0 {
            return true;
        }
        let Some(end) = addr.checked_add(len - 1) else {
            return false;
        };
        let mut cur = addr;
        loop {
            let Some(i) = self.find(cur) else {
                return false;
            };
            let last = self.regions[i].last;
            if last >= end {
                return true;
            }
            cur = last + 1;
        }
    }

    /// Reset every device.
    pub fn reset(&mut self) {
        for r in &mut self.regions {
            r.device.reset();
        }
        self.pending_irqs = 0;
    }

    /// Find the first device of concrete type `T`.
    pub fn device_mut<T: Any>(&mut self) -> Option<&mut T> {
        self.regions
            .iter_mut()
            .find_map(|r| r.device.as_any_mut().and_then(|a| a.downcast_mut::<T>()))
    }

    /// Iterate over the memory map as `(base, size, name)`.
    pub fn memory_map(&self) -> impl Iterator<Item = (u32, u32, &'static str)> + '_ {
        self.regions
            .iter()
            .map(|r| (r.base, r.last - r.base + 1, r.device.name()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Ram(Vec<u8>);
    impl BusDevice for Ram {
        fn read(&mut self, o: u32, w: AccessWidth) -> Result<u32, BusFault> {
            let o = o as usize;
            Ok((0..w.bytes() as usize).fold(0, |acc, i| acc | u32::from(self.0[o + i]) << (8 * i)))
        }
        fn write(&mut self, o: u32, w: AccessWidth, v: u32) -> Result<(), BusFault> {
            for i in 0..w.bytes() as usize {
                self.0[o as usize + i] = (v >> (8 * i)) as u8;
            }
            Ok(())
        }
        fn tick(&mut self, _: u64) -> Option<u32> {
            None
        }
        fn name(&self) -> &'static str {
            "ram"
        }
    }

    fn bus() -> SystemBus {
        let mut b = SystemBus::new();
        b.map(0x1000, 0x100, Box::new(Ram(vec![0; 0x100])))
            .expect("map");
        b.map(0x2000, 0x100, Box::new(Ram(vec![0; 0x100])))
            .expect("map");
        b
    }

    #[test]
    fn routes_and_masks() {
        let mut b = bus();
        b.write(0x1004, AccessWidth::Word, 0xDEAD_BEEF).expect("w");
        assert_eq!(b.read(0x1004, AccessWidth::Byte), Ok(0xEF));
        assert_eq!(b.read(0x1006, AccessWidth::HalfWord), Ok(0xDEAD));
        b.write(0x2000, AccessWidth::Byte, 0x1234).expect("w");
        assert_eq!(b.read(0x2000, AccessWidth::Word), Ok(0x34));
    }

    #[test]
    fn faults() {
        let mut b = bus();
        assert_eq!(
            b.read(0x1002, AccessWidth::Word),
            Err(BusFault::MisalignedAccess {
                addr: 0x1002,
                width: AccessWidth::Word
            })
        );
        assert_eq!(
            b.read(0x1100, AccessWidth::Byte),
            Err(BusFault::UnmappedAddress(0x1100))
        );
        assert_eq!(
            b.read(0x0, AccessWidth::Byte),
            Err(BusFault::UnmappedAddress(0))
        );
        assert_eq!(
            b.write(0xFFFF_FFFC, AccessWidth::Word, 0),
            Err(BusFault::UnmappedAddress(0xFFFF_FFFC))
        );
    }

    #[test]
    fn rejects_overlap() {
        let mut b = bus();
        let e = b
            .map(0x10FF, 2, Box::new(Ram(vec![0; 2])))
            .expect_err("overlap");
        assert!(matches!(e, MapError::Overlap { other: "ram", .. }));
        assert!(b.map(0xFFFF_FFFF, 2, Box::new(Ram(vec![0; 2]))).is_err());
    }

    #[test]
    fn load_spans_regions_and_checks_mapping() {
        let mut b = SystemBus::new();
        b.map(0x0, 4, Box::new(Ram(vec![0; 4]))).expect("map");
        b.map(0x4, 4, Box::new(Ram(vec![0; 4]))).expect("map");
        b.load(0x2, &[1, 2, 3, 4]).expect("load");
        assert_eq!(b.read(0x4, AccessWidth::HalfWord), Ok(0x0403));
        assert!(b.is_mapped(0, 8));
        assert!(!b.is_mapped(0, 9));
        assert_eq!(b.load(0x6, &[0; 4]), Err(BusFault::UnmappedAddress(8)));
    }
}
