//! System bus: device trait, access widths, faults and the MMIO address router.

use crate::clock::{ClockHandle, VirtualClock};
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

    /// Called on every cold reset with its cause. Default: [`BusDevice::reset`].
    /// Devices that latch reset causes (or must survive some resets) override it.
    fn on_reset(&mut self, cause: ResetCause) {
        let _ = cause;
        self.reset();
    }

    /// Power is about to be cut at cycle `now` (brownout). Called before
    /// [`BusDevice::on_reset`]; devices with non-volatile state use it to
    /// model interrupted operations. Default: no-op.
    fn brownout(&mut self, now: u64) {
        let _ = now;
    }

    /// The simulation has left the timeline it explored before: a debugger
    /// rewound and then changed something (a brownout, a register write), so
    /// what happens next is new. Devices that hold back output replayed after
    /// a rewind (UART backends) treat everything from here on as new.
    /// Default: no-op.
    fn history_diverged(&mut self) {}

    /// Byte range (device offsets, inclusive) whose contents changed without
    /// a bus write since the last call, e.g. a flash program or erase
    /// completing. The bus forwards it to the decode-cache coherence log.
    fn take_modified_range(&mut self) -> Option<(u32, u32)> {
        None
    }

    /// Downcasting hook so boards and tests can reach a concrete device.
    fn as_any_mut(&mut self) -> Option<&mut dyn Any> {
        None
    }

    /// The next virtual cycle at which this device needs a [`BusDevice::tick`]
    /// even if software does not touch it (a UART frame finishing, a timer
    /// compare, a watchdog underflow). `None` means "nothing scheduled".
    ///
    /// The bus re-queries this after every tick and after every bus access
    /// to the device, and feeds it to the [`VirtualClock`] scheduler.
    fn next_event(&self) -> Option<u64> {
        None
    }

    /// Devices that drive CPU interrupt lines (CLINT, PLIC) return themselves.
    fn as_interrupt_controller(&mut self) -> Option<&mut dyn InterruptController> {
        None
    }

    /// Devices that initiate bus transactions (DMA) return themselves.
    fn as_bus_master(&mut self) -> Option<&mut dyn BusMaster> {
        None
    }

    /// Whether the device currently refuses all accesses (e.g. flash busy
    /// programming). The CPU uses this to stall even when the instruction
    /// would be served from its decode cache, as real hardware would.
    fn is_busy(&self) -> bool {
        false
    }

    /// Reads never change this device's state, IRQ line or schedule (plain
    /// memory), so a read does not have to tick it. Default: `false`.
    fn passive_reads(&self) -> bool {
        false
    }

    /// Like [`BusDevice::passive_reads`], for writes.
    fn passive_writes(&self) -> bool {
        false
    }

    /// Snapshot of the device's internal (non-bulk-memory) state, for
    /// checkpoints and reverse execution. Bulk memory is captured separately
    /// through [`BusDevice::as_paged_memory`]. Devices without state return
    /// `None`. Must not include host-side sinks (output backends).
    fn save_state(&self) -> Option<Box<dyn Any>> {
        None
    }

    /// Restore a state produced by [`BusDevice::save_state`] of the same device.
    fn restore_state(&mut self, state: &dyn Any) {
        let _ = state;
    }

    /// Devices backed by a large byte array (SRAM, flash) expose it page by
    /// page so snapshots can share unchanged pages (copy-on-write).
    fn as_paged_memory(&mut self) -> Option<&mut dyn PagedMemory> {
        None
    }

    /// Board-level requests raised during the last tick (e.g. a watchdog
    /// asking for a cold reset).
    fn take_system_request(&mut self) -> Option<SystemRequest> {
        None
    }
}

/// Page-granular access to a device's backing memory, with dirty tracking.
pub trait PagedMemory {
    /// Page size in bytes.
    fn page_size(&self) -> usize;
    /// Whole backing array.
    fn bytes(&self) -> &[u8];
    /// Whole backing array, for restore. Callers restore whole pages and
    /// then call [`PagedMemory::clear_dirty`].
    fn bytes_mut(&mut self) -> &mut [u8];
    /// Whether page `page` changed since the last [`PagedMemory::clear_dirty`].
    fn is_page_dirty(&self, page: usize) -> bool;
    /// Forget all dirty bits.
    fn clear_dirty(&mut self);
}

/// Dirty-page bitmap helper shared by memory devices.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct DirtyPages {
    bits: Vec<u64>,
    shift: u32,
}

impl DirtyPages {
    /// Tracker for `size` bytes in pages of `page_size` (a power of two).
    pub fn new(size: usize, page_size: usize) -> Self {
        let pages = size.div_ceil(page_size.max(1));
        Self {
            bits: alloc::vec![0; pages.div_ceil(64)],
            shift: page_size.max(1).trailing_zeros(),
        }
    }

    /// Mark bytes `[offset, offset + len)` dirty.
    #[inline]
    pub fn mark(&mut self, offset: usize, len: usize) {
        if len == 0 {
            return;
        }
        let first = offset >> self.shift;
        let last = (offset + len - 1) >> self.shift;
        for p in first..=last {
            if let Some(w) = self.bits.get_mut(p / 64) {
                *w |= 1 << (p % 64);
            }
        }
    }

    /// Mark everything dirty.
    pub fn mark_all(&mut self) {
        self.bits.iter_mut().for_each(|w| *w = u64::MAX);
    }

    /// Whether page `page` is dirty.
    #[inline]
    pub fn is_dirty(&self, page: usize) -> bool {
        self.bits
            .get(page / 64)
            .is_some_and(|w| w & (1 << (page % 64)) != 0)
    }

    /// Clear all bits.
    pub fn clear(&mut self) {
        self.bits.iter_mut().for_each(|w| *w = 0);
    }
}

/// A device that turns IRQ lines into `mip` bits.
pub trait InterruptController {
    /// Present the level of every device IRQ line (bit `n` = IRQ id `n`).
    fn update_lines(&mut self, lines: u64);
    /// `mip` bits this controller asserts (`MSIP`, `MTIP`, `MEIP`).
    fn mip(&self) -> u32;
}

/// A device that masters the bus.
pub trait BusMaster {
    /// Perform every transfer due at or before `now`. The master itself is
    /// temporarily unmapped while this runs, so it cannot reach its own
    /// registers through `bus`.
    fn service(&mut self, now: u64, bus: &mut SystemBus);
}

/// Requests a device can make to the board.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SystemRequest {
    /// Cold reset: CPU registers and volatile memory are cleared, flash is
    /// kept. For [`ResetCause::Brownout`] devices first see
    /// [`BusDevice::brownout`].
    Reset(ResetCause),
}

/// Why the board was reset.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ResetCause {
    /// Power-on reset.
    PowerOn,
    /// Independent watchdog underflow.
    Watchdog,
    /// Supply brownout (power cut), including injected faults.
    Brownout,
    /// Software-requested reset.
    Software,
    /// External reset pin, host or debugger.
    External,
}

impl ResetCause {
    /// Precedence when several causes arrive in the same cycle (higher wins).
    pub const fn rank(self) -> u8 {
        match self {
            ResetCause::PowerOn => 4,
            ResetCause::Brownout => 3,
            ResetCause::Watchdog => 2,
            ResetCause::Software => 1,
            ResetCause::External => 0,
        }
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
    /// More devices than the bus can track.
    #[error("too many devices (max {MAX_DEVICES})")]
    TooManyDevices,
}

/// Maximum number of mapped devices (dirty/controller sets are `u64` masks).
pub const MAX_DEVICES: usize = 64;

struct Region {
    base: u32,
    /// Inclusive end address.
    last: u32,
    /// `None` only while a bus master is being serviced.
    device: Option<Box<dyn BusDevice>>,
    /// IRQ id asserted at the last tick.
    irq: Option<u32>,
}

/// Scheduling and device state of a [`SystemBus`] (no bulk memory).
pub struct BusState {
    cycles: u64,
    dirty: u64,
    busy: u64,
    lines: u64,
    irqs: Vec<Option<u32>>,
    deadlines: Vec<Option<u64>>,
    written: Option<(u32, u32)>,
    devices: Vec<Option<Box<dyn Any>>>,
}

impl core::fmt::Debug for BusState {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("BusState")
            .field("cycles", &self.cycles)
            .finish_non_exhaustive()
    }
}

/// Result of [`SystemBus::advance`].
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Advance {
    /// `mip` bits driven by the interrupt controllers.
    pub mip: u32,
    /// Device IRQ lines (bit `n` = IRQ id `n`).
    pub lines: u64,
    /// A device asked for a cold reset.
    pub reset: Option<ResetCause>,
}

/// MMIO address router and device scheduler.
///
/// Regions are kept sorted by base address; lookup checks the most recently
/// hit region first (instruction fetch and stack traffic are very local),
/// then falls back to a binary search. No allocation happens on the access
/// path or in [`SystemBus::advance`].
///
/// Devices are ticked lazily: only when their scheduled
/// [`BusDevice::next_event`] is due, or when software (or a bus master)
/// accessed them since the last advance.
pub struct SystemBus {
    regions: Vec<Region>,
    last_hit: usize,
    clock: VirtualClock,
    /// Devices accessed since the last advance (bit = region index).
    dirty: u64,
    controllers: u64,
    masters: u64,
    /// Devices reporting [`BusDevice::is_busy`] (bit = region index).
    busy: u64,
    lines: u64,
    /// Inclusive byte range written since the last [`SystemBus::take_written_range`].
    written: Option<(u32, u32)>,
    /// Devices whose reads / writes need no tick (bit = region index).
    quiet_reads: u64,
    quiet_writes: u64,
    /// Result of the last full [`SystemBus::advance`], reused while nothing
    /// was accessed and nothing is due (`None` = recompute).
    cached: Option<(u32, u64)>,
}

impl Default for SystemBus {
    fn default() -> Self {
        Self::new()
    }
}

impl SystemBus {
    /// An empty bus at virtual cycle 0.
    pub fn new() -> Self {
        Self {
            regions: Vec::new(),
            last_hit: 0,
            clock: VirtualClock::new(),
            dirty: 0,
            controllers: 0,
            masters: 0,
            busy: 0,
            lines: 0,
            written: None,
            quiet_reads: 0,
            quiet_writes: 0,
            cached: None,
        }
    }

    /// The virtual clock.
    pub fn clock(&self) -> &VirtualClock {
        &self.clock
    }

    /// The virtual clock (mutable, for snapshot restore).
    pub fn clock_mut(&mut self) -> &mut VirtualClock {
        &mut self.clock
    }

    /// A handle for devices that need the current cycle.
    pub fn clock_handle(&self) -> ClockHandle {
        self.clock.handle()
    }

    /// Current virtual cycle.
    #[inline]
    pub fn cycles(&self) -> u64 {
        self.clock.cycles()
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
        if self.regions.len() >= MAX_DEVICES {
            return Err(MapError::TooManyDevices);
        }
        if let Some(r) = self
            .regions
            .iter()
            .find(|r| base <= r.last && r.base <= last)
        {
            let other = r.device.as_ref().map_or("?", |d| d.name());
            return Err(MapError::Overlap {
                name,
                base,
                size,
                other,
            });
        }
        let idx = self.regions.partition_point(|r| r.base < base);
        self.regions.insert(
            idx,
            Region {
                base,
                last,
                device: Some(device),
                irq: None,
            },
        );
        self.last_hit = 0;
        self.reindex();
        Ok(())
    }

    /// Recompute role masks and the schedule after the region list changed.
    fn reindex(&mut self) {
        self.controllers = 0;
        self.masters = 0;
        self.quiet_reads = 0;
        self.quiet_writes = 0;
        self.cached = None;
        self.clock.resize(self.regions.len());
        for (i, r) in self.regions.iter_mut().enumerate() {
            if let Some(d) = r.device.as_mut() {
                if d.passive_reads() {
                    self.quiet_reads |= 1 << i;
                }
                if d.passive_writes() {
                    self.quiet_writes |= 1 << i;
                }
                if d.as_interrupt_controller().is_some() {
                    self.controllers |= 1 << i;
                }
                if d.as_bus_master().is_some() {
                    self.masters |= 1 << i;
                }
                self.clock.schedule(i, d.next_event());
            }
        }
        // Tick everything once at the next advance so IRQ levels are known.
        self.dirty = if self.regions.len() == 64 {
            u64::MAX
        } else {
            (1 << self.regions.len()) - 1
        };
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
        if addr + (width.bytes() - 1) > r.last || r.device.is_none() {
            return Err(BusFault::UnmappedAddress(addr));
        }
        Ok((i, addr - r.base))
    }

    /// Read `width` bytes at `addr`.
    #[inline]
    pub fn read(&mut self, addr: u32, width: AccessWidth) -> Result<u32, BusFault> {
        let (i, off) = self.route(addr, width)?;
        self.dirty |= (1 << i) & !self.quiet_reads;
        match self.regions[i].device.as_mut() {
            Some(d) => d.read(off, width).map(|v| v & width.mask()),
            None => Err(BusFault::UnmappedAddress(addr)),
        }
    }

    /// Write the low `width` bytes of `value` at `addr`.
    #[inline]
    pub fn write(&mut self, addr: u32, width: AccessWidth, value: u32) -> Result<(), BusFault> {
        let (i, off) = self.route(addr, width)?;
        self.dirty |= (1 << i) & !self.quiet_writes;
        match self.regions[i].device.as_mut() {
            Some(d) => {
                let r = d.write(off, width, value & width.mask());
                if d.is_busy() {
                    self.busy |= 1 << i;
                }
                r?
            }
            None => return Err(BusFault::UnmappedAddress(addr)),
        }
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

    /// Set the current cycle without ticking anything (called before each
    /// instruction so devices see the right time on register access).
    #[inline]
    pub fn sync_clock(&mut self, now: u64) {
        self.clock.set_cycles(now);
    }

    /// Whether an access to `addr` would be refused because its device is
    /// busy. Constant time when nothing is busy.
    #[inline]
    pub fn is_stalled(&mut self, addr: u32) -> bool {
        if self.busy == 0 {
            return false;
        }
        self.find(addr).is_some_and(|i| self.busy & (1 << i) != 0)
    }

    /// Whether a device was touched from outside the run loop (e.g. through
    /// [`SystemBus::device_mut`]) and has not been serviced since.
    pub fn has_pending_work(&self) -> bool {
        self.dirty != 0
    }

    /// Whether the next [`SystemBus::advance`] has real work to do (a device
    /// was accessed, or nothing has been computed yet). With `false` and no
    /// deadline due, `advance` returns its cached result.
    #[inline]
    pub fn needs_settle(&self) -> bool {
        self.dirty != 0 || self.cached.is_none()
    }

    /// Earliest cycle at which some device has scheduled work.
    pub fn next_event(&mut self) -> Option<u64> {
        self.clock.next_deadline()
    }

    /// Move time to `now`, then service and tick every device that is due
    /// or was accessed since the last advance, recompute IRQ lines, and
    /// let the interrupt controllers produce `mip`.
    pub fn advance(&mut self, now: u64) -> Advance {
        self.clock.set_cycles(now);
        // Fast path: nothing accessed, nothing due, so no line or `mip` can
        // have changed since the last full pass.
        if let Some((mip, lines)) = self.cached {
            if self.dirty == 0 && self.clock.next_deadline().is_none_or(|d| d > now) {
                return Advance {
                    mip,
                    lines,
                    reset: None,
                };
            }
        }
        let mut reset: Option<ResetCause> = None;
        // A bus master may touch other devices, which makes them dirty
        // again; a few passes always settle because masters only act when
        // their own deadline is due.
        for _ in 0..4 {
            let mut work = core::mem::take(&mut self.dirty);
            while let Some(i) = self.clock.pop_due() {
                work |= 1 << i;
            }
            if work == 0 {
                break;
            }
            while work != 0 {
                let i = work.trailing_zeros() as usize;
                work &= work - 1;
                if let Some(c) = self.tick_device(i, now) {
                    if reset.is_none_or(|r| c.rank() > r.rank()) {
                        reset = Some(c);
                    }
                }
            }
        }
        self.lines = self
            .regions
            .iter()
            .filter_map(|r| r.irq)
            .filter(|&id| id < 64)
            .fold(0, |acc, id| acc | 1 << id);
        let mut mip = 0;
        let mut c = self.controllers;
        while c != 0 {
            let i = c.trailing_zeros() as usize;
            c &= c - 1;
            if let Some(ic) = self.regions[i]
                .device
                .as_mut()
                .and_then(|d| d.as_interrupt_controller())
            {
                ic.update_lines(self.lines);
                mip |= ic.mip();
            }
        }
        self.cached = Some((mip, self.lines));
        Advance {
            mip,
            lines: self.lines,
            reset,
        }
    }

    fn tick_device(&mut self, i: usize, now: u64) -> Option<ResetCause> {
        if self.masters & (1 << i) != 0 {
            if let Some(mut dev) = self.regions[i].device.take() {
                if let Some(m) = dev.as_bus_master() {
                    m.service(now, self);
                }
                self.regions[i].device = Some(dev);
            }
        }
        let dev = self.regions[i].device.as_mut()?;
        let irq = dev.tick(now);
        if dev.is_busy() {
            self.busy |= 1 << i;
        } else {
            self.busy &= !(1 << i);
        }
        let reset = dev.take_system_request().map(|SystemRequest::Reset(c)| c);
        let next = dev.next_event();
        let modified = dev.take_modified_range();
        self.regions[i].irq = irq;
        self.clock.schedule(i, next);
        if let Some((lo, hi)) = modified {
            let base = self.regions[i].base;
            self.note_written(base.wrapping_add(lo), base.wrapping_add(hi));
        }
        reset
    }

    /// Capture scheduling state and every device's internal state.
    pub fn save_state(&self) -> BusState {
        BusState {
            cycles: self.clock.cycles(),
            dirty: self.dirty,
            busy: self.busy,
            lines: self.lines,
            irqs: self.regions.iter().map(|r| r.irq).collect(),
            deadlines: self.clock.deadlines().to_vec(),
            written: self.written,
            devices: self
                .regions
                .iter()
                .map(|r| r.device.as_ref().and_then(|d| d.save_state()))
                .collect(),
        }
    }

    /// Restore a state captured by [`SystemBus::save_state`] on this bus
    /// (same memory map). Bulk memory is restored separately.
    pub fn restore_state(&mut self, s: &BusState) {
        for (r, (irq, dev)) in self.regions.iter_mut().zip(s.irqs.iter().zip(&s.devices)) {
            r.irq = *irq;
            if let (Some(d), Some(state)) = (r.device.as_mut(), dev) {
                d.restore_state(state.as_ref());
            }
        }
        self.dirty = s.dirty;
        self.busy = s.busy;
        self.lines = s.lines;
        self.cached = None;
        self.written = s.written;
        self.clock.restore(s.cycles, &s.deadlines);
    }

    /// Number of mapped devices (indices for [`SystemBus::paged_memory`]).
    pub fn device_count(&self) -> usize {
        self.regions.len()
    }

    /// Paged memory of device `index`, if it has any.
    pub fn paged_memory(&mut self, index: usize) -> Option<&mut dyn PagedMemory> {
        self.regions
            .get_mut(index)?
            .device
            .as_mut()?
            .as_paged_memory()
    }

    /// Base address of device `index`.
    pub fn device_base(&self, index: usize) -> Option<u32> {
        self.regions.get(index).map(|r| r.base)
    }

    /// Note that `[lo, hi]` changed behind the bus (e.g. a memory restore),
    /// so the decode cache drops it.
    pub fn invalidate_code(&mut self, lo: u32, hi: u32) {
        self.note_written(lo, hi);
    }

    /// The address range written since the CPU last consumed it (without
    /// consuming it). Debuggers use it for write watchpoints.
    pub fn written_range(&self) -> Option<(u32, u32)> {
        self.written
    }

    /// IRQ lines asserted at the last advance (bit `n` = IRQ id `n`).
    pub fn pending_irqs(&self) -> u64 {
        self.lines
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
            let dev = r.device.as_mut().ok_or(BusFault::UnmappedAddress(cur))?;
            dev.load(cur - r.base, &rest[..n])?;
            self.dirty |= 1 << i;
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
        r.device.as_ref()?.peek(addr - r.base)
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

    /// Cut power at the current cycle: every device sees
    /// [`BusDevice::brownout`]. Follow with [`SystemBus::reset`].
    pub fn brownout(&mut self) {
        let now = self.clock.cycles();
        for i in 0..self.regions.len() {
            let r = &mut self.regions[i];
            let Some(d) = r.device.as_mut() else { continue };
            d.brownout(now);
            if let Some((lo, hi)) = d.take_modified_range() {
                let base = r.base;
                self.note_written(base.wrapping_add(lo), base.wrapping_add(hi));
            }
        }
    }

    /// Reset every device (cold reset). Virtual time keeps running.
    pub fn reset(&mut self, cause: ResetCause) {
        for r in &mut self.regions {
            if let Some(d) = r.device.as_mut() {
                d.on_reset(cause);
            }
            r.irq = None;
        }
        self.lines = 0;
        self.busy = 0;
        // Volatile memory was cleared behind the decode cache's back.
        self.written = Some((0, u32::MAX));
        self.reindex();
    }

    /// Tell every device that the timeline diverged
    /// ([`BusDevice::history_diverged`]).
    pub fn history_diverged(&mut self) {
        for r in &mut self.regions {
            if let Some(d) = r.device.as_mut() {
                d.history_diverged();
            }
        }
    }

    /// Find the first device of concrete type `T`. The device is treated as
    /// accessed, so it is ticked (and its IRQ/schedule refreshed) at the next
    /// [`SystemBus::advance`].
    pub fn device_mut<T: Any>(&mut self) -> Option<&mut T> {
        let i = self.regions.iter_mut().position(|r| {
            r.device
                .as_mut()
                .and_then(|d| d.as_any_mut())
                .is_some_and(|a| a.is::<T>())
        })?;
        self.dirty |= 1 << i;
        self.regions[i]
            .device
            .as_mut()?
            .as_any_mut()?
            .downcast_mut::<T>()
    }

    /// Iterate over the memory map as `(base, size, name)`.
    pub fn memory_map(&self) -> impl Iterator<Item = (u32, u32, &'static str)> + '_ {
        self.regions.iter().map(|r| {
            (
                r.base,
                r.last - r.base + 1,
                r.device.as_ref().map_or("?", |d| d.name()),
            )
        })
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
