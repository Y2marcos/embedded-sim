//! Decode cache.
//!
//! The cache covers a fixed set of executable windows (typically flash and
//! SRAM). Each window has one slot per halfword, because RV32C allows
//! instructions on any 2-byte boundary. A slot holds the [`DecodedOp`] and
//! the instruction length. Slots are filled on first fetch and dropped by
//! [`DecodeCache::invalidate`] whenever the underlying bytes may have changed
//! (CPU stores, loader writes, and in later phases DMA and flash
//! program/erase).
//!
//! All storage is allocated when a window is added; lookups, fills and
//! invalidations never allocate.

use crate::decode::DecodedOp;
use alloc::vec;
use alloc::vec::Vec;

/// One cached decode result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CachedOp {
    /// Decoded operation.
    pub op: DecodedOp,
    /// Instruction length in bytes (2 or 4).
    pub len: u8,
}

struct Window {
    base: u32,
    /// Exclusive end.
    end: u32,
    slots: Vec<Option<CachedOp>>,
}

/// Counters for cache effectiveness.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct CacheStats {
    /// Lookups served from the cache.
    pub hits: u64,
    /// Lookups that required a fetch + decode.
    pub misses: u64,
    /// Slots dropped by invalidation.
    pub invalidated: u64,
}

/// Halfword-indexed decode cache over a set of address windows.
#[derive(Default)]
pub struct DecodeCache {
    windows: Vec<Window>,
    stats: CacheStats,
}

impl DecodeCache {
    /// An empty cache (every lookup misses until windows are added).
    pub fn new() -> Self {
        Self::default()
    }

    /// Cache instructions fetched from `[base, base + size)`.
    /// Overlapping windows are ignored for the overlapping part's later window.
    pub fn add_window(&mut self, base: u32, size: u32) {
        let base = base & !1;
        let end = base.saturating_add(size);
        let slots = ((end - base) / 2) as usize;
        self.windows.push(Window {
            base,
            end,
            slots: vec![None; slots],
        });
    }

    #[inline]
    fn slot(&mut self, pc: u32) -> Option<&mut Option<CachedOp>> {
        let w = self
            .windows
            .iter_mut()
            .find(|w| pc >= w.base && pc < w.end)?;
        w.slots.get_mut(((pc - w.base) / 2) as usize)
    }

    /// Look up the decode result for `pc`.
    #[inline]
    pub fn get(&mut self, pc: u32) -> Option<CachedOp> {
        let hit = self.slot(pc).and_then(|s| *s);
        if hit.is_some() {
            self.stats.hits += 1;
        } else {
            self.stats.misses += 1;
        }
        hit
    }

    /// Record a decode result for `pc` (no-op outside cached windows).
    #[inline]
    pub fn insert(&mut self, pc: u32, entry: CachedOp) {
        if let Some(s) = self.slot(pc) {
            *s = Some(entry);
        }
    }

    /// Drop every slot whose instruction could overlap bytes `[lo, hi]`
    /// (inclusive). A 32-bit instruction starting 2 bytes before `lo` also
    /// overlaps, so the range is widened by one halfword downwards.
    pub fn invalidate(&mut self, lo: u32, hi: u32) {
        let lo = lo.saturating_sub(2) & !1;
        for w in &mut self.windows {
            if hi < w.base || lo >= w.end {
                continue;
            }
            let a = ((lo.max(w.base) - w.base) / 2) as usize;
            let b = ((hi.min(w.end - 1) - w.base) / 2) as usize;
            for s in &mut w.slots[a..=b] {
                if s.take().is_some() {
                    self.stats.invalidated += 1;
                }
            }
        }
    }

    /// Drop everything.
    pub fn flush(&mut self) {
        for w in &mut self.windows {
            w.slots.iter_mut().for_each(|s| *s = None);
        }
    }

    /// Hit/miss/invalidation counters.
    pub fn stats(&self) -> CacheStats {
        self.stats
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const NOP: CachedOp = CachedOp {
        op: DecodedOp::Fence,
        len: 4,
    };

    #[test]
    fn fill_hit_invalidate() {
        let mut c = DecodeCache::new();
        c.add_window(0x100, 0x40);
        assert_eq!(c.get(0x104), None);
        c.insert(0x104, NOP);
        c.insert(0x108, NOP);
        c.insert(0x10C, NOP);
        c.insert(0x200, NOP); // outside: ignored
        assert_eq!(c.get(0x104), Some(NOP));
        assert_eq!(c.get(0x200), None);
        // A byte store at 0x109 kills the instruction at 0x108 and one that
        // could start at 0x106 (none cached), but not 0x104 or 0x10C.
        c.invalidate(0x109, 0x109);
        assert_eq!(c.get(0x108), None);
        assert_eq!(c.get(0x104), Some(NOP));
        assert_eq!(c.get(0x10C), Some(NOP));
        // A store at 0x10C also kills an instruction starting at 0x10A.
        c.insert(0x10A, NOP);
        c.invalidate(0x10C, 0x10F);
        assert_eq!(c.get(0x10A), None);
        assert_eq!(c.get(0x10C), None);
        let s = c.stats();
        assert_eq!(s.invalidated, 3);
        assert!(s.hits >= 3 && s.misses >= 3);
    }

    #[test]
    fn range_edges_are_clamped() {
        let mut c = DecodeCache::new();
        c.add_window(0x0, 0x10);
        c.insert(0xE, NOP);
        c.invalidate(0x0, u32::MAX);
        assert_eq!(c.get(0xE), None);
        c.insert(0x0, NOP);
        c.invalidate(0x10, 0x20);
        assert_eq!(c.get(0x0), Some(NOP));
        c.flush();
        assert_eq!(c.get(0x0), None);
    }
}
