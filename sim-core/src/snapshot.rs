//! Copy-on-write checkpoints and deterministic replay.
//!
//! A [`Snapshot`] holds the full [`MachineState`] (CPU, scheduler, device
//! registers) plus a page table for every paged memory (SRAM, flash). Page
//! tables share unchanged 4 KiB pages with the previous snapshot through
//! reference counting, so a checkpoint costs one copy per page dirtied since
//! the last one. [`SnapshotRing`] takes a checkpoint every `interval`
//! virtual cycles and keeps the newest `capacity` of them.
//!
//! Because execution is deterministic, any earlier position on the timeline
//! is reached by restoring the nearest checkpoint at or before it and
//! replaying forward ([`SnapshotRing::seek`]). Positions are counted in
//! [`Machine::steps`].
//!
//! Host interventions (debugger memory writes, injected brownouts) change the
//! future: callers that make them should drop later checkpoints with
//! [`SnapshotRing::truncate_after`].

use crate::machine::{Machine, MachineState};
use alloc::collections::VecDeque;
use alloc::rc::Rc;
use alloc::vec::Vec;

/// One checkpoint.
pub struct Snapshot {
    state: MachineState,
    steps: u64,
    cycles: u64,
    /// `(device index, page table)` for every paged memory.
    memories: Vec<(usize, Vec<Rc<[u8]>>)>,
}

impl Snapshot {
    /// Timeline position.
    pub fn steps(&self) -> u64 {
        self.steps
    }
    /// Virtual cycle.
    pub fn cycles(&self) -> u64 {
        self.cycles
    }
}

/// Why a seek failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum SeekError {
    /// The target lies before the oldest checkpoint still in the ring.
    #[error("position {target} is before the oldest checkpoint ({oldest:?})")]
    BeforeHistory {
        /// Requested position.
        target: u64,
        /// Oldest available position.
        oldest: Option<u64>,
    },
}

/// Ring of periodic checkpoints.
pub struct SnapshotRing {
    interval: u64,
    capacity: usize,
    ring: VecDeque<Snapshot>,
    /// Position of the checkpoint the live memory's dirty bits are relative to.
    base: Option<u64>,
    next_at: u64,
}

impl SnapshotRing {
    /// Default checkpoint interval in virtual cycles.
    pub const DEFAULT_INTERVAL: u64 = 50_000;
    /// Default number of checkpoints kept.
    pub const DEFAULT_CAPACITY: usize = 64;

    /// An empty ring.
    pub fn new(interval: u64, capacity: usize) -> Self {
        Self {
            interval: interval.max(1),
            capacity: capacity.max(1),
            ring: VecDeque::new(),
            base: None,
            next_at: 0,
        }
    }

    /// Checkpoint interval in cycles.
    pub fn interval(&self) -> u64 {
        self.interval
    }

    /// Number of checkpoints held.
    pub fn len(&self) -> usize {
        self.ring.len()
    }

    /// Whether the ring is empty.
    pub fn is_empty(&self) -> bool {
        self.ring.is_empty()
    }

    /// Checkpoints, oldest first.
    pub fn iter(&self) -> impl Iterator<Item = &Snapshot> {
        self.ring.iter()
    }

    /// Bytes held in distinct memory pages across all checkpoints.
    pub fn page_bytes(&self) -> usize {
        let mut seen: Vec<*const u8> = Vec::new();
        let mut total = 0;
        for s in &self.ring {
            for (_, table) in &s.memories {
                for p in table {
                    let ptr = p.as_ptr();
                    if !seen.contains(&ptr) {
                        seen.push(ptr);
                        total += p.len();
                    }
                }
            }
        }
        total
    }

    /// Take a checkpoint if `interval` cycles have passed since the last one.
    #[inline]
    pub fn maybe_take(&mut self, m: &mut Machine) -> bool {
        if m.cycles() >= self.next_at {
            self.take(m);
            true
        } else {
            false
        }
    }

    /// Take a checkpoint now. If one already exists at this position (as
    /// happens while replaying), it is reused.
    pub fn take(&mut self, m: &mut Machine) {
        let steps = m.steps();
        self.next_at = m.cycles() + self.interval;
        if self.ring.iter().any(|s| s.steps == steps) {
            // Deterministic replay reproduced an existing checkpoint: memory
            // matches it, so it becomes the diff base.
            self.rebase(m, steps);
            return;
        }
        let base = self
            .base
            .and_then(|b| self.ring.iter().find(|s| s.steps == b));
        let mut memories = Vec::new();
        for idx in 0..m.bus.device_count() {
            let Some(mem) = m.bus.paged_memory(idx) else {
                continue;
            };
            let ps = mem.page_size();
            let prev = base
                .and_then(|b| b.memories.iter().find(|(i, _)| *i == idx))
                .map(|(_, t)| t);
            let bytes = mem.bytes();
            let table: Vec<Rc<[u8]>> = bytes
                .chunks(ps)
                .enumerate()
                .map(|(p, chunk)| match prev.and_then(|t| t.get(p)) {
                    Some(shared) if !mem.is_page_dirty(p) => Rc::clone(shared),
                    _ => Rc::from(chunk),
                })
                .collect();
            mem.clear_dirty();
            memories.push((idx, table));
        }
        let snap = Snapshot {
            state: m.save_state(),
            steps,
            cycles: m.cycles(),
            memories,
        };
        let pos = self.ring.partition_point(|s| s.steps < steps);
        self.ring.insert(pos, snap);
        while self.ring.len() > self.capacity {
            self.ring.pop_front();
        }
        self.base = Some(steps);
    }

    fn rebase(&mut self, m: &mut Machine, steps: u64) {
        for idx in 0..m.bus.device_count() {
            if let Some(mem) = m.bus.paged_memory(idx) {
                mem.clear_dirty();
            }
        }
        self.base = Some(steps);
    }

    /// Drop checkpoints after position `steps` (the future changed).
    pub fn truncate_after(&mut self, steps: u64) {
        self.ring.retain(|s| s.steps <= steps);
        if self.base.is_some_and(|b| b > steps) {
            self.base = None;
        }
        if let Some(last) = self.ring.back() {
            self.next_at = self.next_at.min(last.cycles + self.interval);
        }
    }

    /// Restore the newest checkpoint at or before `steps`; returns its position.
    pub fn restore_before(&mut self, m: &mut Machine, steps: u64) -> Result<u64, SeekError> {
        let idx =
            self.ring
                .iter()
                .rposition(|s| s.steps <= steps)
                .ok_or(SeekError::BeforeHistory {
                    target: steps,
                    oldest: self.ring.front().map(|s| s.steps),
                })?;
        let snap = &self.ring[idx];
        for (dev, table) in &snap.memories {
            let base = m.bus.device_base(*dev).unwrap_or(0);
            let Some(mem) = m.bus.paged_memory(*dev) else {
                continue;
            };
            let ps = mem.page_size();
            let bytes = mem.bytes_mut();
            for (p, page) in table.iter().enumerate() {
                if let Some(dst) = bytes.get_mut(p * ps..p * ps + page.len()) {
                    if dst != &page[..] {
                        dst.copy_from_slice(page);
                    }
                }
            }
            mem.clear_dirty();
            let len = (table.len() * ps) as u32;
            m.bus
                .invalidate_code(base, base.wrapping_add(len.saturating_sub(1)));
        }
        m.restore_state(&snap.state);
        let (s, c) = (snap.steps, snap.cycles);
        self.base = Some(s);
        self.next_at = c + self.interval;
        Ok(s)
    }

    /// Move the machine to timeline position `steps` (backwards or forwards)
    /// by restoring the nearest earlier checkpoint and replaying.
    /// `after_step` runs after every replayed step (to re-apply recorded
    /// host interventions at the position they were made).
    pub fn seek_with(
        &mut self,
        m: &mut Machine,
        steps: u64,
        mut after_step: impl FnMut(&mut Machine),
    ) -> Result<(), SeekError> {
        if steps < m.steps()
            || self
                .ring
                .iter()
                .any(|s| s.steps > m.steps() && s.steps <= steps)
        {
            self.restore_before(m, steps)?;
        }
        while m.steps() < steps {
            self.maybe_take(m);
            m.step();
            after_step(m);
        }
        Ok(())
    }

    /// Drop checkpoints at or after position `steps`.
    pub fn truncate_from(&mut self, steps: u64) {
        match steps.checked_sub(1) {
            Some(p) => self.truncate_after(p),
            None => {
                self.ring.clear();
                self.base = None;
            }
        }
    }

    /// Positions of all checkpoints, oldest first.
    pub fn positions(&self) -> Vec<u64> {
        self.ring.iter().map(|s| s.steps).collect()
    }

    /// [`SnapshotRing::seek_with`] without interventions.
    pub fn seek(&mut self, m: &mut Machine, steps: u64) -> Result<(), SeekError> {
        self.seek_with(m, steps, |_| {})
    }

    /// Move to the first step boundary at or after virtual cycle `cycle`.
    pub fn seek_cycle(&mut self, m: &mut Machine, cycle: u64) -> Result<(), SeekError> {
        if cycle < m.cycles() {
            let idx = self.ring.iter().rposition(|s| s.cycles <= cycle).ok_or(
                SeekError::BeforeHistory {
                    target: cycle,
                    oldest: self.ring.front().map(|s| s.cycles),
                },
            )?;
            let steps = self.ring[idx].steps;
            self.restore_before(m, steps)?;
        }
        while m.cycles() < cycle {
            self.maybe_take(m);
            m.step();
        }
        Ok(())
    }

    /// Run forward for up to `steps` steps, taking checkpoints on schedule.
    pub fn run_steps(&mut self, m: &mut Machine, steps: u64) {
        for _ in 0..steps {
            self.maybe_take(m);
            m.step();
        }
    }
}
