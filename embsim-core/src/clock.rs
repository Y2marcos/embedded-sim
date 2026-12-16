//! Virtual time.
//!
//! [`VirtualClock`] is the only notion of time in the simulator. It holds the
//! current cycle and a [`BinaryHeap`] of future device events ordered by
//! `(cycle, device index)`, so ties are broken the same way in every run
//! and after every snapshot restore. Devices that need the current time between ticks (to
//! timestamp a register write, or to compute a free-running counter on read)
//! hold a cheap [`ClockHandle`].
//!
//! The heap uses lazy deletion: each device has at most one *live* deadline
//! (`scheduled[device]`); entries whose time no longer matches are skipped
//! when popped. When stale entries would grow the heap past its reserved
//! capacity, it is rebuilt from the live deadlines, so scheduling never
//! allocates after construction.

use alloc::collections::BinaryHeap;
use alloc::rc::Rc;
use alloc::vec::Vec;
use core::cell::Cell;
use core::cmp::Reverse;

/// Read-only view of the current virtual cycle, shareable with devices.
#[derive(Debug, Clone, Default)]
pub struct ClockHandle(Rc<Cell<u64>>);

impl ClockHandle {
    /// Current virtual cycle.
    #[inline]
    pub fn now(&self) -> u64 {
        self.0.get()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Entry {
    at: u64,
    /// Ties at the same cycle go to the lower device index. This order
    /// depends only on the deadlines themselves, so a schedule rebuilt from
    /// a snapshot behaves exactly like the original.
    device: usize,
    seq: u64,
}

/// Cycle counter plus event scheduler.
#[derive(Debug)]
pub struct VirtualClock {
    now: Rc<Cell<u64>>,
    heap: BinaryHeap<Reverse<Entry>>,
    scheduled: Vec<Option<u64>>,
    seq: u64,
    capacity: usize,
}

impl Default for VirtualClock {
    fn default() -> Self {
        Self::new()
    }
}

impl VirtualClock {
    const MIN_CAPACITY: usize = 256;

    /// A clock at cycle 0 with no devices.
    pub fn new() -> Self {
        Self {
            now: Rc::new(Cell::new(0)),
            heap: BinaryHeap::with_capacity(Self::MIN_CAPACITY),
            scheduled: Vec::new(),
            seq: 0,
            capacity: Self::MIN_CAPACITY,
        }
    }

    /// Current virtual cycle.
    #[inline]
    pub fn cycles(&self) -> u64 {
        self.now.get()
    }

    /// Move time to `cycle`. Time never runs backwards except through
    /// [`VirtualClock::restore`].
    #[inline]
    pub fn set_cycles(&mut self, cycle: u64) {
        debug_assert!(cycle >= self.now.get(), "virtual time must be monotonic");
        self.now.set(cycle);
    }

    /// Restore time and pending deadlines (used by snapshot restore).
    pub fn restore(&mut self, cycle: u64, deadlines: &[Option<u64>]) {
        self.now.set(cycle);
        self.resize(deadlines.len());
        self.scheduled.copy_from_slice(deadlines);
        self.rebuild();
    }

    /// Live deadline of every device (for snapshots and inspection).
    pub fn deadlines(&self) -> &[Option<u64>] {
        &self.scheduled
    }

    /// A handle devices can keep to read the current cycle.
    pub fn handle(&self) -> ClockHandle {
        ClockHandle(Rc::clone(&self.now))
    }

    /// Set the number of schedulable devices (clears all deadlines).
    pub fn resize(&mut self, devices: usize) {
        self.scheduled.clear();
        self.scheduled.resize(devices, None);
        self.capacity = Self::MIN_CAPACITY.max(devices * 4);
        self.heap.clear();
        // Only (re)allocates when the device count grew past the reservation,
        // so a cold reset (same devices) never allocates.
        self.heap.reserve_exact(self.capacity);
    }

    /// Set (or clear, with `None`) the single pending deadline of `device`.
    pub fn schedule(&mut self, device: usize, at: Option<u64>) {
        let Some(slot) = self.scheduled.get_mut(device) else {
            return;
        };
        if *slot == at {
            return;
        }
        *slot = at;
        if let Some(at) = at {
            if self.heap.len() >= self.capacity {
                self.rebuild();
            } else {
                self.seq += 1;
                self.heap.push(Reverse(Entry {
                    at,
                    seq: self.seq,
                    device,
                }));
            }
        }
    }

    fn rebuild(&mut self) {
        self.heap.clear();
        for (device, at) in self.scheduled.iter().enumerate() {
            if let Some(at) = *at {
                self.seq += 1;
                self.heap.push(Reverse(Entry {
                    at,
                    seq: self.seq,
                    device,
                }));
            }
        }
    }

    fn drop_stale(&mut self) {
        while let Some(Reverse(e)) = self.heap.peek() {
            if self.scheduled.get(e.device).copied().flatten() == Some(e.at) {
                break;
            }
            self.heap.pop();
        }
    }

    /// Cycle of the earliest live deadline.
    pub fn next_deadline(&mut self) -> Option<u64> {
        self.drop_stale();
        self.heap.peek().map(|Reverse(e)| e.at)
    }

    /// Pop the next device whose deadline is `<= now`, clearing that deadline.
    pub fn pop_due(&mut self) -> Option<usize> {
        self.drop_stale();
        let now = self.now.get();
        match self.heap.peek() {
            Some(Reverse(e)) if e.at <= now => {
                let device = e.device;
                self.heap.pop();
                if let Some(s) = self.scheduled.get_mut(device) {
                    *s = None;
                }
                Some(device)
            }
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;

    #[test]
    fn orders_by_time_then_device_index() {
        let mut c = VirtualClock::new();
        c.resize(4);
        c.schedule(2, Some(50));
        c.schedule(3, Some(10));
        c.schedule(0, Some(50));
        c.schedule(1, Some(10));
        assert_eq!(c.next_deadline(), Some(10));
        assert_eq!(c.pop_due(), None, "nothing due at cycle 0");
        c.set_cycles(60);
        let order: Vec<_> = core::iter::from_fn(|| c.pop_due()).collect();
        assert_eq!(order, vec![1, 3, 0, 2]);
        assert_eq!(c.next_deadline(), None);
    }

    #[test]
    fn rescheduling_replaces_the_old_deadline() {
        let mut c = VirtualClock::new();
        c.resize(1);
        c.schedule(0, Some(100));
        c.schedule(0, Some(300));
        assert_eq!(c.next_deadline(), Some(300));
        c.schedule(0, None);
        assert_eq!(c.next_deadline(), None);
        c.schedule(0, Some(20));
        c.set_cycles(20);
        assert_eq!(c.pop_due(), Some(0));
        assert_eq!(c.pop_due(), None);
    }

    #[test]
    fn heap_stays_bounded_under_churn() {
        let mut c = VirtualClock::new();
        c.resize(2);
        let reserved = c.heap.capacity();
        c.schedule(1, Some(1_000_000));
        for t in 0..10_000u64 {
            c.schedule(0, Some(500_000 + t)); // a watchdog being kicked
        }
        assert!(c.heap.len() <= c.capacity);
        assert_eq!(c.heap.capacity(), reserved, "no reallocation");
        assert_eq!(c.next_deadline(), Some(509_999));
        let handle = c.handle();
        c.set_cycles(42);
        assert_eq!(handle.now(), 42);
    }
}
