//! Several boards in one process, on one virtual timeline, with their
//! UART0s wired together in pairs.
//!
//! Boards advance in lockstep quanta of `latency` cycles (conservative
//! synchronisation): a byte that finishes shifting out of one board at
//! cycle `c` arrives at its peer's RX at `c + latency`, which is never
//! earlier than the end of the quantum in which it was sent. So no board
//! ever receives a byte "in its past", and the whole mesh is deterministic:
//! the same images give the same run, bit for bit, every time, whatever the
//! host does.

use crate::uart::{Uart, UartBackend};
use embsim_core::{Machine, RunExit};
use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;

/// Default link latency (and lockstep quantum), in cycles.
pub const DEFAULT_LATENCY: u64 = 200;

/// Records what a board's UART transmits, optionally forwarding it.
#[derive(Clone, Default)]
pub struct TxLog(Rc<RefCell<VecDeque<(u64, u8)>>>);

struct Tap {
    log: TxLog,
    inner: Option<Box<dyn UartBackend>>,
}

impl UartBackend for Tap {
    fn transmit(&mut self, byte: u8, cycle: u64) {
        self.log.0.borrow_mut().push_back((cycle, byte));
        if let Some(i) = &mut self.inner {
            i.transmit(byte, cycle);
        }
    }
}

/// A UART backend that records transmitted bytes for a [`Mesh`] (and also
/// forwards them to `inner`, e.g. stdout). Pass the backend to the board's
/// UART0 and the log to [`Mesh::add`].
pub fn tap(inner: Option<Box<dyn UartBackend>>) -> (TxLog, Box<dyn UartBackend>) {
    let log = TxLog::default();
    let backend = Box::new(Tap {
        log: log.clone(),
        inner,
    });
    (log, backend)
}

/// Errors building a mesh.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum MeshError {
    /// A link names a board that does not exist.
    #[error("link {0}-{1}: no such board")]
    NoSuchBoard(usize, usize),
    /// A board's UART0 is already linked (links are point to point).
    #[error("board {0} is already linked (UART0 is point to point)")]
    AlreadyLinked(usize),
    /// A board cannot be linked to itself.
    #[error("board {0} cannot be linked to itself")]
    SelfLink(usize),
}

struct Node {
    machine: Machine,
    tx: TxLog,
    peer: Option<usize>,
    exit: Option<RunExit>,
}

/// How a [`Mesh::run`] ended.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MeshReport {
    /// Each board's last exit: `WfiHalt` (asleep, nothing more arrived),
    /// `Lockup`, or `CycleLimit`.
    pub exits: Vec<RunExit>,
    /// Shared virtual time reached.
    pub cycles: u64,
    /// Bytes carried over links.
    pub bytes: u64,
}

/// Boards running in lockstep with point-to-point UART links.
pub struct Mesh {
    nodes: Vec<Node>,
    latency: u64,
    now: u64,
    bytes: u64,
}

impl Mesh {
    /// An empty mesh whose links deliver bytes `latency` cycles (min 1)
    /// after they finish transmitting.
    pub fn new(latency: u64) -> Self {
        Self {
            nodes: Vec::new(),
            latency: latency.max(1),
            now: 0,
            bytes: 0,
        }
    }

    /// Add a board whose UART0 backend came from [`tap`]; returns its index.
    pub fn add(&mut self, machine: Machine, tx: TxLog) -> usize {
        self.nodes.push(Node {
            machine,
            tx,
            peer: None,
            exit: None,
        });
        self.nodes.len() - 1
    }

    /// Wire UART0 of boards `a` and `b` together (TX of each to RX of the other).
    pub fn link(&mut self, a: usize, b: usize) -> Result<(), MeshError> {
        if a >= self.nodes.len() || b >= self.nodes.len() {
            return Err(MeshError::NoSuchBoard(a, b));
        }
        if a == b {
            return Err(MeshError::SelfLink(a));
        }
        for i in [a, b] {
            if self.nodes[i].peer.is_some() {
                return Err(MeshError::AlreadyLinked(i));
            }
        }
        self.nodes[a].peer = Some(b);
        self.nodes[b].peer = Some(a);
        Ok(())
    }

    /// Board `i`.
    pub fn board(&mut self, i: usize) -> Option<&mut Machine> {
        self.nodes.get_mut(i).map(|n| &mut n.machine)
    }

    /// Number of boards.
    pub fn len(&self) -> usize {
        self.nodes.len()
    }

    /// Whether the mesh has no boards.
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    /// Shared virtual time.
    pub fn cycles(&self) -> u64 {
        self.now
    }

    /// Deliver everything transmitted so far; returns the number of bytes.
    fn deliver(&mut self) -> u64 {
        let mut n = 0;
        for i in 0..self.nodes.len() {
            let sent: Vec<(u64, u8)> = self.nodes[i].tx.0.borrow_mut().drain(..).collect();
            let Some(p) = self.nodes[i].peer else {
                continue;
            };
            if sent.is_empty() {
                continue;
            }
            let peer = &mut self.nodes[p];
            if let Some(u) = peer.machine.bus.device_mut::<Uart>() {
                for (c, b) in sent {
                    u.schedule_rx(c + self.latency, &[b]);
                    n += 1;
                }
            }
            peer.exit = None;
        }
        n
    }

    /// Run until every board is halted or locked up with nothing left in
    /// flight, or until `max_cycles` of shared time.
    pub fn run(&mut self, max_cycles: u64) -> MeshReport {
        while self.now < max_cycles {
            let end = self.now.saturating_add(self.latency).min(max_cycles);
            for node in &mut self.nodes {
                if matches!(node.exit, Some(RunExit::Lockup { .. })) {
                    continue;
                }
                node.exit = match node.machine.run(end) {
                    RunExit::CycleLimit => None,
                    e => Some(e),
                };
            }
            self.now = end;
            let moved = self.deliver();
            self.bytes += moved;
            if moved == 0 && self.nodes.iter().all(|n| n.exit.is_some()) {
                break;
            }
        }
        MeshReport {
            exits: self
                .nodes
                .iter()
                .map(|n| n.exit.unwrap_or(RunExit::CycleLimit))
                .collect(),
            cycles: self.now,
            bytes: self.bytes,
        }
    }
}
