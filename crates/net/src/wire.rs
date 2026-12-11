//! Pluggable Ethernet wire backends for deterministic testing and emulation.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;

/// Virtual Ethernet medium attached to an emulated NIC.
pub trait WireBackend {
    /// Whether the physical link partner is present and link can come up.
    fn link_up(&self) -> bool {
        true
    }

    /// Called by the NIC when a complete Ethernet frame (without FCS) is transmitted.
    fn on_tx(&mut self, frame: &[u8]);

    /// Polls the next incoming Ethernet frame (without FCS) queued for the NIC.
    fn poll_rx(&mut self) -> Option<Vec<u8>>;
}

/// Simple wire that loops every transmitted frame straight back into the RX queue.
#[derive(Debug, Default)]
pub struct LoopbackWire {
    link: bool,
    rx: VecDeque<Vec<u8>>,
}

impl LoopbackWire {
    pub fn new() -> Self {
        Self {
            link: true,
            rx: VecDeque::new(),
        }
    }

    pub fn set_link_up(&mut self, up: bool) {
        self.link = up;
    }
}

impl WireBackend for LoopbackWire {
    fn link_up(&self) -> bool {
        self.link
    }

    fn on_tx(&mut self, frame: &[u8]) {
        if self.link {
            self.rx.push_back(frame.to_vec());
        }
    }

    fn poll_rx(&mut self) -> Option<Vec<u8>> {
        self.rx.pop_front()
    }
}

/// Shared state for [`QueueWire`], allowing host test code to observe TX frames
/// and inject RX frames while the NIC is owned by a `Machine`.
#[derive(Debug, Default)]
pub struct WireQueues {
    pub link_up: bool,
    pub tx_captured: VecDeque<Vec<u8>>,
    pub rx_pending: VecDeque<Vec<u8>>,
}

/// Host-accessible Ethernet wire backed by shared queues.
#[derive(Debug, Clone)]
pub struct QueueWire {
    inner: Rc<RefCell<WireQueues>>,
}

impl QueueWire {
    pub fn new() -> Self {
        Self {
            inner: Rc::new(RefCell::new(WireQueues {
                link_up: true,
                tx_captured: VecDeque::new(),
                rx_pending: VecDeque::new(),
            })),
        }
    }

    pub fn set_link_up(&self, up: bool) {
        self.inner.borrow_mut().link_up = up;
    }

    pub fn push_rx(&self, frame: Vec<u8>) {
        self.inner.borrow_mut().rx_pending.push_back(frame);
    }

    pub fn pop_tx(&self) -> Option<Vec<u8>> {
        self.inner.borrow_mut().tx_captured.pop_front()
    }

    pub fn tx_count(&self) -> usize {
        self.inner.borrow().tx_captured.len()
    }
}

impl Default for QueueWire {
    fn default() -> Self {
        Self::new()
    }
}

impl WireBackend for QueueWire {
    fn link_up(&self) -> bool {
        self.inner.borrow().link_up
    }

    fn on_tx(&mut self, frame: &[u8]) {
        self.inner
            .borrow_mut()
            .tx_captured
            .push_back(frame.to_vec());
    }

    fn poll_rx(&mut self) -> Option<Vec<u8>> {
        self.inner.borrow_mut().rx_pending.pop_front()
    }
}
