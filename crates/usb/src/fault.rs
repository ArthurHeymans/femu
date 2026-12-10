//! Deterministic timeline of USB hotplug, migration, and input events.

use crate::bus::{PortPath, UsbDevice};

/// A scripted bus event triggered at a specific virtual timestamp.
pub enum FaultEvent {
    Attach {
        path: PortPath,
        device: Box<dyn UsbDevice>,
    },
    Detach {
        path: PortPath,
    },
    /// Detaches the device at `from` and re-attaches it at `to` after `reattach_delay_ns`
    /// (models USB2 <-> USB3 root-port migration or contact bounce).
    PortMigrate {
        from: PortPath,
        to: PortPath,
        reattach_delay_ns: u64,
    },
    /// Injects a HID keyboard key press/release into the device at `path`.
    KeyPress {
        path: PortPath,
        modifiers: u8,
        usage: u8,
    },
}

/// Ordered list of timed USB events.
#[derive(Default)]
pub struct FaultScript {
    events: Vec<(u64, FaultEvent)>,
}

impl FaultScript {
    pub fn schedule(&mut self, at_ns: u64, event: FaultEvent) {
        let pos = self
            .events
            .partition_point(|(existing, _)| *existing <= at_ns);
        self.events.insert(pos, (at_ns, event));
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        self.events.first().map(|(at, _)| *at)
    }

    pub fn pop_due(&mut self, now_ns: u64) -> Option<FaultEvent> {
        if self.events.first().is_some_and(|(at, _)| *at <= now_ns) {
            Some(self.events.remove(0).1)
        } else {
            None
        }
    }
}
