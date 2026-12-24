//! The DXIO service that the SMU of AM4 and SP3 processors runs for firmware.

use femu_pci::Bdf;

const RESULT_OK: u32 = 3;
const REPLY_SM_STATE: u32 = 2;

/// Where the link training state machine stopped, as `GET_SM_STATE` reports it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
enum State {
    Configured = 0x05,
    Done = 0x0d,
    Mapped = 0x0f,
}

/// The state machine and the stops that firmware asked for with `SET_VARIABLE`.
#[derive(Debug)]
pub(crate) struct Dxio {
    state: State,
    stop_after_map: bool,
    stop_after_configure: bool,
    /// `SM_START` ran.
    started: bool,
    /// The engine list, as firmware loaded it.
    engines: Vec<u8>,
}

impl Default for Dxio {
    fn default() -> Self {
        Self {
            state: State::Done,
            stop_after_map: false,
            stop_after_configure: false,
            started: false,
            engines: Vec::new(),
        }
    }
}

impl Dxio {
    /// Runs the request in `args[0]`. Returns the arguments firmware reads
    /// back, and what to add to the trace.
    pub(crate) fn request(&mut self, args: [u32; 6]) -> ([u32; 6], String) {
        let [request, variable, value, ..] = args;
        let mut reply = args;
        reply[0] = RESULT_OK;
        let mut detail = String::new();
        match request {
            // GET_VERSION: major, minor
            0x13 => reply[1..4].copy_from_slice(&[0, 0x001e, 0x0413]),
            // SET_VARIABLE
            0x22 => match variable {
                0x0e => self.stop_after_map = value != 0,
                0x0f => self.stop_after_configure = value != 0,
                _ => {}
            },
            // SM_START
            0x307 => {
                self.started = true;
                self.state = if self.stop_after_map {
                    State::Mapped
                } else {
                    self.after_map()
                }
            }
            // SM_RESUME
            0x308 => {
                self.state = match self.state {
                    State::Mapped => self.after_map(),
                    State::Configured | State::Done => State::Done,
                }
            }
            // GET_SM_STATE
            0x09 => {
                let state = self.state as u32;
                reply[1..3].copy_from_slice(&[REPLY_SM_STATE, state]);
                detail = format!(" state={state:#04x}");
            }
            _ => {}
        }
        (reply, detail)
    }

    /// Take the engine list of `LOAD_DATA`.
    pub(crate) fn load_engines(&mut self, list: Vec<u8>) {
        self.engines = list;
    }

    /// The `len` bytes of the engine list that `GET_ENGINE_CFG` returns: with
    /// each PCIe link's port, and once training is over, the result of the
    /// links that are `up` by their root port.
    pub(crate) fn engines(&self, len: usize, up: impl Fn(Bdf) -> bool) -> Vec<u8> {
        let trained = self.started && self.state == State::Done;
        let mut list = self.engines.clone();
        list.resize(len, 0);
        let Some((header, records)) = list.split_at_mut_checked(engine::FIRST) else {
            return list;
        };
        let count = u16::from_le_bytes([header[engine::COUNT], header[engine::COUNT + 1]]);
        let mut next_port = [0u8; 2];
        // Which port of a core gets which lanes is not known from hardware; the
        // chipset, the last record, is port 0 in MSI's port remap.
        for record in records
            .as_chunks_mut::<{ engine::SIZE }>()
            .0
            .iter_mut()
            .take(count.into())
            .rev()
            .filter(|record| record[engine::KIND] == engine::KIND_PCIE)
        {
            let port = &mut next_port[usize::from(record[engine::START_LANE] >= 16)];
            record[engine::PORT] = *port;
            *port += 1;
            let bridge = record[engine::BRIDGE];
            let up = trained && up(Bdf::new(0, bridge >> 3, bridge & 7));
            record[engine::RESULT] = if up { engine::RESULT_TRAINED } else { 0 };
        }
        list
    }

    fn after_map(&self) -> State {
        if self.stop_after_configure {
            State::Configured
        } else {
            State::Done
        }
    }
}

/// `LOAD_DATA` heap type of the engine list.
pub(crate) const HEAP_ENGINES: u32 = 3;

/// The DXIO engine list: a header with the count, then one record per link.
mod engine {
    pub const COUNT: usize = 0x0c;
    pub const FIRST: usize = 0x10;
    pub const SIZE: usize = 0x28;
    /// In a record: its type, and the first of its lanes.
    pub const KIND: usize = 0x00;
    pub const START_LANE: usize = 0x02;
    pub const KIND_PCIE: u8 = 1;
    /// `device << 3 | function` of the link's root port.
    pub const BRIDGE: usize = 0x0c;
    /// Filled in by the DXIO firmware: the port in its PCIe core, and the
    /// result of the training.
    pub const PORT: usize = 0x19;
    pub const RESULT: usize = 0x1d;
    pub const RESULT_TRAINED: u8 = 0x0e;
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The engine list MSI gives DXIO: x16 at 3.1, M.2 at 1.1, chipset at 1.3.
    #[test]
    fn dxio_returns_ports_when_mapped_and_results_only_for_links_that_are_up() {
        let mut heap = vec![0u8; 0x90];
        heap[engine::COUNT] = 3;
        for (i, (lane, bridge)) in [(16, 0x19), (0, 0x09), (8, 0x0b)].into_iter().enumerate() {
            let at = engine::FIRST + i * engine::SIZE;
            heap[at + engine::KIND] = engine::KIND_PCIE;
            heap[at + engine::START_LANE] = lane;
            heap[at + engine::BRIDGE] = bridge;
        }
        let field = |heap: &[u8], offset| {
            [0, 1, 2].map(|i| heap[engine::FIRST + i * engine::SIZE + offset])
        };
        // Nothing in the x16 slot.
        let up = |bdf| bdf != Bdf::new(0, 3, 1);
        let mut dxio = Dxio::default();
        dxio.load_engines(heap);
        assert_eq!(field(&dxio.engines(0x90, up), engine::RESULT), [0; 3]);
        // Stop with the ports mapped, then run to the end.
        dxio.request([0x22, 0x0e, 1, 0, 0, 0]);
        dxio.request([0x307, 0, 0, 0, 0, 0]);
        let mapped = dxio.engines(0x90, up);
        assert_eq!(field(&mapped, engine::PORT), [0, 1, 0]);
        assert_eq!(field(&mapped, engine::RESULT), [0; 3]);
        dxio.request([0x308, 0, 0, 0, 0, 0]);
        assert_eq!(
            field(&dxio.engines(0x90, up), engine::RESULT),
            [0, 0x0e, 0x0e]
        );
        // The buffer decides the length, short or long.
        assert_eq!(dxio.engines(13, up).len(), 13);
        assert_eq!(dxio.engines(0xa0, up)[0x90..], [0; 0x10]);
    }
}
