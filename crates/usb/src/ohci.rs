//! Strict OHCI (USB 1.1) host controller model with shared topology, Done Queue,
//! two-page CBP/BE DMA, and 1 ms frame timing.

use std::collections::BTreeMap;

use femu_bus::{Clock, Device, DmaBus, DmaConfig, DmaPort, Reg, Width};
use femu_pci::{Function, Identity};
use tock_registers::register_bitfields;

use crate::bus::{PortOwner, SharedBus, TransferResult, UsbBus, UsbSpeed};
use crate::registers::DwordWrite;
use crate::transaction::{self, Endpoints, Pid, Target};
use crate::violation::Violation;

/// OHCI MMIO BAR0 window size (4 KiB).
pub const OHCI_MMIO_LEN: u64 = 0x1000;

const FRAME_NS: u64 = 1_000_000;
/// ED and TD pointers keep their flags below the address.
const LINK_ADDRESS: u32 = !0xf;

register_bitfields![u32,
    Control [
        PERIODIC_LIST_EN OFFSET(2) NUMBITS(1) [],
        CONTROL_LIST_EN OFFSET(4) NUMBITS(1) [],
        BULK_LIST_EN OFFSET(5) NUMBITS(1) [],
        /// `HCFS`, the functional state.
        STATE OFFSET(6) NUMBITS(2) [
            Operational = 2,
        ],
    ],
    CommandStatus [
        RESET OFFSET(0) NUMBITS(1) [],
    ],
    /// `HcInterruptStatus`, `HcInterruptEnable` and `HcInterruptDisable`.
    Interrupt [
        DONE_HEAD_WRITTEN OFFSET(1) NUMBITS(1) [],
        START_OF_FRAME OFFSET(2) NUMBITS(1) [],
        MASTER_ENABLE OFFSET(31) NUMBITS(1) [],
    ],
    RhStatus [
        SET_GLOBAL_POWER OFFSET(16) NUMBITS(1) [],
    ],
    /// `HcRhPortStatus` as firmware reads it.
    PortStatus [
        CONNECTED OFFSET(0) NUMBITS(1) [],
        ENABLED OFFSET(1) NUMBITS(1) [],
        RESET OFFSET(4) NUMBITS(1) [],
        POWERED OFFSET(8) NUMBITS(1) [],
        LOW_SPEED OFFSET(9) NUMBITS(1) [],
        CONNECT_CHANGE OFFSET(16) NUMBITS(1) [],
        ENABLE_CHANGE OFFSET(17) NUMBITS(1) [],
        RESET_CHANGE OFFSET(20) NUMBITS(1) [],
    ],
    /// `HcRhPortStatus` as firmware writes it.
    PortCommand [
        CLEAR_ENABLE OFFSET(0) NUMBITS(1) [],
        SET_RESET OFFSET(4) NUMBITS(1) [],
        SET_POWER OFFSET(8) NUMBITS(1) [],
        CLEAR_POWER OFFSET(9) NUMBITS(1) [],
        CONNECT_CHANGE OFFSET(16) NUMBITS(1) [],
        ENABLE_CHANGE OFFSET(17) NUMBITS(1) [],
        RESET_CHANGE OFFSET(20) NUMBITS(1) [],
    ],
    EdControl [
        DEVICE OFFSET(0) NUMBITS(7) [],
        ENDPOINT OFFSET(7) NUMBITS(4) [],
        /// Other values take the direction from the TD.
        DIRECTION OFFSET(11) NUMBITS(2) [
            Out = 1,
            In = 2,
        ],
        LOW_SPEED OFFSET(13) NUMBITS(1) [],
        SKIP OFFSET(14) NUMBITS(1) [],
        ISOCHRONOUS OFFSET(15) NUMBITS(1) [],
        MAX_PACKET OFFSET(16) NUMBITS(11) [],
    ],
    EdHead [
        HALTED OFFSET(0) NUMBITS(1) [],
        TOGGLE_CARRY OFFSET(1) NUMBITS(1) [],
    ],
    TdControl [
        DIRECTION OFFSET(19) NUMBITS(2) [
            Setup = 0,
            Out = 1,
            In = 2,
        ],
        TOGGLE OFFSET(24) NUMBITS(1) [],
        /// `TOGGLE` counts, not the carry of the ED.
        TOGGLE_FROM_TD OFFSET(25) NUMBITS(1) [],
        CONDITION OFFSET(28) NUMBITS(4) [
            NoError = 0,
            Stall = 4,
            DeviceNotResponding = 5,
            DataOverrun = 8,
        ],
    ],
];

/// The parts of an ED that say which endpoint it is.
fn ed_identity(ed: Reg<u32, EdControl::Register>) -> u32 {
    let mask = EdControl::DEVICE.val(u32::MAX)
        + EdControl::ENDPOINT.val(u32::MAX)
        + EdControl::DIRECTION.val(u32::MAX)
        + EdControl::LOW_SPEED::SET
        + EdControl::ISOCHRONOUS::SET
        + EdControl::MAX_PACKET.val(u32::MAX);
    ed.get() & mask.mask()
}

/// The control or the bulk list.
#[derive(Clone, Copy, Default)]
struct EdList {
    head: u32,
    /// Where the controller goes on, 0 for the head. It stays at an ED with work
    /// left, also when the list is disabled.
    current: u32,
}

/// Strict OHCI host controller attached to a [`SharedBus`].
pub struct OhciController {
    pub pci: Function,
    pub bus: SharedBus,
    owner: PortOwner,
    port_offset: usize,
    num_ports: u8,
    clock: Clock,
    dma: DmaBus,
    violations: Vec<Violation>,

    control: Reg<u32, Control::Register>,
    cmd_status: Reg<u32, CommandStatus::Register>,
    int_status: Reg<u32, Interrupt::Register>,
    int_enable: Reg<u32, Interrupt::Register>,
    hcca: u32,
    control_list: EdList,
    bulk_list: EdList,
    /// The EDs of all lists that were active in this frame, with their identity.
    /// The controller may hold them until the next one starts.
    active_eds: BTreeMap<u32, u32>,
    done_head: u32,
    fm_interval: u32,
    fm_number: u32,
    last_frame_ns: u64,
    endpoints: Endpoints,
}

impl OhciController {
    pub fn new(identity: Identity, num_ports: u8, clock: Clock) -> Self {
        let bus = UsbBus::new_shared(usize::from(num_ports), true, PortOwner::Companion(0));
        Self::with_shared_bus(identity, num_ports, clock, bus, PortOwner::Companion(0), 0)
    }

    pub fn with_shared_bus(
        identity: Identity,
        num_ports: u8,
        clock: Clock,
        bus: SharedBus,
        owner: PortOwner,
        port_offset: usize,
    ) -> Self {
        assert!((1..=15).contains(&num_ports));
        let mut pci = Function::new(identity);
        pci.header.set_mmio_bar(0, OHCI_MMIO_LEN as u32);
        Self {
            pci,
            bus,
            owner,
            port_offset,
            num_ports,
            clock,
            dma: DmaBus::new(DmaConfig::BIT32),
            violations: Vec::new(),
            control: Reg::default(),
            cmd_status: Reg::default(),
            int_status: Reg::default(),
            int_enable: Reg::default(),
            hcca: 0,
            control_list: EdList::default(),
            bulk_list: EdList::default(),
            active_eds: BTreeMap::new(),
            done_head: 0,
            fm_interval: 0x0000_2edf,
            fm_number: 0,
            last_frame_ns: 0,
            endpoints: Endpoints::default(),
        }
    }

    pub fn amd_fch(num_ports: u8, clock: Clock) -> Self {
        Self::new(Self::amd_fch_identity(), num_ports, clock)
    }

    pub fn amd_fch_companion(
        num_ports: u8,
        clock: Clock,
        bus: SharedBus,
        companion_idx: usize,
        port_offset: usize,
    ) -> Self {
        let mut id = Self::amd_fch_identity();
        id.header_type = 0x80; // Multifunction device (00:12.0 OHCI + 00:12.2 EHCI)
        Self::with_shared_bus(
            id,
            num_ports,
            clock,
            bus,
            PortOwner::Companion(companion_idx),
            port_offset,
        )
    }

    fn amd_fch_identity() -> Identity {
        Identity {
            vendor: 0x1022,
            device: 0x7807,
            revision: 0x11,
            class: 0x0c_03_10,
            header_type: 0,
        }
    }

    pub fn set_handoff_quiesced(&mut self, quiesced: bool) {
        self.dma.set_quiesced(quiesced);
    }

    pub fn take_violations(&mut self) -> Vec<Violation> {
        let mut out = std::mem::take(&mut self.violations);
        out.extend(self.dma.take_violations().into_iter().map(Violation::Dma));
        out
    }

    fn operational(&self) -> bool {
        self.control.matches_all(Control::STATE::Operational)
    }

    pub fn check_quiesced(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if self.operational() {
            errs.push("OHCI HcControl.HCFS is still Operational after handoff".into());
        }
        if self.int_enable.is_set(Interrupt::MASTER_ENABLE) {
            errs.push(format!(
                "OHCI HcInterruptEnable={:#x} still has MIE set after handoff",
                self.int_enable.get()
            ));
        }
        for v in &self.violations {
            errs.push(v.to_string());
        }
        for v in self.dma.violations() {
            errs.push(format!("OHCI {v}"));
        }
        if errs.is_empty() { Ok(()) } else { Err(errs) }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        let mut earliest = self.bus.borrow().next_event_ns();
        if self.operational() && self.control.is_set(Control::PERIODIC_LIST_EN) {
            let next_frame = self.last_frame_ns.saturating_add(FRAME_NS);
            earliest = Some(earliest.map_or(next_frame, |cur| cur.min(next_frame)));
        }
        earliest
    }

    fn read_port(&self, index: usize) -> u32 {
        let bus = self.bus.borrow();
        let Some(port) = bus.ports.get(self.port_offset + index) else {
            return 0;
        };
        let powered = PortStatus::POWERED.val(port.is_powered().into());
        if port.owner != self.owner {
            return powered.value;
        }
        let low_speed = port.is_connected()
            && port
                .device
                .as_ref()
                .is_some_and(|dev| dev.speed() == UsbSpeed::Low);
        (powered
            + PortStatus::CONNECTED.val(port.is_connected().into())
            + PortStatus::LOW_SPEED.val(low_speed.into())
            + PortStatus::ENABLED.val(port.is_enabled().into())
            + PortStatus::RESET.val(port.is_resetting().into())
            + PortStatus::CONNECT_CHANGE.val(port.connect_change.into())
            + PortStatus::ENABLE_CHANGE.val(port.enable_change.into())
            + PortStatus::RESET_CHANGE.val(port.reset_change.into()))
        .value
    }

    fn write_port(&mut self, index: usize, val: u32) {
        let mut bus = self.bus.borrow_mut();
        let Some(port) = bus.ports.get_mut(self.port_offset + index) else {
            return;
        };
        if port.owner != self.owner {
            return;
        }
        let val = Reg::<u32, PortCommand::Register>::new(val);
        if val.is_set(PortCommand::CLEAR_ENABLE) {
            port.disable();
        }
        if val.is_set(PortCommand::SET_RESET) {
            port.finish_reset(true);
        }
        if val.is_set(PortCommand::SET_POWER) {
            port.set_power(true);
        }
        if val.is_set(PortCommand::CLEAR_POWER) {
            port.set_power(false);
        }
        if val.is_set(PortCommand::CONNECT_CHANGE) {
            port.connect_change = false;
        }
        if val.is_set(PortCommand::ENABLE_CHANGE) {
            port.enable_change = false;
        }
        if val.is_set(PortCommand::RESET_CHANGE) {
            port.reset_change = false;
        }
    }

    fn hc_reset(&mut self) {
        self.control.set(0);
        self.cmd_status.set(0);
        self.int_status.set(0);
        self.int_enable.set(0);
        self.hcca = 0;
        self.control_list = EdList::default();
        self.bulk_list = EdList::default();
        self.active_eds.clear();
        self.done_head = 0;
        self.fm_number = 0;
        self.endpoints.clear();
        let mut bus = self.bus.borrow_mut();
        for i in 0..usize::from(self.num_ports) {
            if let Some(port) = bus.ports.get_mut(self.port_offset + i)
                && port.owner == self.owner
            {
                port.disable();
                port.connect_change = port.is_connected();
            }
        }
    }

    pub fn process(&mut self, port: &mut DmaPort<'_>) {
        let now = self.clock.now();
        self.bus.borrow_mut().tick(now);
        if !self.operational() {
            return;
        }

        // Advance frame counter at real 1 ms intervals.
        let mut new_frame = false;
        if now >= self.last_frame_ns + FRAME_NS {
            let steps = ((now - self.last_frame_ns) / FRAME_NS) as u32;
            self.last_frame_ns += u64::from(steps) * FRAME_NS;
            self.fm_number = self.fm_number.wrapping_add(steps) & 0xffff;
            self.int_status.modify(Interrupt::START_OF_FRAME::SET);
            new_frame = true;
            if self.hcca != 0 {
                self.dma.write_u32(
                    port,
                    "ohci_hcca_fn",
                    u64::from(self.hcca) + 0x80,
                    4,
                    self.fm_number,
                );
            }
        }

        if new_frame {
            self.active_eds.clear();
        }
        if self.control.is_set(Control::CONTROL_LIST_EN) {
            self.control_list.current = self.process_async_list(port, self.control_list);
        }
        if self.control.is_set(Control::BULK_LIST_EN) {
            self.bulk_list.current = self.process_async_list(port, self.bulk_list);
        }
        if new_frame && self.control.is_set(Control::PERIODIC_LIST_EN) && self.hcca != 0 {
            let slot = u64::from(self.fm_number & 31);
            if let Some(head) =
                self.dma
                    .read_u32(port, "ohci_hcca_int", u64::from(self.hcca) + slot * 4, 4)
                && head != 0
            {
                self.process_ed_list(port, head, 0);
            }
        }

        // Publish Done Queue into HCCA.HccaDoneHead and set WDH (OHCI 1.0a §5.2.9),
        // including any TDs that retired while WDH was previously latched.
        if self.done_head != 0
            && self.hcca != 0
            && !self.int_status.is_set(Interrupt::DONE_HEAD_WRITTEN)
        {
            self.dma.write_u32(
                port,
                "ohci_hcca_dh",
                u64::from(self.hcca) + 0x84,
                4,
                self.done_head,
            );
            self.done_head = 0;
            self.int_status.modify(Interrupt::DONE_HEAD_WRITTEN::SET);
        }
    }

    /// Run a list from its current ED to the end, and then from the head up to
    /// it. Returns the new current ED.
    fn process_async_list(&mut self, port: &mut DmaPort<'_>, list: EdList) -> u32 {
        let after = self.process_ed_list(port, list.current, 0);
        let before = self.process_ed_list(port, list.head, list.current);
        after.or(before).unwrap_or(0)
    }

    /// Run the EDs from `ed_addr` up to `end`, or to the end of the list.
    /// Returns the first one with work left.
    fn process_ed_list(&mut self, port: &mut DmaPort<'_>, ed_addr: u32, end: u32) -> Option<u32> {
        let mut pending = None;
        let mut ed_addr = u64::from(ed_addr);
        for _ in 0..32 {
            if ed_addr == 0 || ed_addr == u64::from(end) {
                break;
            }
            let Some(flags) = self.dma.read_u32(port, "ohci_ed_flags", ed_addr, 16) else {
                break;
            };
            let Some(tail_p) = self.dma.read_u32(port, "ohci_ed_tail", ed_addr + 4, 4) else {
                break;
            };
            let Some(mut head_p) = self.dma.read_u32(port, "ohci_ed_head", ed_addr + 8, 4) else {
                break;
            };
            let Some(next_ed) = self.dma.read_u32(port, "ohci_ed_next", ed_addr + 12, 4) else {
                break;
            };

            let ed = Reg::<u32, EdControl::Register>::new(flags);
            let halted = Reg::<u32, EdHead::Register>::new(head_p).is_set(EdHead::HALTED);
            if !ed.is_set(EdControl::SKIP) {
                let new = ed_identity(ed);
                if let Some(old) = self.active_eds.insert(ed_addr as u32, new)
                    && old != new
                {
                    self.violations.push(Violation::OhciLiveEdReused {
                        ed_addr: ed_addr as u32,
                        old,
                        new,
                    });
                }
            }
            if !ed.is_set(EdControl::SKIP) && !halted {
                let tail = tail_p & LINK_ADDRESS;

                for _ in 0..32 {
                    let head = head_p & LINK_ADDRESS;
                    if head == tail || head == 0 {
                        break;
                    }
                    let td_addr = u64::from(head);
                    let carry =
                        Reg::<u32, EdHead::Register>::new(head_p).is_set(EdHead::TOGGLE_CARRY);
                    let Some((next_td, halt, carry)) = self.execute_td(port, td_addr, ed, carry)
                    else {
                        pending = pending.or(Some(ed_addr as u32));
                        break;
                    };
                    // Link retired TD onto Done Queue.
                    self.dma
                        .write_u32(port, "ohci_td_done_link", td_addr + 8, 4, self.done_head);
                    self.done_head = td_addr as u32;

                    let flags =
                        EdHead::HALTED.val(halt.into()) + EdHead::TOGGLE_CARRY.val(carry.into());
                    head_p = (next_td & LINK_ADDRESS) | flags.value;
                    self.dma
                        .write_u32(port, "ohci_ed_head_wb", ed_addr + 8, 4, head_p);
                    if halt {
                        break;
                    }
                }
            }
            ed_addr = u64::from(next_ed & LINK_ADDRESS);
        }
        pending
    }

    /// Computes OHCI 1.0a §4.3.1.3.1 two-page buffer segments for `(cbp, be)`.
    /// Returns `None` if `be < cbp` on the same 4 KiB page (malformed guest TD).
    fn td_segments(cbp: u32, be: u32) -> Option<[(u64, usize); 2]> {
        if cbp == 0 {
            return Some([(0, 0), (0, 0)]);
        }
        let cbp_page = cbp & !0xfff;
        let be_page = be & !0xfff;
        if cbp_page == be_page {
            let diff = be.checked_sub(cbp)?;
            Some([(u64::from(cbp), diff as usize + 1), (0, 0)])
        } else {
            let first_len = (0x1000 - (cbp & 0xfff)) as usize;
            let second_len = (be & 0xfff) as usize + 1;
            Some([
                (u64::from(cbp), first_len),
                (u64::from(be_page), second_len),
            ])
        }
    }

    fn execute_td(
        &mut self,
        port: &mut DmaPort<'_>,
        td_addr: u64,
        ed: Reg<u32, EdControl::Register>,
        carry: bool,
    ) -> Option<(u32, bool, bool)> {
        let ctrl = self.dma.read_u32(port, "ohci_td_ctrl", td_addr, 16)?;
        let mut ctrl = Reg::<u32, TdControl::Register>::new(ctrl);
        let cbp = self.dma.read_u32(port, "ohci_td_cbp", td_addr + 4, 4)?;
        let next_td = self.dma.read_u32(port, "ohci_td_next", td_addr + 8, 4)?;
        let be = self.dma.read_u32(port, "ohci_td_be", td_addr + 12, 4)?;

        let pid = match ed.read_as_enum(EdControl::DIRECTION) {
            Some(EdControl::DIRECTION::Value::Out) => Some(Pid::Out),
            Some(EdControl::DIRECTION::Value::In) => Some(Pid::In),
            None => ctrl.read_as_enum(TdControl::DIRECTION).map(
                |direction: TdControl::DIRECTION::Value| match direction {
                    TdControl::DIRECTION::Value::Setup => Pid::Setup,
                    TdControl::DIRECTION::Value::Out => Pid::Out,
                    TdControl::DIRECTION::Value::In => Pid::In,
                },
            ),
        };
        let Some(segs) = Self::td_segments(cbp, be) else {
            self.violations
                .push(Violation::OhciMalformedTd { td_addr, cbp, be });
            return Some((next_td, true, carry));
        };
        let total_len = segs[0].1 + segs[1].1;

        let endpoint = ed.read(EdControl::ENDPOINT) as u8;
        let toggle = if ctrl.is_set(TdControl::TOGGLE_FROM_TD) {
            ctrl.is_set(TdControl::TOGGLE)
        } else {
            carry
        };
        let (result, carry) = if endpoint == 0 && pid == Some(Pid::Setup) && total_len != 8 {
            (TransferResult::TransactionError, carry)
        } else {
            transaction::run(
                &self.bus,
                &mut self.endpoints,
                &mut self.violations,
                Target {
                    owner: self.owner,
                    address: ed.read(EdControl::DEVICE) as u8,
                    endpoint,
                    max_packet: ed.read(EdControl::MAX_PACKET) as usize,
                    toggle,
                },
                pid,
                total_len,
                |out| Self::read_segments(&mut self.dma, port, &segs, out),
            )
        };
        match result {
            TransferResult::Nak => None,
            TransferResult::Done(data) => {
                let new_cbp = if pid == Some(Pid::In) {
                    let copied = data.len().min(total_len);
                    let mut done = 0;
                    for &(addr, seg_len) in &segs {
                        if done >= copied || seg_len == 0 {
                            break;
                        }
                        let take = seg_len.min(copied - done);
                        if !self.dma.write_bytes(
                            port,
                            "ohci_td_in",
                            addr,
                            1,
                            &data[done..done + take],
                        ) {
                            ctrl.modify(TdControl::CONDITION::DeviceNotResponding);
                            self.dma
                                .write_u32(port, "ohci_td_err", td_addr, 4, ctrl.get());
                            return Some((next_td, true, carry));
                        }
                        done += take;
                    }
                    if copied == total_len {
                        0
                    } else if copied < segs[0].1 {
                        cbp.wrapping_add(copied as u32)
                    } else {
                        (be & !0xfff).wrapping_add((copied - segs[0].1) as u32)
                    }
                } else {
                    0
                };
                ctrl.modify(
                    TdControl::CONDITION::NoError
                        + TdControl::TOGGLE_FROM_TD::SET
                        + TdControl::TOGGLE.val(carry.into()),
                );
                self.dma
                    .write_u32(port, "ohci_td_wb", td_addr, 4, ctrl.get());
                self.dma
                    .write_u32(port, "ohci_td_cbp_wb", td_addr + 4, 4, new_cbp);
                Some((next_td, false, carry))
            }
            TransferResult::Stall | TransferResult::Babble | TransferResult::TransactionError => {
                ctrl.modify(match result {
                    TransferResult::Stall => TdControl::CONDITION::Stall,
                    TransferResult::Babble => TdControl::CONDITION::DataOverrun,
                    _ => TdControl::CONDITION::DeviceNotResponding,
                });
                self.dma
                    .write_u32(port, "ohci_td_err", td_addr, 4, ctrl.get());
                Some((next_td, true, carry))
            }
        }
    }

    /// Fills `out` from the buffer of a TD, which is `out.len()` bytes long.
    fn read_segments(
        dma: &mut DmaBus,
        port: &mut DmaPort<'_>,
        segs: &[(u64, usize); 2],
        mut out: &mut [u8],
    ) -> bool {
        for &(addr, len) in segs.iter().filter(|&&(_, len)| len != 0) {
            let (segment, rest) = out.split_at_mut(len);
            if !dma.read_bytes(port, "ohci_out", addr, 1, segment) {
                return false;
            }
            out = rest;
        }
        true
    }
}

impl Device for OhciController {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let val: u32 = match offset & !3 {
            0x00 => 0x10,
            0x04 => self.control.get(),
            0x08 => self.cmd_status.get(),
            0x0c => self.int_status.get(),
            0x10 | 0x14 => self.int_enable.get(),
            0x18 => self.hcca,
            0x20 => self.control_list.head,
            0x24 => self.control_list.current,
            0x28 => self.bulk_list.head,
            0x2c => self.bulk_list.current,
            0x30 => self.done_head,
            0x34 => self.fm_interval,
            0x3c => self.fm_number,
            0x48 => u32::from(self.num_ports) | (0x02 << 24),
            off if (0x54..0x54 + u64::from(self.num_ports) * 4).contains(&off) => {
                self.read_port(((off - 0x54) / 4) as usize)
            }
            _ => 0,
        };
        let mut r = femu_bus::block::Read::new(offset, width);
        r.supply(offset & !3, 4, u64::from(val));
        r.finish(0)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        for write in DwordWrite::split(offset, width, value) {
            let pointer = |old: u32| write.apply(old, LINK_ADDRESS, 0);
            match write.at {
                0x04 => self.control = Reg::new(write.apply(self.control.get(), u32::MAX, 0)),
                0x08 => {
                    let command = write.apply(self.cmd_status.get(), u32::MAX, 0);
                    let command = Reg::<u32, CommandStatus::Register>::new(command);
                    if command.is_set(CommandStatus::RESET) {
                        self.hc_reset();
                    } else {
                        self.cmd_status = command;
                    }
                }
                0x0c => self.int_status = Reg::new(write.apply(self.int_status.get(), 0, u32::MAX)),
                0x10 => self.int_enable = Reg::new(self.int_enable.get() | write.value()),
                0x14 => self.int_enable = Reg::new(self.int_enable.get() & !write.value()),
                0x18 => self.hcca = write.apply(self.hcca, !0xff, 0),
                0x20 => self.control_list.head = pointer(self.control_list.head),
                0x24 => self.control_list.current = pointer(self.control_list.current),
                0x28 => self.bulk_list.head = pointer(self.bulk_list.head),
                0x2c => self.bulk_list.current = pointer(self.bulk_list.current),
                0x34 => self.fm_interval = write.apply(self.fm_interval, u32::MAX, 0),
                // OHCI 1.0a §7.4, on the root hub registers: "Each register is
                // read and written as a Dword."
                0x50 => {
                    let Some(val) = write.whole("OHCI HcRhStatus", &mut self.violations) else {
                        continue;
                    };
                    let status = Reg::<u32, RhStatus::Register>::new(val);
                    if status.is_set(RhStatus::SET_GLOBAL_POWER) {
                        let mut bus = self.bus.borrow_mut();
                        for i in 0..usize::from(self.num_ports) {
                            if let Some(port) = bus.ports.get_mut(self.port_offset + i)
                                && port.owner == self.owner
                            {
                                port.set_power(true);
                            }
                        }
                    }
                }
                off if (0x54..0x54 + u64::from(self.num_ports) * 4).contains(&off) => {
                    let Some(val) = write.whole("OHCI HcRhPortStatus", &mut self.violations) else {
                        continue;
                    };
                    self.write_port(((off - 0x54) / 4) as usize, val);
                }
                _ => {}
            }
        }
    }

    fn reset(&mut self) {
        self.hc_reset();
    }
}
