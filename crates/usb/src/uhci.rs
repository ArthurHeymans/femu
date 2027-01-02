//! Strict UHCI (USB 1.1) host controller model with shared topology and 1 ms frame timing.

use femu_bus::block::Write;
use femu_bus::{Clock, Device, DmaBus, DmaConfig, DmaPort, Line, Reg, Width};
use femu_pci::{Function, Identity};
use tock_registers::register_bitfields;

use crate::bus::{PortOwner, SharedBus, TransferResult, UsbBus, UsbSpeed};
use crate::registers::covers;
use crate::transaction::{self, Endpoints, Pid, Target};
use crate::violation::Violation;

/// UHCI I/O BAR4 window size (32 bytes).
pub const UHCI_IO_LEN: u32 = 32;

const FRAME_NS: u64 = 1_000_000;
const USBSTS_W1C_MASK: u16 = 0x1f;
const USBINTR_MASK: u16 = 0x0f;
const SOFMOD_RESET: u8 = 0x40;
/// Frame list pointers, queue heads and TDs keep their flags below the address.
const LINK_ADDRESS: u32 = !0xf;

register_bitfields![u16,
    UsbCmd [
        RUN OFFSET(0) NUMBITS(1) [],
        HOST_RESET OFFSET(1) NUMBITS(1) [],
        GLOBAL_RESET OFFSET(2) NUMBITS(1) [],
    ],
    UsbSts [
        INTERRUPT OFFSET(0) NUMBITS(1) [],
        ERROR OFFSET(1) NUMBITS(1) [],
        RESUME OFFSET(2) NUMBITS(1) [],
        HALTED OFFSET(5) NUMBITS(1) [],
    ],
    UsbIntr [
        TIMEOUT_CRC OFFSET(0) NUMBITS(1) [],
        RESUME OFFSET(1) NUMBITS(1) [],
        COMPLETE OFFSET(2) NUMBITS(1) [],
        SHORT_PACKET OFFSET(3) NUMBITS(1) [],
    ],
    PortSc [
        CONNECTED OFFSET(0) NUMBITS(1) [],
        CONNECT_CHANGE OFFSET(1) NUMBITS(1) [],
        ENABLED OFFSET(2) NUMBITS(1) [],
        ENABLE_CHANGE OFFSET(3) NUMBITS(1) [],
        ALWAYS_ONE OFFSET(7) NUMBITS(1) [],
        LOW_SPEED OFFSET(8) NUMBITS(1) [],
        RESET OFFSET(9) NUMBITS(1) [],
    ],
];

register_bitfields![u32,
    Link [
        TERMINATE OFFSET(0) NUMBITS(1) [],
        QUEUE_HEAD OFFSET(1) NUMBITS(1) [],
    ],
    TdStatus [
        /// Minus one, so `0x7ff` is zero bytes.
        ACTUAL_LENGTH OFFSET(0) NUMBITS(11) [],
        STATUS OFFSET(16) NUMBITS(8) [],
        CRC_TIMEOUT OFFSET(18) NUMBITS(1) [],
        BABBLE OFFSET(20) NUMBITS(1) [],
        STALLED OFFSET(22) NUMBITS(1) [],
        ACTIVE OFFSET(23) NUMBITS(1) [],
        INTERRUPT OFFSET(24) NUMBITS(1) [],
    ],
    TdToken [
        PID OFFSET(0) NUMBITS(8) [
            Setup = 0x2d,
            In = 0x69,
            Out = 0xe1,
        ],
        DEVICE OFFSET(8) NUMBITS(7) [],
        ENDPOINT OFFSET(15) NUMBITS(4) [],
        TOGGLE OFFSET(19) NUMBITS(1) [],
        /// Encoded like `ACTUAL_LENGTH`.
        MAX_LENGTH OFFSET(21) NUMBITS(11) [],
    ],
];

/// Strict UHCI host controller attached to a [`SharedBus`].
pub struct UhciController {
    pub pci: Function,
    pub bus: SharedBus,
    owner: PortOwner,
    port_offset: usize,
    clock: Clock,
    dma: DmaBus,
    irq_line: Option<Line>,
    violations: Vec<Violation>,

    usbcmd: Reg<u16, UsbCmd::Register>,
    usbsts_w1c: Reg<u16, UsbSts::Register>,
    usbintr: Reg<u16, UsbIntr::Register>,
    frnum: u16,
    frbaseadd: u32,
    sofmod: u8,
    last_frame_ns: u64,
    endpoints: Endpoints,
}

impl UhciController {
    pub fn new(identity: Identity, clock: Clock) -> Self {
        let bus = UsbBus::new_shared(2, true, PortOwner::Companion(0));
        Self::with_shared_bus(identity, clock, bus, PortOwner::Companion(0), 0)
    }

    pub fn with_shared_bus(
        identity: Identity,
        clock: Clock,
        bus: SharedBus,
        owner: PortOwner,
        port_offset: usize,
    ) -> Self {
        let mut pci = Function::new(identity);
        pci.header.set_io_bar(4, UHCI_IO_LEN);
        pci.write(0xc0, Width::B2, 0x2000);
        Self {
            pci,
            bus,
            owner,
            port_offset,
            clock,
            dma: DmaBus::new(DmaConfig::BIT32),
            irq_line: None,
            violations: Vec::new(),
            usbcmd: Reg::default(),
            usbsts_w1c: Reg::default(),
            usbintr: Reg::default(),
            frnum: 0,
            frbaseadd: 0,
            sofmod: SOFMOD_RESET,
            last_frame_ns: 0,
            endpoints: Endpoints::default(),
        }
    }

    /// Connects a PCI INTx interrupt line driven by `USBSTS` masked by `USBINTR`.
    pub fn with_irq_line(mut self, line: Line) -> Self {
        self.irq_line = Some(line);
        self.update_irq();
        self
    }

    pub fn interrupt_pending(&self) -> bool {
        let (status, enabled) = (self.usbsts_w1c, self.usbintr);
        let completed = status.is_set(UsbSts::INTERRUPT)
            && enabled.any_matching_bits_set(UsbIntr::COMPLETE::SET + UsbIntr::SHORT_PACKET::SET);
        let failed = status.is_set(UsbSts::ERROR) && enabled.is_set(UsbIntr::TIMEOUT_CRC);
        let resumed = status.is_set(UsbSts::RESUME) && enabled.is_set(UsbIntr::RESUME);
        completed || failed || resumed
    }

    /// Also run every tick, so a change of `COMMAND.INTX_DISABLE` takes effect.
    pub(crate) fn update_irq(&self) {
        femu_pci::update_intx_line(
            self.irq_line.as_ref(),
            self.interrupt_pending(),
            self.pci.header.command.get(),
        );
    }

    pub fn intel_ich9(clock: Clock) -> Self {
        Self::new(Self::ich9_identity(), clock)
    }

    pub fn intel_ich9_companion(
        clock: Clock,
        bus: SharedBus,
        companion_idx: usize,
        port_offset: usize,
    ) -> Self {
        let mut id = Self::ich9_identity();
        id.header_type = 0x80; // Multifunction device (00:1d.0 UHCI + 00:1d.7 EHCI)
        Self::with_shared_bus(
            id,
            clock,
            bus,
            PortOwner::Companion(companion_idx),
            port_offset,
        )
    }

    fn ich9_identity() -> Identity {
        Identity {
            vendor: 0x8086,
            device: 0x2934,
            revision: 0x03,
            class: 0x0c_03_00,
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

    pub fn check_quiesced(&mut self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if self.usbcmd.is_set(UsbCmd::RUN) {
            errs.push("UHCI USBCMD.RS is still set after handoff".into());
        }
        if self.usbintr.get() != 0 {
            errs.push(format!(
                "UHCI USBINTR={:#x} still has enabled interrupts after handoff",
                self.usbintr.get()
            ));
        }
        if self.usbsts_w1c.get() != 0 {
            errs.push(format!(
                "UHCI USBSTS={:#x} still has latched status bits after handoff",
                self.usbsts_w1c.get()
            ));
        }
        for v in &self.violations {
            errs.push(v.to_string());
        }
        for v in self.dma.violations() {
            errs.push(format!("UHCI {v}"));
        }
        if errs.is_empty() { Ok(()) } else { Err(errs) }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        let mut earliest = self.bus.borrow().next_event_ns();
        if self.usbcmd.is_set(UsbCmd::RUN) {
            let next_frame = self.last_frame_ns.saturating_add(FRAME_NS);
            earliest = Some(earliest.map_or(next_frame, |cur| cur.min(next_frame)));
        }
        earliest
    }

    fn read_portsc(&self, index: usize) -> u16 {
        let mut val = Reg::<u16, PortSc::Register>::default();
        val.write(PortSc::ALWAYS_ONE::SET);
        let bus = self.bus.borrow();
        let port = bus.ports.get(self.port_offset + index);
        if let Some(port) = port.filter(|port| port.owner == self.owner) {
            let low_speed = port.is_connected()
                && port
                    .device
                    .as_ref()
                    .is_some_and(|dev| dev.speed() == UsbSpeed::Low);
            val.modify(
                PortSc::CONNECTED.val(port.is_connected().into())
                    + PortSc::LOW_SPEED.val(low_speed.into())
                    + PortSc::CONNECT_CHANGE.val(port.connect_change.into())
                    + PortSc::ENABLED.val(port.is_enabled().into())
                    + PortSc::ENABLE_CHANGE.val(port.enable_change.into())
                    + PortSc::RESET.val(port.is_resetting().into()),
            );
        }
        val.get()
    }

    fn write_portsc(&mut self, index: usize, val: u16) {
        let mut bus = self.bus.borrow_mut();
        let Some(port) = bus.ports.get_mut(self.port_offset + index) else {
            return;
        };
        if port.owner != self.owner {
            return;
        }
        let val = Reg::<u16, PortSc::Register>::new(val);
        if val.is_set(PortSc::CONNECT_CHANGE) {
            port.connect_change = false;
        }
        if val.is_set(PortSc::ENABLE_CHANGE) {
            port.enable_change = false;
        }
        if val.is_set(PortSc::RESET) {
            port.start_reset(None);
        } else if port.is_resetting() {
            port.finish_reset(val.is_set(PortSc::ENABLED));
        } else if val.is_set(PortSc::ENABLED) && port.is_connected() {
            port.link = crate::bus::Link::Enabled;
        } else {
            port.disable();
        }
    }

    fn hcreset(&mut self) {
        self.usbcmd.set(0);
        self.usbsts_w1c.set(0);
        self.usbintr.set(0);
        self.frnum = 0;
        self.frbaseadd = 0;
        self.sofmod = SOFMOD_RESET;
        self.endpoints.clear();
        self.update_irq();
        let mut bus = self.bus.borrow_mut();
        for i in 0..2 {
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
        if !self.usbcmd.is_set(UsbCmd::RUN) || self.frbaseadd == 0 {
            return;
        }
        if now >= self.last_frame_ns + FRAME_NS {
            let steps = ((now - self.last_frame_ns) / FRAME_NS) as u16;
            self.last_frame_ns += u64::from(steps) * FRAME_NS;
            self.frnum = self.frnum.wrapping_add(steps) & 0x7ff;
        }
        let frame = u64::from(self.frnum & 0x3ff);
        let Some(mut link) =
            self.dma
                .read_u32(port, "uhci_fl", u64::from(self.frbaseadd) + frame * 4, 4)
        else {
            return;
        };

        for _ in 0..64 {
            let flags = Reg::<u32, Link::Register>::new(link);
            if flags.is_set(Link::TERMINATE) {
                break;
            }
            let addr = u64::from(link & LINK_ADDRESS);
            if flags.is_set(Link::QUEUE_HEAD) {
                let Some(hlink) = self.dma.read_u32(port, "uhci_qh_h", addr, 16) else {
                    break;
                };
                let Some(mut elink) = self.dma.read_u32(port, "uhci_qh_e", addr + 4, 4) else {
                    break;
                };
                for _ in 0..32 {
                    let flags = Reg::<u32, Link::Register>::new(elink);
                    if flags.is_set(Link::TERMINATE) || flags.is_set(Link::QUEUE_HEAD) {
                        break;
                    }
                    let td_addr = u64::from(elink & LINK_ADDRESS);
                    let (next_td, retired) = self.execute_td(port, td_addr);
                    if !retired {
                        break;
                    }
                    elink = next_td;
                    self.dma.write_u32(port, "uhci_qh_e_wb", addr + 4, 4, elink);
                }
                link = hlink;
            } else {
                // UHCI 1.1 §3.4.2: standalone inactive or NAK'd TD still follows its link.
                let (next_link, _) = self.execute_td(port, addr);
                link = next_link;
            }
        }
    }

    /// Returns `(next_link_pointer, retired)`.
    fn execute_td(&mut self, port: &mut DmaPort<'_>, td_addr: u64) -> (u32, bool) {
        let Some(link) = self.dma.read_u32(port, "uhci_td_link", td_addr, 16) else {
            return (Link::TERMINATE::SET.value, false);
        };
        let Some(ctrl_sts) = self.dma.read_u32(port, "uhci_td_cs", td_addr + 4, 4) else {
            return (Link::TERMINATE::SET.value, false);
        };
        let mut status = Reg::<u32, TdStatus::Register>::new(ctrl_sts);
        if !status.is_set(TdStatus::ACTIVE) {
            return (link, false);
        }
        let Some(token) = self.dma.read_u32(port, "uhci_td_tok", td_addr + 8, 4) else {
            return (Link::TERMINATE::SET.value, false);
        };
        let Some(buf) = self.dma.read_u32(port, "uhci_td_buf", td_addr + 12, 4) else {
            return (Link::TERMINATE::SET.value, false);
        };

        let token = Reg::<u32, TdToken::Register>::new(token);
        let pid = token
            .read_as_enum(TdToken::PID)
            .map(|pid: TdToken::PID::Value| match pid {
                TdToken::PID::Value::Setup => Pid::Setup,
                TdToken::PID::Value::In => Pid::In,
                TdToken::PID::Value::Out => Pid::Out,
            });
        let max_len = match token.read(TdToken::MAX_LENGTH) {
            0x7ff => 0,
            len => len as usize + 1,
        };

        // A TD is one packet, and software sets the toggle of each.
        let (result, _) = transaction::run(
            &self.bus,
            &mut self.endpoints,
            &mut self.violations,
            Target {
                owner: self.owner,
                address: token.read(TdToken::DEVICE) as u8,
                endpoint: token.read(TdToken::ENDPOINT) as u8,
                max_packet: max_len,
                toggle: token.is_set(TdToken::TOGGLE),
            },
            pid,
            max_len,
            |out| {
                let label = if pid == Some(Pid::Setup) {
                    "uhci_setup"
                } else {
                    "uhci_out"
                };
                self.dma.read_bytes(port, label, u64::from(buf), 1, out)
            },
        );
        match result {
            TransferResult::Nak => (link, false),
            TransferResult::Done(data) => {
                let actual = if pid == Some(Pid::In) {
                    let copied = data.len().min(max_len);
                    if copied > 0
                        && !self.dma.write_bytes(
                            port,
                            "uhci_td_in",
                            u64::from(buf),
                            1,
                            &data[..copied],
                        )
                    {
                        status.modify(
                            TdStatus::ACTIVE::CLEAR
                                + TdStatus::STALLED::SET
                                + TdStatus::CRC_TIMEOUT::SET,
                        );
                        self.dma
                            .write_u32(port, "uhci_td_err", td_addr + 4, 4, status.get());
                        self.usbsts_w1c.modify(UsbSts::ERROR::SET);
                        return (link, false);
                    }
                    copied
                } else {
                    max_len
                };
                // Zero bytes wrap to 0x7ff.
                let actual = (actual as u32).wrapping_sub(1);
                status.modify(TdStatus::STATUS.val(0) + TdStatus::ACTUAL_LENGTH.val(actual));
                self.dma
                    .write_u32(port, "uhci_td_wb", td_addr + 4, 4, status.get());
                if status.is_set(TdStatus::INTERRUPT) {
                    self.usbsts_w1c.modify(UsbSts::INTERRUPT::SET);
                }
                (link, true)
            }
            TransferResult::Stall | TransferResult::Babble | TransferResult::TransactionError => {
                status.modify(TdStatus::ACTIVE::CLEAR + TdStatus::STALLED::SET);
                match result {
                    TransferResult::Stall => {}
                    TransferResult::Babble => status.modify(TdStatus::BABBLE::SET),
                    _ => status.modify(TdStatus::CRC_TIMEOUT::SET),
                }
                self.dma
                    .write_u32(port, "uhci_td_err", td_addr + 4, 4, status.get());
                self.usbsts_w1c.modify(UsbSts::ERROR::SET);
                (link, false)
            }
        }
    }
}

impl Device for UhciController {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut r = femu_bus::block::Read::new(offset, width);
        r.supply(0x00, 2, u64::from(self.usbcmd.get()));
        if r.touches(0x02, 2) {
            let mut status = self.usbsts_w1c;
            status.modify(UsbSts::HALTED.val((!self.usbcmd.is_set(UsbCmd::RUN)).into()));
            r.supply(0x02, 2, u64::from(status.get()));
        }
        r.supply(0x04, 2, u64::from(self.usbintr.get()));
        r.supply(0x06, 2, u64::from(self.frnum));
        r.supply(0x08, 4, u64::from(self.frbaseadd));
        r.supply(0x0c, 1, u64::from(self.sofmod));
        if r.touches(0x10, 2) {
            r.supply(0x10, 2, u64::from(self.read_portsc(0)));
        }
        if r.touches(0x12, 2) {
            r.supply(0x12, 2, u64::from(self.read_portsc(1)));
        }
        r.finish(0)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let write = Write::new(offset, width, value);
        if let Some(part) = write.part(0x00, 2) {
            let cmd = part.apply(self.usbcmd.get().into(), 0xffff, 0);
            let cmd = Reg::<u16, UsbCmd::Register>::new(cmd as u16);
            if cmd.is_set(UsbCmd::HOST_RESET) || cmd.is_set(UsbCmd::GLOBAL_RESET) {
                self.hcreset();
            } else {
                self.usbcmd = cmd;
            }
        }
        if let Some(part) = write.part(0x02, 2) {
            let status = part.apply(self.usbsts_w1c.get().into(), 0, USBSTS_W1C_MASK.into());
            self.usbsts_w1c.set(status as u16);
            self.update_irq();
        }
        if let Some(part) = write.part(0x04, 2) {
            let enabled = part.apply(self.usbintr.get().into(), USBINTR_MASK.into(), 0);
            self.usbintr.set(enabled as u16);
            self.update_irq();
        }
        if let Some(part) = write.part(0x08, 4) {
            self.frbaseadd = part.apply(self.frbaseadd.into(), 0xffff_f000, 0) as u32;
        }
        if let Some(part) = write.part(0x0c, 1) {
            self.sofmod = part.apply(self.sofmod.into(), 0xff, 0) as u8;
        }
        // These take words only. Byte writes have unpredictable effects (UHCI
        // 1.1 §2.1, table 2).
        for (at, register) in [
            (0x06, "UHCI FRNUM"),
            (0x10, "UHCI PORTSC1"),
            (0x12, "UHCI PORTSC2"),
        ] {
            let Some(part) = write.part(at, 2) else {
                continue;
            };
            if !covers(offset, width, at, 2) {
                self.violations.push(Violation::PartialRegisterWrite {
                    register,
                    offset,
                    width,
                });
                continue;
            }
            let value = part.apply(0, 0xffff, 0) as u16;
            match at {
                0x06 => self.frnum = value & 0x7ff,
                0x10 => self.write_portsc(0, value),
                _ => self.write_portsc(1, value),
            }
        }
    }

    fn reset(&mut self) {
        self.hcreset();
    }
}
