//! Strict UHCI (USB 1.1) host controller model with shared topology and 1 ms frame timing.

use std::collections::BTreeMap;

use femu_bus::{Clock, Device, DmaBus, DmaConfig, Line, Ram, Width};
use femu_pci::{Function, Identity};

use crate::bus::{
    ControlPipe, PortOwner, SetupPacket, SharedBus, TransferResult, UsbBus, UsbSpeed,
};
use crate::violation::Violation;

/// UHCI I/O BAR4 window size (32 bytes).
pub const UHCI_IO_LEN: u32 = 32;

const FRAME_NS: u64 = 1_000_000;
const USBCMD_RUN_STOP: u16 = 1 << 0;
const USBSTS_ERR_INT: u16 = 1 << 1;
const USBSTS_HCHALTED: u16 = 1 << 5;
const USBSTS_W1C_MASK: u16 = 0x1f;
const TD_CS_CRC_TIMEOUT: u32 = 1 << 18;
const TD_CS_STALLED: u32 = 1 << 22;
const TD_CS_ACTIVE: u32 = 1 << 23;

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

    usbcmd: u16,
    usbsts_w1c: u16,
    usbintr: u16,
    frnum: u16,
    frbaseadd: u32,
    sofmod: u8,
    last_frame_ns: u64,
    pipes: BTreeMap<u8, ControlPipe>,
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
            usbcmd: 0,
            usbsts_w1c: 0,
            usbintr: 0,
            frnum: 0,
            frbaseadd: 0,
            sofmod: 0x40,
            last_frame_ns: 0,
            pipes: BTreeMap::new(),
        }
    }

    /// Connects a PCI INTx interrupt line driven by `USBSTS` masked by `USBINTR`.
    pub fn with_irq_line(mut self, line: Line) -> Self {
        self.irq_line = Some(line);
        self.update_irq();
        self
    }

    pub fn interrupt_pending(&self) -> bool {
        let int_ok = (self.usbsts_w1c & 1 != 0) && (self.usbintr & 0x0c != 0);
        let err_ok = (self.usbsts_w1c & 2 != 0) && (self.usbintr & 0x01 != 0);
        let res_ok = (self.usbsts_w1c & 4 != 0) && (self.usbintr & 0x02 != 0);
        int_ok || err_ok || res_ok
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

    pub fn set_dma_bme_enabled(&mut self, enabled: bool) {
        self.dma.set_bme_enabled(enabled);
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
        if self.usbcmd & 1 != 0 {
            errs.push("UHCI USBCMD.RS is still set after handoff".into());
        }
        if self.usbintr & 0x0f != 0 {
            errs.push(format!(
                "UHCI USBINTR={:#x} still has enabled interrupts after handoff",
                self.usbintr
            ));
        }
        if self.usbsts_w1c & 0x1f != 0 {
            errs.push(format!(
                "UHCI USBSTS={:#x} still has latched status bits after handoff",
                self.usbsts_w1c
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
        if self.usbcmd & 1 != 0 {
            let next_frame = self.last_frame_ns.saturating_add(FRAME_NS);
            earliest = Some(earliest.map_or(next_frame, |cur| cur.min(next_frame)));
        }
        earliest
    }

    fn read_portsc(&self, index: usize) -> u16 {
        let bus = self.bus.borrow();
        let Some(port) = bus.ports.get(self.port_offset + index) else {
            return 0x0080;
        };
        if port.owner != self.owner {
            return 0x0080;
        }
        let mut val: u16 = 0x0080;
        if port.is_connected() {
            val |= 1 << 0;
            if let Some(dev) = port.device.as_ref()
                && dev.speed() == UsbSpeed::Low
            {
                val |= 1 << 8;
            }
        }
        if port.connect_change {
            val |= 1 << 1;
        }
        if port.is_enabled() {
            val |= 1 << 2;
        }
        if port.enable_change {
            val |= 1 << 3;
        }
        if port.is_resetting() {
            val |= 1 << 9;
        }
        val
    }

    fn write_portsc(&mut self, index: usize, val: u16) {
        let mut bus = self.bus.borrow_mut();
        let Some(port) = bus.ports.get_mut(self.port_offset + index) else {
            return;
        };
        if port.owner != self.owner {
            return;
        }
        if val & (1 << 1) != 0 {
            port.connect_change = false;
        }
        if val & (1 << 3) != 0 {
            port.enable_change = false;
        }
        let pr = val & (1 << 9) != 0;
        if pr {
            port.start_reset(None);
        } else if port.is_resetting() {
            port.finish_reset(val & (1 << 2) != 0);
        } else if val & (1 << 2) != 0 && port.is_connected() {
            port.link = crate::bus::Link::Enabled;
        } else {
            port.disable();
        }
    }

    fn hcreset(&mut self) {
        self.usbcmd = 0;
        self.usbsts_w1c = 0;
        self.usbintr = 0;
        self.frnum = 0;
        self.frbaseadd = 0;
        self.sofmod = 0x40;
        self.pipes.clear();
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

    pub fn process(&mut self, ram: &mut Ram) {
        let now = self.clock.now();
        self.bus.borrow_mut().tick(now);
        if self.usbcmd & 1 == 0 || self.frbaseadd == 0 {
            return;
        }
        if now >= self.last_frame_ns + FRAME_NS {
            let steps = ((now - self.last_frame_ns) / FRAME_NS) as u16;
            self.last_frame_ns += u64::from(steps) * FRAME_NS;
            self.frnum = self.frnum.wrapping_add(steps) & 0x7ff;
        }
        let frame = u64::from(self.frnum & 0x3ff);
        let Some(mut link) = self.dma.read_u32(
            ram,
            "uhci_fl",
            u64::from(self.frbaseadd & !0xfff) + frame * 4,
            4,
        ) else {
            return;
        };

        for _ in 0..64 {
            if link & 1 != 0 {
                break;
            }
            let addr = u64::from(link & !0xf);
            if link & 2 != 0 {
                let Some(hlink) = self.dma.read_u32(ram, "uhci_qh_h", addr, 16) else {
                    break;
                };
                let Some(mut elink) = self.dma.read_u32(ram, "uhci_qh_e", addr + 4, 4) else {
                    break;
                };
                for _ in 0..32 {
                    if elink & 1 != 0 || elink & 2 != 0 {
                        break;
                    }
                    let td_addr = u64::from(elink & !0xf);
                    let (next_td, retired) = self.execute_td(ram, td_addr);
                    if !retired {
                        break;
                    }
                    elink = next_td;
                    self.dma.write_u32(ram, "uhci_qh_e_wb", addr + 4, 4, elink);
                }
                link = hlink;
            } else {
                // UHCI 1.1 §3.4.2: standalone inactive or NAK'd TD still follows its link.
                let (next_link, _) = self.execute_td(ram, addr);
                link = next_link;
            }
        }
    }

    /// Returns `(next_link_pointer, retired)`.
    fn execute_td(&mut self, ram: &mut Ram, td_addr: u64) -> (u32, bool) {
        let Some(link) = self.dma.read_u32(ram, "uhci_td_link", td_addr, 16) else {
            return (1, false);
        };
        let Some(ctrl_sts) = self.dma.read_u32(ram, "uhci_td_cs", td_addr + 4, 4) else {
            return (1, false);
        };
        if ctrl_sts & (1 << 23) == 0 {
            return (link, false);
        }
        let Some(token) = self.dma.read_u32(ram, "uhci_td_tok", td_addr + 8, 4) else {
            return (1, false);
        };
        let Some(buf) = self.dma.read_u32(ram, "uhci_td_buf", td_addr + 12, 4) else {
            return (1, false);
        };

        let pid = (token & 0xff) as u8;
        let dev_addr = ((token >> 8) & 0x7f) as u8;
        let endpoint = ((token >> 15) & 0x0f) as u8;
        let max_len_raw = (token >> 21) & 0x7ff;
        let max_len = if max_len_raw == 0x7ff {
            0
        } else {
            (max_len_raw + 1) as usize
        };

        let result = self.dispatch_td(ram, dev_addr, endpoint, pid, max_len, u64::from(buf));
        match result {
            TransferResult::Nak => (link, false),
            TransferResult::Done(data) => {
                let actual = if pid == 0x69 {
                    let copied = data.len().min(max_len);
                    if copied > 0
                        && !self.dma.write_bytes(
                            ram,
                            "uhci_td_in",
                            u64::from(buf),
                            1,
                            &data[..copied],
                        )
                    {
                        let new_cs = (ctrl_sts & !TD_CS_ACTIVE) | TD_CS_STALLED | TD_CS_CRC_TIMEOUT;
                        self.dma
                            .write_u32(ram, "uhci_td_err", td_addr + 4, 4, new_cs);
                        self.usbsts_w1c |= USBSTS_ERR_INT;
                        return (link, false);
                    }
                    copied
                } else {
                    max_len
                };
                let act_len = if actual == 0 {
                    0x7ff
                } else {
                    (actual - 1) as u32
                };
                let new_cs = (ctrl_sts & !(0xff << 16) & !0x7ff) | act_len;
                self.dma
                    .write_u32(ram, "uhci_td_wb", td_addr + 4, 4, new_cs);
                if ctrl_sts & (1 << 24) != 0 {
                    self.usbsts_w1c |= 1;
                }
                (link, true)
            }
            TransferResult::Stall | TransferResult::Babble | TransferResult::TransactionError => {
                let err = match result {
                    TransferResult::Stall => 1 << 22,
                    TransferResult::Babble => (1 << 22) | (1 << 20),
                    _ => (1 << 22) | (1 << 18),
                };
                let new_cs = (ctrl_sts & !(1 << 23)) | err;
                self.dma
                    .write_u32(ram, "uhci_td_err", td_addr + 4, 4, new_cs);
                self.usbsts_w1c |= 2;
                (link, false)
            }
        }
    }

    fn dispatch_td(
        &mut self,
        ram: &mut Ram,
        dev_addr: u8,
        endpoint: u8,
        pid: u8,
        max_len: usize,
        buf: u64,
    ) -> TransferResult {
        if endpoint == 0 && pid == 0x2d {
            let mut raw = [0u8; 8];
            if !self.dma.read_bytes(ram, "uhci_setup", buf, 1, &mut raw) {
                return TransferResult::TransactionError;
            }
            let Some(setup) = SetupPacket::from_bytes(&raw) else {
                return TransferResult::TransactionError;
            };
            return self.pipes.entry(dev_addr).or_default().on_setup(setup);
        }

        let out_buf = if pid == 0xe1 && max_len > 0 {
            let mut out = vec![0u8; max_len];
            if !self.dma.read_bytes(ram, "uhci_out", buf, 1, &mut out) {
                return TransferResult::TransactionError;
            }
            out
        } else {
            Vec::new()
        };

        let mut bus = self.bus.borrow_mut();
        let dev = match bus.find_by_address_for_owner_mut(self.owner, dev_addr) {
            Ok(Some(d)) => d,
            Ok(None) => return TransferResult::TransactionError,
            Err(v) => {
                self.violations.push(v);
                return TransferResult::TransactionError;
            }
        };

        if endpoint == 0 {
            let pipe = self.pipes.entry(dev_addr).or_default();
            match pid {
                0x69 => pipe.on_in(dev, max_len),
                0xe1 => pipe.on_out(dev, &out_buf),
                _ => TransferResult::TransactionError,
            }
        } else {
            match pid {
                0x69 => dev.transfer_in(endpoint, max_len),
                0xe1 => dev.transfer_out(endpoint, &out_buf),
                _ => TransferResult::TransactionError,
            }
        }
    }
}

impl Device for UhciController {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut r = femu_bus::block::Read::new(offset, width);
        r.supply(0x00, 2, u64::from(self.usbcmd));
        if r.touches(0x02, 2) {
            let halted = if self.usbcmd & USBCMD_RUN_STOP == 0 {
                USBSTS_HCHALTED
            } else {
                0
            };
            r.supply(
                0x02,
                2,
                u64::from((self.usbsts_w1c & USBSTS_W1C_MASK) | halted),
            );
        }
        r.supply(0x04, 2, u64::from(self.usbintr));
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

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        match offset {
            0x00 => {
                let v = value as u16;
                if v & 0x06 != 0 {
                    self.hcreset();
                } else {
                    self.usbcmd = v;
                }
            }
            0x02 => {
                self.usbsts_w1c &= !((value as u16) & 0x1f);
                self.update_irq();
            }
            0x04 => {
                self.usbintr = (value as u16) & 0x0f;
                self.update_irq();
            }
            0x06 => self.frnum = (value as u16) & 0x7ff,
            0x08 => self.frbaseadd = (value as u32) & !0xfff,
            0x0c => self.sofmod = value as u8,
            0x10 => self.write_portsc(0, value as u16),
            0x12 => self.write_portsc(1, value as u16),
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.hcreset();
    }
}
