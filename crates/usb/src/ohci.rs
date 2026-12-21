//! Strict OHCI (USB 1.1) host controller model with shared topology, Done Queue,
//! two-page CBP/BE DMA, and 1 ms frame timing.

use std::collections::BTreeMap;

use femu_bus::{Clock, Device, DmaBus, DmaConfig, Line, Ram, Width};
use femu_pci::{Function, Identity};

use crate::bus::{
    ControlPipe, PortOwner, SetupPacket, SharedBus, TransferResult, UsbBus, UsbSpeed,
};
use crate::violation::Violation;

/// OHCI MMIO BAR0 window size (4 KiB).
pub const OHCI_MMIO_LEN: u64 = 0x1000;

const FRAME_NS: u64 = 1_000_000;
const TD_CC_DEVICE_NOT_RESPONDING: u32 = 5;
const TD_CC_SHIFT: u32 = 28;
const TD_CTRL_PRESERVE_MASK: u32 = 0x0fff_ffff;

/// Strict OHCI host controller attached to a [`SharedBus`].
pub struct OhciController {
    pub pci: Function,
    pub bus: SharedBus,
    owner: PortOwner,
    port_offset: usize,
    num_ports: u8,
    clock: Clock,
    dma: DmaBus,
    irq_line: Option<Line>,
    violations: Vec<Violation>,

    control: u32,
    cmd_status: u32,
    int_status: u32,
    int_enable: u32,
    hcca: u32,
    ctrl_head_ed: u32,
    bulk_head_ed: u32,
    done_head: u32,
    fm_interval: u32,
    fm_number: u32,
    last_frame_ns: u64,
    pipes: BTreeMap<u8, ControlPipe>,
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
            irq_line: None,
            violations: Vec::new(),
            control: 0,
            cmd_status: 0,
            int_status: 0,
            int_enable: 0,
            hcca: 0,
            ctrl_head_ed: 0,
            bulk_head_ed: 0,
            done_head: 0,
            fm_interval: 0x0000_2edf,
            fm_number: 0,
            last_frame_ns: 0,
            pipes: BTreeMap::new(),
        }
    }

    /// Connects a PCI INTx interrupt line driven by `HcInterruptEnable.MIE`
    /// and `HcInterruptStatus & HcInterruptEnable`.
    pub fn with_irq_line(mut self, line: Line) -> Self {
        self.irq_line = Some(line);
        self.update_irq();
        self
    }

    pub fn interrupt_pending(&self) -> bool {
        (self.int_enable & 0x8000_0000) != 0
            && (self.int_status & self.int_enable & 0x7fff_ffff) != 0
    }

    pub(crate) fn update_irq(&self) {
        femu_pci::update_intx_line(
            self.irq_line.as_ref(),
            self.interrupt_pending(),
            self.pci.header.command.get(),
        );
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

    pub fn check_quiesced(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if ((self.control >> 6) & 3) == 2 {
            errs.push("OHCI HcControl.HCFS is still Operational after handoff".into());
        }
        if self.int_enable & 0x8000_0000 != 0 {
            errs.push(format!(
                "OHCI HcInterruptEnable={:#x} still has MIE set after handoff",
                self.int_enable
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
        if ((self.control >> 6) & 3) == 2 && self.control & (1 << 2) != 0 {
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
        if port.owner != self.owner {
            return u32::from(port.is_powered()) << 8;
        }
        let mut val = 0u32;
        if port.is_connected() {
            val |= 1 << 0;
            if let Some(dev) = port.device.as_ref()
                && dev.speed() == UsbSpeed::Low
            {
                val |= 1 << 9;
            }
        }
        if port.is_enabled() {
            val |= 1 << 1;
        }
        if port.is_resetting() {
            val |= 1 << 4;
        }
        if port.is_powered() {
            val |= 1 << 8;
        }
        if port.connect_change {
            val |= 1 << 16;
        }
        if port.enable_change {
            val |= 1 << 17;
        }
        if port.reset_change {
            val |= 1 << 20;
        }
        val
    }

    fn write_port(&mut self, index: usize, val: u32) {
        let mut bus = self.bus.borrow_mut();
        let Some(port) = bus.ports.get_mut(self.port_offset + index) else {
            return;
        };
        if port.owner != self.owner {
            return;
        }
        if val & (1 << 0) != 0 {
            port.disable();
        }
        if val & (1 << 4) != 0 {
            port.finish_reset(true);
        }
        if val & (1 << 8) != 0 {
            port.set_power(true);
        }
        if val & (1 << 9) != 0 {
            port.set_power(false);
        }
        if val & (1 << 16) != 0 {
            port.connect_change = false;
        }
        if val & (1 << 17) != 0 {
            port.enable_change = false;
        }
        if val & (1 << 20) != 0 {
            port.reset_change = false;
        }
    }

    fn hc_reset(&mut self) {
        self.control = 0;
        self.cmd_status = 0;
        self.int_status = 0;
        self.int_enable = 0;
        self.hcca = 0;
        self.ctrl_head_ed = 0;
        self.bulk_head_ed = 0;
        self.done_head = 0;
        self.fm_number = 0;
        self.pipes.clear();
        self.update_irq();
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

    pub fn process(&mut self, ram: &mut Ram) {
        let now = self.clock.now();
        self.bus.borrow_mut().tick(now);
        if ((self.control >> 6) & 3) != 2 {
            return;
        }

        // Advance frame counter at real 1 ms intervals.
        let mut new_frame = false;
        if now >= self.last_frame_ns + FRAME_NS {
            let steps = ((now - self.last_frame_ns) / FRAME_NS) as u32;
            self.last_frame_ns += u64::from(steps) * FRAME_NS;
            self.fm_number = self.fm_number.wrapping_add(steps) & 0xffff;
            self.int_status |= 1 << 2; // SF (StartOfFrame)
            new_frame = true;
            if self.hcca != 0 {
                self.dma.write_u32(
                    ram,
                    "ohci_hcca_fn",
                    u64::from(self.hcca) + 0x80,
                    4,
                    self.fm_number,
                );
            }
        }

        if self.control & (1 << 4) != 0 && self.ctrl_head_ed != 0 {
            self.process_ed_list(ram, u64::from(self.ctrl_head_ed));
        }
        if self.control & (1 << 5) != 0 && self.bulk_head_ed != 0 {
            self.process_ed_list(ram, u64::from(self.bulk_head_ed));
        }
        if new_frame && self.control & (1 << 2) != 0 && self.hcca != 0 {
            let slot = u64::from(self.fm_number & 31);
            if let Some(head) =
                self.dma
                    .read_u32(ram, "ohci_hcca_int", u64::from(self.hcca) + slot * 4, 4)
                && head != 0
            {
                self.process_ed_list(ram, u64::from(head));
            }
        }

        // Publish Done Queue into HCCA.HccaDoneHead and set WDH (OHCI 1.0a §5.2.9),
        // including any TDs that retired while WDH was previously latched.
        if self.done_head != 0 && self.hcca != 0 && (self.int_status & (1 << 1)) == 0 {
            self.dma.write_u32(
                ram,
                "ohci_hcca_dh",
                u64::from(self.hcca) + 0x84,
                4,
                self.done_head,
            );
            self.done_head = 0;
            self.int_status |= 1 << 1; // WDH
        }
        self.update_irq();
    }

    fn process_ed_list(&mut self, ram: &mut Ram, mut ed_addr: u64) {
        for _ in 0..32 {
            if ed_addr == 0 {
                break;
            }
            let Some(flags) = self.dma.read_u32(ram, "ohci_ed_flags", ed_addr, 16) else {
                break;
            };
            let Some(tail_p) = self.dma.read_u32(ram, "ohci_ed_tail", ed_addr + 4, 4) else {
                break;
            };
            let Some(mut head_p) = self.dma.read_u32(ram, "ohci_ed_head", ed_addr + 8, 4) else {
                break;
            };
            let Some(next_ed) = self.dma.read_u32(ram, "ohci_ed_next", ed_addr + 12, 4) else {
                break;
            };

            let skip = flags & (1 << 14) != 0;
            let halted = head_p & 1 != 0;
            if !skip && !halted {
                let dev_addr = (flags & 0x7f) as u8;
                let endpoint = ((flags >> 7) & 0x0f) as u8;
                let ed_dir = (flags >> 11) & 3;
                let tail = tail_p & !0xf;

                for _ in 0..32 {
                    let td_addr = u64::from(head_p & !0xf);
                    if (head_p & !0xf) == tail || td_addr == 0 {
                        break;
                    }
                    let Some((next_td, halt)) =
                        self.execute_td(ram, td_addr, dev_addr, endpoint, ed_dir)
                    else {
                        break;
                    };
                    // Link retired TD onto Done Queue.
                    self.dma
                        .write_u32(ram, "ohci_td_done_link", td_addr + 8, 4, self.done_head);
                    self.done_head = td_addr as u32;

                    head_p = (next_td & !0xf) | (head_p & 2) | u32::from(halt);
                    self.dma
                        .write_u32(ram, "ohci_ed_head_wb", ed_addr + 8, 4, head_p);
                    if halt {
                        break;
                    }
                }
            }
            ed_addr = u64::from(next_ed & !0xf);
        }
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
        ram: &mut Ram,
        td_addr: u64,
        dev_addr: u8,
        endpoint: u8,
        ed_dir: u32,
    ) -> Option<(u32, bool)> {
        let ctrl = self.dma.read_u32(ram, "ohci_td_ctrl", td_addr, 16)?;
        let cbp = self.dma.read_u32(ram, "ohci_td_cbp", td_addr + 4, 4)?;
        let next_td = self.dma.read_u32(ram, "ohci_td_next", td_addr + 8, 4)?;
        let be = self.dma.read_u32(ram, "ohci_td_be", td_addr + 12, 4)?;

        let dp = if ed_dir == 1 || ed_dir == 2 {
            ed_dir
        } else {
            (ctrl >> 19) & 3
        };
        let Some(segs) = Self::td_segments(cbp, be) else {
            self.violations
                .push(Violation::OhciMalformedTd { td_addr, cbp, be });
            return Some((next_td, true));
        };
        let total_len = segs[0].1 + segs[1].1;

        let result = self.dispatch_td(ram, dev_addr, endpoint, dp, total_len, &segs);
        match result {
            TransferResult::Nak => None,
            TransferResult::Done(data) => {
                let new_cbp = if dp == 2 {
                    let copied = data.len().min(total_len);
                    let mut done = 0;
                    for &(addr, seg_len) in &segs {
                        if done >= copied || seg_len == 0 {
                            break;
                        }
                        let take = seg_len.min(copied - done);
                        if !self.dma.write_bytes(
                            ram,
                            "ohci_td_in",
                            addr,
                            1,
                            &data[done..done + take],
                        ) {
                            let new_ctrl = (ctrl & TD_CTRL_PRESERVE_MASK)
                                | (TD_CC_DEVICE_NOT_RESPONDING << TD_CC_SHIFT);
                            self.dma.write_u32(ram, "ohci_td_err", td_addr, 4, new_ctrl);
                            return Some((next_td, true));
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
                let new_ctrl = ctrl & 0x0fff_ffff;
                self.dma.write_u32(ram, "ohci_td_wb", td_addr, 4, new_ctrl);
                self.dma
                    .write_u32(ram, "ohci_td_cbp_wb", td_addr + 4, 4, new_cbp);
                Some((next_td, false))
            }
            TransferResult::Stall | TransferResult::Babble | TransferResult::TransactionError => {
                let cc: u32 = match result {
                    TransferResult::Stall => 4,
                    TransferResult::Babble => 8,
                    _ => 5,
                };
                let new_ctrl = (ctrl & 0x0fff_ffff) | (cc << 28);
                self.dma.write_u32(ram, "ohci_td_err", td_addr, 4, new_ctrl);
                Some((next_td, true))
            }
        }
    }

    fn read_segments(
        &mut self,
        ram: &mut Ram,
        segs: &[(u64, usize); 2],
        total: usize,
    ) -> Option<Vec<u8>> {
        let mut out = vec![0u8; total];
        let mut done = 0;
        for &(addr, seg_len) in segs {
            if seg_len == 0 {
                continue;
            }
            if !self
                .dma
                .read_bytes(ram, "ohci_out", addr, 1, &mut out[done..done + seg_len])
            {
                return None;
            }
            done += seg_len;
        }
        Some(out)
    }

    fn dispatch_td(
        &mut self,
        ram: &mut Ram,
        dev_addr: u8,
        endpoint: u8,
        dp: u32,
        total_len: usize,
        segs: &[(u64, usize); 2],
    ) -> TransferResult {
        if endpoint == 0 && dp == 0 {
            if total_len != 8 {
                return TransferResult::TransactionError;
            }
            let Some(raw) = self.read_segments(ram, segs, 8) else {
                return TransferResult::TransactionError;
            };
            let Some(setup) = SetupPacket::from_bytes(&raw) else {
                return TransferResult::TransactionError;
            };
            return self.pipes.entry(dev_addr).or_default().on_setup(setup);
        }

        let out_buf = if dp == 1 && total_len > 0 {
            let Some(out) = self.read_segments(ram, segs, total_len) else {
                return TransferResult::TransactionError;
            };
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
            match dp {
                2 => pipe.on_in(dev, total_len),
                1 => pipe.on_out(dev, &out_buf),
                _ => TransferResult::TransactionError,
            }
        } else {
            match dp {
                2 => dev.transfer_in(endpoint, total_len),
                1 => dev.transfer_out(endpoint, &out_buf),
                _ => TransferResult::TransactionError,
            }
        }
    }
}

impl Device for OhciController {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let val: u32 = match offset & !3 {
            0x00 => 0x10,
            0x04 => self.control,
            0x08 => self.cmd_status,
            0x0c => self.int_status,
            0x10 | 0x14 => self.int_enable,
            0x18 => self.hcca,
            0x20 => self.ctrl_head_ed,
            0x28 => self.bulk_head_ed,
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

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let val = value as u32;
        match offset & !3 {
            0x04 => self.control = val,
            0x08 => {
                if val & 1 != 0 {
                    self.hc_reset();
                } else {
                    self.cmd_status = val & !1;
                }
            }
            0x0c => {
                self.int_status &= !val;
                self.update_irq();
            }
            0x10 => {
                self.int_enable |= val;
                self.update_irq();
            }
            0x14 => {
                self.int_enable &= !val;
                self.update_irq();
            }
            0x18 => self.hcca = val & !0xff,
            0x20 => self.ctrl_head_ed = val & !0xf,
            0x28 => self.bulk_head_ed = val & !0xf,
            0x34 => self.fm_interval = val,
            0x50 => {
                if val & (1 << 16) != 0 {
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
                self.write_port(((off - 0x54) / 4) as usize, val);
            }
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.hc_reset();
    }
}
