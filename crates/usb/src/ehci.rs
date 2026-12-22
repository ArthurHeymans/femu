//! Strict EHCI (USB 2.0) host controller model with shared topology, DMA, and spec checks.

use std::collections::BTreeMap;

use femu_bus::{Clock, Device, DmaBus, DmaConfig, Line, Ram, Width};
use femu_pci::{Function, Identity};

use crate::bus::{
    ControlPipe, PortOwner, SetupPacket, SharedBus, TransferResult, UsbBus, UsbSpeed,
};
use crate::violation::Violation;

/// EHCI MMIO register window size (1 KiB BAR 0).
pub const EHCI_MMIO_LEN: u64 = 0x400;

const MICROFRAME_NS: u64 = 125_000;
const FRAME_NS: u64 = 1_000_000;
const USBSTS_USBERRINT: u32 = 1 << 1;
const QTD_STS_XACT_ERR: u32 = 0x08;
const QTD_STS_HALT: u32 = 0x40;
const QTD_STS_CLEAR_MASK: u32 = 0xff;

/// Hardware personality for [`EhciController`].
#[derive(Debug, Clone)]
pub struct EhciConfig {
    pub num_ports: u8,
    pub companions: u8,
    pub ports_per_companion: u8,
    pub port_power_control: bool,
    pub ac64: bool,
    pub debug_port: u8,
    pub pci_identity: Identity,
}

impl EhciConfig {
    /// Intel 6/7-series PCH EHCI with integrated RMH (PPC=1, 32-bit DMA, no companions).
    pub fn intel_pch(num_ports: u8) -> Self {
        Self {
            num_ports,
            companions: 0,
            ports_per_companion: 0,
            port_power_control: true,
            ac64: false,
            debug_port: 1,
            pci_identity: Identity {
                vendor: 0x8086,
                device: 0x1c26,
                revision: 0x04,
                class: 0x0c_03_20,
                header_type: 0,
            },
        }
    }

    /// Intel ICH9 EHCI with UHCI companions.
    pub fn intel_ich9(num_ports: u8, companions: u8) -> Self {
        Self {
            num_ports,
            companions,
            ports_per_companion: 2,
            port_power_control: true,
            ac64: false,
            debug_port: 1,
            pci_identity: Identity {
                vendor: 0x8086,
                device: 0x293a,
                revision: 0x03,
                class: 0x0c_03_20,
                header_type: 0,
            },
        }
    }

    /// AMD FCH EHCI (Hudson/Bolton: PPC=1, OHCI companions).
    pub fn amd_fch(num_ports: u8, companions: u8) -> Self {
        Self {
            num_ports,
            companions,
            ports_per_companion: 5,
            port_power_control: true,
            ac64: false,
            debug_port: 1,
            pci_identity: Identity {
                vendor: 0x1022,
                device: 0x7808,
                revision: 0x11,
                class: 0x0c_03_20,
                header_type: 0,
            },
        }
    }
}

/// Strict EHCI host controller attached to a [`SharedBus`].
pub struct EhciController {
    pub pci: Function,
    pub bus: SharedBus,
    config: EhciConfig,
    clock: Clock,
    dma: DmaBus,
    irq_line: Option<Line>,
    violations: Vec<Violation>,

    usbcmd: u32,
    usbsts_w1c: u32,
    usbintr: u32,
    frindex: u32,
    ctrldssegment: u32,
    periodiclistbase: u32,
    asynclistaddr: u32,
    configflag: u32,

    pipes: BTreeMap<u8, ControlPipe>,
    last_frame_ns: u64,
}

impl EhciController {
    pub fn new(config: EhciConfig, clock: Clock) -> Self {
        let initially_powered = !config.port_power_control;
        let initial_owner = if config.companions > 0 {
            PortOwner::Companion(0)
        } else {
            PortOwner::Ehci
        };
        let bus = UsbBus::new_shared(
            usize::from(config.num_ports),
            initially_powered,
            initial_owner,
        );
        Self::with_shared_bus(config, clock, bus)
    }

    pub fn with_shared_bus(config: EhciConfig, clock: Clock, bus: SharedBus) -> Self {
        assert!((1..=15).contains(&config.num_ports));
        let mut pci = Function::new(config.pci_identity);
        pci.header.set_mmio_bar(0, EHCI_MMIO_LEN as u32);
        let dma = DmaBus::new(if config.ac64 {
            DmaConfig::BIT64
        } else {
            DmaConfig::BIT32
        });
        Self {
            pci,
            bus,
            config,
            clock,
            dma,
            irq_line: None,
            violations: Vec::new(),
            usbcmd: 0x0008_0000,
            usbsts_w1c: 0,
            usbintr: 0,
            frindex: 0,
            ctrldssegment: 0,
            periodiclistbase: 0,
            asynclistaddr: 0,
            configflag: 0,
            pipes: BTreeMap::new(),
            last_frame_ns: 0,
        }
    }

    fn companion_for_port(&self, index: usize) -> PortOwner {
        if self.config.companions == 0 || self.config.ports_per_companion == 0 {
            PortOwner::Companion(0)
        } else {
            PortOwner::Companion(
                (index / usize::from(self.config.ports_per_companion))
                    .min(usize::from(self.config.companions - 1)),
            )
        }
    }

    /// Connects a PCI INTx interrupt line driven by `USBSTS & USBINTR`.
    pub fn with_irq_line(mut self, line: Line) -> Self {
        self.irq_line = Some(line);
        self.update_irq();
        self
    }

    pub fn interrupt_pending(&self) -> bool {
        (self.usbsts_w1c & self.usbintr & 0x3f) != 0
    }

    /// Also run every tick, so a change of `COMMAND.INTX_DISABLE` takes effect.
    pub(crate) fn update_irq(&self) {
        femu_pci::update_intx_line(
            self.irq_line.as_ref(),
            self.interrupt_pending(),
            self.pci.header.command.get(),
        );
    }

    pub fn violations(&self) -> &[Violation] {
        &self.violations
    }

    pub fn take_violations(&mut self) -> Vec<Violation> {
        let mut out = std::mem::take(&mut self.violations);
        out.extend(self.dma.take_violations().into_iter().map(Violation::Dma));
        out
    }

    pub fn set_dma_bme_enabled(&mut self, enabled: bool) {
        self.dma.set_bme_enabled(enabled);
    }

    pub fn set_handoff_quiesced(&mut self, quiesced: bool) {
        self.dma.set_quiesced(quiesced);
    }

    pub fn check_quiesced(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if self.usbcmd & 1 != 0 {
            errs.push("EHCI USBCMD.RS is still set after handoff".into());
        }
        if self.usbcmd & (1 << 4) != 0 {
            errs.push("EHCI USBCMD.PSE is still set after handoff".into());
        }
        if self.usbcmd & (1 << 5) != 0 {
            errs.push("EHCI USBCMD.ASE is still set after handoff".into());
        }
        if self.usbintr & 0x3f != 0 {
            errs.push(format!(
                "EHCI USBINTR={:#x} still has enabled interrupts after handoff",
                self.usbintr
            ));
        }
        if self.usbsts_w1c & 0x3f != 0 {
            errs.push(format!(
                "EHCI USBSTS={:#x} still has latched W1C status bits after handoff",
                self.usbsts_w1c
            ));
        }
        for v in self.violations() {
            errs.push(v.to_string());
        }
        for v in self.dma.violations() {
            errs.push(format!("EHCI {v}"));
        }
        if errs.is_empty() { Ok(()) } else { Err(errs) }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        let mut earliest = self.bus.borrow().next_event_ns();
        if self.usbcmd & 1 != 0 && self.usbcmd & (1 << 4) != 0 {
            let next_frame = self.last_frame_ns.saturating_add(FRAME_NS);
            earliest = Some(earliest.map_or(next_frame, |cur| cur.min(next_frame)));
        }
        earliest
    }

    fn hcsparams(&self) -> u32 {
        u32::from(self.config.num_ports)
            | (u32::from(self.config.port_power_control) << 4)
            | (u32::from(self.config.ports_per_companion) << 8)
            | (u32::from(self.config.companions) << 12)
            | (u32::from(self.config.debug_port) << 20)
    }

    fn hccparams(&self) -> u32 {
        u32::from(self.config.ac64) | (1 << 1)
    }

    fn usbsts(&self) -> u32 {
        let running = self.usbcmd & 1 != 0;
        let halted = u32::from(!running) << 12;
        let pss = u32::from(running && (self.usbcmd & (1 << 4) != 0)) << 14;
        let ass = u32::from(running && (self.usbcmd & (1 << 5) != 0)) << 15;
        (self.usbsts_w1c & 0x3f) | halted | pss | ass
    }

    fn read_portsc(&self, index: usize) -> u32 {
        let bus = self.bus.borrow();
        let Some(port) = bus.ports.get(index) else {
            return 0;
        };
        if port.owner != PortOwner::Ehci {
            return (1 << 13) | (u32::from(port.is_powered()) << 12);
        }
        let mut val = 0u32;
        if port.is_connected() {
            val |= 1 << 0;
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
            val |= 1 << 8;
        }
        if let Some(dev) = port.device.as_ref()
            && port.is_powered()
            && !port.is_enabled()
            && !port.is_resetting()
        {
            match dev.speed() {
                UsbSpeed::Low => val |= 1 << 10,
                UsbSpeed::Full | UsbSpeed::High | UsbSpeed::Super => val |= 2 << 10,
            }
        }
        if port.is_powered() {
            val |= 1 << 12;
        }
        val
    }

    fn write_portsc(&mut self, index: usize, value: u32) {
        let companion = self.companion_for_port(index);
        let mut bus = self.bus.borrow_mut();
        let Some(port) = bus.ports.get_mut(index) else {
            return;
        };
        if port.owner != PortOwner::Ehci {
            return;
        }
        if value & (1 << 1) != 0 {
            port.connect_change = false;
        }
        if value & (1 << 3) != 0 {
            port.enable_change = false;
        }
        if value & (1 << 13) != 0 {
            // Release port to companion OHCI/UHCI.
            bus.set_owner(index, companion);
            return;
        }
        if self.config.port_power_control {
            port.set_power(value & (1 << 12) != 0);
        }
        if value & (1 << 2) == 0 {
            port.disable();
        }
        let pr = value & (1 << 8) != 0;
        if pr {
            if !port.is_powered() && self.config.port_power_control {
                self.violations.push(Violation::EhciResetUnpoweredPort {
                    port: index as u8 + 1,
                });
            }
            port.start_reset(None);
        } else if port.is_resetting() {
            let is_high = port
                .device
                .as_ref()
                .is_some_and(|d| d.speed() == UsbSpeed::High);
            port.finish_reset(is_high);
        }
    }

    fn hcreset(&mut self) {
        self.usbcmd = 0x0008_0000;
        self.usbsts_w1c = 0;
        self.usbintr = 0;
        self.frindex = 0;
        self.ctrldssegment = 0;
        self.periodiclistbase = 0;
        self.asynclistaddr = 0;
        self.configflag = 0;
        self.pipes.clear();
        self.update_irq();
        let num = usize::from(self.config.num_ports);
        let has_companions = self.config.companions > 0;
        let ppc = self.config.port_power_control;
        let mut bus = self.bus.borrow_mut();
        for i in 0..num {
            if has_companions {
                let comp = self.companion_for_port(i);
                if bus.ports.get(i).is_some_and(|p| p.owner == PortOwner::Ehci) {
                    bus.set_owner(i, comp);
                }
            }
            if let Some(port) = bus.ports.get_mut(i)
                && port.owner == PortOwner::Ehci
            {
                if ppc {
                    port.set_power(false);
                } else {
                    port.disable();
                }
            }
        }
    }

    pub fn process(&mut self, ram: &mut Ram) {
        let now = self.clock.now();
        self.bus.borrow_mut().tick(now);

        if self.usbcmd & 1 == 0 {
            return;
        }

        if now >= self.last_frame_ns + MICROFRAME_NS {
            let steps = ((now - self.last_frame_ns) / MICROFRAME_NS) as u32;
            self.last_frame_ns += u64::from(steps) * MICROFRAME_NS;
            self.frindex = self.frindex.wrapping_add(steps) & 0x3fff;
        }

        if self.usbcmd & (1 << 5) != 0 && (self.asynclistaddr & !0x1f) != 0 {
            self.process_async_schedule(ram);
        }

        if self.usbcmd & (1 << 6) != 0 {
            self.usbcmd &= !(1 << 6);
            self.usbsts_w1c |= 1 << 5; // IAA
        }

        if self.usbcmd & (1 << 4) != 0 && (self.periodiclistbase & !0xfff) != 0 {
            self.process_periodic_schedule(ram);
        }
    }

    fn seg_addr(&self, lo: u32) -> u64 {
        if self.config.ac64 {
            (u64::from(self.ctrldssegment) << 32) | u64::from(lo)
        } else {
            u64::from(lo)
        }
    }

    fn process_async_schedule(&mut self, ram: &mut Ram) {
        let start = self.seg_addr(self.asynclistaddr & !0x1f);
        let mut qh_addr = start;
        for _ in 0..64 {
            let Some(next_link) = self.dma.read_u32(ram, "ehci_qh_link", qh_addr, 32) else {
                break;
            };
            self.execute_qh(ram, qh_addr, false);
            if next_link & 1 != 0 {
                self.violations
                    .push(Violation::EhciAsyncNotCircular { qh_addr });
                break;
            }
            let next = self.seg_addr(next_link & !0x1f);
            if next == start || next == 0 {
                break;
            }
            qh_addr = next;
        }
    }

    fn process_periodic_schedule(&mut self, ram: &mut Ram) {
        let fls = (self.usbcmd >> 2) & 3;
        let list_len = match fls {
            1 => 512u32,
            2 => 256u32,
            _ => 1024u32,
        };
        let frame = (self.frindex >> 3) % list_len;
        let entry_addr = self.seg_addr(self.periodiclistbase & !0xfff) + u64::from(frame) * 4;
        let Some(mut link) = self.dma.read_u32(ram, "ehci_frame_list", entry_addr, 4) else {
            return;
        };
        for _ in 0..32 {
            if link & 1 != 0 {
                break;
            }
            let typ = (link >> 1) & 3;
            let qh_addr = self.seg_addr(link & !0x1f);
            if typ != 1 || qh_addr == 0 {
                break;
            }
            let Some(next_link) = self.dma.read_u32(ram, "ehci_pqh_link", qh_addr, 32) else {
                break;
            };
            self.execute_qh(ram, qh_addr, true);
            link = next_link;
        }
    }

    fn execute_qh(&mut self, ram: &mut Ram, qh_addr: u64, periodic: bool) {
        let Some(ep_chars) = self.dma.read_u32(ram, "ehci_qh_chars", qh_addr + 4, 4) else {
            return;
        };
        let Some(ep_caps) = self.dma.read_u32(ram, "ehci_qh_caps", qh_addr + 8, 4) else {
            return;
        };
        let Some(mut overlay_next) = self.dma.read_u32(ram, "ehci_qh_next", qh_addr + 16, 4) else {
            return;
        };
        let Some(mut overlay_token) = self.dma.read_u32(ram, "ehci_qh_token", qh_addr + 24, 4)
        else {
            return;
        };

        // EHCI 1.0 §4.10.3: never resume a halted QH until software clears Halted.
        if overlay_token & 0x40 != 0 {
            return;
        }

        let has_active_overlay = overlay_token & 0x80 != 0;
        let mut qtd_addr = if has_active_overlay {
            let cur = self
                .dma
                .read_u32(ram, "ehci_qh_cur", qh_addr + 12, 4)
                .unwrap_or(0);
            if cur & !0x1f != 0 {
                u64::from(cur & !0x1f)
            } else if overlay_next & 1 == 0 {
                u64::from(overlay_next & !0x1f)
            } else {
                return;
            }
        } else if overlay_next & 1 == 0 {
            u64::from(overlay_next & !0x1f)
        } else {
            return;
        };

        let Some(first_token) = self.dma.read_u32(ram, "ehci_qtd_token", qtd_addr + 8, 4) else {
            return;
        };
        if first_token & 0x80 == 0 {
            return;
        }

        let dev_addr = (ep_chars & 0x7f) as u8;
        let endpoint = ((ep_chars >> 8) & 0x0f) as u8;
        let eps = (ep_chars >> 12) & 3;
        let rl = ((ep_chars >> 28) & 0x0f) as u8;
        let s_mask = (ep_caps & 0xff) as u8;
        let c_mask = ((ep_caps >> 8) & 0xff) as u8;
        let hub_addr = ((ep_caps >> 16) & 0x7f) as u8;
        let port_num = ((ep_caps >> 23) & 0x7f) as u8;
        let is_split = eps == 0 || eps == 1;

        if is_split
            && let Some((expected_hub, expected_port)) = self
                .bus
                .borrow()
                .split_parent_for_owner(PortOwner::Ehci, dev_addr)
            && (hub_addr != expected_hub || port_num != expected_port)
        {
            self.violations.push(Violation::EhciSplitWrongHubOrPort {
                qh_addr,
                dev_addr,
                expected_hub,
                expected_port,
                actual_hub: hub_addr,
                actual_port: port_num,
            });
        }

        if periodic {
            if rl != 0 {
                self.violations
                    .push(Violation::EhciPeriodicNonZeroRl { qh_addr, rl });
            }
            if s_mask == 0 {
                self.violations
                    .push(Violation::EhciPeriodicZeroSMask { qh_addr });
            }
            if is_split && (c_mask == 0 || hub_addr == 0 || port_num == 0) {
                self.violations.push(Violation::EhciPeriodicSplitInvalid {
                    qh_addr,
                    c_mask,
                    hub_addr,
                    port_num,
                });
            }
        } else {
            if s_mask != 0 {
                self.violations
                    .push(Violation::EhciAsyncNonZeroSMask { qh_addr, s_mask });
            }
            if is_split && (hub_addr == 0 || port_num == 0) {
                self.violations.push(Violation::EhciAsyncSplitMissingHub {
                    qh_addr,
                    hub_addr,
                    port_num,
                });
            }
        }

        for _ in 0..32 {
            let Some(next_qtd) = self.dma.read_u32(ram, "ehci_qtd", qtd_addr, 32) else {
                break;
            };
            let Some(alt_next_qtd) = self.dma.read_u32(ram, "ehci_qtd_alt", qtd_addr + 4, 4) else {
                break;
            };
            let Some(token) = self.dma.read_u32(ram, "ehci_qtd_tok", qtd_addr + 8, 4) else {
                break;
            };
            if token & 0x80 == 0 {
                break;
            }

            let pid = (token >> 8) & 3;
            let total_bytes = ((token >> 16) & 0x7fff) as usize;
            let ioc = token & (1 << 15) != 0;

            let mut bufs = [0u64; 5];
            for (i, slot) in bufs.iter_mut().enumerate() {
                let Some(lo) =
                    self.dma
                        .read_u32(ram, "ehci_qtd_buf", qtd_addr + 12 + (i as u64) * 4, 4)
                else {
                    return;
                };
                let hi = if self.config.ac64 {
                    match self.dma.read_u32(
                        ram,
                        "ehci_qtd_buf_hi",
                        qtd_addr + 32 + (i as u64) * 4,
                        4,
                    ) {
                        Some(v) => v,
                        None => return,
                    }
                } else {
                    0
                };
                *slot = (u64::from(hi) << 32) | u64::from(lo);
            }

            let result = self.dispatch_qtd(ram, dev_addr, endpoint, pid, total_bytes, &bufs);

            match result {
                TransferResult::Nak => break,
                TransferResult::Done(data) => {
                    let (copied, short) = if pid == 1 {
                        let c = data.len().min(total_bytes);
                        if c > 0 && !self.write_qtd_buffer(ram, &bufs, &data[..c]) {
                            let new_token =
                                (token & !QTD_STS_CLEAR_MASK) | QTD_STS_HALT | QTD_STS_XACT_ERR;
                            self.dma
                                .write_u32(ram, "ehci_qtd_err", qtd_addr + 8, 4, new_token);
                            self.usbsts_w1c |= USBSTS_USBERRINT;
                            break;
                        }
                        (c, c < total_bytes)
                    } else {
                        (total_bytes, false)
                    };
                    let remaining = (total_bytes - copied) as u32;
                    let new_token = ((token & !(0x7fff << 16)) & !0xff) | (remaining << 16);
                    self.dma
                        .write_u32(ram, "ehci_qtd_wb", qtd_addr + 8, 4, new_token);
                    let advance_link = if short && (alt_next_qtd & 1 == 0) {
                        alt_next_qtd
                    } else {
                        next_qtd
                    };
                    overlay_token = new_token;
                    overlay_next = advance_link;
                    self.dma
                        .write_u32(ram, "ehci_qh_cur_wb", qh_addr + 12, 4, qtd_addr as u32);
                    self.dma
                        .write_u32(ram, "ehci_qh_next_wb", qh_addr + 16, 4, overlay_next);
                    self.dma
                        .write_u32(ram, "ehci_qh_tok_wb", qh_addr + 24, 4, overlay_token);
                    if ioc {
                        self.usbsts_w1c |= 1 << 0;
                    }
                    if advance_link & 1 != 0 {
                        break;
                    }
                    qtd_addr = u64::from(advance_link & !0x1f);
                }
                TransferResult::Stall
                | TransferResult::Babble
                | TransferResult::TransactionError => {
                    let err_bits = match result {
                        TransferResult::Stall => 0x40,
                        TransferResult::Babble => 0x40 | 0x10,
                        _ => 0x40 | 0x08,
                    };
                    let new_token = (token & !0xff) | err_bits;
                    self.dma
                        .write_u32(ram, "ehci_qtd_err", qtd_addr + 8, 4, new_token);
                    self.dma
                        .write_u32(ram, "ehci_qh_cur_wb", qh_addr + 12, 4, qtd_addr as u32);
                    self.dma
                        .write_u32(ram, "ehci_qh_tok_wb", qh_addr + 24, 4, new_token);
                    self.usbsts_w1c |= 1 << 1;
                    break;
                }
            }
        }
    }

    fn dispatch_qtd(
        &mut self,
        ram: &mut Ram,
        dev_addr: u8,
        endpoint: u8,
        pid: u32,
        total_bytes: usize,
        bufs: &[u64; 5],
    ) -> TransferResult {
        if endpoint == 0 && pid == 2 {
            let mut raw = [0u8; 8];
            if !self.read_qtd_buffer(ram, bufs, &mut raw) {
                return TransferResult::TransactionError;
            }
            let Some(setup) = SetupPacket::from_bytes(&raw) else {
                return TransferResult::TransactionError;
            };
            return self.pipes.entry(dev_addr).or_default().on_setup(setup);
        }

        let out_buf = if pid == 0 && total_bytes > 0 {
            let mut out = vec![0u8; total_bytes];
            if !self.read_qtd_buffer(ram, bufs, &mut out) {
                return TransferResult::TransactionError;
            }
            out
        } else {
            Vec::new()
        };

        let mut bus = self.bus.borrow_mut();
        let dev = match bus.find_by_address_for_owner_mut(PortOwner::Ehci, dev_addr) {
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
                1 => pipe.on_in(dev, total_bytes),
                0 => pipe.on_out(dev, &out_buf),
                _ => TransferResult::TransactionError,
            }
        } else {
            match pid {
                1 => dev.transfer_in(endpoint, total_bytes),
                0 => dev.transfer_out(endpoint, &out_buf),
                _ => TransferResult::TransactionError,
            }
        }
    }

    fn read_qtd_buffer(&mut self, ram: &mut Ram, bufs: &[u64; 5], out: &mut [u8]) -> bool {
        let mut done = 0;
        let mut page_idx = 0;
        let mut offset_in_page = (bufs[0] & 0xfff) as usize;
        while done < out.len() && page_idx < 5 {
            let page_base = bufs[page_idx] & !0xfff;
            let chunk = (0x1000 - offset_in_page).min(out.len() - done);
            if !self.dma.read_bytes(
                ram,
                "ehci_data_out",
                page_base + offset_in_page as u64,
                1,
                &mut out[done..done + chunk],
            ) {
                return false;
            }
            done += chunk;
            page_idx += 1;
            offset_in_page = 0;
        }
        done == out.len()
    }

    fn write_qtd_buffer(&mut self, ram: &mut Ram, bufs: &[u64; 5], data: &[u8]) -> bool {
        let mut done = 0;
        let mut page_idx = 0;
        let mut offset_in_page = (bufs[0] & 0xfff) as usize;
        while done < data.len() && page_idx < 5 {
            let page_base = bufs[page_idx] & !0xfff;
            let chunk = (0x1000 - offset_in_page).min(data.len() - done);
            if !self.dma.write_bytes(
                ram,
                "ehci_data_in",
                page_base + offset_in_page as u64,
                1,
                &data[done..done + chunk],
            ) {
                return false;
            }
            done += chunk;
            page_idx += 1;
            offset_in_page = 0;
        }
        done == data.len()
    }
}

impl Device for EhciController {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let reg_off = offset & !3;
        let shift = (offset & 3) * 8;
        let val: u32 = match reg_off {
            0x00 => 0x0100_0020,
            0x04 => self.hcsparams(),
            0x08 => self.hccparams(),
            0x20 => self.usbcmd,
            0x24 => self.usbsts(),
            0x28 => self.usbintr,
            0x2c => self.frindex,
            0x30 => self.ctrldssegment,
            0x34 => self.periodiclistbase,
            0x38 => self.asynclistaddr,
            0x60 => self.configflag,
            off if (0x64..0x64 + u64::from(self.config.num_ports) * 4).contains(&off) => {
                self.read_portsc(((off - 0x64) / 4) as usize)
            }
            _ => 0,
        };
        (u64::from(val) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let val = value as u32;
        match offset {
            0x20 => {
                if val & 2 != 0 {
                    if self.usbcmd & 1 != 0 {
                        self.violations.push(Violation::EhciHcresetWhileRunning);
                    }
                    self.hcreset();
                } else {
                    self.usbcmd = val;
                }
            }
            0x24 => {
                self.usbsts_w1c &= !(val & 0x3f);
                self.update_irq();
            }
            0x28 => {
                self.usbintr = val & 0x3f;
                self.update_irq();
            }
            0x2c => self.frindex = val & 0x3fff,
            0x30 => self.ctrldssegment = val,
            0x34 => self.periodiclistbase = val & !0xfff,
            0x38 => self.asynclistaddr = val & !0x1f,
            0x60 => {
                let prev = self.configflag & 1;
                self.configflag = val & 1;
                if prev == 0 && self.configflag == 1 {
                    let mut bus = self.bus.borrow_mut();
                    for i in 0..usize::from(self.config.num_ports) {
                        if bus
                            .ports
                            .get(i)
                            .is_some_and(|p| matches!(p.owner, PortOwner::Companion(_)))
                        {
                            bus.set_owner(i, PortOwner::Ehci);
                        }
                    }
                }
            }
            off if (0x64..0x64 + u64::from(self.config.num_ports) * 4).contains(&off) => {
                self.write_portsc(((off - 0x64) / 4) as usize, val);
            }
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.hcreset();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn intx_line_tracks_usbsts_usbintr_cmd_disable_and_reset() {
        let irq = Line::new();
        let mut ehci =
            EhciController::new(EhciConfig::intel_pch(6), Clock::new()).with_irq_line(irq.clone());
        assert!(!irq.level());

        ehci.write(0x28, Width::B4, 0x01); // USBINT enable
        ehci.usbsts_w1c |= 0x01;
        ehci.update_irq();
        assert!(irq.level());

        // The controller is stopped, so only the tick itself can notice.
        ehci.pci
            .write(0x04, Width::B2, u64::from(femu_pci::CMD_INTX_DISABLE));
        crate::chipset::tick(&mut ehci);
        assert!(!irq.level());
        ehci.pci.write(0x04, Width::B2, 0);
        crate::chipset::tick(&mut ehci);
        assert!(irq.level());

        // W1C clears USBSTS.USBINT.
        ehci.write(0x24, Width::B4, 0x01);
        assert!(!irq.level());

        // HCRESET drops a latched interrupt line.
        ehci.usbsts_w1c |= 0x01;
        ehci.update_irq();
        assert!(irq.level());
        ehci.write(0x20, Width::B4, 0x02);
        assert!(!irq.level());
    }
}
