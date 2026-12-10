//! Strict EHCI (USB 2.0) host controller model with DMA and spec checks.

use std::fmt;

use femu_bus::{Clock, Device, DmaBus, DmaConfig, DmaViolation, Ram, Width};
use femu_pci::{Function, Identity};

use crate::bus::{SetupPacket, TransferResult, UsbBus, UsbSpeed};

/// EHCI MMIO register window size (1 KiB BAR 0).
pub const EHCI_MMIO_LEN: u64 = 0x400;

/// Spec violations caught by the strict EHCI model.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EhciViolation {
    Dma(DmaViolation),
    /// EHCI 1.0 §3.6.2: S-Mask must be zero for Queue Heads in the Async Schedule.
    AsyncQhNonZeroSMask {
        qh_addr: u64,
        s_mask: u8,
    },
    /// EHCI 1.0 §3.6.2: Split-transaction Async QH for LS/FS device missing Hub Addr or Port.
    AsyncSplitMissingHub {
        qh_addr: u64,
        hub_addr: u8,
        port_num: u8,
    },
    /// EHCI 1.0 §3.6.2: RL (NAK Count Reload) must be 0 in the Periodic Schedule.
    PeriodicQhNonZeroRl {
        qh_addr: u64,
        rl: u8,
    },
    /// EHCI 1.0 §3.6.2: Periodic QH must have a non-zero S-Mask.
    PeriodicQhZeroSMask {
        qh_addr: u64,
    },
    /// EHCI 1.0 §3.6.2: Split-transaction Periodic QH missing C-Mask, Hub Addr, or Port.
    PeriodicSplitInvalid {
        qh_addr: u64,
        c_mask: u8,
        hub_addr: u8,
        port_num: u8,
    },
    /// Transfer attempted on a root port that is not powered (PPC=1 and PP=0).
    ResetUnpoweredPort {
        port: u8,
    },
}

impl fmt::Display for EhciViolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Dma(v) => write!(f, "EHCI {v}"),
            Self::AsyncQhNonZeroSMask { qh_addr, s_mask } => write!(
                f,
                "EHCI async QH {qh_addr:#x} has non-zero S-Mask {s_mask:#x} (spec §3.6.2)"
            ),
            Self::AsyncSplitMissingHub {
                qh_addr,
                hub_addr,
                port_num,
            } => write!(
                f,
                "EHCI async split QH {qh_addr:#x} missing hub/port (hub={hub_addr}, port={port_num})"
            ),
            Self::PeriodicQhNonZeroRl { qh_addr, rl } => write!(
                f,
                "EHCI periodic QH {qh_addr:#x} has non-zero RL={rl} (spec §3.6.2)"
            ),
            Self::PeriodicQhZeroSMask { qh_addr } => write!(
                f,
                "EHCI periodic QH {qh_addr:#x} has S-Mask=0 (spec §3.6.2)"
            ),
            Self::PeriodicSplitInvalid {
                qh_addr,
                c_mask,
                hub_addr,
                port_num,
            } => write!(
                f,
                "EHCI periodic split QH {qh_addr:#x} invalid (c_mask={c_mask:#x}, hub={hub_addr}, port={port_num})"
            ),
            Self::ResetUnpoweredPort { port } => {
                write!(f, "EHCI port {port} reset attempted while PP=0 (PPC=1)")
            }
        }
    }
}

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
    /// Intel 6/7-series PCH EHCI (e.g. ThinkPad X220: PPC=1, 32-bit DMA, debug port 1).
    pub fn intel_pch(num_ports: u8, companions: u8) -> Self {
        Self {
            num_ports,
            companions,
            ports_per_companion: 2,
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

/// Strict EHCI host controller attached to a [`UsbBus`].
pub struct EhciController {
    pub pci: Function,
    pub bus: UsbBus,
    config: EhciConfig,
    clock: Clock,
    dma: DmaBus,
    violations: Vec<EhciViolation>,

    // Operational registers
    usbcmd: u32,
    usbsts_w1c: u32,
    usbintr: u32,
    frindex: u32,
    ctrldssegment: u32,
    periodiclistbase: u32,
    asynclistaddr: u32,
    configflag: u32,
    port_reset_written: Vec<bool>,

    // Pending SETUP packet per (dev_addr, ep) for multi-qTD control transfers.
    pending_setup: Option<(u8, u8, SetupPacket)>,
    last_frame_ns: u64,
}

impl EhciController {
    pub fn new(config: EhciConfig, clock: Clock) -> Self {
        assert!((1..=15).contains(&config.num_ports));
        let mut pci = Function::new(config.pci_identity);
        pci.header.set_mmio_bar(0, EHCI_MMIO_LEN as u32);
        let dma = DmaBus::new(if config.ac64 {
            DmaConfig::BIT64
        } else {
            DmaConfig::BIT32
        });
        let initially_powered = !config.port_power_control;
        let mut bus = UsbBus::new(usize::from(config.num_ports), initially_powered);
        for port in &mut bus.ports {
            port.companion_owner = true;
        }
        let port_reset_written = vec![false; usize::from(config.num_ports)];
        Self {
            pci,
            bus,
            config,
            clock,
            dma,
            violations: Vec::new(),
            usbcmd: 0x0008_0000,
            usbsts_w1c: 0,
            usbintr: 0,
            frindex: 0,
            ctrldssegment: 0,
            periodiclistbase: 0,
            asynclistaddr: 0,
            configflag: 0,
            port_reset_written,
            pending_setup: None,
            last_frame_ns: 0,
        }
    }

    pub fn violations(&self) -> &[EhciViolation] {
        &self.violations
    }

    pub fn take_violations(&mut self) -> Vec<EhciViolation> {
        let mut out = std::mem::take(&mut self.violations);
        out.extend(self.dma.take_violations().into_iter().map(EhciViolation::Dma));
        out
    }

    /// Marks the controller as handed off to the OS; any further DMA triggers a violation.
    pub fn set_handoff_quiesced(&mut self, quiesced: bool) {
        self.dma.set_quiesced(quiesced);
    }

    /// Verifies EHCI OS-handoff quiesce invariants.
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
        self.bus.next_event_ns()
    }

    fn hcsparams(&self) -> u32 {
        u32::from(self.config.num_ports)
            | (u32::from(self.config.port_power_control) << 4)
            | (u32::from(self.config.ports_per_companion) << 8)
            | (u32::from(self.config.companions) << 12)
            | (u32::from(self.config.debug_port) << 20)
    }

    fn hccparams(&self) -> u32 {
        u32::from(self.config.ac64) | (1 << 1) | (0x68 << 8)
    }

    fn usbsts(&self) -> u32 {
        let running = self.usbcmd & 1 != 0;
        let halted = u32::from(!running) << 12;
        let pss = u32::from(running && (self.usbcmd & (1 << 4) != 0)) << 14;
        let ass = u32::from(running && (self.usbcmd & (1 << 5) != 0)) << 15;
        (self.usbsts_w1c & 0x3f) | halted | pss | ass
    }

    fn read_portsc(&self, index: usize) -> u32 {
        let Some(port) = self.bus.ports.get(index) else {
            return 0;
        };
        if port.companion_owner {
            // Owned by companion controller: EHCI sees PO=1 and PP state only.
            return (1 << 13) | (u32::from(port.powered) << 12);
        }
        let mut val = 0u32;
        if port.connected() {
            val |= 1 << 0; // CCS
        }
        if port.connect_change {
            val |= 1 << 1; // CSC
        }
        if port.enabled {
            val |= 1 << 2; // PE
        }
        if port.enable_change {
            val |= 1 << 3; // PEC
        }
        if port.resetting {
            val |= 1 << 8; // PR
        }
        if let Some(dev) = port.device.as_ref()
            && port.powered
            && !port.enabled
            && !port.resetting
        {
            // Line Status (bits 11:10): K-state (01b) for Low-Speed, J-state (10b) for FS/HS.
            match dev.speed() {
                UsbSpeed::Low => val |= 1 << 10,
                UsbSpeed::Full | UsbSpeed::High | UsbSpeed::Super => val |= 2 << 10,
            }
        }
        if port.powered {
            val |= 1 << 12; // PP
        }
        val
    }

    fn write_portsc(&mut self, index: usize, value: u32) {
        let Some(port) = self.bus.ports.get_mut(index) else {
            return;
        };
        // W1C change bits
        if value & (1 << 1) != 0 {
            port.connect_change = false;
        }
        if value & (1 << 3) != 0 {
            port.enable_change = false;
        }
        // Port Owner (PO): firmware can release a port to a companion by writing PO=1.
        if value & (1 << 13) != 0 {
            port.companion_owner = true;
            port.enabled = false;
            port.resetting = false;
            return;
        }
        if port.companion_owner {
            return;
        }
        // Port Power (PP)
        if self.config.port_power_control {
            port.set_power(value & (1 << 12) != 0);
        }
        // Port Enable: firmware may clear PE by writing 0, cannot directly set PE=1.
        if value & (1 << 2) == 0 {
            port.enabled = false;
        }
        // Port Reset (PR)
        let pr = value & (1 << 8) != 0;
        if pr {
            if !port.powered && self.config.port_power_control {
                self.violations
                    .push(EhciViolation::ResetUnpoweredPort { port: index as u8 + 1 });
            }
            port.resetting = true;
            port.enabled = false;
            self.port_reset_written[index] = true;
        } else if self.port_reset_written[index] {
            self.port_reset_written[index] = false;
            port.resetting = false;
            if port.powered
                && let Some(dev) = port.device.as_mut()
            {
                dev.reset();
                // EHCI 1.0 §2.3.9: only High-Speed devices chirp and enable on EHCI.
                port.enabled = dev.speed() == UsbSpeed::High;
            }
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
        self.pending_setup = None;
        for (i, port) in self.bus.ports.iter_mut().enumerate() {
            port.companion_owner = true;
            if self.config.port_power_control {
                port.set_power(false);
            } else {
                port.enabled = false;
                port.resetting = false;
            }
            self.port_reset_written[i] = false;
        }
    }

    /// Advances USB bus timers and executes active EHCI Async and Periodic schedules.
    pub fn process(&mut self, ram: &mut Ram) {
        let now = self.clock.now();
        self.bus.tick(now);

        if self.usbcmd & 1 == 0 {
            return;
        }

        // Advance FRINDEX by 1 microframe per 125 us.
        if now >= self.last_frame_ns + 125_000 {
            let steps = ((now - self.last_frame_ns) / 125_000) as u32;
            self.last_frame_ns += u64::from(steps) * 125_000;
            self.frindex = self.frindex.wrapping_add(steps) & 0x3fff;
        }

        // Process Asynchronous Schedule.
        if self.usbcmd & (1 << 5) != 0 && (self.asynclistaddr & !0x1f) != 0 {
            self.process_async_schedule(ram);
        }

        // Process Interrupt on Async Advance Doorbell (IAAD).
        if self.usbcmd & (1 << 6) != 0 {
            self.usbcmd &= !(1 << 6);
            self.usbsts_w1c |= 1 << 5; // IAA
        }

        // Process Periodic Schedule.
        if self.usbcmd & (1 << 4) != 0 && (self.periodiclistbase & !0xfff) != 0 {
            self.process_periodic_schedule(ram);
        }
    }

    fn process_async_schedule(&mut self, ram: &mut Ram) {
        let start = u64::from(self.asynclistaddr & !0x1f);
        let mut qh_addr = start;
        for _ in 0..64 {
            let Some(next_link) = self.dma.read_u32(ram, "ehci_qh_link", qh_addr, 32) else {
                break;
            };
            self.execute_qh(ram, qh_addr, false);
            if next_link & 1 != 0 {
                break;
            }
            let next = u64::from(next_link & !0x1f);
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
        let entry_addr = u64::from(self.periodiclistbase & !0xfff) + u64::from(frame) * 4;
        let Some(mut link) = self.dma.read_u32(ram, "ehci_frame_list", entry_addr, 4) else {
            return;
        };
        for _ in 0..32 {
            if link & 1 != 0 {
                break;
            }
            // Only QH (typ == 1) supported for interrupt endpoints.
            let typ = (link >> 1) & 3;
            let qh_addr = u64::from(link & !0x1f);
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
        let Some(mut overlay_next) = self.dma.read_u32(ram, "ehci_qh_next", qh_addr + 16, 4)
        else {
            return;
        };
        let Some(mut overlay_token) = self.dma.read_u32(ram, "ehci_qh_token", qh_addr + 24, 4)
        else {
            return;
        };

        // Check if this QH actually has active work (either overlay active or next_qtd valid).
        let has_active_overlay = overlay_token & 0x80 != 0;
        let mut qtd_addr = if has_active_overlay {
            let cur = self.dma.read_u32(ram, "ehci_qh_cur", qh_addr + 12, 4).unwrap_or(0);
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

        // Peek first qTD token: if not active, nothing to execute on this QH.
        let Some(first_token) = self.dma.read_u32(ram, "ehci_qtd_token", qtd_addr + 8, 4) else {
            return;
        };
        if first_token & 0x80 == 0 {
            return;
        }

        // Strict EHCI 1.0 §3.6.2 QH field validation.
        let dev_addr = (ep_chars & 0x7f) as u8;
        let endpoint = ((ep_chars >> 8) & 0x0f) as u8;
        let eps = (ep_chars >> 12) & 3;
        let rl = ((ep_chars >> 28) & 0x0f) as u8;
        let s_mask = (ep_caps & 0xff) as u8;
        let c_mask = ((ep_caps >> 8) & 0xff) as u8;
        let hub_addr = ((ep_caps >> 16) & 0x7f) as u8;
        let port_num = ((ep_caps >> 23) & 0x7f) as u8;
        let is_split = eps == 0 || eps == 1; // Full or Low speed behind HS hub

        if periodic {
            if rl != 0 {
                self.violations
                    .push(EhciViolation::PeriodicQhNonZeroRl { qh_addr, rl });
            }
            if s_mask == 0 {
                self.violations
                    .push(EhciViolation::PeriodicQhZeroSMask { qh_addr });
            }
            if is_split && (c_mask == 0 || hub_addr == 0 || port_num == 0) {
                self.violations.push(EhciViolation::PeriodicSplitInvalid {
                    qh_addr,
                    c_mask,
                    hub_addr,
                    port_num,
                });
            }
        } else {
            if s_mask != 0 {
                self.violations
                    .push(EhciViolation::AsyncQhNonZeroSMask { qh_addr, s_mask });
            }
            if is_split && (hub_addr == 0 || port_num == 0) {
                self.violations.push(EhciViolation::AsyncSplitMissingHub {
                    qh_addr,
                    hub_addr,
                    port_num,
                });
            }
        }

        // Execute up to 32 chained qTDs on this QH.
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

            let pid = (token >> 8) & 3; // 0=OUT, 1=IN, 2=SETUP
            let total_bytes = ((token >> 16) & 0x7fff) as usize;
            let ioc = token & (1 << 15) != 0;

            let mut bufs = [0u64; 5];
            for (i, slot) in bufs.iter_mut().enumerate() {
                let lo = self
                    .dma
                    .read_u32(ram, "ehci_qtd_buf", qtd_addr + 12 + (i as u64) * 4, 4)
                    .unwrap_or(0);
                let hi = if self.config.ac64 {
                    self.dma
                        .read_u32(ram, "ehci_qtd_buf_hi", qtd_addr + 32 + (i as u64) * 4, 4)
                        .unwrap_or(0)
                } else {
                    0
                };
                *slot = (u64::from(hi) << 32) | u64::from(lo);
            }

            let result = self.dispatch_qtd(ram, dev_addr, endpoint, pid, total_bytes, &bufs);

            match result {
                TransferResult::Nak => {
                    // Leave ACTIVE set; retry on next frame/tick.
                    break;
                }
                TransferResult::Ack => {
                    let new_token = (token & !(0x7fff << 16)) & !0xff;
                    self.dma.write_u32(ram, "ehci_qtd_wb", qtd_addr + 8, 4, new_token);
                    overlay_token = new_token;
                    overlay_next = next_qtd;
                    self.dma.write_u32(ram, "ehci_qh_cur_wb", qh_addr + 12, 4, qtd_addr as u32);
                    self.dma.write_u32(ram, "ehci_qh_next_wb", qh_addr + 16, 4, overlay_next);
                    self.dma.write_u32(ram, "ehci_qh_tok_wb", qh_addr + 24, 4, overlay_token);
                    if ioc {
                        self.usbsts_w1c |= 1 << 0; // USBINT
                    }
                    if next_qtd & 1 != 0 {
                        break;
                    }
                    qtd_addr = u64::from(next_qtd & !0x1f);
                }
                TransferResult::Data(data) => {
                    let copied = data.len().min(total_bytes);
                    self.write_qtd_buffer(ram, &bufs, &data[..copied]);
                    let remaining = (total_bytes - copied) as u32;
                    let new_token = ((token & !(0x7fff << 16)) & !0xff) | (remaining << 16);
                    self.dma.write_u32(ram, "ehci_qtd_wb", qtd_addr + 8, 4, new_token);
                    let short = copied < total_bytes;
                    let advance_link = if short && (alt_next_qtd & 1 == 0) {
                        alt_next_qtd
                    } else {
                        next_qtd
                    };
                    overlay_token = new_token;
                    overlay_next = advance_link;
                    self.dma.write_u32(ram, "ehci_qh_cur_wb", qh_addr + 12, 4, qtd_addr as u32);
                    self.dma.write_u32(ram, "ehci_qh_next_wb", qh_addr + 16, 4, overlay_next);
                    self.dma.write_u32(ram, "ehci_qh_tok_wb", qh_addr + 24, 4, overlay_token);
                    if ioc {
                        self.usbsts_w1c |= 1 << 0; // USBINT
                    }
                    if advance_link & 1 != 0 {
                        break;
                    }
                    qtd_addr = u64::from(advance_link & !0x1f);
                }
                TransferResult::Stall | TransferResult::Babble | TransferResult::TransactionError => {
                    let err_bits = match result {
                        TransferResult::Stall => 0x40,            // Halted
                        TransferResult::Babble => 0x40 | 0x10,    // Halted | Babble
                        TransferResult::TransactionError => 0x40 | 0x08, // Halted | XactErr
                        _ => 0x40,
                    };
                    let new_token = (token & !0xff) | err_bits;
                    self.dma.write_u32(ram, "ehci_qtd_err", qtd_addr + 8, 4, new_token);
                    self.dma.write_u32(ram, "ehci_qh_cur_wb", qh_addr + 12, 4, qtd_addr as u32);
                    self.dma.write_u32(ram, "ehci_qh_tok_wb", qh_addr + 24, 4, new_token);
                    self.usbsts_w1c |= 1 << 1; // USBERRINT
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
        if endpoint == 0 {
            match pid {
                // SETUP
                2 => {
                    let mut raw = [0u8; 8];
                    self.read_qtd_buffer(ram, bufs, &mut raw);
                    let Some(setup) = SetupPacket::from_bytes(&raw) else {
                        return TransferResult::TransactionError;
                    };
                    self.pending_setup = Some((dev_addr, endpoint, setup));
                    TransferResult::Ack
                }
                // IN (Data IN or Status IN for OUT/no-data control transfer)
                1 => {
                    let Some((s_addr, s_ep, setup)) = self.pending_setup else {
                        return TransferResult::TransactionError;
                    };
                    if s_addr != dev_addr || s_ep != endpoint {
                        return TransferResult::TransactionError;
                    }
                    if total_bytes == 0 && !setup.is_in() {
                        // Status IN stage for no-data control transfer (e.g. SET_ADDRESS, SET_CONFIG).
                        self.pending_setup = None;
                        let Some(dev) = self.bus.find_by_address_mut(dev_addr) else {
                            return TransferResult::TransactionError;
                        };
                        return match dev.control(setup, &[]) {
                            TransferResult::Ack | TransferResult::Data(_) => {
                                TransferResult::Data(Vec::new())
                            }
                            other => other,
                        };
                    }
                    let Some(dev) = self.bus.find_by_address_mut(dev_addr) else {
                        return TransferResult::TransactionError;
                    };
                    dev.control(setup, &[])
                }
                // OUT (Data OUT or Status OUT for IN control transfer)
                0 => {
                    let Some((s_addr, s_ep, setup)) = self.pending_setup else {
                        return TransferResult::TransactionError;
                    };
                    if s_addr != dev_addr || s_ep != endpoint {
                        return TransferResult::TransactionError;
                    }
                    if total_bytes == 0 && setup.is_in() {
                        self.pending_setup = None;
                        return TransferResult::Ack;
                    }
                    let mut out = vec![0u8; total_bytes];
                    self.read_qtd_buffer(ram, bufs, &mut out);
                    let Some(dev) = self.bus.find_by_address_mut(dev_addr) else {
                        return TransferResult::TransactionError;
                    };
                    let res = dev.control(setup, &out);
                    self.pending_setup = None;
                    res
                }
                _ => TransferResult::TransactionError,
            }
        } else {
            match pid {
                1 => {
                    let Some(dev) = self.bus.find_by_address_mut(dev_addr) else {
                        return TransferResult::TransactionError;
                    };
                    dev.transfer_in(endpoint, total_bytes)
                }
                0 => {
                    let mut out = vec![0u8; total_bytes];
                    self.read_qtd_buffer(ram, bufs, &mut out);
                    let Some(dev) = self.bus.find_by_address_mut(dev_addr) else {
                        return TransferResult::TransactionError;
                    };
                    dev.transfer_out(endpoint, &out)
                }
                _ => TransferResult::TransactionError,
            }
        }
    }

    fn read_qtd_buffer(&mut self, ram: &mut Ram, bufs: &[u64; 5], out: &mut [u8]) {
        let mut done = 0;
        let mut page_idx = 0;
        let mut offset_in_page = (bufs[0] & 0xfff) as usize;
        while done < out.len() && page_idx < 5 {
            let page_base = bufs[page_idx] & !0xfff;
            let chunk = (0x1000 - offset_in_page).min(out.len() - done);
            self.dma.read_bytes(
                ram,
                "ehci_data_out",
                page_base + offset_in_page as u64,
                1,
                &mut out[done..done + chunk],
            );
            done += chunk;
            page_idx += 1;
            offset_in_page = 0;
        }
    }

    fn write_qtd_buffer(&mut self, ram: &mut Ram, bufs: &[u64; 5], data: &[u8]) {
        let mut done = 0;
        let mut page_idx = 0;
        let mut offset_in_page = (bufs[0] & 0xfff) as usize;
        while done < data.len() && page_idx < 5 {
            let page_base = bufs[page_idx] & !0xfff;
            let chunk = (0x1000 - offset_in_page).min(data.len() - done);
            self.dma.write_bytes(
                ram,
                "ehci_data_in",
                page_base + offset_in_page as u64,
                1,
                &data[done..done + chunk],
            );
            done += chunk;
            page_idx += 1;
            offset_in_page = 0;
        }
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
                    self.hcreset();
                } else {
                    self.usbcmd = val;
                }
            }
            0x24 => {
                self.usbsts_w1c &= !(val & 0x3f);
            }
            0x28 => {
                self.usbintr = val & 0x3f;
            }
            0x2c => {
                self.frindex = val & 0x3fff;
            }
            0x30 => {
                self.ctrldssegment = val;
            }
            0x34 => {
                self.periodiclistbase = val & !0xfff;
            }
            0x38 => {
                self.asynclistaddr = val & !0x1f;
            }
            0x60 => {
                let prev = self.configflag & 1;
                self.configflag = val & 1;
                if prev == 0 && self.configflag == 1 {
                    for port in &mut self.bus.ports {
                        port.companion_owner = false;
                        if port.connected() {
                            port.connect_change = true;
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

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset & !3 {
            0x00 => "caplength_hciversion".into(),
            0x04 => "hcsparams".into(),
            0x08 => "hccparams".into(),
            0x20 => "usbcmd".into(),
            0x24 => "usbsts".into(),
            0x28 => "usbintr".into(),
            0x2c => "frindex".into(),
            0x30 => "ctrldssegment".into(),
            0x34 => "periodiclistbase".into(),
            0x38 => "asynclistaddr".into(),
            0x60 => "configflag".into(),
            off if (0x64..0x64 + u64::from(self.config.num_ports) * 4).contains(&off) => {
                format!("portsc[{}]", (off - 0x64) / 4)
            }
            _ => return None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::PortPath;
    use crate::hid::{HidKeyboard, KeyboardProfile};
    use crate::hub::{Hub, HubKind};

    fn write_u32(ram: &mut Ram, addr: u64, val: u32) {
        ram.write(addr, Width::B4, u64::from(val));
    }

    #[test]
    fn ppc_requires_port_power_and_strict_mode_flags_illegal_async_smask() {
        let clock = Clock::new();
        let mut ehci = EhciController::new(EhciConfig::intel_pch(4, 2), clock);
        ehci.bus
            .attach(&PortPath::root(1), Box::new(Hub::new(HubKind::HighSpeedSingleTt, 4)))
            .unwrap();

        // Claim ports with CONFIGFLAG=1: port 1 is still unpowered (PPC=1 => CCS=0).
        ehci.write(0x60, Width::B4, 1);
        assert_eq!(ehci.read(0x64, Width::B4) & 1, 0);

        // Power on port 1 (PP=1): now CCS=1 and CSC=1.
        ehci.write(0x64, Width::B4, 1 << 12);
        assert_eq!(ehci.read(0x64, Width::B4) & 0x3, 0x3);

        // Reset port 1 (PR=1 then PR=0): HS hub enables (PE=1).
        ehci.write(0x64, Width::B4, (1 << 12) | (1 << 8));
        ehci.write(0x64, Width::B4, 1 << 12);
        assert_ne!(ehci.read(0x64, Width::B4) & (1 << 2), 0);

        // Build an Async QH with illegal non-zero S-Mask = 0x01 and an active SETUP qTD.
        let mut ram = Ram::new(8192);
        let qh = 0x1000u64;
        let qtd = 0x1100u64;
        write_u32(&mut ram, qh, (qh as u32) | 2); // horizontal link to self
        write_u32(&mut ram, qh + 4, (2 << 12) | (64 << 16)); // HS, addr 0, ep 0
        write_u32(&mut ram, qh + 8, (1 << 30) | 0x01); // illegal S-Mask=1 in Async!
        write_u32(&mut ram, qh + 16, qtd as u32);
        write_u32(&mut ram, qtd, 1); // terminate
        write_u32(&mut ram, qtd + 4, 1);
        write_u32(&mut ram, qtd + 8, 0x80 | (2 << 8) | (8 << 16)); // ACTIVE, SETUP, 8 bytes
        write_u32(&mut ram, qtd + 12, 0x1200);

        ehci.write(0x38, Width::B4, qh);
        ehci.write(0x20, Width::B4, (1 << 5) | 1); // ASE | RS
        ehci.process(&mut ram);

        let violations = ehci.take_violations();
        assert!(
            violations
                .iter()
                .any(|v| matches!(v, EhciViolation::AsyncQhNonZeroSMask { s_mask: 1, .. })),
            "expected AsyncQhNonZeroSMask, got {violations:?}"
        );
    }

    #[test]
    fn periodic_split_interrupt_in_reads_keyboard_behind_hs_hub() {
        let clock = Clock::new();
        let mut ehci = EhciController::new(EhciConfig::intel_pch(2, 0), clock.clone());
        let mut hub = Hub::new(HubKind::HighSpeedMultiTt, 4);
        let mut kbd = HidKeyboard::new(KeyboardProfile::default());
        kbd.push_key(0, 0x0b); // 'h'
        hub.port_mut(1).unwrap().attach(Box::new(kbd));
        ehci.bus.attach(&PortPath::root(1), Box::new(hub)).unwrap();

        // Power and reset root port 1 -> HS hub enabled at addr 0.
        ehci.write(0x60, Width::B4, 1);
        ehci.write(0x64, Width::B4, 1 << 12);
        ehci.write(0x64, Width::B4, (1 << 12) | (1 << 8));
        ehci.write(0x64, Width::B4, 1 << 12);

        // Give hub addr 2, power+reset child port 1, assign keyboard addr 3.
        let hub_dev = ehci.bus.find_by_address_mut(0).unwrap();
        hub_dev.set_address(2);
        let port1 = hub_dev.as_hub_mut().unwrap().port_mut(1).unwrap();
        port1.set_power(true);
        port1.finish_reset();
        port1.device.as_mut().unwrap().set_address(3);

        // Set up Periodic Frame List at 0x1000, Periodic QH at 0x2000, qTD at 0x2100, buf at 0x2200.
        let mut ram = Ram::new(0x4000);
        let frame_list = 0x1000u64;
        let qh = 0x2000u64;
        let qtd = 0x2100u64;
        let buf = 0x2200u64;
        for f in 0..1024u64 {
            write_u32(&mut ram, frame_list + f * 4, (qh as u32) | 2);
        }
        write_u32(&mut ram, qh, 1); // terminate
        // addr=3, ep=1, EPS=Low(1), MPS=8, RL=0
        write_u32(&mut ram, qh + 4, 3 | (1 << 8) | (1 << 12) | (8 << 16));
        // S-Mask=0x01, C-Mask=0x1c, HubAddr=2, PortNum=1, Mult=1
        write_u32(
            &mut ram,
            qh + 8,
            0x01 | (0x1c << 8) | (2 << 16) | (1 << 23) | (1 << 30),
        );
        write_u32(&mut ram, qh + 16, qtd as u32);
        write_u32(&mut ram, qtd, 1);
        write_u32(&mut ram, qtd + 4, 1);
        write_u32(&mut ram, qtd + 8, 0x80 | (1 << 8) | (8 << 16)); // ACTIVE, IN, 8 bytes
        write_u32(&mut ram, qtd + 12, buf as u32);

        ehci.write(0x34, Width::B4, frame_list);
        ehci.write(0x20, Width::B4, (1 << 4) | 1); // PSE | RS
        ehci.process(&mut ram);

        assert!(ehci.take_violations().is_empty());
        assert_eq!(ram.read(qtd + 8, Width::B4) & 0x80, 0); // retired
        assert_eq!(ram.read(buf + 2, Width::B1), 0x0b); // 'h' usage code

        // Handoff quiesce: stop schedule, clear USBINTR/USBSTS.
        ehci.write(0x20, Width::B4, 0);
        ehci.write(0x28, Width::B4, 0);
        ehci.write(0x24, Width::B4, 0x3f);
        ehci.set_handoff_quiesced(true);
        assert_eq!(ehci.check_quiesced(), Ok(()));
    }
}
