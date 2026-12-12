//! Polled Intel 700-series PF model for firmware boot. One PF, one VSI and
//! one paged-HMC queue pair. No VFs, offloads, interrupt delivery or ARQ events.
#![forbid(unsafe_code)]
mod admin;
mod queue;
use admin::Admin;
use femu_bus::{Device, DeviceViolation, DmaBus, Ram, Width};
use femu_net::WireBackend;
use femu_pci::{Bdf, EndpointViolation, Header, Identity, PciDma, PciEndpoint, QuiesceIssue};
use queue::{Hmc, Queue};
use std::{any::Any, fmt};

const BAR_SIZE: u32 = 0x400000;
type Result<T> = std::result::Result<T, &'static str>;

/// Persistent hardware conditions. `Stats::injected` distinguishes hitting
/// the requested failure from an unrelated earlier initialization failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Fault {
    #[default]
    None,
    FirmwareNotReady,
    PfReset,
    AdminTimeout,
    AdminError,
    MissingVsi,
    RejectMapping,
    InvalidHandle,
    NoFilterSpace,
    RejectPromisc,
    TxEnable,
    RxEnable,
    TxDisable,
    RxDisable,
    NoLink,
    /// Mark each inbound packet with RXE, retaining its original payload.
    RxError,
    /// Stop fetching LAN TX descriptors after the tail advances.
    TxStall,
}
#[derive(Default, Debug, Clone, Copy)]
pub struct Stats {
    pub commands: u64,
    pub tx: u64,
    pub rx: u64,
    pub resets: u64,
    pub injected: bool,
}
#[derive(Default)]
struct Pf {
    aq: Admin,
    hmc: Hmc,
    tx: Queue,
    rx: Queue,
    tx_allowed: bool,
    tx_ctl: u32,
    resetting: bool,
    irq: u32,
    causes: u32,
}
#[derive(Debug)]
struct Violation(&'static str);
impl fmt::Display for Violation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.0)
    }
}
impl DeviceViolation for Violation {
    fn as_any(&self) -> &dyn Any {
        self
    }
}

pub struct I40e {
    pci: Header,
    mac: [u8; 6],
    wire: Box<dyn WireBackend>,
    dma: DmaBus,
    pf: Pf,
    stats: Stats,
    fault: Fault,
    issues: Vec<Violation>,
    halted: bool,
}
impl I40e {
    /// Model the common PF interface used by X710, XL710, XXV710 and X722.
    /// Device IDs select PCI identity and advertised speed, not media emulation.
    pub fn new(device: u16, mac: [u8; 6], wire: Box<dyn WireBackend>) -> Self {
        let mut pci = Header::new(Identity {
            vendor: 0x8086,
            device,
            class: 0x020000,
            revision: 1,
            header_type: 0,
        });
        pci.set_mmio64_bar(0, BAR_SIZE, true);
        pci.write(0x10, Width::B4, 0xf0000000);
        Self {
            pci,
            mac,
            wire,
            dma: DmaBus::default(),
            pf: Pf::default(),
            stats: Stats::default(),
            fault: Fault::None,
            issues: Vec::new(),
            halted: false,
        }
    }
    pub fn with_fault(mut self, fault: Fault) -> Self {
        self.fault = fault;
        self
    }
    pub fn stats(&self) -> Stats {
        self.stats
    }
    fn inject(&mut self, fault: Fault) -> bool {
        let hit = self.fault == fault;
        self.stats.injected |= hit;
        hit
    }
    pub fn quiesced(&self) -> bool {
        self.pci.command.get() & 4 == 0
            && self.pf.aq.len & admin::ENABLE == 0
            && self.pf.tx.status() == 0
            && self.pf.rx.status() == 0
            && self.pf.hmc.segment & 1 == 0
            && self.pf.irq & 1 == 0
            && self.pf.causes == 0
    }
    fn process(&mut self, ram: &mut Ram) {
        if self.halted || self.pf.resetting {
            return;
        }
        if let Err(msg) = self.admin_tick(ram).and_then(|_| self.queue_tick(ram)) {
            self.halted = true;
            self.issues.push(Violation(msg));
        }
    }
}
impl Device for I40e {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if width != Width::B4 {
            return 0;
        }
        // PF0, global queue 0. GLHMC object sizes are log2(bytes).
        let value = match offset {
            0x80000 => self.pf.aq.low,
            0x80100 => self.pf.aq.high,
            0x80200 => self.pf.aq.len,
            0x80300 => self.pf.aq.head,
            0x80400 => self.pf.aq.tail,
            0x92400 => u32::from(self.pf.resetting),
            0xb6008 => {
                if self.inject(Fault::FirmwareNotReady) {
                    0
                } else {
                    0x18
                }
            }
            0xc2004 => 7,
            0xc200c => 5,
            0x1c0400 => 1 << 31,
            0x1e2120 => u32::from_le_bytes(self.mac[..4].try_into().unwrap()),
            0x1e2140 => u32::from(u16::from_le_bytes([self.mac[4], self.mac[5]])),
            0xe4000 => self.pf.tx.head,
            0x100000 => self.pf.tx.status(),
            0x104000 => self.pf.tx_ctl,
            0x108000 => self.pf.tx.tail,
            0x120000 => self.pf.rx.status(),
            0x128000 => self.pf.rx.tail,
            0x38480 => self.pf.irq,
            0x38800 => self.pf.causes,
            _ => 0,
        };
        u64::from(value)
    }
    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if width != Width::B4 {
            self.issues.push(Violation("non-dword CSR write"));
            return;
        }
        let v = value as u32;
        match offset {
            0x92400 if v & 1 != 0 => {
                if self.inject(Fault::PfReset) {
                    self.pf.resetting = true;
                } else {
                    self.reset();
                    self.stats.resets += 1;
                }
            }
            0x80000 => self.pf.aq.low = v,
            0x80100 => self.pf.aq.high = v,
            0x80200 => self.pf.aq.len = v,
            0x80300 => self.pf.aq.head = v,
            0x80400 => self.pf.aq.tail = v,
            // SDDATA is staged until SDCMD commits the segment descriptor.
            0xc0100 => self.pf.hmc.low = v,
            0xc0200 => self.pf.hmc.high = v,
            0xc0000 if v & (1 << 31) != 0 => {
                if self.pf.tx.ring.is_some() || self.pf.rx.ring.is_some() {
                    self.issues
                        .push(Violation("HMC segment changed with live queue"));
                }
                if v & 0xfff != 0 {
                    self.issues.push(Violation("unsupported HMC segment"));
                }
                self.pf.hmc.segment =
                    (u64::from(self.pf.hmc.high) << 32) | u64::from(self.pf.hmc.low);
            }
            0xc6200 => self.pf.hmc.tx_base = v,
            0xc6300 => self.pf.hmc.tx_count = v,
            0xc6400 => self.pf.hmc.rx_base = v,
            0xc6500 => self.pf.hmc.rx_count = v,
            // TX pre-disable uses the absolute queue index. QENA request
            // and status diverge until the next successful queue tick.
            0xe6500 if v & 0x7ff == 0 => self.pf.tx_allowed = v & (1 << 31) != 0,
            0xe4000 => self.pf.tx.head = v,
            0x100000 => self.pf.tx.request = v & 1 != 0,
            0x104000 => self.pf.tx_ctl = v,
            0x108000 => self.pf.tx.tail = v,
            0x120000 => self.pf.rx.request = v & 1 != 0,
            0x128000 => self.pf.rx.tail = v,
            0x38480 => self.pf.irq = v,
            0x38800 => self.pf.causes = v,
            _ => {}
        }
    }
    fn reset(&mut self) {
        self.pf = Pf::default();
        self.halted = false;
    }
}
impl PciEndpoint for I40e {
    fn label(&self) -> &'static str {
        "i40e"
    }
    fn config(&self) -> &Header {
        &self.pci
    }
    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.pci
    }
    fn mmio_window(&self) -> Option<(u64, u64)> {
        let base =
            (u64::from(self.pci.bar[1].get()) << 32) | u64::from(self.pci.bar[0].get() & !15);
        (self.pci.command.get() & 2 != 0 && base != 0).then_some((base, u64::from(BAR_SIZE)))
    }
    fn bar_device(&mut self) -> Option<&mut dyn Device> {
        Some(self)
    }
    fn tick(&mut self, dma: &mut PciDma<'_>) {
        self.dma.set_bme_enabled(dma.bme_allowed());
        self.process(dma.ram_mut());
    }
    fn take_violations(&mut self, bdf: Bdf) -> Vec<EndpointViolation> {
        self.issues
            .drain(..)
            .map(|issue| EndpointViolation::Device {
                bdf,
                label: "i40e",
                detail: Box::new(issue),
            })
            .chain(
                self.dma
                    .take_violations()
                    .into_iter()
                    .map(|violation| EndpointViolation::Dma { bdf, violation }),
            )
            .collect()
    }
    fn arm_handoff(&mut self) {
        self.dma.set_quiesced(true);
    }
    fn check_quiesced(&mut self, bdf: Bdf) -> Vec<QuiesceIssue> {
        if self.quiesced() {
            vec![]
        } else {
            vec![QuiesceIssue::ControllerStillRunning {
                bdf,
                label: "i40e",
                detail: "active DMA, HMC, queues or interrupts".into(),
            }]
        }
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use femu_net::LoopbackWire;

    fn endpoint() -> I40e {
        I40e::new(0x1572, [2, 0, 0, 0, 0, 1], Box::new(LoopbackWire::new()))
    }

    #[test]
    fn invalid_admin_tail_stops_before_dma_and_reset_cancels_pending_work() {
        let mut nic = endpoint();
        let mut ram = Ram::new(4096);
        nic.write(0x80000, Width::B4, 4096);
        nic.write(0x80200, Width::B4, 0x80000008);
        nic.write(0x80400, Width::B4, 8);
        nic.process(&mut ram);
        assert_eq!(nic.issues[0].0, "ATQ index outside configured ring");
        assert!(nic.dma.violations().is_empty());
        nic.write(0x92400, Width::B4, 1);
        assert!(nic.quiesced());
        nic.process(&mut ram);
        assert_eq!(nic.stats().commands, 0);
    }

    #[test]
    fn dma_after_handoff_does_not_complete_admin_commands() {
        let mut nic = endpoint();
        nic.dma.set_bme_enabled(true);
        nic.arm_handoff();
        nic.write(0x80000, Width::B4, 128);
        nic.write(0x80200, Width::B4, 0x80000008);
        nic.write(0x80400, Width::B4, 1);
        nic.process(&mut Ram::new(4096));
        assert!(matches!(
            nic.dma.violations(),
            [femu_bus::DmaViolation::AccessAfterHandoff { .. }]
        ));
        assert_eq!(nic.read(0x80300, Width::B4), 0);
    }

    #[test]
    fn queue_without_a_backing_page_never_acknowledges_enable() {
        let mut nic = endpoint();
        nic.dma.set_bme_enabled(true);
        nic.pf.aq.mapped = true;
        nic.write(0xc0100, Width::B4, 0x1801);
        nic.write(0xc0000, Width::B4, 1 << 31);
        nic.write(0xc6500, Width::B4, 1);
        nic.write(0x120000, Width::B4, 1);
        nic.process(&mut Ram::new(8192));
        assert_eq!(nic.read(0x120000, Width::B4), 1);
        assert_eq!(nic.issues[0].0, "absent HMC backing page");
    }
}
