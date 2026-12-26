//! Strict EHCI (USB 2.0) host controller model with shared topology, DMA, and spec checks.

use std::collections::BTreeMap;
use std::ops::{Deref, DerefMut};

use femu_bus::{Clock, Device, DmaBus, DmaConfig, Line, Ram, Reg, Width};
use femu_pci::{Function, Identity};
use tock_registers::register_bitfields;

use crate::bus::{ControlPipe, PortOwner, SharedBus, TransferResult, UsbBus, UsbSpeed};
use crate::transaction::{self, Pid, Target};
use crate::violation::Violation;

/// EHCI MMIO register window size (1 KiB BAR 0).
pub const EHCI_MMIO_LEN: u64 = 0x400;

const MICROFRAME_NS: u64 = 125_000;
const FRAME_NS: u64 = 1_000_000;
/// The interrupts of `USBSTS`, which are write 1 to clear, and of `USBINTR`.
const INTERRUPTS: u32 = 0x3f;
/// Queue head and qTD pointers keep their flags below the address.
const LINK_ADDRESS: u32 = !0x1f;

register_bitfields![u32,
    HcsParams [
        PORTS OFFSET(0) NUMBITS(4) [],
        PORT_POWER_CONTROL OFFSET(4) NUMBITS(1) [],
        PORTS_PER_COMPANION OFFSET(8) NUMBITS(4) [],
        COMPANIONS OFFSET(12) NUMBITS(4) [],
        DEBUG_PORT OFFSET(20) NUMBITS(4) [],
    ],
    HccParams [
        ADDRESS_64BIT OFFSET(0) NUMBITS(1) [],
        PROGRAMMABLE_FRAME_LIST OFFSET(1) NUMBITS(1) [],
        EECP OFFSET(8) NUMBITS(8) [],
    ],
    UsbCmd [
        RUN OFFSET(0) NUMBITS(1) [],
        HOST_RESET OFFSET(1) NUMBITS(1) [],
        FRAME_LIST_SIZE OFFSET(2) NUMBITS(2) [
            Entries1024 = 0,
            Entries512 = 1,
            Entries256 = 2,
        ],
        PERIODIC_EN OFFSET(4) NUMBITS(1) [],
        ASYNC_EN OFFSET(5) NUMBITS(1) [],
        ASYNC_ADVANCE_DOORBELL OFFSET(6) NUMBITS(1) [],
        /// In microframes.
        INTERRUPT_THRESHOLD OFFSET(16) NUMBITS(8) [],
    ],
    UsbSts [
        INTERRUPT OFFSET(0) NUMBITS(1) [],
        ERROR OFFSET(1) NUMBITS(1) [],
        ASYNC_ADVANCE OFFSET(5) NUMBITS(1) [],
        HALTED OFFSET(12) NUMBITS(1) [],
        PERIODIC_RUNNING OFFSET(14) NUMBITS(1) [],
        ASYNC_RUNNING OFFSET(15) NUMBITS(1) [],
    ],
    PortSc [
        CONNECTED OFFSET(0) NUMBITS(1) [],
        CONNECT_CHANGE OFFSET(1) NUMBITS(1) [],
        ENABLED OFFSET(2) NUMBITS(1) [],
        ENABLE_CHANGE OFFSET(3) NUMBITS(1) [],
        RESET OFFSET(8) NUMBITS(1) [],
        LINE_STATUS OFFSET(10) NUMBITS(2) [
            KState = 1,
            JState = 2,
        ],
        POWERED OFFSET(12) NUMBITS(1) [],
        COMPANION_OWNED OFFSET(13) NUMBITS(1) [],
    ],
    Link [
        TERMINATE OFFSET(0) NUMBITS(1) [],
        TYPE OFFSET(1) NUMBITS(2) [
            QueueHead = 1,
        ],
    ],
    EndpointCharacteristics [
        DEVICE OFFSET(0) NUMBITS(7) [],
        ENDPOINT OFFSET(8) NUMBITS(4) [],
        SPEED OFFSET(12) NUMBITS(2) [
            Full = 0,
            Low = 1,
            High = 2,
        ],
        NAK_RELOAD OFFSET(28) NUMBITS(4) [],
    ],
    EndpointCapabilities [
        START_MASK OFFSET(0) NUMBITS(8) [],
        COMPLETE_MASK OFFSET(8) NUMBITS(8) [],
        HUB OFFSET(16) NUMBITS(7) [],
        PORT OFFSET(23) NUMBITS(7) [],
    ],
    QtdToken [
        STATUS OFFSET(0) NUMBITS(8) [],
        TRANSACTION_ERROR OFFSET(3) NUMBITS(1) [],
        BABBLE OFFSET(4) NUMBITS(1) [],
        HALTED OFFSET(6) NUMBITS(1) [],
        ACTIVE OFFSET(7) NUMBITS(1) [],
        PID OFFSET(8) NUMBITS(2) [
            Out = 0,
            In = 1,
            Setup = 2,
        ],
        INTERRUPT OFFSET(15) NUMBITS(1) [],
        LENGTH OFFSET(16) NUMBITS(15) [],
    ],
];

/// Hardware personality for [`EhciController`].
#[derive(Debug, Clone)]
pub struct EhciConfig {
    pub num_ports: u8,
    pub companions: u8,
    pub ports_per_companion: u8,
    pub port_power_control: bool,
    pub ac64: bool,
    pub debug_port: u8,
    /// PCI configuration offset of the `USBLEGSUP` extended capability
    /// (`HCCPARAMS.EECP`), or 0 for none.
    pub eecp: u8,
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
            // Intel PCH/ICH datasheets: USBLEGSUP at D29/D26:F0 offset 68h.
            eecp: 0x68,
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
            // Intel PCH/ICH datasheets: USBLEGSUP at D29/D26:F0 offset 68h.
            eecp: 0x68,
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
            eecp: 0,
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

/// `USBLEGSUP`: capability ID 01h, no next capability.
const USBLEGSUP_CAP_ID: u32 = 0x01;
/// `USBLEGSUP` HC BIOS Owned (bit 16) and HC OS Owned (bit 24) semaphores.
const USBLEGSUP_BIOS_OWNED: u32 = 1 << 16;
const USBLEGSUP_OS_OWNED: u32 = 1 << 24;
/// `USBLEGCTLSTS` SMI enables: bits 5:0 and 15:13.
const USBLEGCTLSTS_ENABLES: u32 = 0x0000_e03f;
/// `USBLEGCTLSTS` SMI on BAR, PCI Command and OS Ownership Change (bits 31:29, W1C).
const USBLEGCTLSTS_W1C: u32 = 0xe000_0000;
const USBLEGCTLSTS_OS_OWNERSHIP_CHANGE: u32 = 1 << 29;

/// EHCI PCI configuration space: the standard function plus the legacy support
/// extended capability at `EECP` (EHCI 1.0 sections 2.1.7 and 2.1.8).
///
/// `USBLEGCTLSTS` bits 21:16 mirror `USBSTS` on hardware and read 0 here, and
/// no SMI is raised; firmware handing the controller over only needs the
/// semaphores, enables and the ownership-change status.
pub struct EhciPciConfig {
    function: Function,
    eecp: u8,
    usblegsup: u32,
    usblegctlsts: u32,
}

impl EhciPciConfig {
    pub fn new(function: Function, eecp: u8) -> Self {
        assert!(eecp == 0 || ((0x40..=0xf8).contains(&eecp) && eecp % 4 == 0));
        Self {
            function,
            eecp,
            usblegsup: USBLEGSUP_CAP_ID,
            usblegctlsts: 0,
        }
    }

    /// Whether `offset` falls in `USBLEGSUP` (`Some(false)`) or `USBLEGCTLSTS` (`Some(true)`).
    fn legacy(&self, offset: u64) -> Option<bool> {
        let eecp = u64::from(self.eecp);
        (eecp != 0 && (eecp..eecp + 8).contains(&offset)).then(|| offset >= eecp + 4)
    }
}

impl Deref for EhciPciConfig {
    type Target = Function;

    fn deref(&self) -> &Function {
        &self.function
    }
}

impl DerefMut for EhciPciConfig {
    fn deref_mut(&mut self) -> &mut Function {
        &mut self.function
    }
}

impl Device for EhciPciConfig {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let Some(ctlsts) = self.legacy(offset) else {
            return self.function.read(offset, width);
        };
        let value = if ctlsts {
            self.usblegctlsts
        } else {
            self.usblegsup
        };
        (u64::from(value) >> ((offset & 3) * 8)) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let Some(ctlsts) = self.legacy(offset) else {
            return self.function.write(offset, width, value);
        };
        let shift = (offset & 3) * 8;
        let lanes = (width.mask() << shift) as u32;
        let written = ((value << shift) as u32) & lanes;
        if ctlsts {
            let rw = lanes & USBLEGCTLSTS_ENABLES;
            self.usblegctlsts = (self.usblegctlsts & !rw) | (written & rw);
            self.usblegctlsts &= !(written & USBLEGCTLSTS_W1C);
        } else {
            let rw = lanes & (USBLEGSUP_BIOS_OWNED | USBLEGSUP_OS_OWNED);
            let old = self.usblegsup;
            self.usblegsup = (old & !rw) | (written & rw);
            if (old ^ self.usblegsup) & USBLEGSUP_OS_OWNED != 0 {
                self.usblegctlsts |= USBLEGCTLSTS_OS_OWNERSHIP_CHANGE;
            }
        }
    }

    fn storage_only(&self, offset: u64) -> bool {
        self.legacy(offset).is_none() && self.function.storage_only(offset)
    }

    fn name(&self, offset: u64) -> Option<String> {
        match self.legacy(offset) {
            Some(false) => Some("usblegsup".into()),
            Some(true) => Some("usblegctlsts".into()),
            None => self.function.name(offset),
        }
    }

    fn reset(&mut self) {
        self.function.reset();
        self.usblegsup = USBLEGSUP_CAP_ID;
        self.usblegctlsts = 0;
    }
}

/// Strict EHCI host controller attached to a [`SharedBus`].
pub struct EhciController {
    pub pci: EhciPciConfig,
    pub bus: SharedBus,
    config: EhciConfig,
    clock: Clock,
    dma: DmaBus,
    irq_line: Option<Line>,
    violations: Vec<Violation>,

    usbcmd: Reg<u32, UsbCmd::Register>,
    usbsts_w1c: Reg<u32, UsbSts::Register>,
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
        let mut pci = EhciPciConfig::new(Function::new(config.pci_identity), config.eecp);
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
            usbcmd: usbcmd_reset(),
            usbsts_w1c: Reg::default(),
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
        self.usbsts_w1c.get() & self.usbintr != 0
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
        if self.usbcmd.is_set(UsbCmd::RUN) {
            errs.push("EHCI USBCMD.RS is still set after handoff".into());
        }
        if self.usbcmd.is_set(UsbCmd::PERIODIC_EN) {
            errs.push("EHCI USBCMD.PSE is still set after handoff".into());
        }
        if self.usbcmd.is_set(UsbCmd::ASYNC_EN) {
            errs.push("EHCI USBCMD.ASE is still set after handoff".into());
        }
        if self.usbintr != 0 {
            errs.push(format!(
                "EHCI USBINTR={:#x} still has enabled interrupts after handoff",
                self.usbintr
            ));
        }
        if self.usbsts_w1c.get() != 0 {
            errs.push(format!(
                "EHCI USBSTS={:#x} still has latched W1C status bits after handoff",
                self.usbsts_w1c.get()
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
        if self
            .usbcmd
            .matches_all(UsbCmd::RUN::SET + UsbCmd::PERIODIC_EN::SET)
        {
            let next_frame = self.last_frame_ns.saturating_add(FRAME_NS);
            earliest = Some(earliest.map_or(next_frame, |cur| cur.min(next_frame)));
        }
        earliest
    }

    fn hcsparams(&self) -> u32 {
        let config = &self.config;
        (HcsParams::PORTS.val(config.num_ports.into())
            + HcsParams::PORT_POWER_CONTROL.val(config.port_power_control.into())
            + HcsParams::PORTS_PER_COMPANION.val(config.ports_per_companion.into())
            + HcsParams::COMPANIONS.val(config.companions.into())
            + HcsParams::DEBUG_PORT.val(config.debug_port.into()))
        .value
    }

    fn hccparams(&self) -> u32 {
        (HccParams::ADDRESS_64BIT.val(self.config.ac64.into())
            + HccParams::PROGRAMMABLE_FRAME_LIST::SET
            + HccParams::EECP.val(self.config.eecp.into()))
        .value
    }

    fn usbsts(&self) -> u32 {
        let running = self.usbcmd.is_set(UsbCmd::RUN);
        let periodic = running && self.usbcmd.is_set(UsbCmd::PERIODIC_EN);
        let asynchronous = running && self.usbcmd.is_set(UsbCmd::ASYNC_EN);
        let mut status = self.usbsts_w1c;
        status.modify(
            UsbSts::HALTED.val((!running).into())
                + UsbSts::PERIODIC_RUNNING.val(periodic.into())
                + UsbSts::ASYNC_RUNNING.val(asynchronous.into()),
        );
        status.get()
    }

    fn read_portsc(&self, index: usize) -> u32 {
        let bus = self.bus.borrow();
        let Some(port) = bus.ports.get(index) else {
            return 0;
        };
        let powered = PortSc::POWERED.val(port.is_powered().into());
        if port.owner != PortOwner::Ehci {
            return (powered + PortSc::COMPANION_OWNED::SET).value;
        }
        let mut val = Reg::<u32, PortSc::Register>::default();
        val.write(
            powered
                + PortSc::CONNECTED.val(port.is_connected().into())
                + PortSc::CONNECT_CHANGE.val(port.connect_change.into())
                + PortSc::ENABLED.val(port.is_enabled().into())
                + PortSc::ENABLE_CHANGE.val(port.enable_change.into())
                + PortSc::RESET.val(port.is_resetting().into()),
        );
        if let Some(dev) = port.device.as_ref()
            && port.is_powered()
            && !port.is_enabled()
            && !port.is_resetting()
        {
            val.modify(match dev.speed() {
                UsbSpeed::Low => PortSc::LINE_STATUS::KState,
                UsbSpeed::Full | UsbSpeed::High | UsbSpeed::Super => PortSc::LINE_STATUS::JState,
            });
        }
        val.get()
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
        let value = Reg::<u32, PortSc::Register>::new(value);
        if value.is_set(PortSc::CONNECT_CHANGE) {
            port.connect_change = false;
        }
        if value.is_set(PortSc::ENABLE_CHANGE) {
            port.enable_change = false;
        }
        if value.is_set(PortSc::COMPANION_OWNED) {
            // Release port to companion OHCI/UHCI.
            bus.set_owner(index, companion);
            return;
        }
        if self.config.port_power_control {
            port.set_power(value.is_set(PortSc::POWERED));
        }
        if !value.is_set(PortSc::ENABLED) {
            port.disable();
        }
        if value.is_set(PortSc::RESET) {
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
        self.usbcmd = usbcmd_reset();
        self.usbsts_w1c.set(0);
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

        if !self.usbcmd.is_set(UsbCmd::RUN) {
            return;
        }

        if now >= self.last_frame_ns + MICROFRAME_NS {
            let steps = ((now - self.last_frame_ns) / MICROFRAME_NS) as u32;
            self.last_frame_ns += u64::from(steps) * MICROFRAME_NS;
            self.frindex = self.frindex.wrapping_add(steps) & 0x3fff;
        }

        if self.usbcmd.is_set(UsbCmd::ASYNC_EN) && self.asynclistaddr != 0 {
            self.process_async_schedule(ram);
        }

        if self.usbcmd.is_set(UsbCmd::ASYNC_ADVANCE_DOORBELL) {
            self.usbcmd.modify(UsbCmd::ASYNC_ADVANCE_DOORBELL::CLEAR);
            self.usbsts_w1c.modify(UsbSts::ASYNC_ADVANCE::SET);
        }

        if self.usbcmd.is_set(UsbCmd::PERIODIC_EN) && self.periodiclistbase != 0 {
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
        let start = self.seg_addr(self.asynclistaddr);
        let mut qh_addr = start;
        for _ in 0..64 {
            let Some(next_link) = self.dma.read_u32(ram, "ehci_qh_link", qh_addr, 32) else {
                break;
            };
            self.execute_qh(ram, qh_addr, false);
            if terminates(next_link) {
                self.violations
                    .push(Violation::EhciAsyncNotCircular { qh_addr });
                break;
            }
            let next = self.seg_addr(next_link & LINK_ADDRESS);
            if next == start || next == 0 {
                break;
            }
            qh_addr = next;
        }
    }

    fn process_periodic_schedule(&mut self, ram: &mut Ram) {
        use UsbCmd::FRAME_LIST_SIZE::Value::{Entries256, Entries512, Entries1024};
        let list_len = match self.usbcmd.read_as_enum(UsbCmd::FRAME_LIST_SIZE) {
            Some(Entries512) => 512,
            Some(Entries256) => 256,
            Some(Entries1024) | None => 1024,
        };
        let frame = (self.frindex >> 3) % list_len;
        let entry_addr = self.seg_addr(self.periodiclistbase) + u64::from(frame) * 4;
        let Some(mut link) = self.dma.read_u32(ram, "ehci_frame_list", entry_addr, 4) else {
            return;
        };
        for _ in 0..32 {
            if terminates(link) {
                break;
            }
            let qh_addr = self.seg_addr(link & LINK_ADDRESS);
            let is_qh = Reg::<u32, Link::Register>::new(link).matches_all(Link::TYPE::QueueHead);
            if !is_qh || qh_addr == 0 {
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
        let Some(overlay_next) = self.dma.read_u32(ram, "ehci_qh_next", qh_addr + 16, 4) else {
            return;
        };
        let Some(overlay_token) = self.dma.read_u32(ram, "ehci_qh_token", qh_addr + 24, 4) else {
            return;
        };

        // EHCI 1.0 §4.10.3: never resume a halted QH until software clears Halted.
        let overlay = Reg::<u32, QtdToken::Register>::new(overlay_token);
        if overlay.is_set(QtdToken::HALTED) {
            return;
        }

        let current = if overlay.is_set(QtdToken::ACTIVE) {
            self.dma
                .read_u32(ram, "ehci_qh_cur", qh_addr + 12, 4)
                .map_or(0, |current| current & LINK_ADDRESS)
        } else {
            0
        };
        let mut qtd_addr = if current != 0 {
            self.seg_addr(current)
        } else if !terminates(overlay_next) {
            self.seg_addr(overlay_next & LINK_ADDRESS)
        } else {
            return;
        };

        let Some(first_token) = self.dma.read_u32(ram, "ehci_qtd_token", qtd_addr + 8, 4) else {
            return;
        };
        if !Reg::<u32, QtdToken::Register>::new(first_token).is_set(QtdToken::ACTIVE) {
            return;
        }

        let chars = Reg::<u32, EndpointCharacteristics::Register>::new(ep_chars);
        let caps = Reg::<u32, EndpointCapabilities::Register>::new(ep_caps);
        let dev_addr = chars.read(EndpointCharacteristics::DEVICE) as u8;
        let endpoint = chars.read(EndpointCharacteristics::ENDPOINT) as u8;
        let rl = chars.read(EndpointCharacteristics::NAK_RELOAD) as u8;
        let is_split = chars.matches_any(&[
            EndpointCharacteristics::SPEED::Full,
            EndpointCharacteristics::SPEED::Low,
        ]);
        let s_mask = caps.read(EndpointCapabilities::START_MASK) as u8;
        let c_mask = caps.read(EndpointCapabilities::COMPLETE_MASK) as u8;
        let hub_addr = caps.read(EndpointCapabilities::HUB) as u8;
        let port_num = caps.read(EndpointCapabilities::PORT) as u8;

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
            let mut token = Reg::<u32, QtdToken::Register>::new(token);
            if !token.is_set(QtdToken::ACTIVE) {
                break;
            }

            let pid =
                token
                    .read_as_enum(QtdToken::PID)
                    .map(|pid: QtdToken::PID::Value| match pid {
                        QtdToken::PID::Value::Out => Pid::Out,
                        QtdToken::PID::Value::In => Pid::In,
                        QtdToken::PID::Value::Setup => Pid::Setup,
                    });
            let total_bytes = token.read(QtdToken::LENGTH) as usize;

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

            let result = transaction::run(
                &self.bus,
                &mut self.pipes,
                &mut self.violations,
                Target {
                    owner: PortOwner::Ehci,
                    address: dev_addr,
                    endpoint,
                },
                pid,
                total_bytes,
                |out| Self::read_qtd_buffer(&mut self.dma, ram, &bufs, out),
            );

            match result {
                TransferResult::Nak => break,
                TransferResult::Done(data) => {
                    let (copied, short) = if pid == Some(Pid::In) {
                        let c = data.len().min(total_bytes);
                        if c > 0 && !Self::write_qtd_buffer(&mut self.dma, ram, &bufs, &data[..c]) {
                            token.modify(
                                QtdToken::STATUS.val(0)
                                    + QtdToken::HALTED::SET
                                    + QtdToken::TRANSACTION_ERROR::SET,
                            );
                            self.dma
                                .write_u32(ram, "ehci_qtd_err", qtd_addr + 8, 4, token.get());
                            self.usbsts_w1c.modify(UsbSts::ERROR::SET);
                            break;
                        }
                        (c, c < total_bytes)
                    } else {
                        (total_bytes, false)
                    };
                    let remaining = (total_bytes - copied) as u32;
                    token.modify(QtdToken::STATUS.val(0) + QtdToken::LENGTH.val(remaining));
                    self.dma
                        .write_u32(ram, "ehci_qtd_wb", qtd_addr + 8, 4, token.get());
                    let next = if short && !terminates(alt_next_qtd) {
                        alt_next_qtd
                    } else {
                        next_qtd
                    };
                    self.dma
                        .write_u32(ram, "ehci_qh_cur_wb", qh_addr + 12, 4, qtd_addr as u32);
                    self.dma
                        .write_u32(ram, "ehci_qh_next_wb", qh_addr + 16, 4, next);
                    self.dma
                        .write_u32(ram, "ehci_qh_tok_wb", qh_addr + 24, 4, token.get());
                    if token.is_set(QtdToken::INTERRUPT) {
                        self.usbsts_w1c.modify(UsbSts::INTERRUPT::SET);
                    }
                    if terminates(next) {
                        break;
                    }
                    qtd_addr = self.seg_addr(next & LINK_ADDRESS);
                }
                TransferResult::Stall
                | TransferResult::Babble
                | TransferResult::TransactionError => {
                    let cause = match result {
                        TransferResult::Stall => QtdToken::STATUS.val(0),
                        TransferResult::Babble => QtdToken::BABBLE::SET,
                        _ => QtdToken::TRANSACTION_ERROR::SET,
                    };
                    token.modify(QtdToken::STATUS.val(0) + QtdToken::HALTED::SET + cause);
                    self.dma
                        .write_u32(ram, "ehci_qtd_err", qtd_addr + 8, 4, token.get());
                    self.dma
                        .write_u32(ram, "ehci_qh_cur_wb", qh_addr + 12, 4, qtd_addr as u32);
                    self.dma
                        .write_u32(ram, "ehci_qh_tok_wb", qh_addr + 24, 4, token.get());
                    self.usbsts_w1c.modify(UsbSts::ERROR::SET);
                    break;
                }
            }
        }
    }

    fn read_qtd_buffer(dma: &mut DmaBus, ram: &mut Ram, bufs: &[u64; 5], out: &mut [u8]) -> bool {
        let mut done = 0;
        for (addr, len) in qtd_chunks(bufs, out.len()) {
            if !dma.read_bytes(ram, "ehci_data_out", addr, 1, &mut out[done..done + len]) {
                return false;
            }
            done += len;
        }
        done == out.len()
    }

    fn write_qtd_buffer(dma: &mut DmaBus, ram: &mut Ram, bufs: &[u64; 5], data: &[u8]) -> bool {
        let mut done = 0;
        for (addr, len) in qtd_chunks(bufs, data.len()) {
            if !dma.write_bytes(ram, "ehci_data_in", addr, 1, &data[done..done + len]) {
                return false;
            }
            done += len;
        }
        done == data.len()
    }
}

/// `USBCMD` after a reset: an interrupt at most every 8 microframes.
fn usbcmd_reset() -> Reg<u32, UsbCmd::Register> {
    Reg::new(UsbCmd::INTERRUPT_THRESHOLD.val(8).value)
}

fn terminates(link: u32) -> bool {
    Reg::<u32, Link::Register>::new(link).is_set(Link::TERMINATE)
}

/// The address and length of each piece of the first `len` bytes of a qTD
/// buffer. The first page has an offset, the others start at zero.
fn qtd_chunks(bufs: &[u64; 5], mut len: usize) -> impl Iterator<Item = (u64, usize)> {
    const PAGE: u64 = 0x1000;
    let first = bufs[0];
    let pages = bufs[1..].iter().map(|page| page & !(PAGE - 1));
    std::iter::once(first).chain(pages).map_while(move |addr| {
        let chunk = len.min((PAGE - addr % PAGE) as usize);
        len -= chunk;
        (chunk > 0).then_some((addr, chunk))
    })
}

impl Device for EhciController {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let reg_off = offset & !3;
        let shift = (offset & 3) * 8;
        let val: u32 = match reg_off {
            0x00 => 0x0100_0020,
            0x04 => self.hcsparams(),
            0x08 => self.hccparams(),
            0x20 => self.usbcmd.get(),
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
                let command = Reg::<u32, UsbCmd::Register>::new(val);
                if command.is_set(UsbCmd::HOST_RESET) {
                    if self.usbcmd.is_set(UsbCmd::RUN) {
                        self.violations.push(Violation::EhciHcresetWhileRunning);
                    }
                    self.hcreset();
                } else {
                    self.usbcmd = command;
                }
            }
            0x24 => {
                let status = self.usbsts_w1c.get() & !(val & INTERRUPTS);
                self.usbsts_w1c.set(status);
                self.update_irq();
            }
            0x28 => {
                self.usbintr = val & INTERRUPTS;
                self.update_irq();
            }
            0x2c => self.frindex = val & 0x3fff,
            0x30 => self.ctrldssegment = val,
            0x34 => self.periodiclistbase = val & !0xfff,
            0x38 => self.asynclistaddr = val & LINK_ADDRESS,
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
        ehci.usbsts_w1c.modify(UsbSts::INTERRUPT::SET);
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
        ehci.usbsts_w1c.modify(UsbSts::INTERRUPT::SET);
        ehci.update_irq();
        assert!(irq.level());
        ehci.write(0x20, Width::B4, 0x02);
        assert!(!irq.level());
    }

    #[test]
    fn legacy_support_capability_at_eecp() {
        let mut ehci = EhciController::new(EhciConfig::intel_pch(6), Clock::new());
        // HCCPARAMS.EECP points at USBLEGSUP in configuration space.
        assert_eq!(ehci.read(0x08, Width::B4) >> 8 & 0xff, 0x68);
        assert_eq!(ehci.pci.read(0x68, Width::B4), 0x0000_0001);
        assert_eq!(ehci.pci.name(0x6a).as_deref(), Some("usblegsup"));

        // BIOS takes ownership; the capability ID stays read-only.
        ehci.pci.write(0x68, Width::B4, 0x0001_00ff);
        assert_eq!(ehci.pci.read(0x68, Width::B4), 0x0001_0001);
        assert_eq!(ehci.pci.read(0x6a, Width::B1), 0x01);

        // Enables are read/write, the status mirror bits are read-only.
        ehci.pci.write(0x6c, Width::B4, 0x003f_e03f);
        assert_eq!(ehci.pci.read(0x6c, Width::B4), 0x0000_e03f);

        // The OS requests ownership with a byte write: the change is latched in
        // USBLEGCTLSTS bit 29 and cleared by writing 1.
        ehci.pci.write(0x6b, Width::B1, 0x01);
        assert_eq!(ehci.pci.read(0x68, Width::B4), 0x0101_0001);
        assert_eq!(ehci.pci.read(0x6c, Width::B4), 0x2000_e03f);
        ehci.pci.write(0x6c, Width::B4, 0x2000_0000);
        assert_eq!(ehci.pci.read(0x6c, Width::B4), 0);

        // The PCI command register is untouched by all of this.
        ehci.pci.write(0x04, Width::B2, 0x0006);
        assert_eq!(ehci.pci.read(0x04, Width::B2), 0x0006);

        ehci.pci.reset();
        assert_eq!(ehci.pci.read(0x68, Width::B4), 0x0000_0001);
        assert_eq!(ehci.pci.read(0x6c, Width::B4), 0);

        // Without EECP the offsets are plain function-specific storage.
        let amd = EhciController::new(EhciConfig::amd_fch(4, 1), Clock::new());
        assert_eq!(amd.hccparams() >> 8 & 0xff, 0);
    }

    #[test]
    fn segment_register_applies_to_qtds() {
        const SEGMENT: u64 = 1 << 32;
        let bus = UsbBus::new_shared(1, true, PortOwner::Ehci);
        let config = EhciConfig {
            num_ports: 1,
            ac64: true,
            port_power_control: false,
            ..EhciConfig::intel_pch(1)
        };
        let mut ehci = EhciController::with_shared_bus(config, Clock::new(), bus);
        ehci.set_dma_bme_enabled(true);
        // The pages below the segment are never touched, so they cost nothing.
        let mut ram = Ram::new(SEGMENT as usize + 0x4000);
        let mut put = |addr: u64, value: u32| ram.write(SEGMENT + addr, Width::B4, value.into());
        // A circular queue head with one active IN qTD.
        put(0x1000, 0x1002);
        put(0x1004, 2 << 12);
        put(0x1010, 0x2000);
        put(0x2000, 1);
        put(0x2004, 1);
        put(0x2008, (QtdToken::ACTIVE::SET + QtdToken::PID::In).value);
        ehci.write(0x30, Width::B4, 1);
        ehci.write(0x38, Width::B4, 0x1000);
        ehci.write(0x20, Width::B4, 0x21);
        ehci.process(&mut ram);

        let token =
            Reg::<u32, QtdToken::Register>::new(ram.read(SEGMENT + 0x2008, Width::B4) as u32);
        // No device answers, so the controller halts the qTD.
        assert!(token.is_set(QtdToken::HALTED) && !token.is_set(QtdToken::ACTIVE));
        assert!(ehci.take_violations().is_empty());
    }
}
