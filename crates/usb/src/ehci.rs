//! Strict EHCI (USB 2.0) host controller model with shared topology, DMA, and spec checks.

use femu_bus::{Clock, Device, DmaBus, DmaConfig, DmaPort, Line, NextTick, Reg, Width};
use femu_pci::{Function, Identity};
use tock_registers::register_bitfields;

use crate::bus::{PortOwner, SharedBus, TransferResult, UsbBus, UsbSpeed};
use crate::registers::DwordWrite;
use crate::transaction::{self, Endpoints, Pid, Target};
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
    LegSup [
        CAPABILITY_ID OFFSET(0) NUMBITS(8) [
            LegacySupport = 1
        ],
        BIOS_OWNED OFFSET(16) NUMBITS(1) [],
        OS_OWNED OFFSET(24) NUMBITS(1) [],
    ],
    LegCtlSts [
        OS_OWNERSHIP_CHANGE OFFSET(29) NUMBITS(1) [],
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
        /// The toggle comes from the qTD, not from the overlay.
        TOGGLE_CONTROL OFFSET(14) NUMBITS(1) [],
        MAX_PACKET OFFSET(16) NUMBITS(11) [],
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
        TOGGLE OFFSET(31) NUMBITS(1) [],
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
    /// (`HCCPARAMS.EECP`), if it has one.
    pub eecp: Option<u8>,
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
            eecp: Some(INTEL_EECP),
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
            eecp: Some(INTEL_EECP),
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
            eecp: None,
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

/// `USBLEGSUP` at D29:F0 and D26:F0, from the ICH and PCH datasheets.
const INTEL_EECP: u8 = 0x68;

/// The USB legacy support capability (EHCI 1.0 sections 2.1.7 and 2.1.8).
/// `USBLEGCTLSTS` bits 21:16 mirror `USBSTS` on hardware. Here they read 0,
/// and no SMI is raised.
#[derive(Device, Default)]
struct LegacySupport {
    #[reg(
        0x0,
        mask = (LegSup::BIOS_OWNED::SET + LegSup::OS_OWNED::SET).value,
        reset = LegSup::CAPABILITY_ID::LegacySupport.value,
        write = Self::ownership_written
    )]
    usblegsup: Reg<u32, LegSup::Register>,
    /// SMI enables in bits 5:0 and 15:13. Bits 31:29 are the SMI status for
    /// BAR writes, PCI command writes and OS ownership changes.
    #[reg(0x4, mask = 0xe03f, w1c = 0xe000_0000)]
    usblegctlsts: Reg<u32, LegCtlSts::Register>,
}

impl LegacySupport {
    const LEN: u64 = 8;

    fn ownership_written(&mut self, old: u32) {
        let old = Reg::<u32, LegSup::Register>::new(old);
        if old.read(LegSup::OS_OWNED) != self.usblegsup.read(LegSup::OS_OWNED) {
            self.usblegctlsts
                .modify(LegCtlSts::OS_OWNERSHIP_CHANGE::SET);
        }
    }
}

/// EHCI configuration space: a function with the USB legacy support
/// capability at `EECP`.
pub struct EhciPci {
    pub func: Function,
    eecp: Option<u8>,
    legacy: LegacySupport,
}

impl EhciPci {
    fn new(func: Function, eecp: Option<u8>) -> Self {
        assert!(eecp.is_none_or(|at| (0x40..=0xf8).contains(&at) && at.is_multiple_of(4)));
        let mut legacy = LegacySupport::default();
        legacy.reset();
        Self { func, eecp, legacy }
    }

    fn legacy_offset(&self, offset: u64) -> Option<u64> {
        offset
            .checked_sub(self.eecp?.into())
            .filter(|at| *at < LegacySupport::LEN)
    }
}

impl Device for EhciPci {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        match self.legacy_offset(offset) {
            Some(at) => self.legacy.read(at, width),
            None => self.func.read(offset, width),
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        match self.legacy_offset(offset) {
            Some(at) => self.legacy.write(at, width, value),
            None => self.func.write(offset, width, value),
        }
    }

    fn storage_only(&self, offset: u64) -> bool {
        self.legacy_offset(offset).is_none() && self.func.storage_only(offset)
    }

    fn name(&self, offset: u64) -> Option<String> {
        match self.legacy_offset(offset) {
            Some(at) => self.legacy.name(at),
            None => self.func.name(offset),
        }
    }

    fn reset(&mut self) {
        self.func.reset();
        self.legacy.reset();
    }
}

/// Strict EHCI host controller attached to a [`SharedBus`].
pub struct EhciController {
    pub pci: EhciPci,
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

    endpoints: Endpoints,
    /// When the present microframe began.
    last_frame_ns: u64,
    /// Microframes run since power-on; `FRINDEX` is its low 14 bits once
    /// software set it.
    microframe: u64,
    /// The last microframe in which each schedule ran, while it is enabled.
    periodic_walked: Option<u64>,
    async_walked: Option<u64>,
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
        let mut pci = EhciPci::new(Function::new(config.pci_identity), config.eecp);
        pci.func.header.set_mmio_bar(0, EHCI_MMIO_LEN as u32);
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
            endpoints: Endpoints::default(),
            last_frame_ns: 0,
            microframe: 0,
            periodic_walked: None,
            async_walked: None,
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
            self.pci.func.header.command.get(),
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

    /// The time worth moving the clock to: once a frame is enough, as
    /// [`process`](Self::process) runs every microframe since the last.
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
            + HccParams::EECP.val(self.config.eecp.map_or(0, u32::from)))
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
        self.periodic_walked = None;
        self.async_walked = None;
        self.ctrldssegment = 0;
        self.periodiclistbase = 0;
        self.asynclistaddr = 0;
        self.configflag = 0;
        self.endpoints.clear();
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

    /// Counts the microframes since the last look. `FRINDEX` counts only
    /// while the controller runs (EHCI 1.0 §2.3.4).
    fn advance_frames(&mut self) {
        let now = self.clock.now();
        if !self.usbcmd.is_set(UsbCmd::RUN) || now < self.last_frame_ns + MICROFRAME_NS {
            return;
        }
        let steps = (now - self.last_frame_ns) / MICROFRAME_NS;
        self.last_frame_ns += steps * MICROFRAME_NS;
        self.microframe += steps;
        self.frindex = self.frindex.wrapping_add(steps as u32) & 0x3fff;
    }

    fn periodic_enabled(&self) -> bool {
        self.usbcmd.is_set(UsbCmd::PERIODIC_EN) && self.periodiclistbase != 0
    }

    fn async_enabled(&self) -> bool {
        self.usbcmd.is_set(UsbCmd::ASYNC_EN) && self.asynclistaddr != 0
    }

    /// When [`process`](Self::process) next has something to do: in the next
    /// microframe while a schedule runs, or when the bus has.
    pub fn next_tick(&self) -> NextTick {
        let bus = NextTick::at_deadline(self.bus.borrow().next_event_ns());
        if !self.usbcmd.is_set(UsbCmd::RUN) {
            return bus;
        }
        let schedules = [
            (self.periodic_enabled(), self.periodic_walked),
            (self.async_enabled(), self.async_walked),
        ];
        let unwalked = |(enabled, walked)| enabled && walked != Some(self.microframe);
        if self.usbcmd.is_set(UsbCmd::ASYNC_ADVANCE_DOORBELL) || schedules.into_iter().any(unwalked)
        {
            NextTick::Every
        } else if schedules.into_iter().any(|(enabled, _)| enabled) {
            bus.min(NextTick::At(self.last_frame_ns + MICROFRAME_NS))
        } else {
            bus
        }
    }

    pub fn process(&mut self, port: &mut DmaPort<'_>) {
        let now = self.clock.now();
        self.bus.borrow_mut().tick(now);

        if !self.usbcmd.is_set(UsbCmd::RUN) {
            return;
        }
        self.advance_frames();

        // The controller runs the periodic schedule at the start of each
        // microframe and the asynchronous one in the time left (EHCI 1.0
        // §4.4). Microframes since the last look run one after another; a
        // schedule that was just enabled starts with the present one.
        if self.periodic_enabled() {
            use UsbCmd::FRAME_LIST_SIZE::Value::{Entries256, Entries512, Entries1024};
            let list_len: u64 = match self.usbcmd.read_as_enum(UsbCmd::FRAME_LIST_SIZE) {
                Some(Entries512) => 512,
                Some(Entries256) => 256,
                Some(Entries1024) | None => 1024,
            };
            let first = self
                .periodic_walked
                .map_or(self.microframe, |walked| walked + 1)
                .max(self.microframe.saturating_sub(8 * list_len - 1));
            for microframe in first..=self.microframe {
                let behind = (self.microframe - microframe) as u32;
                let frindex = self.frindex.wrapping_sub(behind) & 0x3fff;
                self.process_periodic_schedule(port, frindex, list_len as u32);
            }
            self.periodic_walked = Some(self.microframe);
        } else {
            self.periodic_walked = None;
        }

        if self.async_enabled() {
            if self.async_walked != Some(self.microframe) {
                self.process_async_schedule(port);
            }
            self.async_walked = Some(self.microframe);
        } else {
            self.async_walked = None;
        }

        if self.usbcmd.is_set(UsbCmd::ASYNC_ADVANCE_DOORBELL) {
            self.usbcmd.modify(UsbCmd::ASYNC_ADVANCE_DOORBELL::CLEAR);
            self.usbsts_w1c.modify(UsbSts::ASYNC_ADVANCE::SET);
        }
    }

    fn seg_addr(&self, lo: u32) -> u64 {
        if self.config.ac64 {
            (u64::from(self.ctrldssegment) << 32) | u64::from(lo)
        } else {
            u64::from(lo)
        }
    }

    fn process_async_schedule(&mut self, port: &mut DmaPort<'_>) {
        let start = self.seg_addr(self.asynclistaddr);
        let mut qh_addr = start;
        for _ in 0..64 {
            let Some(next_link) = self.dma.read_u32(port, "ehci_qh_link", qh_addr, 32) else {
                break;
            };
            self.execute_qh(port, qh_addr, None);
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

    /// Runs the periodic schedule for the microframe `frindex`.
    fn process_periodic_schedule(&mut self, port: &mut DmaPort<'_>, frindex: u32, list_len: u32) {
        let frame = (frindex >> 3) % list_len;
        let entry_addr = self.seg_addr(self.periodiclistbase) + u64::from(frame) * 4;
        let Some(mut link) = self.dma.read_u32(port, "ehci_frame_list", entry_addr, 4) else {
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
            let Some(next_link) = self.dma.read_u32(port, "ehci_pqh_link", qh_addr, 32) else {
                break;
            };
            self.execute_qh(port, qh_addr, Some((frindex & 7) as u8));
            link = next_link;
        }
    }

    /// Runs the queue head at `qh_addr`: one in the periodic schedule in
    /// `microframe`, or one in the asynchronous schedule with `None`.
    fn execute_qh(&mut self, port: &mut DmaPort<'_>, qh_addr: u64, microframe: Option<u8>) {
        let periodic = microframe.is_some();
        let Some(ep_chars) = self.dma.read_u32(port, "ehci_qh_chars", qh_addr + 4, 4) else {
            return;
        };
        let Some(ep_caps) = self.dma.read_u32(port, "ehci_qh_caps", qh_addr + 8, 4) else {
            return;
        };
        let Some(overlay_next) = self.dma.read_u32(port, "ehci_qh_next", qh_addr + 16, 4) else {
            return;
        };
        let Some(overlay_token) = self.dma.read_u32(port, "ehci_qh_token", qh_addr + 24, 4) else {
            return;
        };

        // EHCI 1.0 §4.10.3: never resume a halted QH until software clears Halted.
        let overlay = Reg::<u32, QtdToken::Register>::new(overlay_token);
        if overlay.is_set(QtdToken::HALTED) {
            return;
        }

        let current = if overlay.is_set(QtdToken::ACTIVE) {
            self.dma
                .read_u32(port, "ehci_qh_cur", qh_addr + 12, 4)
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

        let Some(first_token) = self.dma.read_u32(port, "ehci_qtd_token", qtd_addr + 8, 4) else {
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

        // A periodic queue head starts its transaction only in the
        // microframes its S-mask selects (EHCI 1.0 §4.10.2, §4.12.2).
        if let Some(microframe) = microframe
            && s_mask & 1 << microframe == 0
        {
            return;
        }

        let mut toggle = overlay.is_set(QtdToken::TOGGLE);
        for _ in 0..32 {
            let Some(next_qtd) = self.dma.read_u32(port, "ehci_qtd", qtd_addr, 32) else {
                break;
            };
            let Some(alt_next_qtd) = self.dma.read_u32(port, "ehci_qtd_alt", qtd_addr + 4, 4)
            else {
                break;
            };
            let Some(token) = self.dma.read_u32(port, "ehci_qtd_tok", qtd_addr + 8, 4) else {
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
            if chars.is_set(EndpointCharacteristics::TOGGLE_CONTROL) {
                toggle = token.is_set(QtdToken::TOGGLE);
            }

            let mut bufs = [0u64; 5];
            for (i, slot) in bufs.iter_mut().enumerate() {
                let Some(lo) =
                    self.dma
                        .read_u32(port, "ehci_qtd_buf", qtd_addr + 12 + (i as u64) * 4, 4)
                else {
                    return;
                };
                let hi = if self.config.ac64 {
                    match self.dma.read_u32(
                        port,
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

            let (result, next_toggle) = transaction::run(
                &self.bus,
                &mut self.endpoints,
                &mut self.violations,
                Target {
                    owner: PortOwner::Ehci,
                    address: dev_addr,
                    endpoint,
                    max_packet: chars.read(EndpointCharacteristics::MAX_PACKET) as usize,
                    toggle,
                },
                pid,
                total_bytes,
                |out| Self::read_qtd_buffer(&mut self.dma, port, &bufs, out),
            );
            toggle = next_toggle;
            token.modify(QtdToken::TOGGLE.val(toggle.into()));

            match result {
                TransferResult::Nak => break,
                TransferResult::Done(data) => {
                    let (copied, short) = if pid == Some(Pid::In) {
                        let c = data.len().min(total_bytes);
                        if c > 0 && !Self::write_qtd_buffer(&mut self.dma, port, &bufs, &data[..c])
                        {
                            token.modify(
                                QtdToken::STATUS.val(0)
                                    + QtdToken::HALTED::SET
                                    + QtdToken::TRANSACTION_ERROR::SET,
                            );
                            self.dma
                                .write_u32(port, "ehci_qtd_err", qtd_addr + 8, 4, token.get());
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
                        .write_u32(port, "ehci_qtd_wb", qtd_addr + 8, 4, token.get());
                    let next = if short && !terminates(alt_next_qtd) {
                        alt_next_qtd
                    } else {
                        next_qtd
                    };
                    self.dma
                        .write_u32(port, "ehci_qh_cur_wb", qh_addr + 12, 4, qtd_addr as u32);
                    self.dma
                        .write_u32(port, "ehci_qh_next_wb", qh_addr + 16, 4, next);
                    self.dma
                        .write_u32(port, "ehci_qh_tok_wb", qh_addr + 24, 4, token.get());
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
                        .write_u32(port, "ehci_qtd_err", qtd_addr + 8, 4, token.get());
                    self.dma
                        .write_u32(port, "ehci_qh_cur_wb", qh_addr + 12, 4, qtd_addr as u32);
                    self.dma
                        .write_u32(port, "ehci_qh_tok_wb", qh_addr + 24, 4, token.get());
                    self.usbsts_w1c.modify(UsbSts::ERROR::SET);
                    break;
                }
            }
        }
    }

    fn read_qtd_buffer(
        dma: &mut DmaBus,
        port: &mut DmaPort<'_>,
        bufs: &[u64; 5],
        out: &mut [u8],
    ) -> bool {
        let mut done = 0;
        for (addr, len) in qtd_chunks(bufs, out.len()) {
            if !dma.read_bytes(port, "ehci_data_out", addr, 1, &mut out[done..done + len]) {
                return false;
            }
            done += len;
        }
        done == out.len()
    }

    fn write_qtd_buffer(
        dma: &mut DmaBus,
        port: &mut DmaPort<'_>,
        bufs: &[u64; 5],
        data: &[u8],
    ) -> bool {
        let mut done = 0;
        for (addr, len) in qtd_chunks(bufs, data.len()) {
            if !dma.write_bytes(port, "ehci_data_in", addr, 1, &data[done..done + len]) {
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
            0x2c => {
                self.advance_frames();
                self.frindex
            }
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

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        for write in DwordWrite::split(offset, width, value) {
            match write.at {
                0x20 => {
                    let command = write.apply(self.usbcmd.get(), u32::MAX, 0);
                    let command = Reg::<u32, UsbCmd::Register>::new(command);
                    if command.is_set(UsbCmd::HOST_RESET) {
                        if self.usbcmd.is_set(UsbCmd::RUN) {
                            self.violations.push(Violation::EhciHcresetWhileRunning);
                        }
                        self.hcreset();
                    } else {
                        self.advance_frames();
                        if command.is_set(UsbCmd::RUN) && !self.usbcmd.is_set(UsbCmd::RUN) {
                            // The microframe starts when the controller does.
                            self.last_frame_ns = self.clock.now();
                        }
                        self.usbcmd = command;
                    }
                }
                0x24 => {
                    let status = write.apply(self.usbsts_w1c.get(), 0, INTERRUPTS);
                    self.usbsts_w1c.set(status);
                    self.update_irq();
                }
                0x28 => {
                    self.usbintr = write.apply(self.usbintr, INTERRUPTS, 0);
                    self.update_irq();
                }
                // EHCI 1.0 §2.3.4 to §2.3.7: "Writes must be DWord Writes."
                0x2c => {
                    if let Some(val) = write.whole("EHCI FRINDEX", &mut self.violations) {
                        self.frindex = val & 0x3fff;
                    }
                }
                0x30 => {
                    if let Some(val) = write.whole("EHCI CTRLDSSEGMENT", &mut self.violations) {
                        self.ctrldssegment = val;
                    }
                }
                0x34 => {
                    if let Some(val) = write.whole("EHCI PERIODICLISTBASE", &mut self.violations) {
                        self.periodiclistbase = val & !0xfff;
                    }
                }
                0x38 => {
                    if let Some(val) = write.whole("EHCI ASYNCLISTADDR", &mut self.violations) {
                        self.asynclistaddr = val & LINK_ADDRESS;
                    }
                }
                0x60 => {
                    let prev = self.configflag & 1;
                    self.configflag = write.apply(self.configflag, 1, 0);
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
                    let index = ((off - 0x64) / 4) as usize;
                    let changes = PortSc::CONNECT_CHANGE::SET + PortSc::ENABLE_CHANGE::SET;
                    let old = self.read_portsc(index) & !changes.value;
                    self.write_portsc(index, write.apply(old, u32::MAX, 0));
                }
                _ => {}
            }
        }
    }

    fn reset(&mut self) {
        self.hcreset();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use femu_bus::Ram;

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
        let eecp = ehci.read(0x08, Width::B4) >> 8 & 0xff;
        assert_eq!(ehci.pci.read(eecp, Width::B4), 0x0000_0001);

        // The BIOS takes ownership. The capability ID stays read-only.
        ehci.pci.write(eecp, Width::B4, 0x0001_00ff);
        assert_eq!(ehci.pci.read(eecp, Width::B4), 0x0001_0001);
        ehci.pci.write(eecp + 4, Width::B4, 0x003f_e03f);
        assert_eq!(ehci.pci.read(eecp + 4, Width::B4), 0x0000_e03f);

        // The OS requests it with a byte write, which latches bit 29 until
        // firmware writes a one.
        ehci.pci.write(eecp + 3, Width::B1, 0x01);
        assert_eq!(ehci.pci.read(eecp, Width::B4), 0x0101_0001);
        assert_eq!(ehci.pci.read(eecp + 4, Width::B4), 0x2000_e03f);
        ehci.pci.write(eecp + 4, Width::B4, 0x2000_e03f);
        assert_eq!(ehci.pci.read(eecp + 4, Width::B4), 0x0000_e03f);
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
        ehci.process(&mut DmaPort::new(&mut ram, true));

        let token =
            Reg::<u32, QtdToken::Register>::new(ram.read(SEGMENT + 0x2008, Width::B4) as u32);
        // No device answers, so the controller halts the qTD.
        assert!(token.is_set(QtdToken::HALTED) && !token.is_set(QtdToken::ACTIVE));
        assert!(ehci.take_violations().is_empty());
    }

    /// A frame list whose every entry links one interrupt queue head with
    /// S-mask `s_mask` and an active IN qTD for a device nobody plugged in.
    fn periodic_schedule(s_mask: u32) -> Ram {
        let mut ram = Ram::new(0x5000);
        for frame in 0..1024 {
            ram.write(0x1000 + frame * 4, Width::B4, 0x3002);
        }
        ram.write(0x3000, Width::B4, 1);
        ram.write(0x3004, Width::B4, 2 << 12);
        ram.write(0x3008, Width::B4, s_mask.into());
        ram.write(0x3010, Width::B4, 0x4000);
        ram.write(0x4000, Width::B4, 1);
        ram.write(0x4004, Width::B4, 1);
        let token = QtdToken::ACTIVE::SET + QtdToken::PID::In;
        ram.write(0x4008, Width::B4, token.value.into());
        ram
    }

    fn qtd_done(ram: &mut Ram) -> bool {
        let token = Reg::<u32, QtdToken::Register>::new(ram.read(0x4008, Width::B4) as u32);
        !token.is_set(QtdToken::ACTIVE)
    }

    #[test]
    fn a_periodic_queue_head_waits_for_its_microframe() {
        let clock = Clock::new();
        let mut ehci = EhciController::new(EhciConfig::intel_pch(1), clock.clone());
        let mut ram = periodic_schedule(1 << 3);
        ehci.write(0x34, Width::B4, 0x1000);
        ehci.write(0x20, Width::B4, 0x11); // RUN, periodic schedule
        ehci.process(&mut DmaPort::new(&mut ram, true));
        assert!(!qtd_done(&mut ram), "microframe 0 is not in the S-mask");

        // The controller looks again only in the next microframe.
        assert_eq!(ehci.next_tick(), NextTick::At(MICROFRAME_NS));

        // Ticks that come late still run every microframe in between.
        clock.advance(2 * MICROFRAME_NS);
        ehci.process(&mut DmaPort::new(&mut ram, true));
        assert!(
            !qtd_done(&mut ram),
            "microframes 1 and 2 are not in the S-mask"
        );
        clock.advance(2 * MICROFRAME_NS);
        ehci.process(&mut DmaPort::new(&mut ram, true));
        assert!(qtd_done(&mut ram), "microframe 3 is");
    }

    #[test]
    fn frindex_counts_only_while_the_controller_runs() {
        let clock = Clock::new();
        let mut ehci = EhciController::new(EhciConfig::intel_pch(1), clock.clone());
        clock.advance(FRAME_NS);
        ehci.write(0x20, Width::B4, 0x01);
        clock.advance(FRAME_NS);
        assert_eq!(ehci.read(0x2c, Width::B4), 8);
        ehci.write(0x20, Width::B4, 0x00);
        clock.advance(FRAME_NS);
        assert_eq!(ehci.read(0x2c, Width::B4), 8);
        ehci.write(0x20, Width::B4, 0x01);
        clock.advance(MICROFRAME_NS);
        assert_eq!(ehci.read(0x2c, Width::B4), 9);
    }
}
