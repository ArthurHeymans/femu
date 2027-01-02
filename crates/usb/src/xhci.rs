//! Strict xHCI (USB 3.x) host controller model with shared topology, Intel PCH
//! routing, AMD FCH 64-byte contexts, and external PCIe personalities.

use std::cell::Cell;
use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

use femu_bus::{Clock, Device, DmaBus, DmaConfig, DmaPort, DmaView, Line, Reg, SparseRegs, Width};
use femu_pci::{Identity, PcieFunction};
use zerocopy::{FromBytes, FromZeros, Immutable, IntoBytes};

use crate::bus::{ControlPipe, PortOwner, SetupPacket, SharedBus, TransferResult, UsbBus};
use crate::registers::DwordWrite;
use crate::violation::Violation;

#[path = "xhci_wire.rs"]
mod wire;
use wire::{
    CompletionCode, Dci, EndpointContext, EpCtx0, EpUpdate, EventTrb, Iman, SlotContext, SlotCtx0,
    SlotCtx1, SlotCtx2, SlotCtx3, TRB_ADDRESS_DEVICE, TRB_CONFIGURE_EP, TRB_DATA, TRB_DISABLE_SLOT,
    TRB_ENABLE_SLOT, TRB_EVALUATE_CTX, TRB_LINK, TRB_NOOP_CMD, TRB_NORMAL, TRB_RESET_DEVICE,
    TRB_RESET_EP, TRB_SET_TR_DEQ, TRB_SETUP, TRB_STATUS, TRB_STOP_EP, Trb, TrbControl, TrbStatus,
    UsbCmd, UsbSts, parent_route_string, with_context_entries,
};

const SPT_SS_ENABLE: u32 = 0x80b8;
const SPT_DUAL_ROLE_CFG0: u32 = 0x80d8;
const SPT_DUAL_ROLE_CFG1: u32 = 0x80dc;
const SPT_DUAL_ROLE_ID: u32 = 1 << 20;
const SPT_DUAL_ROLE_SW: u32 = 1 << 21;
const SPT_DUAL_ROLE_HOST_ACTIVE: u32 = 1 << 29;
const SPT_USB2_PDO: u32 = 0x84f8;
const SPT_USB3_PDO: u32 = 0x84fc;

/// xHCI MMIO register window size (64 KiB BAR 0).
pub const XHCI_MMIO_LEN: u64 = 0x1_0000;

const CAP_LEN: u64 = 0x20;
const OP_BASE: u64 = CAP_LEN;
const PORT_BASE: u64 = OP_BASE + 0x400;
const XECP_OFFSET: u64 = 0x800;
const RTS_OFFSET: u64 = 0x1000;
const DB_OFFSET: u64 = 0x2000;

/// Register layout offsets for an xHCI controller MMIO aperture.
#[derive(Debug, Clone, Copy)]
pub struct XhciLayout {
    pub cap_len: u64,
    pub port_base: u64,
    pub xecp_offset: u64,
    pub xecp_stride: u64,
    pub rts_offset: u64,
    pub db_offset: u64,
    pub vendor_range: Option<(u64, u64)>,
}

impl Default for XhciLayout {
    fn default() -> Self {
        Self {
            cap_len: CAP_LEN,
            port_base: PORT_BASE,
            xecp_offset: XECP_OFFSET,
            xecp_stride: 0x10,
            rts_offset: RTS_OFFSET,
            db_offset: DB_OFFSET,
            vendor_range: None,
        }
    }
}

impl XhciLayout {
    pub const SUNRISE_POINT_LP: Self = Self {
        cap_len: 0x80,
        port_base: 0x480,
        xecp_offset: 0x8000,
        xecp_stride: 0x20,
        rts_offset: 0x1000,
        db_offset: 0x2000,
        vendor_range: Some((0x8094, 0x8840)),
    };
}

/// Configuration for [`XhciController`].
#[derive(Debug, Clone)]
pub struct XhciConfig {
    /// Intel 7/8/9-series PCH: USB2/USB3 ports stay routed to EHCI until XUSB2PR/USB3_PSSEN.
    pub intel_routing: bool,
    pub usb2_ports: u8,
    pub usb3_ports: u8,
    pub max_slots: u8,
    pub context_size_64: bool,
    pub ac64: bool,
    pub hci_version: u16,
    /// Number of scratchpad buffers requested in `HCSPARAMS2` (validated in `DCBAA[0]` on start).
    pub max_scratchpad: u16,
    /// Report `CC_SUCCESS` with non-zero residual on short TX (models controllers that trigger
    /// Linux's "Successful completion on short TX" handling).
    pub short_tx_reports_success: bool,
    /// Expose USBLEGSUP extended cap with BIOS_OWNED=1 until firmware sets OS_OWNED=1.
    pub bios_owned_handoff: bool,
    pub layout: XhciLayout,
    pub pci_identity: Identity,
}

impl XhciConfig {
    pub fn intel_pch(usb2_ports: u8, usb3_ports: u8) -> Self {
        Self {
            intel_routing: true,
            usb2_ports,
            usb3_ports,
            max_slots: 32,
            context_size_64: false,
            ac64: true,
            hci_version: 0x0100,
            max_scratchpad: 0,
            short_tx_reports_success: false,
            bios_owned_handoff: false,
            layout: XhciLayout::default(),
            pci_identity: Identity {
                vendor: 0x8086,
                device: 0x1e31,
                revision: 0x04,
                class: 0x0c_03_30,
                header_type: 0,
            },
        }
    }

    /// Sunrise Point-LP xHCI (`8086:9d2f`, rev `0x21`, `CAPLENGTH=0x80`,
    /// `PORTS=0x480`, `xECP=0x8000` with 0x20-byte capability stride).
    pub fn sunrise_point_lp(usb2_ports: u8, usb3_ports: u8) -> Self {
        Self {
            intel_routing: false,
            usb2_ports,
            usb3_ports,
            max_slots: 64,
            context_size_64: false,
            ac64: true,
            hci_version: 0x0100,
            max_scratchpad: 0,
            short_tx_reports_success: false,
            bios_owned_handoff: false,
            layout: XhciLayout::SUNRISE_POINT_LP,
            pci_identity: Identity::intel(0x9d2f, 0x21, 0x0c_03_30, 0x80),
        }
    }

    pub fn amd_fch(usb2_ports: u8, usb3_ports: u8) -> Self {
        Self {
            intel_routing: false,
            usb2_ports,
            usb3_ports,
            max_slots: 64,
            context_size_64: true,
            ac64: true,
            hci_version: 0x0110,
            max_scratchpad: 0,
            short_tx_reports_success: false,
            bios_owned_handoff: false,
            layout: XhciLayout::default(),
            pci_identity: Identity {
                vendor: 0x1022,
                device: 0x15b9,
                revision: 0x00,
                class: 0x0c_03_30,
                header_type: 0,
            },
        }
    }

    pub fn renesas_upd720201(usb2_ports: u8, usb3_ports: u8) -> Self {
        Self {
            intel_routing: false,
            usb2_ports,
            usb3_ports,
            max_slots: 32,
            context_size_64: false,
            ac64: true,
            hci_version: 0x0100,
            max_scratchpad: 0,
            short_tx_reports_success: false,
            bios_owned_handoff: false,
            layout: XhciLayout::default(),
            pci_identity: Identity {
                vendor: 0x1912,
                device: 0x0014,
                revision: 0x03,
                class: 0x0c_03_30,
                header_type: 0,
            },
        }
    }

    pub fn asmedia_asm2142(usb2_ports: u8, usb3_ports: u8) -> Self {
        Self {
            intel_routing: false,
            usb2_ports,
            usb3_ports,
            max_slots: 32,
            context_size_64: false,
            ac64: true,
            hci_version: 0x0110,
            max_scratchpad: 0,
            short_tx_reports_success: false,
            bios_owned_handoff: false,
            layout: XhciLayout::default(),
            pci_identity: Identity {
                vendor: 0x1b21,
                device: 0x2142,
                revision: 0x00,
                class: 0x0c_03_30,
                header_type: 0,
            },
        }
    }

    pub fn via_vl805(usb2_ports: u8, usb3_ports: u8) -> Self {
        Self {
            intel_routing: false,
            usb2_ports,
            usb3_ports,
            max_slots: 32,
            context_size_64: false,
            ac64: true,
            hci_version: 0x0100,
            max_scratchpad: 0,
            short_tx_reports_success: false,
            bios_owned_handoff: false,
            layout: XhciLayout::default(),
            pci_identity: Identity {
                vendor: 0x1106,
                device: 0x3483,
                revision: 0x01,
                class: 0x0c_03_30,
                header_type: 0,
            },
        }
    }

    pub fn total_ports(&self) -> u8 {
        self.usb2_ports + self.usb3_ports
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum EpState {
    /// Ring drained; reported to the guest as `Running` (xHCI keeps idle EPs Running).
    #[default]
    Idle,
    /// Woken by a doorbell from `Stopped`; next tick writes `Running` to the guest context.
    Restarting,
    Running,
    SkippingTd,
    /// Explicitly stopped by Stop Endpoint, Reset Endpoint, or Reset Device.
    Stopped,
    Halted,
}

impl EpState {
    fn ctx_state(self) -> EpCtx0::EP_STATE::Value {
        match self {
            Self::Idle | Self::Restarting | Self::Running | Self::SkippingTd => {
                EpCtx0::EP_STATE::Value::Running
            }
            Self::Stopped => EpCtx0::EP_STATE::Value::Stopped,
            Self::Halted => EpCtx0::EP_STATE::Value::Halted,
        }
    }
}

#[derive(Default)]
struct EndpointRing {
    dequeue: u64,
    cycle: bool,
    state: EpState,
    pipe: ControlPipe,
}

impl EndpointRing {
    fn tr_field(&self) -> u64 {
        (self.dequeue & !0xf) | u64::from(self.cycle)
    }
}

struct SlotState {
    root_port: u8,
    route_string: u32,
    usb_addr: u8,
    is_hub: bool,
    hub_configured: bool,
    endpoints: BTreeMap<Dci, EndpointRing>,
}

/// The transfer ring of endpoint `dci` in `slot_id`.
fn endpoint(
    slots: &mut BTreeMap<u8, SlotState>,
    slot_id: u8,
    dci: Dci,
) -> Option<&mut EndpointRing> {
    slots.get_mut(&slot_id)?.endpoints.get_mut(&dci)
}

fn read_wire<T: FromBytes + FromZeros + IntoBytes>(
    dma: &mut DmaView<'_>,
    label: &'static str,
    addr: u64,
    align: u64,
) -> Option<T> {
    let mut val = T::new_zeroed();
    dma.read_bytes(label, addr, align, val.as_mut_bytes())
        .then_some(val)
}

fn write_wire<T: IntoBytes + Immutable>(
    dma: &mut DmaView<'_>,
    label: &'static str,
    addr: u64,
    align: u64,
    val: &T,
) -> bool {
    dma.write_bytes(label, addr, align, val.as_bytes())
}

/// Strict xHCI host controller attached to a [`SharedBus`].
pub struct XhciController {
    pub pci: PcieFunction,
    pub bus: SharedBus,
    config: XhciConfig,
    clock: Clock,
    dma: DmaBus,
    late_completion: Rc<Cell<bool>>,
    irq_line: Option<Line>,
    violations: Vec<Violation>,

    usbcmd: Reg<u32, UsbCmd::Register>,
    usbsts_w1c: Reg<u32, UsbSts::Register>,
    dnctrl: u32,
    crcr: u64,
    cmd_dequeue: u64,
    cmd_cycle: bool,
    dcbaap: u64,
    max_slots_en: u8,

    /// Root ports whose current change bit has already emitted a PSC event.
    psc_reported: BTreeSet<usize>,
    iman: Reg<u32, Iman::Register>,
    imod: u32,
    erstsz: u32,
    erstba: u64,
    erdp: u64,
    event_ring_base: u64,
    event_ring_size: u32,
    event_enqueue: u32,
    event_cycle: bool,
    events_since_erdp: u32,

    slots: BTreeMap<u8, SlotState>,
    next_usb_addr: u8,
    pending_cmd_doorbell: bool,
    last_xusb2pr: u32,
    last_usb3_pssen: u32,
    usblegsup: u32,
    scratchpad_checked: bool,
    vendor_regs: SparseRegs,
}

impl XhciController {
    pub fn new(config: XhciConfig, clock: Clock) -> Self {
        let initial_owner = if config.intel_routing {
            PortOwner::Ehci
        } else {
            PortOwner::Xhci
        };
        let bus = UsbBus::new_shared(usize::from(config.total_ports()), true, initial_owner);
        Self::with_shared_bus(config, clock, bus)
    }

    fn init_intel_routing_regs(pci: &mut PcieFunction, config: &XhciConfig) {
        if !config.intel_routing {
            return;
        }
        let mask = |ports: u8| {
            1u32.checked_shl(u32::from(ports))
                .map_or(u32::MAX, |v| v - 1)
        };
        let usb2_mask = mask(config.usb2_ports);
        let usb3_mask = mask(config.usb3_ports);
        pci.write(0xd4, Width::B4, u64::from(usb2_mask));
        pci.write(0xdc, Width::B4, u64::from(usb3_mask));
        pci.write(0xd0, Width::B4, 0);
        pci.write(0xd8, Width::B4, 0);
    }

    pub fn with_shared_bus(config: XhciConfig, clock: Clock, bus: SharedBus) -> Self {
        let total = config.total_ports();
        assert!((1..=32).contains(&total));
        let mut pci = PcieFunction::new(config.pci_identity);
        pci.header.set_mmio64_bar(0, XHCI_MMIO_LEN as u32, false);
        Self::init_intel_routing_regs(&mut pci, &config);

        let dma = DmaBus::new(if config.ac64 {
            DmaConfig::BIT64
        } else {
            DmaConfig::BIT32
        });

        let usblegsup = if config.bios_owned_handoff {
            0x0001_0001 // Cap ID=1 (USB Legacy Support), Next=0, HC BIOS Owned=1 (bit 16)
        } else {
            0
        };

        let vendor_regs = Self::initial_vendor_regs(&config);

        Self {
            pci,
            bus,
            config,
            clock,
            dma,
            late_completion: Rc::default(),
            irq_line: None,
            violations: Vec::new(),
            usbcmd: Reg::new(0),
            usbsts_w1c: Reg::new(0),
            dnctrl: 0,
            crcr: 0,
            cmd_dequeue: 0,
            cmd_cycle: true,
            dcbaap: 0,
            max_slots_en: 0,
            psc_reported: BTreeSet::new(),
            iman: Reg::new(0),
            imod: 0,
            erstsz: 0,
            erstba: 0,
            erdp: 0,
            event_ring_base: 0,
            event_ring_size: 0,
            event_enqueue: 0,
            event_cycle: true,
            events_since_erdp: 0,
            slots: BTreeMap::new(),
            next_usb_addr: 1,
            pending_cmd_doorbell: false,
            last_xusb2pr: 0,
            last_usb3_pssen: 0,
            usblegsup,
            scratchpad_checked: false,
            vendor_regs,
        }
    }

    fn initial_vendor_regs(config: &XhciConfig) -> SparseRegs {
        let mut regs = SparseRegs::new();
        if config.layout.vendor_range.is_some() {
            // Host-only default: DUAL_ROLE_CFG1.HOST_ACTIVE = 1, all USB3 ports enabled.
            regs.set_u32(SPT_DUAL_ROLE_CFG1, SPT_DUAL_ROLE_HOST_ACTIVE);
            let ss_mask = (1u32 << config.usb3_ports).saturating_sub(1);
            regs.set_u32(SPT_SS_ENABLE, ss_mask);
        }
        regs
    }

    fn port_disabled_by_vendor(&self, index: usize) -> bool {
        if self.config.layout.vendor_range.is_none() {
            return false;
        }
        let usb2 = usize::from(self.config.usb2_ports);
        if index < usb2 {
            self.vendor_regs.get_u32(SPT_USB2_PDO) & (1u32 << index) != 0
        } else {
            let ss_idx = index - usb2;
            let pdo = self.vendor_regs.get_u32(SPT_USB3_PDO) & (1u32 << ss_idx) != 0;
            let ss_en = self.vendor_regs.get_u32(SPT_SS_ENABLE) & (1u32 << ss_idx) != 0;
            pdo || !ss_en
        }
    }

    pub fn violations(&self) -> &[Violation] {
        &self.violations
    }

    pub fn take_violations(&mut self) -> Vec<Violation> {
        let mut out = std::mem::take(&mut self.violations);
        out.extend(self.dma.take_violations().into_iter().map(Violation::Dma));
        out
    }

    /// Connects a PCI INTx interrupt line driven by `USBCMD.INTE && IMAN.IE && IMAN.IP`.
    pub fn with_irq_line(mut self, line: Line) -> Self {
        self.irq_line = Some(line);
        self.update_irq();
        self
    }

    /// Also run every tick, so a change of `COMMAND.INTX_DISABLE` takes effect.
    pub(crate) fn update_irq(&self) {
        femu_pci::update_intx_line(
            self.irq_line.as_ref(),
            self.interrupt_pending(),
            self.pci.header.command.get(),
        );
    }

    fn set_usbcmd(&mut self, value: u32) {
        self.usbcmd.set(value);
        self.update_irq();
    }

    fn set_iman(&mut self, value: u32) {
        self.iman.set(value);
        self.update_irq();
    }

    fn clear_iman_ip(&mut self) {
        self.iman.modify(Iman::IP::CLEAR);
        self.update_irq();
    }

    fn latch_event_irq(&mut self) {
        self.usbsts_w1c.modify(UsbSts::EINT::SET);
        self.iman.modify(Iman::IP::SET);
        self.update_irq();
    }

    /// True when an enabled interrupt is pending and PCI MSI is configured.
    pub fn msi_pending(&self) -> bool {
        self.interrupt_pending() && self.pci.msi_message().is_some()
    }

    /// Clears `IMAN.IP` after an MSI is delivered (xHCI `ip_autoclear`).
    pub fn msi_delivered(&mut self) {
        self.clear_iman_ip();
    }

    /// True when Interrupter 0 has a pending, enabled interrupt (`IMAN.IP & IMAN.IE`)
    /// and controller-wide interrupts are enabled (`USBCMD.INTE`).
    pub fn interrupt_pending(&self) -> bool {
        self.usbcmd.is_set(UsbCmd::INTE) && self.iman.is_set(Iman::IP) && self.iman.is_set(Iman::IE)
    }

    pub fn set_handoff_quiesced(&mut self, quiesced: bool) {
        self.dma.set_quiesced(quiesced);
    }

    pub fn check_quiesced(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if self.usbcmd.is_set(UsbCmd::RS) {
            errs.push("xHCI USBCMD.RS is still set after handoff".into());
        }
        if self.usbcmd.is_set(UsbCmd::INTE) {
            errs.push("xHCI USBCMD.INTE is still set after handoff".into());
        }
        for v in self.violations() {
            errs.push(v.to_string());
        }
        for v in self.dma.violations() {
            errs.push(format!("xHCI {v}"));
        }
        if errs.is_empty() { Ok(()) } else { Err(errs) }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        self.bus.borrow().next_event_ns()
    }

    /// Set it to complete a command nobody waits for any more, as a controller
    /// does after its driver timed out and went on.
    pub fn late_completion(&self) -> Rc<Cell<bool>> {
        Rc::clone(&self.late_completion)
    }

    fn context_stride(&self) -> u64 {
        if self.config.context_size_64 { 64 } else { 32 }
    }

    /// Synchronizes Intel PCH `XUSB2PR`/`USB3_PSSEN` PCI config registers into `SharedBus` ownership.
    fn sync_intel_routing(&mut self) {
        if !self.config.intel_routing {
            return;
        }
        let xusb2prm = self.pci.read(0xd4, Width::B4) as u32;
        let usb3prm = self.pci.read(0xdc, Width::B4) as u32;
        let xusb2pr = (self.pci.read(0xd0, Width::B4) as u32) & xusb2prm;
        let usb3_pssen = (self.pci.read(0xd8, Width::B4) as u32) & usb3prm;
        if xusb2pr == self.last_xusb2pr && usb3_pssen == self.last_usb3_pssen {
            return;
        }
        self.last_xusb2pr = xusb2pr;
        self.last_usb3_pssen = usb3_pssen;
        let mut bus = self.bus.borrow_mut();
        for i in 0..usize::from(self.config.usb2_ports) {
            let owner = if (xusb2pr & (1 << i)) != 0 {
                PortOwner::Xhci
            } else {
                PortOwner::Ehci
            };
            bus.set_owner(i, owner);
        }
        for j in 0..usize::from(self.config.usb3_ports) {
            let idx = usize::from(self.config.usb2_ports) + j;
            let owner = if (usb3_pssen & (1 << j)) != 0 {
                PortOwner::Xhci
            } else {
                PortOwner::Ehci
            };
            bus.set_owner(idx, owner);
        }
    }

    fn is_usb3_port(&self, port_idx: usize) -> bool {
        port_idx >= usize::from(self.config.usb2_ports)
    }

    fn read_portsc(&mut self, index: usize) -> u32 {
        self.sync_intel_routing();
        let is_usb3 = self.is_usb3_port(index);
        let bus = self.bus.borrow();
        let Some(port) = bus.ports.get(index) else {
            return 0;
        };
        let mut val = 1u32 << 9; // HCCPARAMS1.PPC == 0 => PP is read-only 1
        if port.owner != PortOwner::Xhci || self.port_disabled_by_vendor(index) {
            return val | (5 << 5); // PLS=RxDetect
        }
        if port.is_connected() {
            val |= 1 << 0; // CCS
            if let Some(dev) = port.device.as_ref() {
                val |= u32::from(dev.speed().xhci_speed_id()) << 10;
            }
            if port.is_enabled() {
                val |= 1 << 1; // PED, PLS=U0
            } else {
                val |= 7 << 5; // PLS=Polling
            }
        } else {
            val |= 5 << 5; // PLS=RxDetect
        }
        if port.is_resetting() {
            val |= 1 << 4;
        }
        if port.connect_change {
            val |= 1 << 17;
        }
        if port.enable_change {
            val |= 1 << 18;
        }
        if port.reset_change {
            val |= 1 << 21;
            if is_usb3 {
                val |= 1 << 19;
            }
        }
        val
    }

    fn write_portsc(&mut self, index: usize, value: u32) {
        self.sync_intel_routing();
        let w1c_bits = value & ((1 << 17) | (1 << 18) | (1 << 19) | (1 << 21) | (1 << 22));
        if w1c_bits != 0 && (value & (1 << 1)) != 0 {
            self.violations.push(Violation::XhciPortscPedClobber {
                port: index as u8 + 1,
                value,
            });
        }
        if self.port_disabled_by_vendor(index) {
            return;
        }
        let mut bus = self.bus.borrow_mut();
        let Some(port) = bus.ports.get_mut(index) else {
            return;
        };
        if port.owner != PortOwner::Xhci {
            return;
        }
        if value & (1 << 1) != 0 {
            port.disable();
        }
        if value & (1 << 17) != 0 {
            port.connect_change = false;
        }
        if value & (1 << 18) != 0 {
            port.enable_change = false;
        }
        if value & ((1 << 19) | (1 << 21)) != 0 {
            port.reset_change = false;
        }
        if !(port.connect_change || port.enable_change || port.reset_change) {
            self.psc_reported.remove(&index);
        }
        // Note: HCCPARAMS1.PPC == 0, so PP (bit 9) is read-only 1 and ignored on write.
        if value & ((1 << 4) | (1 << 31)) != 0 {
            port.finish_reset(true);
        }
    }

    fn hcrst(&mut self) {
        self.usbcmd.set(0);
        self.usbsts_w1c.set(0);
        self.dnctrl = 0;
        self.crcr = 0;
        self.cmd_dequeue = 0;
        self.cmd_cycle = true;
        self.dcbaap = 0;
        self.max_slots_en = 0;
        self.psc_reported.clear();
        self.iman.set(0);
        self.imod = 0;
        self.erstsz = 0;
        self.erstba = 0;
        self.erdp = 0;
        self.event_ring_base = 0;
        self.event_ring_size = 0;
        self.event_enqueue = 0;
        self.event_cycle = true;
        self.events_since_erdp = 0;
        self.slots.clear();
        self.next_usb_addr = 1;
        self.pending_cmd_doorbell = false;
        self.scratchpad_checked = false;
        self.update_irq();
        self.sync_intel_routing();
        let usb2_ports = usize::from(self.config.usb2_ports);
        let mut bus = self.bus.borrow_mut();
        for (idx, port) in bus.ports.iter_mut().enumerate() {
            if port.owner == PortOwner::Xhci {
                port.set_power(true);
                // xHCI §4.19.1.2: USB2 ports start Disabled after HCRST until reset;
                // USB3 ports train to Enabled automatically when connected.
                if idx < usb2_ports {
                    port.disable();
                } else if port.is_connected() {
                    port.finish_reset(true);
                }
                port.reset_change = false;
                port.connect_change = port.is_connected();
            }
        }
    }

    pub fn process(&mut self, port: &mut DmaPort<'_>) {
        self.sync_intel_routing();
        let now = self.clock.now();
        self.bus.borrow_mut().tick(now);
        if !port.is_master() {
            return;
        }

        if self.event_ring_base == 0
            && self.erstba != 0
            && self.erstsz > 0
            && let (Some(base), Some(size)) = {
                let mut dma = self.dma.view(port);
                (
                    dma.read_u64("xhci_erst_base", self.erstba, 64),
                    dma.read_u32("xhci_erst_size", self.erstba + 8, 4),
                )
            }
        {
            self.event_ring_base = base & !0x3f;
            self.event_ring_size = size & 0xffff;
            self.event_enqueue = 0;
            self.event_cycle = true;
        }

        if !self.usbcmd.is_set(UsbCmd::RS) {
            return;
        }

        if self.event_ring_base != 0 && self.event_ring_size != 0 && self.late_completion.take() {
            let event = EventTrb::CommandCompletion {
                trb_addr: 0,
                cc: CompletionCode::Success,
                slot_id: 0,
            };
            self.post_event(port, event);
        }

        // Emit Port Status Change events (TRB type 34) once per 0->1 change-bit transition.
        if self.event_ring_base != 0 && self.event_ring_size != 0 {
            let mut emit = Vec::new();
            {
                let bus = self.bus.borrow();
                for (i, port) in bus.ports.iter().enumerate() {
                    let changed = port.owner == PortOwner::Xhci
                        && (port.connect_change || port.enable_change || port.reset_change);
                    if changed {
                        if !self.psc_reported.contains(&i) {
                            emit.push(i);
                        }
                    } else {
                        self.psc_reported.remove(&i);
                    }
                }
            }
            for port_idx in emit {
                if self.post_event(
                    port,
                    EventTrb::PortStatusChange {
                        port_id: port_idx as u8 + 1,
                    },
                ) {
                    self.psc_reported.insert(port_idx);
                }
            }
        }

        if self.config.bios_owned_handoff && (self.usblegsup & (1 << 16)) != 0 {
            self.violations.push(Violation::XhciBiosOwnedActive);
            self.usblegsup &= !(1 << 16); // report once
        }

        if self.config.max_scratchpad > 0 && !self.scratchpad_checked {
            self.scratchpad_checked = true;
            let mut dma = self.dma.view(port);
            let array_ptr = dma.read_u64("xhci_dcbaa0", self.dcbaap, 64).unwrap_or(0);
            let mut valid = array_ptr != 0 && array_ptr.is_multiple_of(64);
            if valid {
                for i in 0..u64::from(self.config.max_scratchpad) {
                    let buf = dma
                        .read_u64("xhci_scratchpad_entry", array_ptr + i * 8, 8)
                        .unwrap_or(0);
                    if buf == 0 || !buf.is_multiple_of(4096) {
                        valid = false;
                        break;
                    }
                }
            }
            if !valid {
                self.violations.push(Violation::XhciMissingScratchpad {
                    expected: self.config.max_scratchpad,
                    array_ptr,
                });
            }
        }

        if self.pending_cmd_doorbell {
            self.pending_cmd_doorbell = false;
            self.process_command_ring(port);
        }

        // Poll all active transfer rings (Running or SkippingTd).
        let eps: Vec<(u8, Dci)> = self
            .slots
            .iter()
            .flat_map(|(&slot_id, slot)| {
                slot.endpoints
                    .iter()
                    .filter(|(_, ep)| {
                        matches!(
                            ep.state,
                            EpState::Restarting | EpState::Running | EpState::SkippingTd
                        )
                    })
                    .map(move |(&dci, _)| (slot_id, dci))
            })
            .collect();
        for (slot_id, dci) in eps {
            self.process_transfer_ring(port, slot_id, dci);
        }
    }

    fn output_ctx_addr(&mut self, port: &mut DmaPort<'_>, slot_id: u8) -> Option<u64> {
        self.dma
            .view(port)
            .read_u64("xhci_dcbaa", self.dcbaap + u64::from(slot_id) * 8, 8)
            .filter(|&addr| addr != 0)
    }

    /// Mirrors an endpoint's internal state and dequeue pointer into the guest Output Device Context.
    fn sync_endpoint_context(&mut self, port: &mut DmaPort<'_>, slot_id: u8, dci: Dci) {
        let Some((state, tr)) = self
            .slots
            .get(&slot_id)
            .and_then(|s| s.endpoints.get(&dci))
            .map(|ep| (ep.state.ctx_state(), ep.tr_field()))
        else {
            return;
        };
        let stride = self.context_stride();
        let Some(out_ctx) = self.output_ctx_addr(port, slot_id) else {
            return;
        };
        let out_ep = dci.output_offset(out_ctx, stride);
        let mut dma = self.dma.view(port);
        if let Some(mut ctx) = read_wire::<EndpointContext>(&mut dma, "xhci_sync_ep", out_ep, 32) {
            ctx = ctx.with_state(state);
            ctx.tr = tr.into();
            write_wire(&mut dma, "xhci_sync_ep", out_ep, 32, &ctx);
        }
    }

    fn post_event(&mut self, port: &mut DmaPort<'_>, event: EventTrb) -> bool {
        if self.event_ring_base == 0 || self.event_ring_size == 0 {
            return false;
        }
        // Check true ring occupancy against ERDP (hardware holds at most size - 1 unread events).
        let erdp_idx = if self.erdp >= self.event_ring_base {
            let delta = (self.erdp - self.event_ring_base) / 16;
            if delta < u64::from(self.event_ring_size) {
                delta as u32
            } else {
                0
            }
        } else {
            0
        };
        let next_enqueue = (self.event_enqueue + 1) % self.event_ring_size;
        if self.events_since_erdp > 0 && next_enqueue == erdp_idx {
            self.violations.push(Violation::XhciEventRingFull {
                enqueue: self.event_enqueue,
                erdp: self.erdp,
            });
            return false;
        }
        let addr = self.event_ring_base + u64::from(self.event_enqueue) * 16;
        let trb = event.into_trb(self.event_cycle);
        if !write_wire(&mut self.dma.view(port), "xhci_ev", addr, 16, &trb) {
            return false;
        }

        self.events_since_erdp = self.events_since_erdp.saturating_add(1);
        self.event_enqueue += 1;
        if self.event_enqueue >= self.event_ring_size {
            self.event_enqueue = 0;
            self.event_cycle = !self.event_cycle;
        }
        self.latch_event_irq();
        true
    }

    /// Halts the endpoint, updates its Output Device Context, and reports why.
    /// The dequeue pointer stays on the failed TRB: firmware must send Reset Endpoint
    /// and Set TR Dequeue Pointer.
    fn halt_ep(&mut self, port: &mut DmaPort<'_>, event: EventTrb) {
        if let EventTrb::Transfer { slot_id, dci, .. } = event {
            if let Some(ep) = endpoint(&mut self.slots, slot_id, dci) {
                ep.state = EpState::Halted;
            }
            self.sync_endpoint_context(port, slot_id, dci);
        }
        self.post_event(port, event);
    }

    fn process_command_ring(&mut self, port: &mut DmaPort<'_>) {
        for _ in 0..64 {
            let trb_addr = self.cmd_dequeue;
            let Some(trb) = read_wire::<Trb>(&mut self.dma.view(port), "xhci_cmd", trb_addr, 16)
            else {
                break;
            };
            if trb.cycle() != self.cmd_cycle {
                break;
            }
            if trb.kind() == TRB_LINK {
                let (target, toggle) = trb.link_target();
                self.cmd_dequeue = target;
                if toggle {
                    self.cmd_cycle = !self.cmd_cycle;
                }
                continue;
            }

            self.cmd_dequeue += 16;
            let ctrl = trb.control();
            let slot_id = ctrl.read(TrbControl::SLOT_ID) as u8;
            let param = trb.param();

            let (cc, out_slot) = match trb.kind() {
                TRB_ENABLE_SLOT => self.cmd_enable_slot(),
                TRB_DISABLE_SLOT => {
                    self.slots.remove(&slot_id);
                    (CompletionCode::Success, slot_id)
                }
                TRB_ADDRESS_DEVICE => {
                    self.cmd_address_device(port, slot_id, param, ctrl.is_set(TrbControl::BSR))
                }
                TRB_CONFIGURE_EP => self.cmd_configure_endpoint(port, slot_id, param),
                TRB_EVALUATE_CTX => self.cmd_evaluate_context(port, slot_id, param),
                TRB_RESET_EP | TRB_STOP_EP | TRB_SET_TR_DEQ => {
                    let Some(dci) = Dci::new(ctrl.read(TrbControl::EP_ID) as u8) else {
                        self.post_event(
                            port,
                            EventTrb::CommandCompletion {
                                trb_addr,
                                cc: CompletionCode::TrbError,
                                slot_id,
                            },
                        );
                        continue;
                    };
                    if let Some(ep) = endpoint(&mut self.slots, slot_id, dci) {
                        match trb.kind() {
                            TRB_RESET_EP => {
                                if ep.state != EpState::Halted {
                                    self.violations.push(Violation::XhciInvalidEndpointState {
                                        slot_id,
                                        dci: dci.get(),
                                        cmd: "ResetEndpoint",
                                        halted: false,
                                    });
                                }
                                ep.state = EpState::Stopped;
                            }
                            TRB_STOP_EP => {
                                if matches!(
                                    ep.state,
                                    EpState::Idle
                                        | EpState::Restarting
                                        | EpState::Running
                                        | EpState::SkippingTd
                                ) {
                                    ep.state = EpState::Stopped;
                                }
                            }
                            _ => {
                                if ep.state != EpState::Stopped {
                                    self.violations.push(Violation::XhciInvalidEndpointState {
                                        slot_id,
                                        dci: dci.get(),
                                        cmd: "SetTrDequeue",
                                        halted: ep.state == EpState::Halted,
                                    });
                                }
                                ep.dequeue = param & !0xf;
                                ep.cycle = param & 1 != 0;
                            }
                        }
                        self.sync_endpoint_context(port, slot_id, dci);
                        (CompletionCode::Success, slot_id)
                    } else {
                        (CompletionCode::SlotNotEnabled, slot_id)
                    }
                }
                TRB_RESET_DEVICE => self.cmd_reset_device(port, slot_id),
                TRB_NOOP_CMD => (CompletionCode::Success, 0),
                other => {
                    self.violations
                        .push(Violation::XhciUnknownCommandTrb { trb_type: other });
                    (CompletionCode::TrbError, slot_id)
                }
            };

            self.post_event(
                port,
                EventTrb::CommandCompletion {
                    trb_addr,
                    cc,
                    slot_id: out_slot,
                },
            );
        }
    }

    fn cmd_enable_slot(&mut self) -> (CompletionCode, u8) {
        let limit = self.max_slots_en.min(self.config.max_slots);
        for id in 1..=limit {
            if let std::collections::btree_map::Entry::Vacant(entry) = self.slots.entry(id) {
                entry.insert(SlotState {
                    root_port: 0,
                    route_string: 0,
                    usb_addr: 0,
                    is_hub: false,
                    hub_configured: false,
                    endpoints: BTreeMap::new(),
                });
                return (CompletionCode::Success, id);
            }
        }
        (CompletionCode::NoSlots, 0)
    }

    fn cmd_address_device(
        &mut self,
        port: &mut DmaPort<'_>,
        slot_id: u8,
        input_ctx: u64,
        bsr: bool,
    ) -> (CompletionCode, u8) {
        if !self.slots.contains_key(&slot_id) {
            return (CompletionCode::SlotNotEnabled, slot_id);
        }
        let stride = self.context_stride();
        let Some(slot_ctx_addr) = input_ctx.checked_add(stride) else {
            return (CompletionCode::TrbError, slot_id);
        };
        let ep0_ctx_addr = Dci::EP0.input_offset(input_ctx, stride);

        let (Some(in_slot), Some(in_ep0)) = ({
            let mut dma = self.dma.view(port);
            (
                read_wire::<SlotContext>(&mut dma, "xhci_sc", slot_ctx_addr, 32),
                read_wire::<EndpointContext>(&mut dma, "xhci_ep0", ep0_ctx_addr, 32),
            )
        }) else {
            return (CompletionCode::TrbError, slot_id);
        };

        let sc0 = Reg::<u32, SlotCtx0::Register>::new(in_slot.dw0.get());
        let sc1 = Reg::<u32, SlotCtx1::Register>::new(in_slot.dw1.get());
        let sc2 = Reg::<u32, SlotCtx2::Register>::new(in_slot.dw2.get());
        let route_string = sc0.read(SlotCtx0::ROUTE_STRING);
        let speed_id = sc0.read(SlotCtx0::SPEED) as u8;
        let root_port = sc1.read(SlotCtx1::ROOT_PORT) as u8;
        let tt_hub_slot_id = sc2.read(SlotCtx2::TT_HUB_SLOT) as u8;
        let tt_port_num = sc2.read(SlotCtx2::TT_PORT) as u8;

        // Validate EP0 Max Packet Size against port speed.
        let actual_mps = in_ep0.max_packet_size();
        let valid = match speed_id {
            2 => actual_mps == 8,                        // Low-Speed
            1 => matches!(actual_mps, 8 | 16 | 32 | 64), // Full-Speed
            3 => actual_mps == 64,                       // High-Speed
            4 | 5 => actual_mps == 512,                  // SuperSpeed
            _ => actual_mps > 0,
        };
        if !valid {
            let expected = match speed_id {
                2 => 8,
                4 | 5 => 512,
                _ => 64,
            };
            self.violations.push(Violation::XhciWrongEp0Mps {
                slot_id,
                expected,
                actual: actual_mps,
            });
        }

        let ep0_tr = in_ep0.tr.get();
        let addr = if bsr {
            0
        } else {
            let a = self.next_usb_addr;
            self.next_usb_addr = (self.next_usb_addr % 127) + 1;
            a
        };

        let (is_hub, tt_parent) = {
            let mut bus = self.bus.borrow_mut();
            let Some(dev) =
                bus.find_by_route_for_owner_mut(PortOwner::Xhci, root_port, route_string)
            else {
                return (CompletionCode::UsbXactErr, slot_id);
            };
            if !bsr {
                dev.set_address(addr);
            }
            let is_hub = dev.as_hub().is_some();
            // Walk the real bus to find the nearest High-Speed hub parent (if any).
            let tt_parent = if !bsr && route_string != 0 && (speed_id == 1 || speed_id == 2) {
                bus.split_parent_for_owner(PortOwner::Xhci, addr)
            } else {
                None
            };
            (is_hub, tt_parent)
        };

        // Check immediate parent hub configuration for any routed child (including HS/SS).
        if route_string != 0 {
            let parent_route = parent_route_string(route_string);
            if let Some((&parent_slot, parent)) = self.slots.iter().find(|(_, s)| {
                s.root_port == root_port && s.route_string == parent_route && s.is_hub
            }) && !parent.hub_configured
            {
                self.violations.push(Violation::XhciHubSlotContextInvalid {
                    slot_id: parent_slot,
                    hub_flag: false,
                    num_ports: 0,
                });
            }
        }

        if let Some((expected_hub_addr, expected_port)) = tt_parent {
            let parent_slot = self
                .slots
                .iter()
                .find(|(_, s)| s.usb_addr == expected_hub_addr && s.is_hub)
                .map(|(&id, s)| (id, s.hub_configured));
            if let Some((expected_slot, hub_configured)) = parent_slot {
                if !hub_configured {
                    self.violations.push(Violation::XhciHubSlotContextInvalid {
                        slot_id: expected_slot,
                        hub_flag: false,
                        num_ports: 0,
                    });
                }
                if tt_hub_slot_id == 0 || tt_port_num == 0 {
                    self.violations.push(Violation::XhciSplitDeviceMissingTt {
                        slot_id,
                        tt_hub_slot_id,
                        tt_port_num,
                    });
                } else if tt_hub_slot_id != expected_slot || tt_port_num != expected_port {
                    self.violations.push(Violation::XhciSplitWrongTt {
                        slot_id,
                        expected_slot,
                        expected_port,
                        actual_slot: tt_hub_slot_id,
                        actual_port: tt_port_num,
                    });
                }
            }
        }

        let slot = self.slots.get_mut(&slot_id).unwrap();
        slot.root_port = root_port;
        slot.route_string = route_string;
        slot.usb_addr = addr;
        slot.is_hub = is_hub;
        slot.endpoints.insert(
            Dci::EP0,
            EndpointRing {
                dequeue: ep0_tr & !0xf,
                cycle: ep0_tr & 1 != 0,
                ..EndpointRing::default()
            },
        );

        if let Some(out_ctx) = self.output_ctx_addr(port, slot_id) {
            let slot_state = if bsr {
                SlotCtx3::SLOT_STATE::Value::Default
            } else {
                SlotCtx3::SLOT_STATE::Value::Addressed
            };
            let out_slot = SlotContext::new(
                in_slot.dw0.get(),
                in_slot.dw1.get(),
                in_slot.dw2.get(),
                addr,
                slot_state,
            );
            // xHCI §6.2.3: copy Input EP0 Context and mark it Running in Output Device Context.
            let out_ep0 = in_ep0.with_state(EpCtx0::EP_STATE::Value::Running);
            let mut dma = self.dma.view(port);
            write_wire(&mut dma, "xhci_out_sc", out_ctx, 32, &out_slot);
            write_wire(
                &mut dma,
                "xhci_out_ep0",
                Dci::EP0.output_offset(out_ctx, stride),
                32,
                &out_ep0,
            );
        }

        (CompletionCode::Success, slot_id)
    }

    fn cmd_reset_device(&mut self, port: &mut DmaPort<'_>, slot_id: u8) -> (CompletionCode, u8) {
        let Some(slot) = self.slots.get_mut(&slot_id) else {
            return (CompletionCode::SlotNotEnabled, slot_id);
        };
        let dropped: Vec<Dci> = slot
            .endpoints
            .keys()
            .copied()
            .filter(|&d| d.get() >= 2)
            .collect();
        slot.usb_addr = 0;
        slot.hub_configured = false;
        slot.endpoints.retain(|&d, _| d == Dci::EP0);
        if let Some(ep0) = slot.endpoints.get_mut(&Dci::EP0) {
            ep0.state = EpState::Stopped;
            ep0.pipe = ControlPipe::default();
        }
        let stride = self.context_stride();
        if let Some(out_ctx) = self.output_ctx_addr(port, slot_id) {
            let mut dma = self.dma.view(port);
            if let Some(sc) = read_wire::<SlotContext>(&mut dma, "xhci_rst_sc", out_ctx, 32) {
                let updated = SlotContext::new(
                    with_context_entries(sc.dw0.get(), 1),
                    sc.dw1.get(),
                    sc.dw2.get(),
                    0,
                    SlotCtx3::SLOT_STATE::Value::Default,
                );
                write_wire(&mut dma, "xhci_rst_sc", out_ctx, 32, &updated);
            }
            for dci in dropped {
                write_wire(
                    &mut dma,
                    "xhci_rst_ep",
                    dci.output_offset(out_ctx, stride),
                    32,
                    &EndpointContext::disabled(),
                );
            }
        }
        self.sync_endpoint_context(port, slot_id, Dci::EP0);
        (CompletionCode::Success, slot_id)
    }

    fn cmd_configure_endpoint(
        &mut self,
        port: &mut DmaPort<'_>,
        slot_id: u8,
        input_ctx: u64,
    ) -> (CompletionCode, u8) {
        let stride = self.context_stride();
        let (Some(drop_flags), Some(add_flags), Some(in_slot)) = ({
            let mut dma = self.dma.view(port);
            (
                dma.read_u32("xhci_icc_drop", input_ctx, 4),
                dma.read_u32("xhci_icc_add", input_ctx + 4, 4),
                read_wire::<SlotContext>(&mut dma, "xhci_cfg_sc", input_ctx + stride, 32),
            )
        }) else {
            return (CompletionCode::TrbError, slot_id);
        };

        let Some(slot) = self.slots.get_mut(&slot_id) else {
            return (CompletionCode::SlotNotEnabled, slot_id);
        };

        if slot.is_hub {
            let sc0 = Reg::<u32, SlotCtx0::Register>::new(in_slot.dw0.get());
            let sc1 = Reg::<u32, SlotCtx1::Register>::new(in_slot.dw1.get());
            let hub_flag = sc0.is_set(SlotCtx0::HUB);
            let num_ports = sc1.read(SlotCtx1::NUM_PORTS) as u8;
            if hub_flag {
                if num_ports == 0 {
                    self.violations.push(Violation::XhciHubSlotContextInvalid {
                        slot_id,
                        hub_flag,
                        num_ports,
                    });
                } else {
                    slot.hub_configured = true;
                }
            }
        }

        let mut ep_updates: Vec<EpUpdate> = Vec::new();
        for raw_dci in 2..=31u8 {
            let dci = Dci::new(raw_dci).unwrap();
            let dci_bit = 1u32 << raw_dci;
            if drop_flags & dci_bit != 0 && add_flags & dci_bit == 0 {
                slot.endpoints.remove(&dci);
                ep_updates.push(EpUpdate {
                    dci,
                    ctx: EndpointContext::disabled(),
                });
            }
            if add_flags & dci_bit != 0 {
                let ep_ctx_addr = dci.input_offset(input_ctx, stride);
                let Some(in_ep) = read_wire::<EndpointContext>(
                    &mut self.dma.view(port),
                    "xhci_ep_ctx",
                    ep_ctx_addr,
                    32,
                ) else {
                    return (CompletionCode::TrbError, slot_id);
                };
                let tr = in_ep.tr.get();
                slot.endpoints.insert(
                    dci,
                    EndpointRing {
                        dequeue: tr & !0xf,
                        cycle: tr & 1 != 0,
                        ..EndpointRing::default()
                    },
                );
                ep_updates.push(EpUpdate {
                    dci,
                    ctx: in_ep.with_state(EpCtx0::EP_STATE::Value::Running),
                });
            }
        }
        let slot_addr = slot.usb_addr;
        let max_dci = slot
            .endpoints
            .keys()
            .copied()
            .map(Dci::get)
            .max()
            .unwrap_or(1);
        let slot_state = if max_dci >= 2 {
            SlotCtx3::SLOT_STATE::Value::Configured
        } else {
            SlotCtx3::SLOT_STATE::Value::Addressed
        };
        if let Some(out_ctx) = self.output_ctx_addr(port, slot_id) {
            let mut dma = self.dma.view(port);
            let out_slot = SlotContext::new(
                with_context_entries(in_slot.dw0.get(), max_dci),
                in_slot.dw1.get(),
                in_slot.dw2.get(),
                slot_addr,
                slot_state,
            );
            write_wire(&mut dma, "xhci_cfg_out_sc", out_ctx, 32, &out_slot);
            for upd in ep_updates {
                let out_ep = upd.dci.output_offset(out_ctx, stride);
                write_wire(&mut dma, "xhci_cfg_out_ep", out_ep, 32, &upd.ctx);
            }
        }
        (CompletionCode::Success, slot_id)
    }

    fn cmd_evaluate_context(
        &mut self,
        port: &mut DmaPort<'_>,
        slot_id: u8,
        input_ctx: u64,
    ) -> (CompletionCode, u8) {
        let stride = self.context_stride();
        let (Some(add_addr), Some(sc_addr)) =
            (input_ctx.checked_add(4), input_ctx.checked_add(stride))
        else {
            return (CompletionCode::TrbError, slot_id);
        };
        let Some(add_flags) = self.dma.view(port).read_u32("xhci_eval_add", add_addr, 4) else {
            return (CompletionCode::TrbError, slot_id);
        };
        if add_flags & 1 != 0
            && let Some(in_slot) =
                read_wire::<SlotContext>(&mut self.dma.view(port), "xhci_eval_sc", sc_addr, 32)
            && let Some(slot) = self.slots.get_mut(&slot_id)
        {
            if slot.is_hub {
                let sc0 = Reg::<u32, SlotCtx0::Register>::new(in_slot.dw0.get());
                let sc1 = Reg::<u32, SlotCtx1::Register>::new(in_slot.dw1.get());
                let hub_flag = sc0.is_set(SlotCtx0::HUB);
                let num_ports = sc1.read(SlotCtx1::NUM_PORTS) as u8;
                if !hub_flag || num_ports == 0 {
                    self.violations.push(Violation::XhciHubSlotContextInvalid {
                        slot_id,
                        hub_flag,
                        num_ports,
                    });
                } else {
                    slot.hub_configured = true;
                }
            }
            if let Some(out_ctx) = self.output_ctx_addr(port, slot_id) {
                let mut dma = self.dma.view(port);
                if let Some(mut out_sc) =
                    read_wire::<SlotContext>(&mut dma, "xhci_eval_out_sc", out_ctx, 32)
                {
                    out_sc.dw0 = in_slot.dw0;
                    out_sc.dw1 = in_slot.dw1;
                    write_wire(&mut dma, "xhci_eval_out_sc", out_ctx, 32, &out_sc);
                }
            }
        }
        // Mirror EP0 Max Packet Size updates (e.g. Full-Speed device enumeration).
        if add_flags & (1 << 1) != 0
            && let Some(in_ep0) = read_wire::<EndpointContext>(
                &mut self.dma.view(port),
                "xhci_eval_ep0",
                Dci::EP0.input_offset(input_ctx, stride),
                32,
            )
            && let Some(out_ctx) = self.output_ctx_addr(port, slot_id)
        {
            let out_ep0_addr = Dci::EP0.output_offset(out_ctx, stride);
            let mut dma = self.dma.view(port);
            if let Some(mut out_ep0) =
                read_wire::<EndpointContext>(&mut dma, "xhci_eval_out_ep0", out_ep0_addr, 32)
            {
                out_ep0.dw1 = in_ep0.dw1;
                write_wire(&mut dma, "xhci_eval_out_ep0", out_ep0_addr, 32, &out_ep0);
            }
        }
        (CompletionCode::Success, slot_id)
    }

    fn process_transfer_ring(&mut self, port: &mut DmaPort<'_>, slot_id: u8, dci: Dci) {
        let restarting = endpoint(&mut self.slots, slot_id, dci).is_some_and(|ep| {
            if ep.state == EpState::Restarting {
                ep.state = EpState::Running;
                true
            } else {
                false
            }
        });
        if restarting {
            self.sync_endpoint_context(port, slot_id, dci);
        }
        for _ in 0..64 {
            let Some(ep) = endpoint(&mut self.slots, slot_id, dci) else {
                return;
            };
            let (trb_addr, cycle, state) = (ep.dequeue, ep.cycle, ep.state);
            if matches!(state, EpState::Idle | EpState::Stopped | EpState::Halted) || trb_addr == 0
            {
                return;
            }
            if state == EpState::SkippingTd {
                if !self.skip_chained_td(port, slot_id, dci) {
                    return;
                }
                continue;
            }
            let Some(trb) = read_wire::<Trb>(&mut self.dma.view(port), "xhci_trb", trb_addr, 16)
            else {
                return;
            };
            if trb.cycle() != cycle {
                // An empty ring stays Running in the guest Output Device Context.
                if let Some(ep) = endpoint(&mut self.slots, slot_id, dci) {
                    ep.state = EpState::Idle;
                }
                return;
            }

            if trb.kind() == TRB_LINK {
                let (target, toggle) = trb.link_target();
                let ep = endpoint(&mut self.slots, slot_id, dci).unwrap();
                ep.dequeue = target;
                if toggle {
                    ep.cycle = !ep.cycle;
                }
                continue;
            }

            match trb.kind() {
                TRB_SETUP => {
                    let ep = endpoint(&mut self.slots, slot_id, dci).unwrap();
                    ep.pipe
                        .on_setup(SetupPacket::from_bytes(trb.param().to_le_bytes()));
                    ep.dequeue += 16;
                }
                TRB_DATA | TRB_STATUS | TRB_NORMAL => {
                    if !self.run_transfer_trb(port, slot_id, dci, trb_addr, trb) {
                        return;
                    }
                }
                _ => {
                    endpoint(&mut self.slots, slot_id, dci).unwrap().dequeue += 16;
                }
            }
        }
        // Budget exhausted with TRBs potentially still runnable: stay EpState::Running.
    }

    /// Runs one TRB against the device. Returns whether the ring can go on to the
    /// next: not after an error, nor after a NAK, which retries on the next tick.
    fn run_transfer_trb(
        &mut self,
        port: &mut DmaPort<'_>,
        slot_id: u8,
        dci: Dci,
        trb_addr: u64,
        trb: Trb,
    ) -> bool {
        let ctrl = trb.control();
        let kind = trb.kind();
        let buf = trb.param();
        let len = Reg::<u32, TrbStatus::Register>::new(trb.status()).read(TrbStatus::TRANSFER_LEN)
            as usize;
        let control = kind != TRB_NORMAL;
        let (dir_in, in_label, out_label) = if control {
            (
                ctrl.is_set(TrbControl::DIR_IN),
                "xhci_ep0_in",
                "xhci_ep0_out",
            )
        } else {
            (dci.is_in(), "xhci_norm_in", "xhci_norm_out")
        };
        // A failed control TRB reports no residual.
        let failed = if control { 0 } else { len as u32 };

        let mut out_data = vec![0u8; if dir_in { 0 } else { len }];
        if !out_data.is_empty()
            && !self
                .dma
                .view(port)
                .read_bytes(out_label, buf, 1, &mut out_data)
        {
            self.halt_ep(
                port,
                EventTrb::Transfer {
                    trb_addr,
                    cc: CompletionCode::UsbXactErr,
                    residual: failed,
                    slot_id,
                    dci,
                },
            );
            return false;
        }

        let result = {
            let slot = self.slots.get_mut(&slot_id).unwrap();
            let pipe = &mut slot.endpoints.get_mut(&dci).unwrap().pipe;
            let mut bus = self.bus.borrow_mut();
            match bus.find_by_route_for_owner_mut(
                PortOwner::Xhci,
                slot.root_port,
                slot.route_string,
            ) {
                None => TransferResult::TransactionError,
                Some(dev) if control && dir_in => pipe.on_in(dev, len),
                Some(dev) if control => pipe.on_out(dev, &out_data),
                Some(dev) if dir_in => dev.transfer_in(dci.ep_num(), len),
                Some(dev) => dev.transfer_out(dci.ep_num(), &out_data),
            }
        };
        let cc = match result {
            TransferResult::Nak => return false,
            TransferResult::Stall => CompletionCode::Stall,
            TransferResult::Babble => CompletionCode::Babble,
            TransferResult::TransactionError => CompletionCode::UsbXactErr,
            TransferResult::Done(data) => {
                // A Status Stage carries no data.
                let residual = if dir_in && kind != TRB_STATUS {
                    let copied = data.len().min(len);
                    if copied > 0
                        && !self
                            .dma
                            .view(port)
                            .write_bytes(in_label, buf, 1, &data[..copied])
                    {
                        self.halt_ep(
                            port,
                            EventTrb::Transfer {
                                trb_addr,
                                cc: CompletionCode::UsbXactErr,
                                residual: failed,
                                slot_id,
                                dci,
                            },
                        );
                        return false;
                    }
                    (len - copied) as u32
                } else {
                    0
                };
                self.complete_trb(port, (slot_id, dci), (trb_addr, ctrl), residual);
                return true;
            }
        };
        self.halt_ep(
            port,
            EventTrb::Transfer {
                trb_addr,
                cc,
                residual: failed,
                slot_id,
                dci,
            },
        );
        false
    }

    /// Moves past a finished TRB and posts its event if it asked for one.
    fn complete_trb(
        &mut self,
        port: &mut DmaPort<'_>,
        (slot_id, dci): (u8, Dci),
        (trb_addr, ctrl): (u64, Reg<u32, TrbControl::Register>),
        residual: u32,
    ) {
        let short = residual > 0;
        endpoint(&mut self.slots, slot_id, dci).unwrap().dequeue += 16;
        if short && ctrl.is_set(TrbControl::CH) {
            self.skip_chained_td(port, slot_id, dci);
        }
        if ctrl.is_set(TrbControl::IOC) || (short && ctrl.is_set(TrbControl::ISP)) {
            let cc = if short && !self.config.short_tx_reports_success {
                CompletionCode::ShortPacket
            } else {
                CompletionCode::Success
            };
            self.post_event(
                port,
                EventTrb::Transfer {
                    trb_addr,
                    cc,
                    residual,
                    slot_id,
                    dci,
                },
            );
        }
    }

    /// xHCI §4.10.1.1: after a short packet on a chained TRB (CH=1), advance dequeue
    /// past all remaining TRBs of the same TD (including Link TRBs) to the next TD.
    /// Returns `true` once the end of the TD is reached, or `false` if skipping must continue next tick.
    fn skip_chained_td(&mut self, port: &mut DmaPort<'_>, slot_id: u8, dci: Dci) -> bool {
        if let Some(ep) = endpoint(&mut self.slots, slot_id, dci) {
            ep.state = EpState::SkippingTd;
        }
        for _ in 0..64 {
            let Some((trb_addr, cycle)) = self
                .slots
                .get(&slot_id)
                .and_then(|s| s.endpoints.get(&dci))
                .map(|e| (e.dequeue, e.cycle))
            else {
                return true;
            };
            let Some(trb) = read_wire::<Trb>(&mut self.dma.view(port), "xhci_skip", trb_addr, 16)
            else {
                return false;
            };
            if trb.cycle() != cycle {
                return false;
            }
            let ep = endpoint(&mut self.slots, slot_id, dci).unwrap();
            if trb.kind() == TRB_LINK {
                let (target, toggle) = trb.link_target();
                ep.dequeue = target;
                if toggle {
                    ep.cycle = !ep.cycle;
                }
                continue;
            }
            ep.dequeue += 16;
            if !trb.control().is_set(TrbControl::CH) {
                ep.state = EpState::Running;
                return true;
            }
        }
        false
    }

    fn read_xecp(&self, off: u64) -> u32 {
        let stride = self.config.layout.xecp_stride;
        let next_dw = (stride / 4) as u32;
        if off < 0x10 {
            return match off {
                0x00 => 0x0000_0002 | (next_dw << 8) | (0x0200 << 16),
                0x04 => u32::from_le_bytes(*b"USB "),
                0x08 => 1 | (u32::from(self.config.usb2_ports) << 8),
                0x0c => 0,
                _ => 0,
            };
        }
        if off >= stride && off < stride + 0x10 {
            return match off - stride {
                0x00 => {
                    let next = if self.config.bios_owned_handoff {
                        next_dw << 8
                    } else {
                        0
                    };
                    0x0000_0002 | next | (0x0300 << 16)
                }
                0x04 => u32::from_le_bytes(*b"USB "),
                0x08 => {
                    u32::from(self.config.usb2_ports + 1) | (u32::from(self.config.usb3_ports) << 8)
                }
                0x0c => 0,
                _ => 0,
            };
        }
        if self.config.bios_owned_handoff && off == stride * 2 {
            return self.usblegsup;
        }
        0
    }
}

impl Device for XhciController {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if width == Width::B8 {
            let lo = self.read(offset, Width::B4);
            let hi = self.read(offset + 4, Width::B4);
            return lo | (hi << 32);
        }
        let reg = offset & !3;
        let shift = (offset & 3) * 8;
        let layout = self.config.layout;
        let xecp_end = layout.xecp_offset + layout.xecp_stride * 2 + 0x10;
        let op = reg.checked_sub(layout.cap_len);
        let val: u32 = match reg {
            0x00 => (layout.cap_len as u32) | (u32::from(self.config.hci_version) << 16),
            0x04 => {
                u32::from(self.config.max_slots)
                    | (1 << 8)
                    | (u32::from(self.config.total_ports()) << 24)
            }
            0x08 => {
                let lo = u32::from(self.config.max_scratchpad & 0x1f);
                let hi = u32::from((self.config.max_scratchpad >> 5) & 0x1f);
                // HCSPARAMS2 (xHCI §5.3.4): IST (bits 3:0) = 1 (guess; non-isoc),
                // ERST_MAX (bits 7:4) = 0 (2^0 = 1 segment, matching `process`).
                const HCSPARAMS2_IST: u32 = 1;
                const HCSPARAMS2_ERST_MAX: u32 = 0;
                HCSPARAMS2_IST | (HCSPARAMS2_ERST_MAX << 4) | (lo << 27) | (hi << 21)
            }
            0x0c => 0,
            0x10 => {
                u32::from(self.config.ac64)
                    | (u32::from(self.config.context_size_64) << 2)
                    | (((layout.xecp_offset / 4) as u32) << 16)
            }
            0x14 => layout.db_offset as u32,
            0x18 => layout.rts_offset as u32,
            _ if op == Some(0x00) => self.usbcmd.get(),
            _ if op == Some(0x04) => {
                let pcd = self.bus.borrow().ports.iter().any(|p| {
                    p.owner == PortOwner::Xhci
                        && (p.connect_change || p.enable_change || p.reset_change)
                });
                let mut sts = Reg::<u32, UsbSts::Register>::new(
                    self.usbsts_w1c.get() & (UsbSts::HSE::SET.value | UsbSts::EINT::SET.value),
                );
                sts.modify(
                    UsbSts::PCD.val(u32::from(pcd))
                        + UsbSts::HCH.val(u32::from(!self.usbcmd.is_set(UsbCmd::RS))),
                );
                sts.get()
            }
            _ if op == Some(0x08) => 1,
            _ if op == Some(0x14) => self.dnctrl,
            _ if op == Some(0x18) => self.crcr as u32,
            _ if op == Some(0x1c) => (self.crcr >> 32) as u32,
            _ if op == Some(0x30) => self.dcbaap as u32,
            _ if op == Some(0x34) => (self.dcbaap >> 32) as u32,
            _ if op == Some(0x38) => u32::from(self.max_slots_en),
            r if (layout.port_base
                ..layout.port_base + u64::from(self.config.total_ports()) * 0x10)
                .contains(&r) =>
            {
                let port_idx = ((r - layout.port_base) / 0x10) as usize;
                if (r - layout.port_base).is_multiple_of(0x10) {
                    self.read_portsc(port_idx)
                } else {
                    0
                }
            }
            r if (layout.xecp_offset..xecp_end).contains(&r) => {
                self.read_xecp(r - layout.xecp_offset)
            }
            r if r == layout.rts_offset + 0x20 => self.iman.get(),
            r if r == layout.rts_offset + 0x24 => self.imod,
            r if r == layout.rts_offset + 0x28 => self.erstsz,
            r if r == layout.rts_offset + 0x30 => self.erstba as u32,
            r if r == layout.rts_offset + 0x34 => (self.erstba >> 32) as u32,
            r if r == layout.rts_offset + 0x38 => self.erdp as u32,
            r if r == layout.rts_offset + 0x3c => (self.erdp >> 32) as u32,
            r if layout
                .vendor_range
                .is_some_and(|(s, e)| (s..e).contains(&r)) =>
            {
                self.vendor_regs.get_u32(r as u32)
            }
            _ => 0,
        };
        (u64::from(val) >> shift) & width.mask()
    }

    /// A qword write is two dword writes, the low one first. Software writes the
    /// 64-bit registers in one of these two ways (xHCI 1.2 §5.1).
    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let layout = self.config.layout;
        let leg_offset = layout.xecp_offset + layout.xecp_stride * 2;
        for write in DwordWrite::split(offset, width, value) {
            let op = write.at.checked_sub(layout.cap_len);
            match write.at {
                _ if op == Some(0x00) => {
                    let command = write.apply(self.usbcmd.get(), u32::MAX, 0);
                    if Reg::<u32, UsbCmd::Register>::new(command).is_set(UsbCmd::HCRST) {
                        self.hcrst();
                    } else {
                        self.set_usbcmd(command);
                    }
                }
                _ if op == Some(0x04) => {
                    let w1c = UsbSts::HSE::SET.value | UsbSts::EINT::SET.value;
                    let next = write.apply(self.usbsts_w1c.get(), 0, w1c);
                    self.usbsts_w1c.set(next);
                }
                // xHCI 1.2 §5.4.4: "This register shall be written as a Dword."
                _ if op == Some(0x14) => {
                    if let Some(val) = write.whole("xHCI DNCTRL", &mut self.violations) {
                        self.dnctrl = val;
                    }
                }
                _ if op == Some(0x18) => {
                    let Some(val) = write.whole("xHCI CRCR", &mut self.violations) else {
                        continue;
                    };
                    self.crcr = (self.crcr & 0xffff_ffff_0000_0000) | u64::from(val);
                    self.cmd_dequeue = self.crcr & !0x3f;
                    self.cmd_cycle = self.crcr & 1 != 0;
                }
                _ if op == Some(0x1c) => {
                    let Some(val) = write.whole("xHCI CRCR", &mut self.violations) else {
                        continue;
                    };
                    self.crcr = (self.crcr & 0x0000_0000_ffff_ffff) | (u64::from(val) << 32);
                    self.cmd_dequeue = self.crcr & !0x3f;
                }
                _ if op == Some(0x30) => {
                    let Some(val) = write.whole("xHCI DCBAAP", &mut self.violations) else {
                        continue;
                    };
                    self.dcbaap = (self.dcbaap & 0xffff_ffff_0000_0000) | u64::from(val & !0x3f);
                }
                _ if op == Some(0x34) => {
                    let Some(val) = write.whole("xHCI DCBAAP", &mut self.violations) else {
                        continue;
                    };
                    self.dcbaap = (self.dcbaap & 0x0000_0000_ffff_ffff) | (u64::from(val) << 32);
                }
                _ if op == Some(0x38) => {
                    self.max_slots_en = write.apply(self.max_slots_en.into(), 0xff, 0) as u8
                }
                r if (layout.port_base
                    ..layout.port_base + u64::from(self.config.total_ports()) * 0x10)
                    .contains(&r) =>
                {
                    let port_idx = ((r - layout.port_base) / 0x10) as usize;
                    if (r - layout.port_base).is_multiple_of(0x10) {
                        // Every bit that the model acts on does so when written as one.
                        self.write_portsc(port_idx, write.value());
                    }
                }
                r if self.config.bios_owned_handoff && r == leg_offset => {
                    let os_owned = write.value() & (1 << 24) != 0;
                    if os_owned {
                        self.usblegsup = (self.usblegsup | (1 << 24)) & !(1 << 16);
                    }
                }
                r if r == layout.rts_offset + 0x20 => {
                    // IP (bit 0) is W1C; IE (bit 1) is RW.
                    let (ip, ie) = (Iman::IP::SET.value, Iman::IE::SET.value);
                    self.set_iman(write.apply(self.iman.get(), ie, ip));
                }
                r if r == layout.rts_offset + 0x24 => {
                    self.imod = write.apply(self.imod, u32::MAX, 0)
                }
                r if r == layout.rts_offset + 0x28 => {
                    self.erstsz = write.apply(self.erstsz, 0xffff, 0)
                }
                r if r == layout.rts_offset + 0x30 => {
                    let Some(val) = write.whole("xHCI ERSTBA", &mut self.violations) else {
                        continue;
                    };
                    self.erstba = (self.erstba & 0xffff_ffff_0000_0000) | u64::from(val & !0x3f);
                    self.event_ring_base = 0;
                }
                r if r == layout.rts_offset + 0x34 => {
                    let Some(val) = write.whole("xHCI ERSTBA", &mut self.violations) else {
                        continue;
                    };
                    self.erstba = (self.erstba & 0x0000_0000_ffff_ffff) | (u64::from(val) << 32);
                    self.event_ring_base = 0;
                }
                r if r == layout.rts_offset + 0x38 => {
                    let Some(val) = write.whole("xHCI ERDP", &mut self.violations) else {
                        continue;
                    };
                    // ERDP.EHB (bit 3) is separate from IMAN.IP (bit 0); EHB is not latched.
                    self.erdp = (self.erdp & 0xffff_ffff_0000_0000) | u64::from(val & !0xf);
                    let enq_addr = self.event_ring_base + u64::from(self.event_enqueue) * 16;
                    if self.erdp == enq_addr {
                        self.events_since_erdp = 0;
                    }
                }
                r if r == layout.rts_offset + 0x3c => {
                    let Some(val) = write.whole("xHCI ERDP", &mut self.violations) else {
                        continue;
                    };
                    self.erdp = (self.erdp & 0x0000_0000_ffff_ffff) | (u64::from(val) << 32);
                    let enq_addr = self.event_ring_base + u64::from(self.event_enqueue) * 16;
                    if self.erdp == enq_addr {
                        self.events_since_erdp = 0;
                    }
                }
                r if (layout.db_offset..layout.db_offset + 0x400).contains(&r) => {
                    // xHCI 1.2 §5.6: "using only Dword accesses."
                    let Some(val) = write.whole("xHCI doorbell", &mut self.violations) else {
                        continue;
                    };
                    let slot_id = ((r - layout.db_offset) / 4) as u8;
                    let target = (val & 0xff) as u8;
                    if !self.usbcmd.is_set(UsbCmd::RS) {
                        self.violations
                            .push(Violation::XhciDoorbellWhileHalted { slot_id, target });
                    } else if slot_id == 0 {
                        self.pending_cmd_doorbell = true;
                    } else if let Some(dci) = Dci::new(target)
                        && let Some(ep) = endpoint(&mut self.slots, slot_id, dci)
                    {
                        match ep.state {
                            EpState::Idle => ep.state = EpState::Running,
                            EpState::Stopped => ep.state = EpState::Restarting,
                            _ => {}
                        }
                    }
                }
                r if layout
                    .vendor_range
                    .is_some_and(|(s, e)| (s..e).contains(&r)) =>
                {
                    let reg = r as u32;
                    // DUAL_ROLE_CFG1 is read-only status derived from DUAL_ROLE_CFG0.
                    if reg != SPT_DUAL_ROLE_CFG1 {
                        let old = self.vendor_regs.get_u32(reg);
                        self.vendor_regs.set_u32(reg, write.apply(old, u32::MAX, 0));
                    }
                    if reg == SPT_DUAL_ROLE_CFG0 {
                        let cfg0 = self.vendor_regs.get_u32(SPT_DUAL_ROLE_CFG0);
                        let host_active = if cfg0 & SPT_DUAL_ROLE_SW != 0 {
                            cfg0 & SPT_DUAL_ROLE_ID == 0
                        } else {
                            true
                        };
                        self.vendor_regs.set_u32(
                            SPT_DUAL_ROLE_CFG1,
                            if host_active {
                                SPT_DUAL_ROLE_HOST_ACTIVE
                            } else {
                                0
                            },
                        );
                    }
                }
                _ => {}
            }
        }
    }

    fn reset(&mut self) {
        self.vendor_regs = Self::initial_vendor_regs(&self.config);
        Self::init_intel_routing_regs(&mut self.pci, &self.config);
        self.last_xusb2pr = 0;
        self.last_usb3_pssen = 0;
        if self.config.intel_routing {
            let mut bus = self.bus.borrow_mut();
            for i in 0..usize::from(self.config.total_ports()) {
                bus.set_owner(i, PortOwner::Ehci);
            }
        }
        self.hcrst();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::MassStorage;
    use crate::bus::{PortPath, UsbSpeed};
    use femu_bus::Ram;
    use femu_bus::{DmaTranslator, Translated};

    #[test]
    fn intel_routing_masks_survive_reset_and_gate_port_ownership() {
        let mut xhci = XhciController::new(XhciConfig::intel_pch(4, 4), Clock::new());
        // Restrict routing masks to 3 ports, then enable all 4 in XUSB2PR/USB3_PSSEN.
        xhci.pci.write(0xd4, Width::B4, 0x7);
        xhci.pci.write(0xdc, Width::B4, 0x7);
        xhci.pci.write(0xd0, Width::B4, 0xf);
        xhci.pci.write(0xd8, Width::B4, 0xf);
        xhci.sync_intel_routing();
        {
            let bus = xhci.bus.borrow();
            assert_eq!(bus.ports[2].owner, PortOwner::Xhci);
            assert_eq!(bus.ports[3].owner, PortOwner::Ehci);
            assert_eq!(bus.ports[6].owner, PortOwner::Xhci);
            assert_eq!(bus.ports[7].owner, PortOwner::Ehci);
        }
        // Simulate PCI warm reset clearing the latch, then Device::reset restoring masks.
        xhci.pci.reset();
        xhci.reset();
        assert_eq!(xhci.pci.read(0xd4, Width::B4), 0xf);
        assert_eq!(xhci.pci.read(0xdc, Width::B4), 0xf);
        assert_eq!(xhci.pci.read(0xd0, Width::B4), 0);
        assert_eq!(xhci.pci.read(0xd8, Width::B4), 0);
        assert_eq!(xhci.bus.borrow().ports[0].owner, PortOwner::Ehci);
    }

    #[test]
    fn intx_line_tracks_inte_iman_cmd_disable_and_reset() {
        let irq = Line::new();
        let mut xhci = XhciController::new(XhciConfig::intel_pch(4, 2), Clock::new())
            .with_irq_line(irq.clone());
        assert!(!irq.level());

        // Enable USBCMD.INTE and IMAN.IE, then latch IMAN.IP.
        xhci.write(0x20, Width::B4, 1 << 2);
        xhci.write(RTS_OFFSET + 0x20, Width::B4, 0b10);
        assert!(!irq.level());
        xhci.latch_event_irq();
        assert!(irq.level());

        // PCI COMMAND.INTX_DISABLE suppresses the line without clearing IMAN.IP.
        xhci.pci
            .write(0x04, Width::B2, u64::from(femu_pci::CMD_INTX_DISABLE));
        crate::chipset::tick(&mut xhci);
        assert!(!irq.level());
        xhci.pci.write(0x04, Width::B2, 0);
        crate::chipset::tick(&mut xhci);
        assert!(irq.level());

        // W1C clears IMAN.IP and deasserts INTx.
        xhci.write(RTS_OFFSET + 0x20, Width::B4, 0b11);
        assert!(!irq.level());

        // HCRST also drops a latched interrupt line.
        xhci.set_iman(0b11);
        assert!(irq.level());
        xhci.write(0x20, Width::B4, 1 << 1);
        assert!(!irq.level());
    }

    #[test]
    fn emits_port_status_change_on_connect_and_reset_and_arms_msi() {
        let clock = Clock::new();
        let mut xhci = XhciController::new(XhciConfig::amd_fch(4, 2), clock);
        xhci.pci.configure_msi(0x50, 0);
        xhci.pci.write(0x52, Width::B2, 0x0081); // 64-bit MSI enable
        xhci.pci.write(0x54, Width::B4, 0xfee0_0000);
        xhci.pci.write(0x5c, Width::B2, 0x0041);
        xhci.bus
            .borrow_mut()
            .attach(
                &PortPath(vec![1]),
                Box::new(MassStorage::new(UsbSpeed::High, vec![0; 4096])),
            )
            .unwrap();

        let mut ram = Ram::new(0x10_0000);
        // ERST at 0x1000 pointing to event ring at 0x2000 (16 entries).
        ram.write(0x1000, Width::B8, 0x2000);
        ram.write(0x1008, Width::B4, 16);
        xhci.write(RTS_OFFSET + 0x28, Width::B4, 1); // ERSTSZ
        xhci.write(RTS_OFFSET + 0x30, Width::B4, 0x1000); // ERSTBA
        xhci.write(RTS_OFFSET + 0x20, Width::B4, 2); // IMAN.IE
        xhci.write(0x20, Width::B4, 0x5); // USBCMD.RS | INTE

        xhci.process(&mut DmaPort::new(&mut ram, true));
        // First event must be Port Status Change (type 34) for port 1.
        let dw0 = ram.read(0x2000, Width::B4) as u32;
        let dw3 = ram.read(0x200c, Width::B4) as u32;
        assert_eq!(dw0 >> 24, 1);
        assert_eq!((dw3 >> 10) & 0x3f, wire::TRB_PORT_STATUS_CHANGE);
        assert!(xhci.msi_pending());

        // msi_delivered() clears IMAN.IP (ip_autoclear) and therefore msi_pending().
        xhci.msi_delivered();
        assert!(!xhci.msi_pending());
        assert_eq!(xhci.read(RTS_OFFSET + 0x20, Width::B4) & 1, 0);

        // Writing PR while CSC is still set must NOT emit a duplicate PSC event.
        xhci.write(PORT_BASE, Width::B4, 1 << 4);
        xhci.process(&mut DmaPort::new(&mut ram, true));
        assert_eq!(ram.read(0x201c, Width::B4), 0);

        // Clearing both CSC and PRC (the earlier PR latched PRC) allows a new edge on the next PR.
        xhci.write(PORT_BASE, Width::B4, (1 << 17) | (1 << 21));
        xhci.write(PORT_BASE, Width::B4, 1 << 4);
        xhci.process(&mut DmaPort::new(&mut ram, true));
        let dw0_2 = ram.read(0x2010, Width::B4) as u32;
        let dw3_2 = ram.read(0x201c, Width::B4) as u32;
        assert_eq!(dw0_2 >> 24, 1);
        assert_eq!((dw3_2 >> 10) & 0x3f, wire::TRB_PORT_STATUS_CHANGE);
        assert!(xhci.msi_pending());
    }

    #[test]
    fn enabling_msi_after_event_reports_pending_and_stop_set_deq_sync_out_ctx() {
        let clock = Clock::new();
        let mut xhci = XhciController::new(XhciConfig::amd_fch(4, 2), clock);
        xhci.pci.configure_msi(0x50, 0);
        xhci.bus
            .borrow_mut()
            .attach(
                &PortPath(vec![1]),
                Box::new(MassStorage::new(UsbSpeed::High, vec![0; 4096])),
            )
            .unwrap();

        let mut ram = Ram::new(0x10_0000);
        // ERST at 0x1000 -> event ring at 0x2000; DCBAA at 0x3000 -> slot 1 out ctx at 0x4000.
        ram.write(0x1000, Width::B8, 0x2000);
        ram.write(0x1008, Width::B4, 16);
        ram.write(0x3008, Width::B8, 0x4000);
        xhci.write(0x50, Width::B4, 0x3000); // DCBAAP
        xhci.write(0x58, Width::B4, 4); // CONFIG.MaxSlotsEn
        xhci.write(RTS_OFFSET + 0x28, Width::B4, 1); // ERSTSZ
        xhci.write(RTS_OFFSET + 0x30, Width::B4, 0x1000); // ERSTBA
        xhci.write(RTS_OFFSET + 0x20, Width::B4, 2); // IMAN.IE
        xhci.write(0x20, Width::B4, 0x5); // USBCMD.RS | INTE

        // Post PSC before MSI is enabled; enabling MSI afterwards must immediately pend.
        xhci.process(&mut DmaPort::new(&mut ram, true));
        assert!(xhci.interrupt_pending());
        assert!(!xhci.msi_pending());
        xhci.pci.write(0x52, Width::B2, 0x0081);
        xhci.pci.write(0x54, Width::B4, 0xfee0_0000);
        xhci.pci.write(0x5c, Width::B2, 0x0041);
        assert!(xhci.msi_pending());
        xhci.msi_delivered();

        // Populate slot 1 with a running EP0 and verify Stop EP + Set TR Dequeue sync Output Context.
        let mut slot = SlotState {
            root_port: 1,
            route_string: 0,
            usb_addr: 1,
            is_hub: false,
            hub_configured: false,
            endpoints: BTreeMap::new(),
        };
        slot.endpoints.insert(
            Dci::EP0,
            EndpointRing {
                dequeue: 0x5000,
                cycle: true,
                state: EpState::Running,
                pipe: ControlPipe::default(),
            },
        );
        xhci.slots.insert(1, slot);
        ram.write(
            0x4040,
            Width::B4,
            u64::from(EpCtx0::EP_STATE::Value::Running as u32),
        );
        ram.write(0x4048, Width::B8, 0x5001);

        // Command ring at 0x6000: Stop EP (slot 1, EP 1), Set TR Deq (0x7001).
        xhci.write(0x38, Width::B4, 0x6001);
        ram.write(
            0x600c,
            Width::B4,
            u64::from((TRB_STOP_EP << 10) | (1 << 16) | (1 << 24) | 1),
        );
        ram.write(0x6010, Width::B8, 0x7001);
        ram.write(
            0x601c,
            Width::B4,
            u64::from((TRB_SET_TR_DEQ << 10) | (1 << 16) | (1 << 24) | 1),
        );
        xhci.write(DB_OFFSET, Width::B4, 0);
        xhci.process(&mut DmaPort::new(&mut ram, true));

        assert_eq!(
            ram.read(0x4040, Width::B4) & 7,
            u64::from(EpCtx0::EP_STATE::Value::Stopped as u32)
        );
        assert_eq!(ram.read(0x4048, Width::B8), 0x7001);

        // Ringing doorbell on Stopped EP0 updates guest state back to Running,
        // and draining an empty ring keeps guest state Running (Idle internally).
        xhci.write(DB_OFFSET + 4, Width::B4, 1);
        xhci.process(&mut DmaPort::new(&mut ram, true));
        assert_eq!(
            ram.read(0x4040, Width::B4) & 7,
            u64::from(EpCtx0::EP_STATE::Value::Running as u32)
        );
    }

    #[test]
    fn full_event_ring_retries_psc_behind_an_iommu() {
        struct OffsetXlat(u64);
        impl DmaTranslator for OffsetXlat {
            fn translate(&self, _: &dyn femu_bus::Memory, iova: u64, _write: bool) -> Option<u64> {
                iova.checked_sub(self.0)
            }
        }

        let clock = Clock::new();
        let mut xhci = XhciController::new(XhciConfig::amd_fch(4, 2), clock);
        xhci.bus
            .borrow_mut()
            .attach(
                &PortPath(vec![1]),
                Box::new(MassStorage::new(UsbSpeed::High, vec![0; 4096])),
            )
            .unwrap();
        let mut ram = Ram::new(0x10_0000);
        let base = 0xf000_0000u64;
        let behind = |ram: &mut Ram, run: &mut dyn FnMut(&mut DmaPort<'_>)| {
            let translator = OffsetXlat(base);
            let memory = ram;
            run(&mut DmaPort::new(
                &mut Translated { memory, translator },
                true,
            ));
        };
        ram.write(0x1000, Width::B8, base + 0x2000);
        ram.write(0x1008, Width::B4, 2); // holds at most 1 unread event
        xhci.write(RTS_OFFSET + 0x28, Width::B4, 1);
        xhci.write(RTS_OFFSET + 0x30, Width::B8, base + 0x1000);
        xhci.write(RTS_OFFSET + 0x38, Width::B8, base + 0x2000);
        // Load ERST with RS=0 first, then pre-fill the 1-slot event ring.
        behind(&mut ram, &mut |port| xhci.process(port));
        xhci.write(0x20, Width::B4, 0x1);
        let noop = EventTrb::CommandCompletion {
            trb_addr: base + 0x3000,
            cc: CompletionCode::Success,
            slot_id: 0,
        };
        behind(&mut ram, &mut |port| assert!(xhci.post_event(port, noop)));
        // Event ring is full on this tick, so the translated PSC event must not be lost.
        behind(&mut ram, &mut |port| xhci.process(port));
        assert_eq!(ram.read(0x201c, Width::B4), 0);

        // Advance ERDP past the NOOP event -> the deferred PSC event now lands via IOVA translation.
        xhci.write(RTS_OFFSET + 0x38, Width::B8, base + 0x2010);
        behind(&mut ram, &mut |port| xhci.process(port));
        let dw0 = ram.read(0x2010, Width::B4) as u32;
        let dw3 = ram.read(0x201c, Width::B4) as u32;
        assert_eq!(dw0 >> 24, 1);
        assert_eq!((dw3 >> 10) & 0x3f, wire::TRB_PORT_STATUS_CHANGE);
    }
}
