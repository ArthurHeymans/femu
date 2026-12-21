//! Strict xHCI (USB 3.x) host controller model with shared topology, Intel PCH
//! routing, AMD FCH 64-byte contexts, and external PCIe personalities.

use std::collections::BTreeMap;

use femu_bus::{Clock, Device, DmaBus, DmaConfig, Ram, Width};
use femu_pci::{Identity, PcieFunction};

use crate::bus::{ControlPipe, PortOwner, SetupPacket, SharedBus, TransferResult, UsbBus};
use crate::violation::Violation;

/// xHCI MMIO register window size (64 KiB BAR 0).
pub const XHCI_MMIO_LEN: u64 = 0x1_0000;

const CAP_LEN: u64 = 0x20;
const OP_BASE: u64 = CAP_LEN;
const PORT_BASE: u64 = OP_BASE + 0x400;
const XECP_OFFSET: u64 = 0x800;
const RTS_OFFSET: u64 = 0x1000;
const DB_OFFSET: u64 = 0x2000;

// TRB types
const TRB_NORMAL: u32 = 1;
const TRB_SETUP: u32 = 2;
const TRB_DATA: u32 = 3;
const TRB_STATUS: u32 = 4;
const TRB_LINK: u32 = 6;
const TRB_ENABLE_SLOT: u32 = 9;
const TRB_DISABLE_SLOT: u32 = 10;
const TRB_ADDRESS_DEVICE: u32 = 11;
const TRB_CONFIGURE_EP: u32 = 12;
const TRB_EVALUATE_CTX: u32 = 13;
const TRB_RESET_EP: u32 = 14;
const TRB_STOP_EP: u32 = 15;
const TRB_SET_TR_DEQ: u32 = 16;
const TRB_NOOP_CMD: u32 = 23;
const TRB_TRANSFER_EVENT: u32 = 32;
const TRB_CMD_COMPLETION: u32 = 33;

// TRB / context field constants
const TRB_BSR: u32 = 1 << 9;
const TRB_CC_SHIFT: u32 = 24;
const SLOT_CTX_STATE_SHIFT: u32 = 27;
const SLOT_STATE_DEFAULT: u32 = 1;
const SLOT_STATE_ADDRESSED: u32 = 2;

// Completion codes
const CC_SUCCESS: u32 = 1;
const CC_BABBLE: u32 = 3;
const CC_USB_XACT_ERR: u32 = 4;
const CC_TRB_ERROR: u32 = 5;
const CC_STALL: u32 = 6;
const CC_NO_SLOTS: u32 = 9;
const CC_SLOT_NOT_ENABLED: u32 = 11;
const CC_SHORT_PACKET: u32 = 13;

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
            pci_identity: Identity {
                vendor: 0x8086,
                device: 0x1e31,
                revision: 0x04,
                class: 0x0c_03_30,
                header_type: 0,
            },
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
    #[default]
    Stopped,
    Running,
    SkippingTd,
    Halted,
}

#[derive(Default)]
struct EndpointRing {
    dequeue: u64,
    cycle: bool,
    state: EpState,
    pipe: ControlPipe,
}

struct SlotState {
    root_port: u8,
    route_string: u32,
    usb_addr: u8,
    is_hub: bool,
    hub_configured: bool,
    endpoints: BTreeMap<u8, EndpointRing>,
}

/// Strict xHCI host controller attached to a [`SharedBus`].
pub struct XhciController {
    pub pci: PcieFunction,
    pub bus: SharedBus,
    config: XhciConfig,
    clock: Clock,
    dma: DmaBus,
    violations: Vec<Violation>,

    usbcmd: u32,
    usbsts_w1c: u32,
    dnctrl: u32,
    crcr: u64,
    cmd_dequeue: u64,
    cmd_cycle: bool,
    dcbaap: u64,
    max_slots_en: u8,

    iman: u32,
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

    pub fn with_shared_bus(config: XhciConfig, clock: Clock, bus: SharedBus) -> Self {
        let total = config.total_ports();
        assert!((1..=32).contains(&total));
        let mut pci = PcieFunction::new(config.pci_identity);
        pci.header.set_mmio64_bar(0, XHCI_MMIO_LEN as u32, false);

        if config.intel_routing {
            let usb2_mask = (1u32 << config.usb2_ports).saturating_sub(1);
            let usb3_mask = (1u32 << config.usb3_ports).saturating_sub(1);
            pci.write(0xd4, Width::B4, u64::from(usb2_mask));
            pci.write(0xdc, Width::B4, u64::from(usb3_mask));
            pci.write(0xd0, Width::B4, 0);
            pci.write(0xd8, Width::B4, 0);
        }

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

        Self {
            pci,
            bus,
            config,
            clock,
            dma,
            violations: Vec::new(),
            usbcmd: 0,
            usbsts_w1c: 0,
            dnctrl: 0,
            crcr: 0,
            cmd_dequeue: 0,
            cmd_cycle: true,
            dcbaap: 0,
            max_slots_en: 0,
            iman: 0,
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

    pub fn set_dma_bme_enabled(&mut self, enabled: bool) {
        self.dma.set_bme_enabled(enabled);
    }

    /// True when Interrupter 0 has a pending, enabled interrupt (`IMAN.IP & IMAN.IE`)
    /// and controller-wide interrupts are enabled (`USBCMD.INTE`).
    pub fn interrupt_pending(&self) -> bool {
        (self.usbcmd & (1 << 2)) != 0 && (self.iman & 0b11) == 0b11
    }

    pub fn set_handoff_quiesced(&mut self, quiesced: bool) {
        self.dma.set_quiesced(quiesced);
    }

    pub fn check_quiesced(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if self.usbcmd & 1 != 0 {
            errs.push("xHCI USBCMD.RS is still set after handoff".into());
        }
        if self.usbcmd & (1 << 2) != 0 {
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

    fn context_stride(&self) -> u64 {
        if self.config.context_size_64 { 64 } else { 32 }
    }

    /// Synchronizes Intel PCH `XUSB2PR`/`USB3_PSSEN` PCI config registers into `SharedBus` ownership.
    fn sync_intel_routing(&mut self) {
        if !self.config.intel_routing {
            return;
        }
        let xusb2pr = self.pci.read(0xd0, Width::B4) as u32;
        let usb3_pssen = self.pci.read(0xd8, Width::B4) as u32;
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
        if port.owner != PortOwner::Xhci {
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
        // Note: HCCPARAMS1.PPC == 0, so PP (bit 9) is read-only 1 and ignored on write.
        if value & ((1 << 4) | (1 << 31)) != 0 {
            port.finish_reset(true);
        }
    }

    fn hcrst(&mut self) {
        self.usbcmd = 0;
        self.usbsts_w1c = 0;
        self.dnctrl = 0;
        self.crcr = 0;
        self.cmd_dequeue = 0;
        self.cmd_cycle = true;
        self.dcbaap = 0;
        self.max_slots_en = 0;
        self.iman = 0;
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

    pub fn process(&mut self, ram: &mut Ram) {
        self.sync_intel_routing();
        let now = self.clock.now();
        self.bus.borrow_mut().tick(now);

        if self.event_ring_base == 0
            && self.erstba != 0
            && self.erstsz > 0
            && let (Some(base), Some(size)) = (
                self.dma.read_u64(ram, "xhci_erst_base", self.erstba, 64),
                self.dma.read_u32(ram, "xhci_erst_size", self.erstba + 8, 4),
            )
        {
            self.event_ring_base = base & !0x3f;
            self.event_ring_size = size & 0xffff;
            self.event_enqueue = 0;
            self.event_cycle = true;
        }

        if self.usbcmd & 1 == 0 {
            return;
        }

        if self.config.bios_owned_handoff && (self.usblegsup & (1 << 16)) != 0 {
            self.violations.push(Violation::XhciBiosOwnedActive);
            self.usblegsup &= !(1 << 16); // report once
        }

        if self.config.max_scratchpad > 0 && !self.scratchpad_checked {
            self.scratchpad_checked = true;
            let array_ptr = self
                .dma
                .read_u64(ram, "xhci_dcbaa0", self.dcbaap, 64)
                .unwrap_or(0);
            let mut valid = array_ptr != 0 && array_ptr.is_multiple_of(64);
            if valid {
                for i in 0..u64::from(self.config.max_scratchpad) {
                    let buf = self
                        .dma
                        .read_u64(ram, "xhci_scratchpad_entry", array_ptr + i * 8, 8)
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
            self.process_command_ring(ram);
        }

        // Poll all active transfer rings (Running or SkippingTd).
        let eps: Vec<(u8, u8)> = self
            .slots
            .iter()
            .flat_map(|(&slot_id, slot)| {
                slot.endpoints
                    .iter()
                    .filter(|(_, ep)| matches!(ep.state, EpState::Running | EpState::SkippingTd))
                    .map(move |(&dci, _)| (slot_id, dci))
            })
            .collect();
        for (slot_id, dci) in eps {
            self.process_transfer_ring(ram, slot_id, dci);
        }
    }

    fn post_event(
        &mut self,
        ram: &mut Ram,
        trb_addr: u64,
        dw2: u32,
        trb_type: u32,
        slot_id: u8,
        ep_id: u8,
    ) {
        if self.event_ring_base == 0 || self.event_ring_size == 0 {
            return;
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
            return;
        }
        self.events_since_erdp = self.events_since_erdp.saturating_add(1);
        let addr = self.event_ring_base + u64::from(self.event_enqueue) * 16;
        let dw3 = (trb_type << 10)
            | (u32::from(ep_id) << 16)
            | (u32::from(slot_id) << 24)
            | u32::from(self.event_cycle);
        self.dma
            .write_u32(ram, "xhci_ev_dw0", addr, 16, trb_addr as u32);
        self.dma
            .write_u32(ram, "xhci_ev_dw1", addr + 4, 4, (trb_addr >> 32) as u32);
        self.dma.write_u32(ram, "xhci_ev_dw2", addr + 8, 4, dw2);
        self.dma.write_u32(ram, "xhci_ev_dw3", addr + 12, 4, dw3);

        self.event_enqueue += 1;
        if self.event_enqueue >= self.event_ring_size {
            self.event_enqueue = 0;
            self.event_cycle = !self.event_cycle;
        }
        self.usbsts_w1c |= 1 << 3;
        self.iman |= 1;
    }

    fn halt_ep_xact_err(
        &mut self,
        ram: &mut Ram,
        slot_id: u8,
        dci: u8,
        trb_addr: u64,
        residual: u32,
    ) {
        if let Some(ep) = self
            .slots
            .get_mut(&slot_id)
            .and_then(|s| s.endpoints.get_mut(&dci))
        {
            ep.state = EpState::Halted;
        }
        self.post_event(
            ram,
            trb_addr,
            (CC_USB_XACT_ERR << TRB_CC_SHIFT) | residual,
            TRB_TRANSFER_EVENT,
            slot_id,
            dci,
        );
    }

    fn process_command_ring(&mut self, ram: &mut Ram) {
        for _ in 0..64 {
            let trb_addr = self.cmd_dequeue;
            let Some(dw3) = self.dma.read_u32(ram, "xhci_cmd_dw3", trb_addr + 12, 4) else {
                break;
            };
            if (dw3 & 1 != 0) != self.cmd_cycle {
                break;
            }
            let Some(dw0) = self.dma.read_u32(ram, "xhci_cmd_dw0", trb_addr, 16) else {
                break;
            };
            let Some(dw1) = self.dma.read_u32(ram, "xhci_cmd_dw1", trb_addr + 4, 4) else {
                break;
            };
            let trb_type = (dw3 >> 10) & 0x3f;

            if trb_type == TRB_LINK {
                self.cmd_dequeue = ((u64::from(dw1) << 32) | u64::from(dw0)) & !0xf;
                if dw3 & (1 << 1) != 0 {
                    self.cmd_cycle = !self.cmd_cycle;
                }
                continue;
            }

            self.cmd_dequeue += 16;
            let slot_id = ((dw3 >> 24) & 0xff) as u8;
            let param = (u64::from(dw1) << 32) | u64::from(dw0);

            let (cc, out_slot) = match trb_type {
                TRB_ENABLE_SLOT => self.cmd_enable_slot(),
                TRB_DISABLE_SLOT => {
                    self.slots.remove(&slot_id);
                    (CC_SUCCESS, slot_id)
                }
                TRB_ADDRESS_DEVICE => {
                    self.cmd_address_device(ram, slot_id, param, dw3 & TRB_BSR != 0)
                }
                TRB_CONFIGURE_EP => self.cmd_configure_endpoint(ram, slot_id, param),
                TRB_EVALUATE_CTX => self.cmd_evaluate_context(ram, slot_id, param),
                TRB_RESET_EP => {
                    let ep_id = ((dw3 >> 16) & 0x1f) as u8;
                    if let Some(slot) = self.slots.get_mut(&slot_id)
                        && let Some(ep) = slot.endpoints.get_mut(&ep_id)
                    {
                        if ep.state != EpState::Halted {
                            self.violations.push(Violation::XhciInvalidEndpointState {
                                slot_id,
                                dci: ep_id,
                                cmd: "ResetEndpoint",
                                halted: false,
                            });
                        }
                        ep.state = EpState::Stopped;
                        (CC_SUCCESS, slot_id)
                    } else {
                        (CC_SLOT_NOT_ENABLED, slot_id)
                    }
                }
                TRB_STOP_EP => {
                    let ep_id = ((dw3 >> 16) & 0x1f) as u8;
                    if let Some(slot) = self.slots.get_mut(&slot_id)
                        && let Some(ep) = slot.endpoints.get_mut(&ep_id)
                    {
                        if matches!(ep.state, EpState::Running | EpState::SkippingTd) {
                            ep.state = EpState::Stopped;
                        }
                        (CC_SUCCESS, slot_id)
                    } else {
                        (CC_SLOT_NOT_ENABLED, slot_id)
                    }
                }
                TRB_SET_TR_DEQ => {
                    let ep_id = ((dw3 >> 16) & 0x1f) as u8;
                    if let Some(slot) = self.slots.get_mut(&slot_id)
                        && let Some(ep) = slot.endpoints.get_mut(&ep_id)
                    {
                        if ep.state != EpState::Stopped {
                            self.violations.push(Violation::XhciInvalidEndpointState {
                                slot_id,
                                dci: ep_id,
                                cmd: "SetTrDequeue",
                                halted: ep.state == EpState::Halted,
                            });
                        }
                        ep.dequeue = param & !0xf;
                        ep.cycle = param & 1 != 0;
                        (CC_SUCCESS, slot_id)
                    } else {
                        (CC_SLOT_NOT_ENABLED, slot_id)
                    }
                }
                TRB_NOOP_CMD => (CC_SUCCESS, 0),
                other => {
                    self.violations
                        .push(Violation::XhciUnknownCommandTrb { trb_type: other });
                    (CC_TRB_ERROR, slot_id)
                }
            };

            self.post_event(ram, trb_addr, cc << 24, TRB_CMD_COMPLETION, out_slot, 0);
        }
    }

    fn cmd_enable_slot(&mut self) -> (u32, u8) {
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
                return (CC_SUCCESS, id);
            }
        }
        (CC_NO_SLOTS, 0)
    }

    fn cmd_address_device(
        &mut self,
        ram: &mut Ram,
        slot_id: u8,
        input_ctx: u64,
        bsr: bool,
    ) -> (u32, u8) {
        if !self.slots.contains_key(&slot_id) {
            return (CC_SLOT_NOT_ENABLED, slot_id);
        }
        let stride = self.context_stride();
        let (Some(slot_ctx), Some(ep0_ctx)) = (
            input_ctx.checked_add(stride),
            stride.checked_mul(2).and_then(|o| input_ctx.checked_add(o)),
        ) else {
            return (CC_TRB_ERROR, slot_id);
        };

        let (Some(sc0), Some(sc1), Some(sc2)) = (
            self.dma.read_u32(ram, "xhci_sc0", slot_ctx, 32),
            self.dma.read_u32(ram, "xhci_sc1", slot_ctx + 4, 4),
            self.dma.read_u32(ram, "xhci_sc2", slot_ctx + 8, 4),
        ) else {
            return (CC_TRB_ERROR, slot_id);
        };

        let route_string = sc0 & 0xf_ffff;
        let speed_id = ((sc0 >> 20) & 0x0f) as u8;
        let root_port = ((sc1 >> 16) & 0xff) as u8;
        let tt_hub_slot_id = (sc2 & 0xff) as u8;
        let tt_port_num = ((sc2 >> 8) & 0xff) as u8;

        // Validate EP0 Max Packet Size in EP0 Context DW1 bits 31:16 against port speed.
        if let Some(ep0_dw1) = self.dma.read_u32(ram, "xhci_ep0_dw1", ep0_ctx + 4, 4) {
            let actual_mps = (ep0_dw1 >> 16) as u16;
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
        }

        let (Some(ep0_tr_lo), Some(ep0_tr_hi)) = (
            self.dma.read_u32(ram, "xhci_ep0_tr_lo", ep0_ctx + 8, 4),
            self.dma.read_u32(ram, "xhci_ep0_tr_hi", ep0_ctx + 12, 4),
        ) else {
            return (CC_TRB_ERROR, slot_id);
        };
        let ep0_tr = (u64::from(ep0_tr_hi) << 32) | u64::from(ep0_tr_lo);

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
                return (CC_USB_XACT_ERR, slot_id);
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
            let parent_route = {
                // Clear the highest non-zero nibble of route_string to get the parent hub's route.
                let mut mask = 0xf_0000u32;
                let mut pr = 0u32;
                while mask != 0 {
                    if route_string & mask != 0 {
                        pr = route_string & !mask;
                        break;
                    }
                    mask >>= 4;
                }
                pr
            };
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
            1,
            EndpointRing {
                dequeue: ep0_tr & !0xf,
                cycle: ep0_tr & 1 != 0,
                ..EndpointRing::default()
            },
        );

        if let Some(out_ctx) =
            self.dma
                .read_u64(ram, "xhci_dcbaa", self.dcbaap + u64::from(slot_id) * 8, 8)
            && out_ctx != 0
        {
            let slot_state = if bsr {
                SLOT_STATE_DEFAULT
            } else {
                SLOT_STATE_ADDRESSED
            };
            self.dma.write_u32(
                ram,
                "xhci_out_sc3",
                out_ctx + 12,
                4,
                u32::from(addr) | (slot_state << SLOT_CTX_STATE_SHIFT),
            );
        }

        (CC_SUCCESS, slot_id)
    }

    fn cmd_configure_endpoint(&mut self, ram: &mut Ram, slot_id: u8, input_ctx: u64) -> (u32, u8) {
        let stride = self.context_stride();
        let (Some(drop_flags), Some(add_flags), Some(sc0), Some(sc1)) = (
            self.dma.read_u32(ram, "xhci_icc_drop", input_ctx, 4),
            self.dma.read_u32(ram, "xhci_icc_add", input_ctx + 4, 4),
            self.dma
                .read_u32(ram, "xhci_cfg_sc0", input_ctx + stride, 32),
            self.dma
                .read_u32(ram, "xhci_cfg_sc1", input_ctx + stride + 4, 4),
        ) else {
            return (CC_TRB_ERROR, slot_id);
        };

        let Some(slot) = self.slots.get_mut(&slot_id) else {
            return (CC_SLOT_NOT_ENABLED, slot_id);
        };

        if slot.is_hub {
            let hub_flag = (sc0 & (1 << 26)) != 0;
            let num_ports = ((sc1 >> 24) & 0xff) as u8;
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

        for dci in 2..=31u8 {
            let dci_bit = 1u32 << dci;
            if drop_flags & dci_bit != 0 && add_flags & dci_bit == 0 {
                slot.endpoints.remove(&dci);
            }
            if add_flags & dci_bit != 0 {
                let ep_ctx = input_ctx + stride * (u64::from(dci) + 1);
                let (Some(tr_lo), Some(tr_hi)) = (
                    self.dma.read_u32(ram, "xhci_ep_tr_lo", ep_ctx + 8, 4),
                    self.dma.read_u32(ram, "xhci_ep_tr_hi", ep_ctx + 12, 4),
                ) else {
                    return (CC_TRB_ERROR, slot_id);
                };
                let tr = (u64::from(tr_hi) << 32) | u64::from(tr_lo);
                slot.endpoints.insert(
                    dci,
                    EndpointRing {
                        dequeue: tr & !0xf,
                        cycle: tr & 1 != 0,
                        ..EndpointRing::default()
                    },
                );
            }
        }
        (CC_SUCCESS, slot_id)
    }

    fn cmd_evaluate_context(&mut self, ram: &mut Ram, slot_id: u8, input_ctx: u64) -> (u32, u8) {
        let stride = self.context_stride();
        let (Some(add_addr), Some(sc0_addr), Some(sc1_addr)) = (
            input_ctx.checked_add(4),
            input_ctx.checked_add(stride),
            input_ctx.checked_add(stride).and_then(|a| a.checked_add(4)),
        ) else {
            return (CC_TRB_ERROR, slot_id);
        };
        let Some(add_flags) = self.dma.read_u32(ram, "xhci_eval_add", add_addr, 4) else {
            return (CC_TRB_ERROR, slot_id);
        };
        if add_flags & 1 != 0
            && let Some(slot) = self.slots.get_mut(&slot_id)
            && slot.is_hub
            && let (Some(sc0), Some(sc1)) = (
                self.dma.read_u32(ram, "xhci_eval_sc0", sc0_addr, 32),
                self.dma.read_u32(ram, "xhci_eval_sc1", sc1_addr, 4),
            )
        {
            let hub_flag = (sc0 & (1 << 26)) != 0;
            let num_ports = ((sc1 >> 24) & 0xff) as u8;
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
        (CC_SUCCESS, slot_id)
    }

    fn process_transfer_ring(&mut self, ram: &mut Ram, slot_id: u8, dci: u8) {
        for _ in 0..64 {
            let (trb_addr, cycle, root_port, route_string, state) = {
                let Some(slot) = self.slots.get(&slot_id) else {
                    return;
                };
                let Some(ep) = slot.endpoints.get(&dci) else {
                    return;
                };
                (
                    ep.dequeue,
                    ep.cycle,
                    slot.root_port,
                    slot.route_string,
                    ep.state,
                )
            };
            if matches!(state, EpState::Stopped | EpState::Halted) || trb_addr == 0 {
                return;
            }
            if state == EpState::SkippingTd {
                if !self.skip_chained_td(ram, slot_id, dci) {
                    return;
                }
                continue;
            }
            let Some(dw3) = self.dma.read_u32(ram, "xhci_trb_dw3", trb_addr + 12, 4) else {
                return;
            };
            if (dw3 & 1 != 0) != cycle {
                if let Some(ep) = self
                    .slots
                    .get_mut(&slot_id)
                    .and_then(|s| s.endpoints.get_mut(&dci))
                {
                    ep.state = EpState::Stopped;
                }
                return;
            }
            let (Some(dw0), Some(dw1), Some(dw2)) = (
                self.dma.read_u32(ram, "xhci_trb_dw0", trb_addr, 16),
                self.dma.read_u32(ram, "xhci_trb_dw1", trb_addr + 4, 4),
                self.dma.read_u32(ram, "xhci_trb_dw2", trb_addr + 8, 4),
            ) else {
                return;
            };
            let trb_type = (dw3 >> 10) & 0x3f;
            let ioc = dw3 & (1 << 5) != 0;
            let isp = dw3 & (1 << 2) != 0;

            if trb_type == TRB_LINK {
                let ep = self
                    .slots
                    .get_mut(&slot_id)
                    .unwrap()
                    .endpoints
                    .get_mut(&dci)
                    .unwrap();
                ep.dequeue = ((u64::from(dw1) << 32) | u64::from(dw0)) & !0xf;
                if dw3 & (1 << 1) != 0 {
                    ep.cycle = !ep.cycle;
                }
                continue;
            }

            let len = (dw2 & 0x1_ffff) as usize;
            let buf_addr = (u64::from(dw1) << 32) | u64::from(dw0);

            match trb_type {
                TRB_SETUP => {
                    let mut raw = [0u8; 8];
                    raw[0..4].copy_from_slice(&dw0.to_le_bytes());
                    raw[4..8].copy_from_slice(&dw1.to_le_bytes());
                    let ep = self
                        .slots
                        .get_mut(&slot_id)
                        .unwrap()
                        .endpoints
                        .get_mut(&dci)
                        .unwrap();
                    if let Some(setup) = SetupPacket::from_bytes(&raw) {
                        ep.pipe.on_setup(setup);
                    }
                    ep.dequeue += 16;
                }
                TRB_DATA | TRB_STATUS => {
                    let dir_in = dw3 & (1 << 16) != 0;
                    let out_data = if !dir_in && len > 0 {
                        let mut buf = vec![0u8; len];
                        if !self
                            .dma
                            .read_bytes(ram, "xhci_ep0_out", buf_addr, 1, &mut buf)
                        {
                            self.halt_ep_xact_err(ram, slot_id, dci, trb_addr, 0);
                            return;
                        }
                        buf
                    } else {
                        Vec::new()
                    };
                    let res = {
                        let mut bus = self.bus.borrow_mut();
                        let ep = self
                            .slots
                            .get_mut(&slot_id)
                            .unwrap()
                            .endpoints
                            .get_mut(&dci)
                            .unwrap();
                        match bus.find_by_route_for_owner_mut(
                            PortOwner::Xhci,
                            root_port,
                            route_string,
                        ) {
                            Some(dev) if dir_in => ep.pipe.on_in(dev, len),
                            Some(dev) => ep.pipe.on_out(dev, &out_data),
                            None => TransferResult::TransactionError,
                        }
                    };
                    match res {
                        TransferResult::Done(data) => {
                            let residual = if dir_in && trb_type == TRB_DATA {
                                let copied = data.len().min(len);
                                if copied > 0
                                    && !self.dma.write_bytes(
                                        ram,
                                        "xhci_ep0_in",
                                        buf_addr,
                                        1,
                                        &data[..copied],
                                    )
                                {
                                    self.halt_ep_xact_err(ram, slot_id, dci, trb_addr, 0);
                                    return;
                                }
                                (len - copied) as u32
                            } else {
                                0
                            };
                            self.slots
                                .get_mut(&slot_id)
                                .unwrap()
                                .endpoints
                                .get_mut(&dci)
                                .unwrap()
                                .dequeue += 16;
                            if residual > 0 && (dw3 & (1 << 4)) != 0 {
                                self.skip_chained_td(ram, slot_id, dci);
                            }
                            if ioc || (residual > 0 && isp) {
                                let cc = if residual > 0 && !self.config.short_tx_reports_success {
                                    CC_SHORT_PACKET
                                } else {
                                    CC_SUCCESS
                                };
                                self.post_event(
                                    ram,
                                    trb_addr,
                                    (cc << 24) | residual,
                                    TRB_TRANSFER_EVENT,
                                    slot_id,
                                    dci,
                                );
                            }
                        }
                        TransferResult::Stall
                        | TransferResult::Babble
                        | TransferResult::TransactionError => {
                            // Do NOT advance dequeue on stall: firmware must Reset Endpoint + Set TR Dequeue.
                            let ep = self
                                .slots
                                .get_mut(&slot_id)
                                .unwrap()
                                .endpoints
                                .get_mut(&dci)
                                .unwrap();
                            ep.state = EpState::Halted;
                            let cc = match res {
                                TransferResult::Stall => CC_STALL,
                                TransferResult::Babble => CC_BABBLE,
                                _ => CC_USB_XACT_ERR,
                            };
                            self.post_event(
                                ram,
                                trb_addr,
                                cc << 24,
                                TRB_TRANSFER_EVENT,
                                slot_id,
                                dci,
                            );
                            return;
                        }
                        TransferResult::Nak => return,
                    }
                }
                TRB_NORMAL => {
                    let ep_num = dci / 2;
                    let is_in = (dci & 1) != 0;
                    let len_u32 = u32::try_from(len).unwrap_or(u32::MAX);
                    let out_data = if !is_in && len > 0 {
                        let mut buf = vec![0u8; len];
                        if !self
                            .dma
                            .read_bytes(ram, "xhci_norm_out", buf_addr, 1, &mut buf)
                        {
                            self.halt_ep_xact_err(ram, slot_id, dci, trb_addr, len_u32);
                            return;
                        }
                        buf
                    } else {
                        Vec::new()
                    };
                    let res = {
                        let mut bus = self.bus.borrow_mut();
                        match bus.find_by_route_for_owner_mut(
                            PortOwner::Xhci,
                            root_port,
                            route_string,
                        ) {
                            Some(dev) if is_in => dev.transfer_in(ep_num, len),
                            Some(dev) => dev.transfer_out(ep_num, &out_data),
                            None => TransferResult::TransactionError,
                        }
                    };
                    match res {
                        TransferResult::Nak => return, // Stay EpState::Running for next tick retry!
                        TransferResult::Done(data) => {
                            let residual = if is_in {
                                let copied = data.len().min(len);
                                if copied > 0
                                    && !self.dma.write_bytes(
                                        ram,
                                        "xhci_norm_in",
                                        buf_addr,
                                        1,
                                        &data[..copied],
                                    )
                                {
                                    self.halt_ep_xact_err(ram, slot_id, dci, trb_addr, len_u32);
                                    return;
                                }
                                (len - copied) as u32
                            } else {
                                0
                            };
                            self.slots
                                .get_mut(&slot_id)
                                .unwrap()
                                .endpoints
                                .get_mut(&dci)
                                .unwrap()
                                .dequeue += 16;
                            if residual > 0 && (dw3 & (1 << 4)) != 0 {
                                self.skip_chained_td(ram, slot_id, dci);
                            }
                            let cc = if residual > 0 && !self.config.short_tx_reports_success {
                                CC_SHORT_PACKET
                            } else {
                                CC_SUCCESS
                            };
                            if ioc || (residual > 0 && isp) {
                                self.post_event(
                                    ram,
                                    trb_addr,
                                    (cc << 24) | residual,
                                    TRB_TRANSFER_EVENT,
                                    slot_id,
                                    dci,
                                );
                            }
                        }
                        TransferResult::Stall
                        | TransferResult::Babble
                        | TransferResult::TransactionError => {
                            let ep = self
                                .slots
                                .get_mut(&slot_id)
                                .unwrap()
                                .endpoints
                                .get_mut(&dci)
                                .unwrap();
                            ep.state = EpState::Halted;
                            let cc = match res {
                                TransferResult::Stall => CC_STALL,
                                TransferResult::Babble => CC_BABBLE,
                                _ => CC_USB_XACT_ERR,
                            };
                            self.post_event(
                                ram,
                                trb_addr,
                                (cc << 24) | (len as u32),
                                TRB_TRANSFER_EVENT,
                                slot_id,
                                dci,
                            );
                            return;
                        }
                    }
                }
                _ => {
                    self.slots
                        .get_mut(&slot_id)
                        .unwrap()
                        .endpoints
                        .get_mut(&dci)
                        .unwrap()
                        .dequeue += 16;
                }
            }
        }
        // Budget exhausted with TRBs potentially still runnable: stay EpState::Running.
    }

    /// xHCI §4.10.1.1: after a short packet on a chained TRB (CH=1), advance dequeue
    /// past all remaining TRBs of the same TD (including Link TRBs) to the next TD.
    /// Returns `true` once the end of the TD is reached, or `false` if skipping must continue next tick.
    fn skip_chained_td(&mut self, ram: &mut Ram, slot_id: u8, dci: u8) -> bool {
        if let Some(ep) = self
            .slots
            .get_mut(&slot_id)
            .and_then(|s| s.endpoints.get_mut(&dci))
        {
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
            let (Some(dw0), Some(dw1), Some(dw3)) = (
                self.dma.read_u32(ram, "xhci_skip_dw0", trb_addr, 16),
                self.dma.read_u32(ram, "xhci_skip_dw1", trb_addr + 4, 4),
                self.dma.read_u32(ram, "xhci_skip_dw3", trb_addr + 12, 4),
            ) else {
                return false;
            };
            if (dw3 & 1 != 0) != cycle {
                return false;
            }
            let trb_type = (dw3 >> 10) & 0x3f;
            let ep = self
                .slots
                .get_mut(&slot_id)
                .unwrap()
                .endpoints
                .get_mut(&dci)
                .unwrap();
            if trb_type == TRB_LINK {
                ep.dequeue = ((u64::from(dw1) << 32) | u64::from(dw0)) & !0xf;
                if dw3 & (1 << 1) != 0 {
                    ep.cycle = !ep.cycle;
                }
                continue;
            }
            ep.dequeue += 16;
            if dw3 & (1 << 4) == 0 {
                ep.state = EpState::Running;
                return true;
            }
        }
        false
    }

    fn read_xecp(&self, off: u64) -> u32 {
        match off {
            0x00 => 0x0200_0402,
            0x04 => u32::from_le_bytes(*b"USB "),
            0x08 => 1 | (u32::from(self.config.usb2_ports) << 8),
            0x0c => 0,
            0x10 => {
                if self.config.bios_owned_handoff {
                    0x0300_0402 // Next cap at +0x10 (offset 0x20 = USBLEGSUP)
                } else {
                    0x0300_0002
                }
            }
            0x14 => u32::from_le_bytes(*b"USB "),
            0x18 => {
                u32::from(self.config.usb2_ports + 1) | (u32::from(self.config.usb3_ports) << 8)
            }
            0x1c => 0,
            0x20 if self.config.bios_owned_handoff => self.usblegsup,
            _ => 0,
        }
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
        let val: u32 = match reg {
            0x00 => (CAP_LEN as u32) | (u32::from(self.config.hci_version) << 16),
            0x04 => {
                u32::from(self.config.max_slots)
                    | (1 << 8)
                    | (u32::from(self.config.total_ports()) << 24)
            }
            0x08 => {
                let lo = u32::from(self.config.max_scratchpad & 0x1f);
                let hi = u32::from((self.config.max_scratchpad >> 5) & 0x1f);
                0x0000_000f | (lo << 27) | (hi << 21)
            }
            0x0c => 0,
            0x10 => {
                u32::from(self.config.ac64)
                    | (u32::from(self.config.context_size_64) << 2)
                    | (((XECP_OFFSET / 4) as u32) << 16)
            }
            0x14 => DB_OFFSET as u32,
            0x18 => RTS_OFFSET as u32,
            0x20 => self.usbcmd,
            0x24 => {
                let pcd = self.bus.borrow().ports.iter().any(|p| {
                    p.owner == PortOwner::Xhci
                        && (p.connect_change || p.enable_change || p.reset_change)
                });
                (self.usbsts_w1c & 0x0c) | (u32::from(pcd) << 4) | u32::from(self.usbcmd & 1 == 0)
            }
            0x28 => 1,
            0x34 => self.dnctrl,
            0x38 => self.crcr as u32,
            0x3c => (self.crcr >> 32) as u32,
            0x50 => self.dcbaap as u32,
            0x54 => (self.dcbaap >> 32) as u32,
            0x58 => u32::from(self.max_slots_en),
            r if (PORT_BASE..PORT_BASE + u64::from(self.config.total_ports()) * 0x10)
                .contains(&r) =>
            {
                let port_idx = ((r - PORT_BASE) / 0x10) as usize;
                if (r - PORT_BASE).is_multiple_of(0x10) {
                    self.read_portsc(port_idx)
                } else {
                    0
                }
            }
            r if (XECP_OFFSET..XECP_OFFSET + 0x40).contains(&r) => self.read_xecp(r - XECP_OFFSET),
            r if r == RTS_OFFSET + 0x20 => self.iman,
            r if r == RTS_OFFSET + 0x24 => self.imod,
            r if r == RTS_OFFSET + 0x28 => self.erstsz,
            r if r == RTS_OFFSET + 0x30 => self.erstba as u32,
            r if r == RTS_OFFSET + 0x34 => (self.erstba >> 32) as u32,
            r if r == RTS_OFFSET + 0x38 => self.erdp as u32,
            r if r == RTS_OFFSET + 0x3c => (self.erdp >> 32) as u32,
            _ => 0,
        };
        (u64::from(val) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if width == Width::B8 {
            self.write(offset, Width::B4, value & 0xffff_ffff);
            self.write(offset + 4, Width::B4, value >> 32);
            return;
        }
        let val = value as u32;
        match offset {
            0x20 => {
                if val & 2 != 0 {
                    self.hcrst();
                } else {
                    self.usbcmd = val;
                }
            }
            0x24 => self.usbsts_w1c &= !(val & 0x0c),
            0x34 => self.dnctrl = val,
            0x38 => {
                self.crcr = (self.crcr & 0xffff_ffff_0000_0000) | u64::from(val);
                self.cmd_dequeue = self.crcr & !0x3f;
                self.cmd_cycle = self.crcr & 1 != 0;
            }
            0x3c => {
                self.crcr = (self.crcr & 0x0000_0000_ffff_ffff) | (u64::from(val) << 32);
                self.cmd_dequeue = self.crcr & !0x3f;
            }
            0x50 => self.dcbaap = (self.dcbaap & 0xffff_ffff_0000_0000) | u64::from(val & !0x3f),
            0x54 => self.dcbaap = (self.dcbaap & 0x0000_0000_ffff_ffff) | (u64::from(val) << 32),
            0x58 => self.max_slots_en = (val & 0xff) as u8,
            r if (PORT_BASE..PORT_BASE + u64::from(self.config.total_ports()) * 0x10)
                .contains(&r) =>
            {
                let port_idx = ((r - PORT_BASE) / 0x10) as usize;
                if (r - PORT_BASE).is_multiple_of(0x10) {
                    self.write_portsc(port_idx, val);
                }
            }
            r if self.config.bios_owned_handoff
                && (XECP_OFFSET + 0x20..XECP_OFFSET + 0x24).contains(&r) =>
            {
                let shift = (r - (XECP_OFFSET + 0x20)) * 8;
                let os_owned = ((val << shift) & (1 << 24)) != 0;
                if os_owned {
                    self.usblegsup = (self.usblegsup | (1 << 24)) & !(1 << 16);
                }
            }
            r if r == RTS_OFFSET + 0x20 => {
                // IP (bit 0) is W1C; IE (bit 1) is RW.
                let ip = if val & 1 != 0 { 0 } else { self.iman & 1 };
                self.iman = ip | (val & 2);
            }
            r if r == RTS_OFFSET + 0x24 => self.imod = val,
            r if r == RTS_OFFSET + 0x28 => self.erstsz = val & 0xffff,
            r if r == RTS_OFFSET + 0x30 => {
                self.erstba = (self.erstba & 0xffff_ffff_0000_0000) | u64::from(val & !0x3f);
                self.event_ring_base = 0;
            }
            r if r == RTS_OFFSET + 0x34 => {
                self.erstba = (self.erstba & 0x0000_0000_ffff_ffff) | (u64::from(val) << 32);
                self.event_ring_base = 0;
            }
            r if r == RTS_OFFSET + 0x38 => {
                // ERDP.EHB (bit 3) is separate from IMAN.IP (bit 0); EHB is not latched.
                self.erdp = (self.erdp & 0xffff_ffff_0000_0000) | u64::from(val & !0xf);
                let enq_addr = self.event_ring_base + u64::from(self.event_enqueue) * 16;
                if self.erdp == enq_addr {
                    self.events_since_erdp = 0;
                }
            }
            r if r == RTS_OFFSET + 0x3c => {
                self.erdp = (self.erdp & 0x0000_0000_ffff_ffff) | (u64::from(val) << 32);
                let enq_addr = self.event_ring_base + u64::from(self.event_enqueue) * 16;
                if self.erdp == enq_addr {
                    self.events_since_erdp = 0;
                }
            }
            r if (DB_OFFSET..DB_OFFSET + 0x400).contains(&r) => {
                let slot_id = ((r - DB_OFFSET) / 4) as u8;
                let target = (val & 0xff) as u8;
                if self.usbcmd & 1 == 0 {
                    self.violations
                        .push(Violation::XhciDoorbellWhileHalted { slot_id, target });
                } else if slot_id == 0 {
                    self.pending_cmd_doorbell = true;
                } else if let Some(ep) = self
                    .slots
                    .get_mut(&slot_id)
                    .and_then(|s| s.endpoints.get_mut(&target))
                    && ep.state == EpState::Stopped
                {
                    ep.state = EpState::Running;
                }
            }
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.hcrst();
    }
}
