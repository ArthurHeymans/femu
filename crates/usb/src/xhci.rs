//! Strict xHCI (USB 3.x) host controller model with PCIe/Intel/AMD personalities.

use std::collections::BTreeMap;
use std::fmt;

use femu_bus::{Clock, Device, DmaBus, DmaConfig, DmaViolation, Ram, Width};
use femu_pci::{Identity, PcieFunction};

use crate::bus::{SetupPacket, TransferResult, UsbBus};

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

// Completion codes
const CC_SUCCESS: u32 = 1;
const CC_BABBLE: u32 = 3;
const CC_USB_XACT_ERR: u32 = 4;
const CC_STALL: u32 = 6;
const CC_NO_SLOTS: u32 = 9;
const CC_SHORT_PACKET: u32 = 13;

/// Spec violations caught by the strict xHCI model.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum XhciViolation {
    Dma(DmaViolation),
    /// Writing PED=1 alongside W1C change bits disables the port on real silicon.
    PortscPedClobber {
        port: u8,
        value: u32,
    },
    /// Hub device configured without Slot Context Hub=1 and NumberOfPorts > 0.
    HubSlotContextInvalid {
        slot_id: u8,
        hub_flag: bool,
        num_ports: u8,
    },
    /// Low/Full-speed device behind a HS hub missing TT Hub Slot ID or TT Port Number.
    SplitDeviceMissingTt {
        slot_id: u8,
        tt_hub_slot_id: u8,
        tt_port_num: u8,
    },
    /// Doorbell rung while USBCMD.RS == 0.
    DoorbellWhileHalted {
        slot_id: u8,
        target: u8,
    },
}

impl fmt::Display for XhciViolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Dma(v) => write!(f, "xHCI {v}"),
            Self::PortscPedClobber { port, value } => write!(
                f,
                "xHCI PORTSC[{port}] write {value:#x} sets PED=1 while clearing change bits"
            ),
            Self::HubSlotContextInvalid {
                slot_id,
                hub_flag,
                num_ports,
            } => write!(
                f,
                "xHCI hub slot {slot_id} configured with hub={hub_flag}, num_ports={num_ports}"
            ),
            Self::SplitDeviceMissingTt {
                slot_id,
                tt_hub_slot_id,
                tt_port_num,
            } => write!(
                f,
                "xHCI LS/FS slot {slot_id} behind HS hub missing TT (tt_slot={tt_hub_slot_id}, tt_port={tt_port_num})"
            ),
            Self::DoorbellWhileHalted { slot_id, target } => write!(
                f,
                "xHCI doorbell({slot_id}, {target}) rung while USBCMD.RS == 0"
            ),
        }
    }
}

/// Silicon personality for [`XhciController`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum XhciPersonality {
    Generic,
    /// Intel 7/8/9-series PCH: ports stay routed to EHCI until XUSB2PR/USB3_PSSEN are written.
    IntelPch,
    /// AMD Phoenix/Zen FCH (64-byte contexts, USB 3.1).
    AmdFch,
    /// External PCIe Renesas uPD720201/202.
    Renesas,
    /// External PCIe ASMedia ASM2142.
    Asmedia,
    /// External PCIe VIA VL805.
    ViaVl805,
}

/// Configuration for [`XhciController`].
#[derive(Debug, Clone)]
pub struct XhciConfig {
    pub personality: XhciPersonality,
    pub usb2_ports: u8,
    pub usb3_ports: u8,
    pub max_slots: u8,
    pub context_size_64: bool,
    pub ac64: bool,
    pub hci_version: u16,
    pub pci_identity: Identity,
}

impl XhciConfig {
    pub fn intel_pch(usb2_ports: u8, usb3_ports: u8) -> Self {
        Self {
            personality: XhciPersonality::IntelPch,
            usb2_ports,
            usb3_ports,
            max_slots: 32,
            context_size_64: false,
            ac64: true,
            hci_version: 0x0100,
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
            personality: XhciPersonality::AmdFch,
            usb2_ports,
            usb3_ports,
            max_slots: 64,
            context_size_64: true,
            ac64: true,
            hci_version: 0x0110,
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
            personality: XhciPersonality::Renesas,
            usb2_ports,
            usb3_ports,
            max_slots: 32,
            context_size_64: false,
            ac64: true,
            hci_version: 0x0100,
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
            personality: XhciPersonality::Asmedia,
            usb2_ports,
            usb3_ports,
            max_slots: 32,
            context_size_64: false,
            ac64: true,
            hci_version: 0x0110,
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
            personality: XhciPersonality::ViaVl805,
            usb2_ports,
            usb3_ports,
            max_slots: 32,
            context_size_64: false,
            ac64: true,
            hci_version: 0x0100,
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

#[derive(Default)]
struct EndpointRing {
    dequeue: u64,
    cycle: bool,
    halted: bool,
    pending_setup: Option<SetupPacket>,
    pending_data: Vec<u8>,
}

struct SlotState {
    root_port: u8,
    route_string: u32,
    dev_addr: u8,
    is_hub: bool,
    endpoints: BTreeMap<u8, EndpointRing>,
}

/// Strict xHCI host controller attached to a [`UsbBus`].
pub struct XhciController {
    pub pci: PcieFunction,
    pub bus: UsbBus,
    config: XhciConfig,
    clock: Clock,
    dma: DmaBus,
    violations: Vec<XhciViolation>,

    // Operational registers
    usbcmd: u32,
    usbsts_w1c: u32,
    dnctrl: u32,
    crcr: u64,
    cmd_dequeue: u64,
    cmd_cycle: bool,
    dcbaap: u64,
    max_slots_en: u8,

    // Interrupter 0 registers
    iman: u32,
    imod: u32,
    erstsz: u32,
    erstba: u64,
    erdp: u64,
    event_ring_base: u64,
    event_ring_size: u32,
    event_enqueue: u32,
    event_cycle: bool,

    // Slots & doorbells
    slots: BTreeMap<u8, SlotState>,
    next_usb_addr: u8,
    pending_doorbells: Vec<(u8, u8)>,
}

impl XhciController {
    pub fn new(config: XhciConfig, clock: Clock) -> Self {
        let total = config.total_ports();
        assert!((1..=32).contains(&total));
        let mut pci = PcieFunction::new(config.pci_identity);
        pci.header.set_mmio64_bar(0, XHCI_MMIO_LEN as u32, false);

        // Intel PCH port routing masks at PCI config 0xD4 (USB2PRM) and 0xDC (USB3PRM).
        if config.personality == XhciPersonality::IntelPch {
            let usb2_mask = (1u32 << config.usb2_ports).saturating_sub(1);
            let usb3_mask = (1u32 << config.usb3_ports).saturating_sub(1);
            pci.write(0xd4, Width::B4, u64::from(usb2_mask));
            pci.write(0xdc, Width::B4, u64::from(usb3_mask));
            pci.write(0xd0, Width::B4, 0); // XUSB2PR starts routed to EHCI
            pci.write(0xd8, Width::B4, 0); // USB3_PSSEN starts disabled
        }

        let dma = DmaBus::new(if config.ac64 {
            DmaConfig::BIT64
        } else {
            DmaConfig::BIT32
        });
        let bus = UsbBus::new(usize::from(total), true);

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
            slots: BTreeMap::new(),
            next_usb_addr: 1,
            pending_doorbells: Vec::new(),
        }
    }

    pub fn violations(&self) -> &[XhciViolation] {
        &self.violations
    }

    pub fn take_violations(&mut self) -> Vec<XhciViolation> {
        let mut out = std::mem::take(&mut self.violations);
        out.extend(self.dma.take_violations().into_iter().map(XhciViolation::Dma));
        out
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
        self.bus.next_event_ns()
    }

    fn context_stride(&self) -> u64 {
        if self.config.context_size_64 { 64 } else { 32 }
    }

    fn port_routed_to_xhci(&mut self, port_idx: usize) -> bool {
        if self.config.personality != XhciPersonality::IntelPch {
            return true;
        }
        if port_idx < usize::from(self.config.usb2_ports) {
            let xusb2pr = self.pci.read(0xd0, Width::B4) as u32;
            (xusb2pr & (1 << port_idx)) != 0
        } else {
            let usb3_idx = port_idx - usize::from(self.config.usb2_ports);
            let usb3_pssen = self.pci.read(0xd8, Width::B4) as u32;
            (usb3_pssen & (1 << usb3_idx)) != 0
        }
    }

    fn is_usb3_port(&self, port_idx: usize) -> bool {
        port_idx >= usize::from(self.config.usb2_ports)
    }

    fn read_portsc(&mut self, index: usize) -> u32 {
        let routed = self.port_routed_to_xhci(index);
        let is_usb3 = self.is_usb3_port(index);
        let Some(port) = self.bus.ports.get(index) else {
            return 0;
        };
        let mut val = u32::from(port.powered) << 9; // PP (bit 9)
        if !routed {
            return val | (5 << 5); // PLS=RxDetect
        }
        if port.connected() {
            val |= 1 << 0; // CCS
            if let Some(dev) = port.device.as_ref() {
                val |= u32::from(dev.speed().xhci_speed_id()) << 10;
            }
            if port.enabled {
                val |= 1 << 1; // PED
                // PLS = U0 (0)
            } else if is_usb3 {
                // USB3 ports auto-train to U0 + PED=1 on connect.
                val |= 1 << 1;
            } else {
                val |= 7 << 5; // PLS = Polling
            }
        } else {
            val |= 5 << 5; // PLS = RxDetect
        }
        if port.resetting {
            val |= 1 << 4; // PR
        }
        if port.connect_change {
            val |= 1 << 17; // CSC
        }
        if port.enable_change {
            val |= 1 << 18; // PEC
        }
        if port.reset_change {
            val |= 1 << 21; // PRC
            if is_usb3 {
                val |= 1 << 19; // WRC
            }
        }
        val
    }

    fn write_portsc(&mut self, index: usize, value: u32) {
        let w1c_bits = value & ((1 << 17) | (1 << 18) | (1 << 19) | (1 << 21) | (1 << 22));
        if w1c_bits != 0 && (value & (1 << 1)) != 0 {
            self.violations.push(XhciViolation::PortscPedClobber {
                port: index as u8 + 1,
                value,
            });
        }
        let Some(port) = self.bus.ports.get_mut(index) else {
            return;
        };
        if value & (1 << 1) != 0 {
            port.enabled = false;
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
        port.set_power(value & (1 << 9) != 0);
        // Port Reset (bit 4) or Warm Port Reset (bit 31)
        if value & ((1 << 4) | (1 << 31)) != 0 {
            port.finish_reset();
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
        self.slots.clear();
        self.next_usb_addr = 1;
        self.pending_doorbells.clear();
        for (i, port) in self.bus.ports.iter_mut().enumerate() {
            port.set_power(true);
            port.enabled = port.connected() && i >= usize::from(self.config.usb2_ports);
            port.resetting = false;
            port.reset_change = false;
            port.connect_change = port.connected();
        }
    }

    /// Processes pending doorbells and advances bus timers.
    pub fn process(&mut self, ram: &mut Ram) {
        let now = self.clock.now();
        self.bus.tick(now);

        // Load event ring segment 0 from ERSTBA if newly configured.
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

        let doorbells = std::mem::take(&mut self.pending_doorbells);
        for (slot_id, target) in doorbells {
            if self.usbcmd & 1 == 0 {
                self.violations
                    .push(XhciViolation::DoorbellWhileHalted { slot_id, target });
                continue;
            }
            if slot_id == 0 {
                self.process_command_ring(ram);
            } else {
                self.process_transfer_ring(ram, slot_id, target);
            }
        }
    }

    fn post_event(&mut self, ram: &mut Ram, trb_addr: u64, dw2: u32, trb_type: u32, slot_id: u8, ep_id: u8) {
        if self.event_ring_base == 0 || self.event_ring_size == 0 {
            return;
        }
        let addr = self.event_ring_base + u64::from(self.event_enqueue) * 16;
        let dw3 = (trb_type << 10)
            | (u32::from(ep_id) << 16)
            | (u32::from(slot_id) << 24)
            | u32::from(self.event_cycle);
        self.dma.write_u32(ram, "xhci_ev_dw0", addr, 16, trb_addr as u32);
        self.dma.write_u32(ram, "xhci_ev_dw1", addr + 4, 4, (trb_addr >> 32) as u32);
        self.dma.write_u32(ram, "xhci_ev_dw2", addr + 8, 4, dw2);
        self.dma.write_u32(ram, "xhci_ev_dw3", addr + 12, 4, dw3);

        self.event_enqueue += 1;
        if self.event_enqueue >= self.event_ring_size {
            self.event_enqueue = 0;
            self.event_cycle = !self.event_cycle;
        }
        self.usbsts_w1c |= 1 << 3; // EINT
        self.iman |= 1; // IP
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
            let dw0 = self.dma.read_u32(ram, "xhci_cmd_dw0", trb_addr, 16).unwrap_or(0);
            let dw1 = self.dma.read_u32(ram, "xhci_cmd_dw1", trb_addr + 4, 4).unwrap_or(0);
            let _dw2 = self.dma.read_u32(ram, "xhci_cmd_dw2", trb_addr + 8, 4).unwrap_or(0);
            let trb_type = (dw3 >> 10) & 0x3f;

            if trb_type == TRB_LINK {
                let target = ((u64::from(dw1) << 32) | u64::from(dw0)) & !0xf;
                self.cmd_dequeue = target;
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
                TRB_ADDRESS_DEVICE => self.cmd_address_device(ram, slot_id, param),
                TRB_CONFIGURE_EP => self.cmd_configure_endpoint(ram, slot_id, param),
                TRB_EVALUATE_CTX => self.cmd_evaluate_context(ram, slot_id, param),
                TRB_RESET_EP => {
                    let ep_id = ((dw3 >> 16) & 0x1f) as u8;
                    if let Some(slot) = self.slots.get_mut(&slot_id)
                        && let Some(ep) = slot.endpoints.get_mut(&ep_id)
                    {
                        ep.halted = false;
                    }
                    (CC_SUCCESS, slot_id)
                }
                TRB_STOP_EP => (CC_SUCCESS, slot_id),
                TRB_SET_TR_DEQ => {
                    let ep_id = ((dw3 >> 16) & 0x1f) as u8;
                    if let Some(slot) = self.slots.get_mut(&slot_id)
                        && let Some(ep) = slot.endpoints.get_mut(&ep_id)
                    {
                        ep.dequeue = param & !0xf;
                        ep.cycle = param & 1 != 0;
                    }
                    (CC_SUCCESS, slot_id)
                }
                TRB_NOOP_CMD => (CC_SUCCESS, 0),
                _ => (CC_SUCCESS, slot_id),
            };

            self.post_event(
                ram,
                trb_addr,
                cc << 24,
                TRB_CMD_COMPLETION,
                out_slot,
                0,
            );
        }
    }

    fn cmd_enable_slot(&mut self) -> (u32, u8) {
        let limit = self.max_slots_en.min(self.config.max_slots);
        for id in 1..=limit {
            if let std::collections::btree_map::Entry::Vacant(entry) = self.slots.entry(id) {
                entry.insert(SlotState {
                    root_port: 0,
                    route_string: 0,
                    dev_addr: 0,
                    is_hub: false,
                    endpoints: BTreeMap::new(),
                });
                return (CC_SUCCESS, id);
            }
        }
        (CC_NO_SLOTS, 0)
    }

    fn cmd_address_device(&mut self, ram: &mut Ram, slot_id: u8, input_ctx: u64) -> (u32, u8) {
        let stride = self.context_stride();
        let slot_ctx = input_ctx + stride;
        let ep0_ctx = input_ctx + stride * 2;

        let sc0 = self.dma.read_u32(ram, "xhci_sc0", slot_ctx, 32).unwrap_or(0);
        let sc1 = self.dma.read_u32(ram, "xhci_sc1", slot_ctx + 4, 4).unwrap_or(0);
        let sc2 = self.dma.read_u32(ram, "xhci_sc2", slot_ctx + 8, 4).unwrap_or(0);

        let route_string = sc0 & 0xf_ffff;
        let speed_id = ((sc0 >> 20) & 0x0f) as u8;
        let root_port = ((sc1 >> 16) & 0xff) as u8;
        let tt_hub_slot_id = (sc2 & 0xff) as u8;
        let tt_port_num = ((sc2 >> 8) & 0xff) as u8;

        // Strict check: LS/FS device behind a HS hub must provide TT Hub Slot ID and Port Number.
        if route_string != 0 && (speed_id == 1 || speed_id == 2) {
            let parent_is_hs_hub = self
                .slots
                .values()
                .any(|s| s.root_port == root_port && s.is_hub);
            if parent_is_hs_hub && (tt_hub_slot_id == 0 || tt_port_num == 0) {
                self.violations.push(XhciViolation::SplitDeviceMissingTt {
                    slot_id,
                    tt_hub_slot_id,
                    tt_port_num,
                });
            }
        }

        let ep0_tr_lo = self.dma.read_u32(ram, "xhci_ep0_tr_lo", ep0_ctx + 8, 4).unwrap_or(0);
        let ep0_tr_hi = self.dma.read_u32(ram, "xhci_ep0_tr_hi", ep0_ctx + 12, 4).unwrap_or(0);
        let ep0_tr = (u64::from(ep0_tr_hi) << 32) | u64::from(ep0_tr_lo);

        let addr = self.next_usb_addr;
        self.next_usb_addr = self.next_usb_addr.wrapping_add(1).max(1);

        let is_hub = if let Some(dev) = self.bus.find_by_route_mut(root_port, route_string) {
            dev.set_address(addr);
            dev.as_hub().is_some()
        } else {
            return (CC_USB_XACT_ERR, slot_id);
        };

        if let Some(slot) = self.slots.get_mut(&slot_id) {
            slot.root_port = root_port;
            slot.route_string = route_string;
            slot.dev_addr = addr;
            slot.is_hub = is_hub;
            slot.endpoints.insert(
                1,
                EndpointRing {
                    dequeue: ep0_tr & !0xf,
                    cycle: ep0_tr & 1 != 0,
                    ..EndpointRing::default()
                },
            );
        }

        // Write Device Address into Output Device Context if DCBAA[slot_id] is set.
        if let Some(out_ctx) = self.dma.read_u64(ram, "xhci_dcbaa", self.dcbaap + u64::from(slot_id) * 8, 8)
            && out_ctx != 0
        {
            self.dma.write_u32(ram, "xhci_out_sc3", out_ctx + 12, 4, u32::from(addr) | (2 << 27));
        }

        (CC_SUCCESS, slot_id)
    }

    fn cmd_configure_endpoint(&mut self, ram: &mut Ram, slot_id: u8, input_ctx: u64) -> (u32, u8) {
        let stride = self.context_stride();
        let add_flags = self.dma.read_u32(ram, "xhci_icc_add", input_ctx + 4, 4).unwrap_or(0);
        let slot_ctx = input_ctx + stride;
        let sc0 = self.dma.read_u32(ram, "xhci_cfg_sc0", slot_ctx, 32).unwrap_or(0);
        let sc1 = self.dma.read_u32(ram, "xhci_cfg_sc1", slot_ctx + 4, 4).unwrap_or(0);

        let Some(slot) = self.slots.get_mut(&slot_id) else {
            return (CC_USB_XACT_ERR, slot_id);
        };

        if slot.is_hub {
            let hub_flag = (sc0 & (1 << 26)) != 0;
            let num_ports = ((sc1 >> 24) & 0xff) as u8;
            if !hub_flag || num_ports == 0 {
                self.violations.push(XhciViolation::HubSlotContextInvalid {
                    slot_id,
                    hub_flag,
                    num_ports,
                });
            }
        }

        for dci in 2..=31u8 {
            if add_flags & (1 << dci) != 0 {
                let ep_ctx = input_ctx + stride * (u64::from(dci) + 1);
                let tr_lo = self.dma.read_u32(ram, "xhci_ep_tr_lo", ep_ctx + 8, 4).unwrap_or(0);
                let tr_hi = self.dma.read_u32(ram, "xhci_ep_tr_hi", ep_ctx + 12, 4).unwrap_or(0);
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
        let add_flags = self.dma.read_u32(ram, "xhci_eval_add", input_ctx + 4, 4).unwrap_or(0);
        if add_flags & 1 != 0
            && let Some(slot) = self.slots.get(&slot_id)
            && slot.is_hub
        {
            let slot_ctx = input_ctx + stride;
            let sc0 = self.dma.read_u32(ram, "xhci_eval_sc0", slot_ctx, 32).unwrap_or(0);
            let sc1 = self.dma.read_u32(ram, "xhci_eval_sc1", slot_ctx + 4, 4).unwrap_or(0);
            let hub_flag = (sc0 & (1 << 26)) != 0;
            let num_ports = ((sc1 >> 24) & 0xff) as u8;
            if !hub_flag || num_ports == 0 {
                self.violations.push(XhciViolation::HubSlotContextInvalid {
                    slot_id,
                    hub_flag,
                    num_ports,
                });
            }
        }
        (CC_SUCCESS, slot_id)
    }

    fn process_transfer_ring(&mut self, ram: &mut Ram, slot_id: u8, dci: u8) {
        for _ in 0..64 {
            let (trb_addr, cycle, root_port, route_string, halted) = {
                let Some(slot) = self.slots.get(&slot_id) else {
                    return;
                };
                let Some(ep) = slot.endpoints.get(&dci) else {
                    return;
                };
                (ep.dequeue, ep.cycle, slot.root_port, slot.route_string, ep.halted)
            };
            if halted || trb_addr == 0 {
                return;
            }
            let Some(dw3) = self.dma.read_u32(ram, "xhci_trb_dw3", trb_addr + 12, 4) else {
                return;
            };
            if (dw3 & 1 != 0) != cycle {
                return;
            }
            let dw0 = self.dma.read_u32(ram, "xhci_trb_dw0", trb_addr, 16).unwrap_or(0);
            let dw1 = self.dma.read_u32(ram, "xhci_trb_dw1", trb_addr + 4, 4).unwrap_or(0);
            let dw2 = self.dma.read_u32(ram, "xhci_trb_dw2", trb_addr + 8, 4).unwrap_or(0);
            let trb_type = (dw3 >> 10) & 0x3f;
            let ioc = dw3 & (1 << 5) != 0;
            let isp = dw3 & (1 << 2) != 0;

            if trb_type == TRB_LINK {
                let target = ((u64::from(dw1) << 32) | u64::from(dw0)) & !0xf;
                let ep = self.slots.get_mut(&slot_id).unwrap().endpoints.get_mut(&dci).unwrap();
                ep.dequeue = target;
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
                    let ep = self.slots.get_mut(&slot_id).unwrap().endpoints.get_mut(&dci).unwrap();
                    ep.pending_setup = SetupPacket::from_bytes(&raw);
                    ep.pending_data.clear();
                    ep.dequeue += 16;
                }
                TRB_DATA => {
                    let dir_in = dw3 & (1 << 16) != 0;
                    let setup = self
                        .slots
                        .get(&slot_id)
                        .and_then(|s| s.endpoints.get(&dci))
                        .and_then(|e| e.pending_setup);
                    let Some(setup) = setup else {
                        return;
                    };
                    if dir_in {
                        let res = match self.bus.find_by_route_mut(root_port, route_string) {
                            Some(dev) => dev.control(setup, &[]),
                            None => TransferResult::TransactionError,
                        };
                        let ep = self.slots.get_mut(&slot_id).unwrap().endpoints.get_mut(&dci).unwrap();
                        ep.dequeue += 16;
                        match res {
                            TransferResult::Data(data) => {
                                let copied = data.len().min(len);
                                self.dma.write_bytes(ram, "xhci_ep0_in", buf_addr, 1, &data[..copied]);
                                let residual = (len - copied) as u32;
                                if residual > 0 && (isp || ioc) {
                                    self.post_event(
                                        ram,
                                        trb_addr,
                                        (CC_SHORT_PACKET << 24) | residual,
                                        TRB_TRANSFER_EVENT,
                                        slot_id,
                                        dci,
                                    );
                                }
                            }
                            TransferResult::Stall => {
                                ep.halted = true;
                                self.post_event(
                                    ram,
                                    trb_addr,
                                    CC_STALL << 24,
                                    TRB_TRANSFER_EVENT,
                                    slot_id,
                                    dci,
                                );
                                return;
                            }
                            _ => {
                                ep.halted = true;
                                self.post_event(
                                    ram,
                                    trb_addr,
                                    CC_USB_XACT_ERR << 24,
                                    TRB_TRANSFER_EVENT,
                                    slot_id,
                                    dci,
                                );
                                return;
                            }
                        }
                    } else {
                        let mut out = vec![0u8; len];
                        self.dma.read_bytes(ram, "xhci_ep0_out", buf_addr, 1, &mut out);
                        let ep = self.slots.get_mut(&slot_id).unwrap().endpoints.get_mut(&dci).unwrap();
                        ep.pending_data = out;
                        ep.dequeue += 16;
                    }
                }
                TRB_STATUS => {
                    let (setup, out_data) = {
                        let ep = self.slots.get_mut(&slot_id).unwrap().endpoints.get_mut(&dci).unwrap();
                        ep.dequeue += 16;
                        (ep.pending_setup.take(), std::mem::take(&mut ep.pending_data))
                    };
                    let mut cc = CC_SUCCESS;
                    if let Some(setup) = setup
                        && !setup.is_in()
                    {
                        let res = match self.bus.find_by_route_mut(root_port, route_string) {
                            Some(dev) => dev.control(setup, &out_data),
                            None => TransferResult::TransactionError,
                        };
                        cc = match res {
                            TransferResult::Ack | TransferResult::Data(_) => CC_SUCCESS,
                            TransferResult::Stall => {
                                self.slots.get_mut(&slot_id).unwrap().endpoints.get_mut(&dci).unwrap().halted = true;
                                CC_STALL
                            }
                            _ => CC_USB_XACT_ERR,
                        };
                    }
                    if ioc || cc != CC_SUCCESS {
                        self.post_event(
                            ram,
                            trb_addr,
                            cc << 24,
                            TRB_TRANSFER_EVENT,
                            slot_id,
                            dci,
                        );
                    }
                }
                TRB_NORMAL => {
                    let ep_num = dci / 2;
                    let is_in = (dci & 1) != 0;
                    if is_in {
                        let res = match self.bus.find_by_route_mut(root_port, route_string) {
                            Some(dev) => dev.transfer_in(ep_num, len),
                            None => TransferResult::TransactionError,
                        };
                        match res {
                            TransferResult::Nak => return, // Leave TRB pending
                            TransferResult::Data(data) => {
                                let copied = data.len().min(len);
                                self.dma.write_bytes(ram, "xhci_norm_in", buf_addr, 1, &data[..copied]);
                                self.slots.get_mut(&slot_id).unwrap().endpoints.get_mut(&dci).unwrap().dequeue += 16;
                                let residual = (len - copied) as u32;
                                let cc = if residual > 0 { CC_SHORT_PACKET } else { CC_SUCCESS };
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
                            TransferResult::Stall | TransferResult::Babble | TransferResult::TransactionError => {
                                let ep = self.slots.get_mut(&slot_id).unwrap().endpoints.get_mut(&dci).unwrap();
                                ep.dequeue += 16;
                                ep.halted = true;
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
                            TransferResult::Ack => {
                                self.slots.get_mut(&slot_id).unwrap().endpoints.get_mut(&dci).unwrap().dequeue += 16;
                            }
                        }
                    } else {
                        let mut out = vec![0u8; len];
                        self.dma.read_bytes(ram, "xhci_norm_out", buf_addr, 1, &mut out);
                        let res = match self.bus.find_by_route_mut(root_port, route_string) {
                            Some(dev) => dev.transfer_out(ep_num, &out),
                            None => TransferResult::TransactionError,
                        };
                        self.slots.get_mut(&slot_id).unwrap().endpoints.get_mut(&dci).unwrap().dequeue += 16;
                        let cc = match res {
                            TransferResult::Ack | TransferResult::Data(_) => CC_SUCCESS,
                            TransferResult::Stall => {
                                self.slots.get_mut(&slot_id).unwrap().endpoints.get_mut(&dci).unwrap().halted = true;
                                CC_STALL
                            }
                            _ => CC_USB_XACT_ERR,
                        };
                        if ioc || cc != CC_SUCCESS {
                            self.post_event(
                                ram,
                                trb_addr,
                                cc << 24,
                                TRB_TRANSFER_EVENT,
                                slot_id,
                                dci,
                            );
                        }
                    }
                }
                _ => {
                    self.slots.get_mut(&slot_id).unwrap().endpoints.get_mut(&dci).unwrap().dequeue += 16;
                }
            }
        }
    }

    fn read_xecp(&self, off: u64) -> u32 {
        // Cap 0 at +0x00: USB 2.0 Supported Protocol (next = +0x10 => 4 dwords)
        // Cap 1 at +0x10: USB 3.0 Supported Protocol (next = 0)
        match off {
            0x00 => 0x0200_0402, // ID=2, Next=4 dwords, Rev=02.00
            0x04 => u32::from_le_bytes(*b"USB "),
            0x08 => 1 | (u32::from(self.config.usb2_ports) << 8),
            0x0c => 0,
            0x10 => 0x0300_0002, // ID=2, Next=0, Rev=03.00
            0x14 => u32::from_le_bytes(*b"USB "),
            0x18 => {
                u32::from(self.config.usb2_ports + 1) | (u32::from(self.config.usb3_ports) << 8)
            }
            0x1c => 0,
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
            0x08 => 0x0000_000f, // HCSPARAMS2 (IST=15, MaxScratchpad=0)
            0x0c => 0,           // HCSPARAMS3
            0x10 => {
                u32::from(self.config.ac64)
                    | (u32::from(self.config.context_size_64) << 2)
                    | (((XECP_OFFSET / 4) as u32) << 16)
            }
            0x14 => DB_OFFSET as u32,
            0x18 => RTS_OFFSET as u32,
            // Operational registers
            0x20 => self.usbcmd,
            0x24 => {
                let hch = u32::from(self.usbcmd & 1 == 0);
                (self.usbsts_w1c & 0x0c) | hch
            }
            0x28 => 1, // PAGESIZE = 4 KiB
            0x34 => self.dnctrl,
            0x38 => self.crcr as u32,
            0x3c => (self.crcr >> 32) as u32,
            0x50 => self.dcbaap as u32,
            0x54 => (self.dcbaap >> 32) as u32,
            0x58 => u32::from(self.max_slots_en),
            // Port register sets
            r if (PORT_BASE..PORT_BASE + u64::from(self.config.total_ports()) * 0x10).contains(&r) => {
                let port_idx = ((r - PORT_BASE) / 0x10) as usize;
                let sub = (r - PORT_BASE) % 0x10;
                if sub == 0 {
                    self.read_portsc(port_idx)
                } else {
                    0
                }
            }
            // Extended Capabilities
            r if (XECP_OFFSET..XECP_OFFSET + 0x40).contains(&r) => self.read_xecp(r - XECP_OFFSET),
            // Runtime / Interrupter 0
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
            0x24 => {
                self.usbsts_w1c &= !(val & 0x0c);
            }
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
            r if (PORT_BASE..PORT_BASE + u64::from(self.config.total_ports()) * 0x10).contains(&r) => {
                let port_idx = ((r - PORT_BASE) / 0x10) as usize;
                let sub = (r - PORT_BASE) % 0x10;
                if sub == 0 {
                    self.write_portsc(port_idx, val);
                }
            }
            r if r == RTS_OFFSET + 0x20 => {
                self.iman = (self.iman & !1) | (val & 2);
                if val & 1 != 0 {
                    self.iman &= !1; // IP is W1C
                }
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
                self.erdp = (self.erdp & 0xffff_ffff_0000_0000) | u64::from(val & !0xf);
            }
            r if r == RTS_OFFSET + 0x3c => {
                self.erdp = (self.erdp & 0x0000_0000_ffff_ffff) | (u64::from(val) << 32);
            }
            r if (DB_OFFSET..DB_OFFSET + 0x400).contains(&r) => {
                let slot_id = ((r - DB_OFFSET) / 4) as u8;
                let target = (val & 0xff) as u8;
                self.pending_doorbells.push((slot_id, target));
            }
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.hcrst();
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset & !3 {
            0x00 => "caplength_hciversion".into(),
            0x04 => "hcsparams1".into(),
            0x10 => "hccparams1".into(),
            0x20 => "usbcmd".into(),
            0x24 => "usbsts".into(),
            0x38 | 0x3c => "crcr".into(),
            0x50 | 0x54 => "dcbaap".into(),
            0x58 => "config".into(),
            r if (DB_OFFSET..DB_OFFSET + 0x400).contains(&r) => {
                format!("doorbell[{}]", (r - DB_OFFSET) / 4)
            }
            _ => return None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::PortPath;
    use crate::hub::{Hub, HubKind};

    #[test]
    fn intel_pch_hides_ports_until_xusb2pr_is_written_and_traps_ped_clobber() {
        let mut xhci = XhciController::new(XhciConfig::intel_pch(2, 2), Clock::new());
        xhci.bus
            .attach(&PortPath::root(1), Box::new(Hub::new(HubKind::HighSpeedMultiTt, 4)))
            .unwrap();

        // Before XUSB2PR is written, port 1 is routed to EHCI (CCS=0 on xHCI).
        assert_eq!(xhci.read(PORT_BASE, Width::B4) & 1, 0);

        // Route USB2 ports to xHCI via PCI config 0xD0.
        let mask = xhci.pci.read(0xd4, Width::B4);
        xhci.pci.write(0xd0, Width::B4, mask);
        assert_eq!(xhci.read(PORT_BASE, Width::B4) & 1, 1);

        // Writing PED=1 alongside CSC=1 triggers strict PortscPedClobber violation.
        xhci.write(PORT_BASE, Width::B4, (1 << 17) | (1 << 1) | (1 << 9));
        let violations = xhci.take_violations();
        assert!(matches!(
            violations.as_slice(),
            [XhciViolation::PortscPedClobber { port: 1, .. }]
        ));
    }

    #[test]
    fn amd_fch_uses_64_byte_contexts_and_validates_hub_slot_context() {
        let mut xhci = XhciController::new(XhciConfig::amd_fch(2, 2), Clock::new());
        assert_ne!(xhci.read(0x10, Width::B4) & (1 << 2), 0); // CSZ=1
        xhci.bus
            .attach(&PortPath::root(1), Box::new(Hub::new(HubKind::HighSpeedSingleTt, 4)))
            .unwrap();

        let mut ram = Ram::new(0x1_0000);
        // Set up DCBAA at 0x1000, Command Ring at 0x2000, ERST at 0x3000, Event Ring at 0x4000.
        ram.write(0x3000, Width::B8, 0x4000);
        ram.write(0x3008, Width::B4, 64);

        xhci.write(0x58, Width::B4, 16); // MaxSlotsEn=16
        xhci.write(0x50, Width::B8, 0x1000); // DCBAAP
        xhci.write(0x38, Width::B8, 0x2001); // CRCR with RCS=1
        xhci.write(RTS_OFFSET + 0x28, Width::B4, 1); // ERSTSZ=1
        xhci.write(RTS_OFFSET + 0x30, Width::B8, 0x3000); // ERSTBA
        xhci.write(0x20, Width::B4, 1); // RS=1

        // Reset root port 1.
        xhci.write(PORT_BASE, Width::B4, (1 << 9) | (1 << 4));

        // 1) Enable Slot command at 0x2000.
        ram.write(0x2000 + 12, Width::B4, u64::from((TRB_ENABLE_SLOT << 10) | 1));
        xhci.write(DB_OFFSET, Width::B4, 0);
        xhci.process(&mut ram);
        let ev_dw3 = ram.read(0x4000 + 12, Width::B4) as u32;
        assert_eq!((ev_dw3 >> 24) & 0xff, 1); // slot_id = 1

        // 2) Address Device at 0x2010 using 64-byte Input Context at 0x5000.
        ram.write(0x5000 + 64 + 4, Width::B4, 1 << 16); // RootHubPort=1
        ram.write(0x5000 + 128 + 8, Width::B8, 0x6001); // EP0 TR dequeue
        ram.write(0x2010, Width::B8, 0x5000);
        ram.write(
            0x2010 + 12,
            Width::B4,
            u64::from((TRB_ADDRESS_DEVICE << 10) | (1 << 24) | 1),
        );

        // 3) Configure Endpoint at 0x2020 with hub=0 (should trigger HubSlotContextInvalid!).
        ram.write(0x2020, Width::B8, 0x5000);
        ram.write(
            0x2020 + 12,
            Width::B4,
            u64::from((TRB_CONFIGURE_EP << 10) | (1 << 24) | 1),
        );
        xhci.write(DB_OFFSET, Width::B4, 0);
        xhci.process(&mut ram);

        let violations = xhci.take_violations();
        assert!(
            violations
                .iter()
                .any(|v| matches!(v, XhciViolation::HubSlotContextInvalid { slot_id: 1, .. })),
            "expected HubSlotContextInvalid, got {violations:?}"
        );
    }
}
