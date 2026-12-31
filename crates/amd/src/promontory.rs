//! AMD Promontory (B450 / 400-series) external chipset device models.
//!
//! On AM4 boards such as the ASRock B450 Pro4, the Promontory chipset sits
//! behind the CPU's `sb_link` PCIe root port as a multi-function endpoint:
//! - Function 0 (`1022:43d5`): Promontory xHCI USB 3.1 controller combining
//!   the real [`XhciController`] engine (`MMIO +0x0000..+0x2fff`) with the
//!   `_PT_` firmware upload engine (`MMIO +0x3000..+0x3014`, PCI config
//!   `0xe2`/`0xf0`) driven by `FchPromontoryXhciPei`.
//! - Function 1 (`1022:43c8`): Promontory AHCI SATA controller backed by the
//!   real [`AhciController`] (4 ports, 64-bit DMA, INTB#).
//! - Function 2 (`1022:43c6`): Promontory PCIe switch upstream port.
//!
//! In DXE, `FchPromontoryGpioDxe` also accesses Promontory GPIO MMIO at
//! `0xfec3_0000`.

use std::any::Any;
use std::cell::{Cell, RefCell};
use std::collections::BTreeMap;
use std::rc::Rc;

use femu_ahci::{AhciConfig, AhciController, AhciDevice};
use femu_bus::{Clock, Device, Fixed, Line, Width};
use femu_pci::{CMD_INTX_DISABLE, CMD_MEM_ENABLE, Header, Identity, PciEndpoint, PcieFunction};

use crate::iommu::Route;
use femu_usb::{SharedBus, XHCI_MMIO_LEN, XhciConfig, XhciController};

const AMD_VENDOR: u16 = 0x1022;
/// B450 400-series Promontory xHCI device ID.
pub const PROMONTORY_B450_XHCI_DID: u16 = 0x43d5;
/// Promontory AHCI SATA controller device ID.
pub const PROMONTORY_SATA_DID: u16 = 0x43c8;
/// Promontory PCIe switch upstream port device ID.
pub const PROMONTORY_SWITCH_DID: u16 = 0x43c6;

/// Promontory DXE GPIO MMIO base (`FchPromontoryGpioDxe`).
pub const PROMONTORY_GPIO_BASE: u64 = 0xfec3_0000;
pub const PROMONTORY_GPIO_LEN: u64 = 0x1000;

/// Returns the [`XhciConfig`] for a Promontory B450 xHCI controller (`1022:43d5`,
/// 6 USB 2.0 + 4 USB 3.1 ports, multi-function header).
pub fn promontory_xhci_config() -> XhciConfig {
    XhciConfig {
        intel_routing: false,
        usb2_ports: 6,
        usb3_ports: 4,
        max_slots: 32,
        context_size_64: false,
        ac64: true,
        hci_version: 0x0110,
        max_scratchpad: 0,
        short_tx_reports_success: false,
        bios_owned_handoff: false,
        layout: femu_usb::XhciLayout::default(),
        pci_identity: Identity {
            vendor: AMD_VENDOR,
            device: PROMONTORY_B450_XHCI_DID,
            revision: 0x01,
            class: 0x0c_03_30, // USB 3.0 xHCI
            header_type: 0x80, // Multi-function device 0 (00.0 xHCI, 00.1 SATA, 00.2 Switch)
        },
    }
}

/// Returns the [`AhciConfig`] for a Promontory B450 AHCI SATA controller (`1022:43c8`,
/// 4 ports, 64-bit DMA, AHCI-only, multi-function header).
pub fn promontory_sata_config() -> AhciConfig {
    AhciConfig {
        pci_identity: Identity {
            vendor: AMD_VENDOR,
            device: PROMONTORY_SATA_DID,
            revision: 0x01,
            class: 0x01_06_01, // SATA AHCI
            header_type: 0x80,
        },
        num_ports: 4,
        ports_implemented: 0x0000_000f,
        num_cmd_slots: 32,
        s64a: true,
        supports_sss: false,
        supports_clo: true,
        supports_sxs: false,
        supports_ahci_only: true,
        decoy_bars: false,
        intel_pcs_quirk: false,
        abar_len: femu_ahci::AHCI_MMIO_LEN,
        firmware_setup: None,
        pcs_enable_mask: 0,
        pcs_oob_retry: false,
        intel_sir: false,
        pch_capabilities: false,
        hba_reset_delay_ns: 0,
        bios_handoff_delay_ns: 0,
        stop_delay_ns: 0,
        clo_delay_ns: 0,
    }
}

/// Promontory B450 xHCI controller (`1022:43d5`) wrapping [`XhciController`] with
/// the `_PT_` firmware upload sideband (`MMIO +0x3000..+0x3014`, PCI `0xe2`/`0xf0`).
pub struct PromontoryXhci {
    xhci: Rc<RefCell<XhciController>>,
    cfg: PromontoryXhciCfg,
    mmio: PromontoryXhciMmio,
}

struct PromontoryXhciCfg {
    xhci: Rc<RefCell<XhciController>>,
    fw_addr_e2: Rc<Cell<u16>>,
    fw_loaded: Rc<Cell<bool>>,
}

impl Device for PromontoryXhciCfg {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if (0xe2..=0xe3).contains(&offset) {
            let val = self.fw_addr_e2.get();
            let shift = (offset - 0xe2) * 8;
            return (u64::from(val) >> shift) & width.mask();
        }
        if (0xf0..=0xf3).contains(&offset) && self.fw_loaded.get() {
            let shift = (offset - 0xf0) * 8;
            return (0x55aa_55aau64 >> shift) & width.mask();
        }
        self.xhci.borrow_mut().pci.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if (0xe2..=0xe3).contains(&offset) {
            let cur = u64::from(self.fw_addr_e2.get());
            let shift = (offset - 0xe2) * 8;
            let mask = width.mask() << shift;
            let next = ((cur & !mask) | ((value & width.mask()) << shift)) as u16;
            self.fw_addr_e2.set(next);
            return;
        }
        self.xhci.borrow_mut().pci.write(offset, width, value);
    }
}

struct PromontoryXhciMmio {
    xhci: Rc<RefCell<XhciController>>,
    /// Indirect register address (`+0x3000` lo, `+0x3001` hi).
    indirect_addr: u16,
    /// Indirect register backing store (`+0x3004` write, `+0x3008` read).
    indirect_regs: BTreeMap<u16, u32>,
    /// Shared PCI config `0xe2` firmware upload address/pacing counter (auto-increments by 2 per DWORD).
    fw_addr_e2: Rc<Cell<u16>>,
    /// Number of firmware DWORDs streamed to `+0x3010`.
    uploaded_dwords: u64,
    /// True once firmware upload completes (`5040h = 3` after streaming DWORDs).
    fw_loaded: Rc<Cell<bool>>,
}

impl PromontoryXhciMmio {
    fn new(
        xhci: Rc<RefCell<XhciController>>,
        fw_addr_e2: Rc<Cell<u16>>,
        fw_loaded: Rc<Cell<bool>>,
    ) -> Self {
        Self {
            xhci,
            indirect_addr: 0,
            indirect_regs: BTreeMap::new(),
            fw_addr_e2,
            uploaded_dwords: 0,
            fw_loaded,
        }
    }

    fn is_pt_offset(offset: u64) -> bool {
        (0x3000..0x3014).contains(&offset)
    }

    fn read_pt_u32(&self, aligned: u64) -> u32 {
        match aligned {
            // Promontory indirect address (`+0x3000`/`+0x3001`)
            0x3000 => u32::from(self.indirect_addr),
            // Promontory indirect write data (`+0x3004`)
            0x3004 => self
                .indirect_regs
                .get(&self.indirect_addr)
                .copied()
                .unwrap_or(0),
            // Promontory indirect read data (`+0x3008`), busy bit at `+0x3009` bit 7 = 0 (ready)
            0x3008 => {
                self.indirect_regs
                    .get(&self.indirect_addr)
                    .copied()
                    .unwrap_or(0)
                    & 0x00ff_ffff
            }
            _ => 0,
        }
    }

    fn write_pt_u32(&mut self, aligned: u64, val: u32) {
        match aligned {
            0x3000 => {
                self.indirect_addr = (val & 0xffff) as u16;
            }
            0x3004 => {
                self.indirect_regs.insert(self.indirect_addr, val);
                if self.indirect_addr == 0x5040 && val == 3 && self.uploaded_dwords > 0 {
                    self.fw_loaded.set(true);
                }
            }
            0x3010 => {
                self.uploaded_dwords += 1;
                // Hardware auto-increments PCI config 0xe2 by 2 after accepting each firmware DWORD.
                self.fw_addr_e2.set(self.fw_addr_e2.get().wrapping_add(2));
            }
            _ => {}
        }
    }
}

impl Device for PromontoryXhciMmio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if !Self::is_pt_offset(offset) {
            return self.xhci.borrow_mut().read(offset, width);
        }
        if offset == 0x3009 && width == Width::B1 {
            // Bit 7 = busy (0 = ready).
            return 0;
        }
        if offset == 0x3000 && width == Width::B1 {
            return u64::from(self.indirect_addr & 0xff);
        }
        if offset == 0x3001 && width == Width::B1 {
            return u64::from(self.indirect_addr >> 8);
        }
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        (u64::from(self.read_pt_u32(aligned)) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if !Self::is_pt_offset(offset) {
            self.xhci.borrow_mut().write(offset, width, value);
            return;
        }
        if offset == 0x3000 && width == Width::B1 {
            self.indirect_addr = (self.indirect_addr & 0xff00) | (value as u16 & 0xff);
            return;
        }
        if offset == 0x3001 && width == Width::B1 {
            self.indirect_addr = (self.indirect_addr & 0x00ff) | ((value as u16 & 0xff) << 8);
            return;
        }
        if offset == 0x3004 && width == Width::B1 {
            // Single-byte indirect register write (used by preload/upload helpers).
            let cur = self
                .indirect_regs
                .get(&self.indirect_addr)
                .copied()
                .unwrap_or(0);
            let next = (cur & !0xff) | (value as u32 & 0xff);
            self.indirect_regs.insert(self.indirect_addr, next);
            if self.indirect_addr == 0x5040 && next == 3 && self.uploaded_dwords > 0 {
                self.fw_loaded.set(true);
            }
            return;
        }
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        let mask = width.mask() << shift;
        let next = if width == Width::B4 && (offset & 3) == 0 {
            value as u32
        } else {
            let cur = u64::from(self.read_pt_u32(aligned));
            ((cur & !mask) | ((value & width.mask()) << shift)) as u32
        };
        self.write_pt_u32(aligned, next);
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset {
            0x3000..=0x3001 => Some("pt_ind_addr".into()),
            0x3004 => Some("pt_ind_wdata".into()),
            0x3008 => Some("pt_ind_rdata".into()),
            0x3009 => Some("pt_ind_status".into()),
            0x3010 => Some("pt_fw_stream".into()),
            _ => self.xhci.borrow().name(offset),
        }
    }
}

impl PromontoryXhci {
    pub fn new(clock: Clock, subsys_vendor: u16) -> Self {
        let mut xhci = XhciController::new(promontory_xhci_config(), clock);
        let subsys = u32::from(subsys_vendor) | (u32::from(PROMONTORY_B450_XHCI_DID) << 16);
        xhci.pci.header.write(0x2c, Width::B4, u64::from(subsys));
        xhci.pci.header.interrupt_pin.set(1); // INTA#

        let xhci = Rc::new(RefCell::new(xhci));
        let fw_addr_e2 = Rc::new(Cell::new(0u16));
        let fw_loaded = Rc::new(Cell::new(false));
        Self {
            xhci: Rc::clone(&xhci),
            cfg: PromontoryXhciCfg {
                xhci: Rc::clone(&xhci),
                fw_addr_e2: Rc::clone(&fw_addr_e2),
                fw_loaded: Rc::clone(&fw_loaded),
            },
            mmio: PromontoryXhciMmio::new(xhci, fw_addr_e2, fw_loaded),
        }
    }

    /// Returns `true` once `FchPromontoryXhciPei` has uploaded the `_PT_` firmware.
    pub fn fw_loaded(&self) -> bool {
        self.mmio.fw_loaded.get()
    }

    /// Number of `_PT_` firmware DWORDs streamed by firmware.
    pub fn uploaded_dwords(&self) -> u64 {
        self.mmio.uploaded_dwords
    }

    /// Returns the shared USB bus for attaching virtual USB devices.
    pub fn bus(&self) -> SharedBus {
        self.xhci.borrow().bus.clone()
    }

    /// Returns the enabled BAR0 MMIO window `(base, len)` if Memory Space Enable is set.
    pub fn mmio_window(&self) -> Option<(u64, u64)> {
        let xhci = self.xhci.borrow();
        if xhci.pci.header.command.get() & CMD_MEM_ENABLE == 0 {
            return None;
        }
        let lo = u64::from(xhci.pci.header.bar[0].get() & !0xf);
        let hi = u64::from(xhci.pci.header.bar[1].get());
        let base = lo | (hi << 32);
        (base != 0 && base != 0xffff_0000 && base != 0xffff_ffff_ffff_0000)
            .then_some((base, XHCI_MMIO_LEN))
    }

    /// Returns the PCI config space device (intercepting `0xe2`/`0xf0`).
    pub fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.cfg
    }

    /// Returns the BAR0 MMIO device (intercepting `_PT_` `+0x3000..+0x3014`).
    pub fn bar_device(&mut self) -> &mut dyn Device {
        &mut self.mmio
    }

    /// Drives the xHCI command/transfer rings against `memory` and updates PCI `Status.IS`.
    /// Returns `(intx_pin_zero_based, irq_active)` for NBIO IOAPIC delivery.
    pub(crate) fn tick(&mut self, route: Route, memory: &mut dyn Fixed) -> (u8, bool) {
        let mut xhci = self.xhci.borrow_mut();
        let cmd = xhci.pci.header.command.get();
        let mem_en = cmd & CMD_MEM_ENABLE != 0;
        let lo = u64::from(xhci.pci.header.bar[0].get() & !0xf);
        let hi = u64::from(xhci.pci.header.bar[1].get());
        let base = lo | (hi << 32);
        if mem_en && base != 0 && base != 0xffff_0000 && base != 0xffff_ffff_ffff_0000 {
            route.tick(&mut *xhci, memory);
        }
        let int_pending = xhci.interrupt_pending();
        let status = xhci.pci.header.status.get();
        xhci.pci.header.status.set(if int_pending {
            status | (1 << 3)
        } else {
            status & !(1 << 3)
        });
        let irq_active = int_pending && (cmd & CMD_INTX_DISABLE) == 0;
        let intx_pin = xhci.pci.header.interrupt_pin.get().saturating_sub(1);
        (intx_pin, irq_active)
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        self.xhci.borrow().next_event_ns()
    }
}

/// Promontory AHCI SATA controller (`1022:43c8`, 4 ports) backed by [`AhciController`].
pub struct PromontorySata {
    pub ahci: AhciController,
    irq: Line,
}

impl PromontorySata {
    pub fn new(clock: Clock, subsys_vendor: u16) -> Self {
        let irq = Line::new();
        let mut ahci =
            AhciController::new(promontory_sata_config(), clock).with_irq_line(irq.clone());
        let subsys = u32::from(subsys_vendor) | (u32::from(PROMONTORY_SATA_DID) << 16);
        ahci.config_mut().write(0x2c, Width::B4, u64::from(subsys));
        ahci.config_mut().write(0x3d, Width::B1, 2); // INTB#
        Self { ahci, irq }
    }

    /// Attaches a SATA device to port `port` (`0..4`).
    pub fn attach_device(&mut self, port: usize, dev: AhciDevice) {
        self.ahci.attach(port, dev);
    }

    /// Drives pending AHCI DMA/state transitions and returns `(intx_pin_zero_based, irq_active)`.
    pub(crate) fn tick(&mut self, route: Route, memory: &mut dyn Fixed) -> (u8, bool) {
        let cmd = self.ahci.config().command.get();
        route.tick(&mut self.ahci, memory);
        let irq_active = self.irq.level() && (cmd & CMD_INTX_DISABLE) == 0;
        let intx_pin = self.ahci.config().interrupt_pin.get().saturating_sub(1);
        (intx_pin, irq_active)
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        self.ahci.next_event_ns()
    }

    pub fn config_mut(&mut self) -> &mut dyn Device {
        self.ahci.config_mut()
    }

    pub fn mmio_windows(&self) -> Vec<(u8, u64, u64)> {
        self.ahci.mmio_windows()
    }

    pub fn bar_device_for(&mut self, bar: u8) -> Option<&mut dyn Device> {
        self.ahci.bar_device_for(bar)
    }
}

/// Promontory PCIe Switch Upstream Port (`1022:43c6`).
pub struct PromontorySwitch {
    cfg: PcieFunction,
}

impl PromontorySwitch {
    pub fn new() -> Self {
        let mut cfg = PcieFunction::new(Identity {
            vendor: AMD_VENDOR,
            device: PROMONTORY_SWITCH_DID,
            revision: 0x01,
            class: 0x06_04_00, // PCI-to-PCI bridge
            header_type: 0x81, // Multi-function Type 1 bridge
        });
        cfg.header.configure_type1_bridge();
        cfg.header.write(0x3d, Width::B1, 3);
        Self { cfg }
    }
}

impl Default for PromontorySwitch {
    fn default() -> Self {
        Self::new()
    }
}

impl PciEndpoint for PromontorySwitch {
    fn label(&self) -> &'static str {
        "promontory-switch"
    }

    fn config(&self) -> &Header {
        &self.cfg.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.cfg
    }

    fn as_any(&self) -> &(dyn Any + 'static) {
        self
    }

    fn as_any_mut(&mut self) -> &mut (dyn Any + 'static) {
        self
    }
}

/// Discrete AMD Promontory (B450 / 400-series) chipset attached behind an AM4
/// CPU's `sb_link` PCIe root port.
pub struct Promontory {
    pub xhci: PromontoryXhci,
    pub sata: PromontorySata,
    pub switch: PromontorySwitch,
    pub gpio: PromontoryGpio,
}

impl Promontory {
    /// `gpio_levels` are the levels the board's straps and pull resistors give
    /// the chipset GPIOs, one bit per pin.
    pub fn new(clock: Clock, subsys_vendor: u16, gpio_levels: u32) -> Self {
        Self {
            xhci: PromontoryXhci::new(clock.clone(), subsys_vendor),
            sata: PromontorySata::new(clock, subsys_vendor),
            switch: PromontorySwitch::new(),
            gpio: PromontoryGpio {
                levels: gpio_levels,
                direction_out: 0,
                output: 0,
            },
        }
    }
}

/// Promontory DXE GPIO MMIO block (`0xfec3_0000`, 4 KiB).
pub struct PromontoryGpio {
    /// Levels the board drives onto the pins.
    levels: u32,
    direction_out: u32,
    output: u32,
}

impl PromontoryGpio {
    /// An output pin reads back what it drives, an input pin the board's level.
    fn input(&self) -> u32 {
        (self.output & self.direction_out) | (self.levels & !self.direction_out)
    }
}

impl Device for PromontoryGpio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let aligned = offset & !3;
        let val = match aligned {
            0x00 => self.direction_out,
            0x04 => self.input(),
            0x08 => self.output,
            _ => 0,
        };
        let shift = (offset & 3) * 8;
        (u64::from(val) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        let mask = (width.mask() << shift) as u32;
        let bits = ((value & width.mask()) << shift) as u32;
        match aligned {
            0x00 => self.direction_out = (self.direction_out & !mask) | bits,
            0x08 => self.output = (self.output & !mask) | bits,
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset & !3 {
            0x00 => "pt_gpio_dir".into(),
            0x04 => "pt_gpio_in".into(),
            0x08 => "pt_gpio_out".into(),
            _ => format!("pt_gpio+{offset:#x}"),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn firmware_upload_sets_running_signature_and_exposes_real_xhci_caps() {
        let mut xhci = PromontoryXhci::new(Clock::new(), AMD_VENDOR);
        assert_eq!(xhci.config_mut().read(0xf0, Width::B4), 0);

        let mmio = xhci.bar_device();
        // Real xHCI 1.1 capability registers and Supported Protocol extended caps.
        assert_eq!(mmio.read(0x00, Width::B4) >> 16, 0x0110);
        let hccparams1 = mmio.read(0x10, Width::B4);
        let xecp_off = ((hccparams1 >> 16) & 0xffff) * 4;
        assert_ne!(xecp_off, 0);
        // First extended cap is Supported Protocol (ID = 2, "USB ").
        assert_eq!(mmio.read(xecp_off, Width::B4) & 0xff, 2);
        assert_eq!(
            mmio.read(xecp_off + 4, Width::B4),
            u64::from(u32::from_le_bytes(*b"USB "))
        );

        // Promontory _PT_ indirect 5040h = 2, 5042h = 1
        mmio.write(0x3000, Width::B2, 0x5040);
        mmio.write(0x3004, Width::B4, 2);
        mmio.write(0x3000, Width::B2, 0x5042);
        mmio.write(0x3004, Width::B4, 1);
        assert_eq!(mmio.read(0x20, Width::B4) & 2, 0);
        assert_eq!(mmio.read(0x3009, Width::B1) & 0x80, 0);

        // Stream firmware DWORDs
        for i in 0..16u64 {
            mmio.write(0x3010, Width::B4, 0xdead_0000 + i);
        }

        // Finish: 5040h = 3
        mmio.write(0x3000, Width::B2, 0x5040);
        mmio.write(0x3004, Width::B4, 3);
        assert_eq!(mmio.read(0x3008, Width::B4), 3);

        assert!(xhci.fw_loaded());
        assert_eq!(xhci.uploaded_dwords(), 16);
        assert_eq!(xhci.config_mut().read(0xe2, Width::B2), 32);
        assert_eq!(xhci.config_mut().read(0xf0, Width::B4), 0x55aa_55aa);
    }
}
