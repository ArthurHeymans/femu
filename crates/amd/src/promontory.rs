//! AMD Promontory (B450 / 400-series) external chipset device models.
//!
//! On AM4 boards such as the ASRock B450 Pro4, the Promontory chipset sits
//! behind the CPU's `sb_link` PCIe root port as a multi-function endpoint:
//! - Function 0 (`1022:43d5`): Promontory xHCI USB 3.1 controller with the
//!   `_PT_` firmware upload engine (`MMIO +0x3000..+0x3010`, PCI config
//!   `0xe2`/`0xef`/`0xf0`) driven by `FchPromontoryXhciPei`.
//! - Function 1 (`1022:43c8`): Promontory AHCI SATA controller.
//! - Function 2 (`1022:43c6`): Promontory PCIe switch upstream port.
//!
//! In DXE, `FchPromontoryGpioDxe` also accesses Promontory GPIO MMIO at
//! `0xfec3_0000`.

use std::any::Any;
use std::cell::Cell;
use std::collections::BTreeMap;
use std::rc::Rc;

use femu_bus::{Device, Width};
use femu_pci::{CMD_MEM_ENABLE, Header, Identity, PciEndpoint, PcieFunction};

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

/// Promontory B450 xHCI controller (`1022:43d5`) with `_PT_` firmware upload
/// and minimal xHCI 1.1 capability/operational registers.
pub struct PromontoryXhci {
    cfg: PromontoryXhciCfg,
    mmio: PromontoryXhciMmio,
}

struct PromontoryXhciCfg {
    pci: PcieFunction,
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
        self.pci.read(offset, width)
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
        self.pci.write(offset, width, value);
    }
}

struct PromontoryXhciMmio {
    /// xHCI operational USBCMD (`+0x20`).
    usbcmd: u32,
    /// xHCI operational DNCTRL (`+0x34`), CRCR (`+0x38`), DCBAAP (`+0x50`), CONFIG (`+0x58`).
    op_regs: BTreeMap<u64, u32>,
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
    fn new(fw_addr_e2: Rc<Cell<u16>>, fw_loaded: Rc<Cell<bool>>) -> Self {
        Self {
            usbcmd: 0,
            op_regs: BTreeMap::new(),
            indirect_addr: 0,
            indirect_regs: BTreeMap::new(),
            fw_addr_e2,
            uploaded_dwords: 0,
            fw_loaded,
        }
    }

    fn read_u32(&self, aligned: u64) -> u32 {
        match aligned {
            // xHCI 1.1 capability registers (CAPLENGTH = 0x20, HCIVERSION = 0x0110)
            0x00 => 0x0110_0020,
            // HCSPARAMS1: 10 ports, 4 interrupters, 32 device slots
            0x04 => 0x0a00_0420,
            // HCSPARAMS2: IST=1, ERSTMax=1
            0x08 => 0x0000_0011,
            // HCSPARAMS3
            0x0c => 0x0000_0000,
            // HCCPARAMS1: AC64=1, XECP=0x0100 (offset 0x400)
            0x10 => 0x0100_0001,
            // DBOFF = 0x1000
            0x14 => 0x0000_1000,
            // RTSOFF = 0x0600
            0x18 => 0x0000_0600,
            // HCCPARAMS2
            0x1c => 0x0000_0000,
            // Operational USBCMD (HCRST bit 1 always reads 0 once reset completes)
            0x20 => self.usbcmd & !0x2,
            // Operational USBSTS: HCH (bit 0) = 1 when R/S (bit 0 of USBCMD) is 0; CNR (bit 11) = 0
            0x24 => u32::from(self.usbcmd & 1 == 0),
            // PAGESIZE = 4 KiB
            0x28 => 0x0000_0001,
            // Promontory indirect address (`+0x3000`/`+0x3001`)
            0x3000 => u32::from(self.indirect_addr),
            // Promontory indirect write data (`+0x3004`)
            0x3004 => self.indirect_regs.get(&self.indirect_addr).copied().unwrap_or(0),
            // Promontory indirect read data (`+0x3008`), busy bit at `+0x3009` bit 7 = 0 (ready)
            0x3008 => self.indirect_regs.get(&self.indirect_addr).copied().unwrap_or(0) & 0x00ff_ffff,
            // Fallback for other operational/runtime/extended-cap registers
            _ => self.op_regs.get(&aligned).copied().unwrap_or(0),
        }
    }

    fn write_u32(&mut self, aligned: u64, val: u32) {
        match aligned {
            0x20 => {
                if val & 0x2 != 0 {
                    // HCRST resets operational state and self-clears.
                    self.usbcmd = 0;
                    self.op_regs.clear();
                } else {
                    self.usbcmd = val;
                }
            }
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
            _ => {
                self.op_regs.insert(aligned, val);
            }
        }
    }
}

impl Device for PromontoryXhciMmio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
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
        (u64::from(self.read_u32(aligned)) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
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
            let cur = u64::from(self.read_u32(aligned));
            ((cur & !mask) | ((value & width.mask()) << shift)) as u32
        };
        self.write_u32(aligned, next);
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset {
            0x00..=0x1f => format!("xhci_cap+{offset:#x}"),
            0x20 => "usbcmd".into(),
            0x24 => "usbsts".into(),
            0x3000..=0x3001 => "pt_ind_addr".into(),
            0x3004 => "pt_ind_wdata".into(),
            0x3008 => "pt_ind_rdata".into(),
            0x3009 => "pt_ind_status".into(),
            0x3010 => "pt_fw_stream".into(),
            _ => format!("pt_xhci+{offset:#x}"),
        })
    }
}

impl PromontoryXhci {
    pub fn new() -> Self {
        let mut pci = PcieFunction::new(Identity {
            vendor: AMD_VENDOR,
            device: PROMONTORY_B450_XHCI_DID,
            revision: 0x01,
            class: 0x0c_03_30, // USB 3.0 xHCI
            header_type: 0x80, // Multi-function device 0 (00.0 xHCI, 00.1 SATA, 00.2 Switch)
        });
        pci.header.set_mmio64_bar(0, 0x0001_0000, false);
        for i in 2..6 {
            pci.header.set_unused_bar(i);
        }
        let subsys = 0x1849u32 | (u32::from(PROMONTORY_B450_XHCI_DID) << 16);
        pci.header.write(0x2c, Width::B4, u64::from(subsys));
        pci.header.write(0x3d, Width::B1, 1); // INTA#
        let fw_addr_e2 = Rc::new(Cell::new(0u16));
        let fw_loaded = Rc::new(Cell::new(false));
        Self {
            cfg: PromontoryXhciCfg {
                pci,
                fw_addr_e2: Rc::clone(&fw_addr_e2),
                fw_loaded: Rc::clone(&fw_loaded),
            },
            mmio: PromontoryXhciMmio::new(fw_addr_e2, fw_loaded),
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
}

impl Default for PromontoryXhci {
    fn default() -> Self {
        Self::new()
    }
}

impl PciEndpoint for PromontoryXhci {
    fn label(&self) -> &'static str {
        "promontory-xhci"
    }

    fn config(&self) -> &Header {
        &self.cfg.pci.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.cfg
    }

    fn mmio_window(&self) -> Option<(u64, u64)> {
        if self.cfg.pci.header.command.get() & CMD_MEM_ENABLE == 0 {
            return None;
        }
        let lo = u64::from(self.cfg.pci.header.bar[0].get() & !0xf);
        let hi = u64::from(self.cfg.pci.header.bar[1].get());
        let base = lo | (hi << 32);
        (base != 0 && base != 0xffff_0000 && base != 0xffff_ffff_ffff_0000)
            .then_some((base, 0x0001_0000))
    }

    fn bar_device(&mut self) -> Option<&mut dyn Device> {
        Some(&mut self.mmio)
    }

    fn as_any(&self) -> &(dyn Any + 'static) {
        self
    }

    fn as_any_mut(&mut self) -> &mut (dyn Any + 'static) {
        self
    }
}

/// Promontory AHCI SATA controller (`1022:43c8`, 0 attached drives).
pub struct PromontorySata {
    cfg: PcieFunction,
    mmio: PromontorySataMmio,
}

struct PromontorySataMmio {
    ghc: u32,
    regs: BTreeMap<u64, u32>,
}

impl Device for PromontorySataMmio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let aligned = offset & !3;
        let val = match aligned {
            0x00 => 0xc734_ff03, // CAP: 4 ports, 64-bit, AHCI-only, 6 Gbps
            0x04 => self.ghc & !1, // GHC (HR self-clears)
            0x0c => 0x0000_0000, // PI: no SATA drives attached
            0x10 => 0x0001_0301, // VS: AHCI 1.3.1
            _ => self.regs.get(&aligned).copied().unwrap_or(0),
        };
        let shift = (offset & 3) * 8;
        (u64::from(val) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let aligned = offset & !3;
        let val = value as u32;
        if aligned == 0x04 {
            if val & 1 != 0 {
                self.ghc = 0x8000_0000;
            } else {
                self.ghc = val | 0x8000_0000;
            }
        } else {
            let shift = (offset & 3) * 8;
            let mask = width.mask() << shift;
            let cur = u64::from(self.regs.get(&aligned).copied().unwrap_or(0));
            let next = ((cur & !mask) | ((value & width.mask()) << shift)) as u32;
            self.regs.insert(aligned, next);
        }
    }
}

impl PromontorySata {
    pub fn new() -> Self {
        let mut cfg = PcieFunction::new(Identity {
            vendor: AMD_VENDOR,
            device: PROMONTORY_SATA_DID,
            revision: 0x01,
            class: 0x01_06_01, // SATA AHCI
            header_type: 0x80,
        });
        for i in 0..5 {
            cfg.header.set_unused_bar(i);
        }
        cfg.header.set_mmio_bar(5, 0x2000);
        let subsys = 0x1849u32 | (u32::from(PROMONTORY_SATA_DID) << 16);
        cfg.header.write(0x2c, Width::B4, u64::from(subsys));
        cfg.header.write(0x3d, Width::B1, 2); // INTB#
        Self {
            cfg,
            mmio: PromontorySataMmio {
                ghc: 0x8000_0000,
                regs: BTreeMap::new(),
            },
        }
    }
}

impl Default for PromontorySata {
    fn default() -> Self {
        Self::new()
    }
}

impl PciEndpoint for PromontorySata {
    fn label(&self) -> &'static str {
        "promontory-sata"
    }

    fn config(&self) -> &Header {
        &self.cfg.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        &mut self.cfg
    }

    fn mmio_windows(&self) -> Vec<(u8, u64, u64)> {
        if self.cfg.header.command.get() & CMD_MEM_ENABLE == 0 {
            return Vec::new();
        }
        let base = u64::from(self.cfg.header.bar[5].get() & !0xf);
        if base != 0 && base != 0xffff_e000 {
            vec![(5, base, 0x2000)]
        } else {
            Vec::new()
        }
    }

    fn bar_device_for(&mut self, bar: u8) -> Option<&mut dyn Device> {
        (bar == 5).then_some(&mut self.mmio as &mut dyn Device)
    }

    fn as_any(&self) -> &(dyn Any + 'static) {
        self
    }

    fn as_any_mut(&mut self) -> &mut (dyn Any + 'static) {
        self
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

/// Promontory DXE GPIO MMIO block (`0xfec3_0000`, 4 KiB).
#[derive(Default)]
pub struct PromontoryGpio {
    dir: u32,
    input: u32,
    output: u32,
}

impl Device for PromontoryGpio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let aligned = offset & !3;
        let val = match aligned {
            0x00 => self.dir,
            0x04 => self.input,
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
            0x00 => self.dir = (self.dir & !mask) | bits,
            0x04 => self.input = (self.input & !mask) | bits,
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
    fn firmware_upload_sets_running_signature() {
        let mut xhci = PromontoryXhci::new();
        assert_eq!(xhci.config_mut().read(0xf0, Width::B4), 0);

        let mmio = xhci.bar_device().unwrap();
        // Indirect 5040h = 2, 5042h = 1, 500eh = 1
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
        assert_eq!(xhci.config_mut().read(0xf0, Width::B4), 0x55aa_55aa);
    }
}
