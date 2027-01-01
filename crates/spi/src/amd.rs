//! Strict AMD FCH SPI100 host controller (`00:14.0` SMBus `1022:790b`, `00:14.3` LPC `1022:790e`,
//! MMIO `0xFEC1_0000`) with 71-byte FIFO, RX-after-TX framing, 3B/4B opcodes, and ROM Armor / slot bounds.

use std::cell::RefCell;
use std::ops::Range;
use std::rc::Rc;

use femu_bus::{Clock, Device, DeviceViolation, DmaPort, MmioPeripheral, Width};
use femu_pci::Bdf;

use crate::chip::Erase;
use crate::flash::NorFlash;
use crate::violation::SpiViolation;

/// AMD SPI100 MMIO register block size (256 bytes, mapped in a 4 KiB page).
pub const AMD_SPI100_MMIO_LEN: u64 = 0x1000;
/// AMD SPI100 hardware FIFO capacity in bytes (`0x80..0xC7`).
pub const AMD_SPI100_FIFO_SIZE: usize = 71;

/// Configuration for [`AmdSpi100Controller`].
#[derive(Debug, Clone)]
pub struct AmdSpi100Config {
    /// PCI revision of `1022:790b` SMBus (`0x51` Renoir/Cezanne, `0x71` Phoenix/Rembrandt).
    pub smbus_rev: u8,
    /// Physical address of `SPI_BAR` (typically `0xFEC1_0000`).
    pub spibar_addr: u32,
    /// Host physical base of ROM Range 2 (`0xFF00_0000` for 16 MiB, or `0` to disable mmap).
    pub rom_range2_base: u32,
    /// Size of ROM Range 2 in bytes (at most 16 MiB).
    pub rom_range2_len: u32,
    /// Deterministic virtual-clock delay before `SPI_STATUS.BUSY` clears (nanoseconds).
    pub cycle_delay_ns: u64,
    /// Simulate ROM Armor / write protection (`SPI_CNTRL0.ILLEGAL_ACCESS` on write/erase opcodes).
    pub write_protected: bool,
    /// Enforce `WREN` (0x06) before every program/erase opcode.
    pub require_wren: bool,
    /// Optional list of write-protected flash byte ranges (e.g., active PSP A/B slot bounds).
    pub protected_ranges: Vec<(String, Range<u32>)>,
    /// Initial `SPI_ROM_PAGE` (`SPIx5C`) 16 MiB bank selector for ROM2 and ROM3 (`0..=3`).
    pub initial_rom_page: u8,
}

impl AmdSpi100Config {
    pub fn phoenix() -> Self {
        Self {
            smbus_rev: 0x71,
            spibar_addr: 0xfec1_0000,
            rom_range2_base: 0xff00_0000,
            rom_range2_len: 16 * 1024 * 1024,
            cycle_delay_ns: 2_000,
            write_protected: false,
            require_wren: true,
            protected_ranges: Vec::new(),
            initial_rom_page: 0,
        }
    }

    pub fn renoir() -> Self {
        Self {
            smbus_rev: 0x51,
            ..Self::phoenix()
        }
    }

    pub fn zeppelin() -> Self {
        Self {
            smbus_rev: 0x59,
            cycle_delay_ns: 0,
            ..Self::phoenix()
        }
    }

    pub fn sp3(rom_page: u8) -> Self {
        Self {
            smbus_rev: 0x61,
            cycle_delay_ns: 0,
            initial_rom_page: rom_page & 0x03,
            ..Self::phoenix()
        }
    }
}

/// Statistics for [`AmdSpi100Controller`].
#[derive(Debug, Default, Clone, Copy)]
pub struct AmdSpi100Stats {
    pub commands: u64,
    pub reads: u64,
    pub programs: u64,
    pub erases_4k: u64,
    pub erases_64k: u64,
    pub illegal_accesses: u64,
}

const REG_SPI_CNTRL0_BYTE2: usize = 0x02;
const REG_SPI_CNTRL0_BYTE3: usize = 0x03;
const SPI_CNTRL0_ILLEGAL_ACCESS: u8 = 0x20;
const SPI_CNTRL0_BUSY: u8 = 0x80;
const ALT_SPI_CS: usize = 0x1d;
const ALT_SPI_CS_PROTECT_EN0: u8 = 1 << 3;
const ALT_SPI_CS_PROTECT_LOCK: u8 = 1 << 5;
const REG_SPI_STATUS_RANGE: std::ops::RangeInclusive<usize> = 0x4c..=0x4f;

struct PendingAmdCmd {
    complete_at_ns: u64,
    rx_offset: usize,
    rx_data: Vec<u8>,
}

struct AmdSpi100State {
    config: AmdSpi100Config,
    flash: NorFlash,
    clock: Clock,
    regs: [u8; 0x100],
    /// LPC bridge `+50h..5ch`: the ROM protect ranges.
    rom_protect: [u32; 4],
    /// The current access comes from SMM.
    smm: bool,
    pending: Option<PendingAmdCmd>,
    stats: AmdSpi100Stats,
    violations: Vec<SpiViolation>,
    trace_events: Vec<String>,
}

impl AmdSpi100State {
    fn new(config: AmdSpi100Config, flash: NorFlash, clock: Clock) -> Self {
        let mut regs = [0u8; 0x100];
        // SPI_CNTRL0: SpiHostAccessRomEn (bit 23) = 1
        regs[0x02] = 0x80;
        // SPEED_CFG: default 33.33 MHz
        regs[0x22] = 0x11;
        // On >16 MiB flash parts, PSP enables 32-bit SPI ROM addressing (SPIx50 bit 0)
        // and maps ROM3 at 0xfd_0000_0000 (SPIx60/SPIx64).
        if flash.len() > 16 * 1024 * 1024 {
            regs[0x50] = 0x01;
            regs[0x60..0x64].copy_from_slice(&0x0000_0000u32.to_le_bytes());
            regs[0x64..0x68].copy_from_slice(&0x0000_00fdu32.to_le_bytes());
        }
        // SPI_ROM_PAGE (SPIx5C): controller-side 16 MiB bank selector for ROM2 and ROM3.
        // Kept independent of the flash chip's WREAR/EAR register.
        regs[0x5c] = config.initial_rom_page & 0x03;
        Self {
            config,
            flash,
            clock,
            regs,
            rom_protect: [0; 4],
            smm: false,
            pending: None,
            stats: AmdSpi100Stats::default(),
            violations: Vec::new(),
            trace_events: Vec::new(),
        }
    }

    fn poll_pending(&mut self) {
        let ready = self
            .pending
            .as_ref()
            .is_some_and(|p| self.clock.now() >= p.complete_at_ns);
        if !ready {
            return;
        }
        if let Some(p) = self.pending.take() {
            for (i, &b) in p.rx_data.iter().enumerate() {
                let dst = p.rx_offset + i;
                if dst < self.regs.len() {
                    self.regs[dst] = b;
                }
            }
            // Clear SPI_STATUS.BUSY (bit 31 at 0x4f) and CMD_TRIGGER.EXECUTE (bit 7 at 0x47)
            self.regs[0x4f] &= !0x80;
            self.regs[0x47] &= !0x80;
            self.regs[0x03] &= !0x80;
        }
    }

    fn addr_from_fifo(&self, force_4b: bool) -> (u32, usize) {
        if force_4b || self.flash.four_byte_mode() {
            let a = (u32::from(self.regs[0x80]) << 24)
                | (u32::from(self.regs[0x81]) << 16)
                | (u32::from(self.regs[0x82]) << 8)
                | u32::from(self.regs[0x83]);
            (a, 4)
        } else {
            let a = (u32::from(self.flash.ext_addr()) << 24)
                | (u32::from(self.regs[0x80]) << 16)
                | (u32::from(self.regs[0x81]) << 8)
                | u32::from(self.regs[0x82]);
            (a, 3)
        }
    }

    fn is_restricted_opcode(&self, opcode: u8) -> bool {
        // SPIx04..0x0B hold 8 restricted opcode slots (non-zero = blocked).
        opcode != 0 && self.regs[0x04..0x0c].contains(&opcode)
    }

    /// Returns the name and bounds of the first protected flash range overlapping
    /// `[addr, addr + len)` modulo flash size.
    fn protected_hit(&self, addr: u64, len: u64) -> Option<(&str, &Range<u32>)> {
        let flash_len = self.flash.len() as u64;
        if len == 0 || flash_len == 0 {
            return None;
        }
        // NorFlash wraps addresses modulo flash_len; check the effective wrapped spans.
        let eff_len = len.min(flash_len);
        let start = addr % flash_len;
        let first_end = (start + eff_len).min(flash_len);
        let wrap_end = (start + eff_len).saturating_sub(flash_len);
        self.config
            .protected_ranges
            .iter()
            .find(|(_, range)| {
                let r_start = u64::from(range.start);
                let r_end = u64::from(range.end);
                (start < r_end && first_end > r_start)
                    || (wrap_end > 0 && 0 < r_end && wrap_end > r_start)
            })
            .map(|(name, range)| (name.as_str(), range))
    }

    /// `AltSPICS[SpiProtectLock]` holds against code outside SMM.
    fn protect_locked(&self) -> bool {
        self.regs[ALT_SPI_CS] & ALT_SPI_CS_PROTECT_LOCK != 0 && !self.smm
    }

    /// The write-protected ROM range, by its register, that `[addr, addr +
    /// len)` touches. The ranges are in the window below 4 GiB.
    fn rom_protect_hit(&self, addr: u32, len: u32) -> Option<usize> {
        if self.regs[ALT_SPI_CS] & ALT_SPI_CS_PROTECT_EN0 == 0 {
            return None;
        }
        let window = (1u64 << 32) - (self.flash.len() as u64).min(16 << 20);
        let start = window + u64::from(addr);
        self.rom_protect.iter().position(|&range| {
            let unit = if range & 1 << 8 != 0 {
                0x1_0000
            } else {
                0x1000
            };
            let base = u64::from(range & 0xffff_f000);
            let end = base + (u64::from(range & 0xff) + 1) * unit;
            range & 1 << 10 != 0 && start < end && start + u64::from(len) > base
        })
    }

    fn check_write_bounds(&mut self, addr: u32, len: u32) -> bool {
        if let Some(range) = self.rom_protect_hit(addr, len) {
            self.regs[0x02] |= SPI_CNTRL0_ILLEGAL_ACCESS;
            self.stats.illegal_accesses += 1;
            self.trace_events.push(format!(
                "SPI100 BLOCKED (ROM protect {range}) addr={addr:#x} len={len:#x}"
            ));
            self.violations.push(SpiViolation::WriteWhileProtected {
                addr,
                reason: "ROM protect range",
            });
            return false;
        }
        if self.config.write_protected {
            self.regs[0x02] |= 1 << 5; // ILLEGAL_ACCESS (bit 21 = byte 2 bit 5)
            self.stats.illegal_accesses += 1;
            self.trace_events.push(format!(
                "SPI100 BLOCKED (write_protected) addr={addr:#x} len={len:#x}"
            ));
            self.violations.push(SpiViolation::WriteWhileProtected {
                addr,
                reason: "SPI100 write_protected / ROM Armor",
            });
            return false;
        }
        if len == 0 {
            return true;
        }
        if self.flash.is_empty() {
            return false;
        }
        if let Some((range_name, range)) = self.protected_hit(u64::from(addr), u64::from(len)) {
            let range_name = range_name.to_owned();
            let (r_start, r_end) = (range.start, range.end);
            self.regs[0x02] |= 1 << 5;
            self.stats.illegal_accesses += 1;
            self.trace_events.push(format!(
                "SPI100 BLOCKED ({range_name} {r_start:#x}..{r_end:#x}) addr={addr:#x} len={len:#x}"
            ));
            self.violations.push(SpiViolation::SlotBoundsViolation {
                range: range_name,
                addr,
                len,
            });
            return false;
        }
        true
    }

    fn execute(&mut self) {
        let cmd = self.regs[0x45];
        let tx = usize::from(self.regs[0x48]);
        let rx = usize::from(self.regs[0x4b]);
        self.stats.commands += 1;

        if tx + rx > AMD_SPI100_FIFO_SIZE {
            self.regs[REG_SPI_CNTRL0_BYTE2] |= SPI_CNTRL0_ILLEGAL_ACCESS;
            self.stats.illegal_accesses += 1;
            self.violations.push(SpiViolation::AmdFifoOverflow {
                tx,
                rx,
                limit: AMD_SPI100_FIFO_SIZE,
            });
            self.regs[0x47] &= !0x80;
            return;
        }

        if self.is_restricted_opcode(cmd) {
            self.regs[0x02] |= 1 << 5; // ILLEGAL_ACCESS
            self.stats.illegal_accesses += 1;
            self.trace_events
                .push(format!("SPI100 BLOCKED (restricted) cmd={cmd:#04x}"));
            self.regs[0x47] &= !0x80;
            return;
        }

        // Assert BUSY while in flight
        self.regs[0x4f] |= 0x80;
        self.regs[0x03] |= 0x80;

        let mut rx_data = vec![0xffu8; rx];
        match cmd {
            _ if self.flash.ignores(cmd) => {}
            // RDID
            0x9f => {
                let id = self.flash.jedec_id();
                for (i, slot) in rx_data.iter_mut().enumerate() {
                    if let Some(&b) = id.get(i) {
                        *slot = b;
                    }
                }
            }
            // REMS
            0x90 => {
                let id = self.flash.jedec_id();
                let pair = [id[0], id[2]];
                for (i, slot) in rx_data.iter_mut().enumerate() {
                    *slot = pair[i & 1];
                }
            }
            // WREN / WRDI
            0x06 => self.flash.set_wel(true),
            0x04 => self.flash.set_wel(false),
            // EN4B / EX4B
            0xb7 => self.flash.set_four_byte_mode(true),
            0xe9 => self.flash.set_four_byte_mode(false),
            // WREAR / RDEAR
            0xc5 if tx >= 1 => self.flash.set_ext_addr(self.regs[0x80]),
            0xc8 if rx >= 1 => rx_data[0] = self.flash.ext_addr(),
            // RDSR
            0x05 => rx_data.fill(self.flash.status_now()),
            // RDSR2 / RDSR3
            0x35 => rx_data.fill(0),
            0x15 => rx_data.fill(u8::from(self.flash.four_byte_mode())),
            // WRSR
            0x01 if tx >= 1 => {
                self.flash.start_write_status(self.regs[0x80]);
            }
            // SFDP (0x5a: 3-byte address + 1 dummy byte)
            0x5a if tx >= 4 => {
                let addr = (u32::from(self.regs[0x80]) << 16)
                    | (u32::from(self.regs[0x81]) << 8)
                    | u32::from(self.regs[0x82]);
                self.flash.read_sfdp(addr, &mut rx_data);
            }
            // READ / FAST_READ (3B or 4B)
            0x03 | 0x0b | 0x13 | 0x0c => {
                let force_4b = matches!(cmd, 0x13 | 0x0c);
                let (addr, hdr) = self.addr_from_fifo(force_4b);
                if tx >= hdr {
                    self.stats.reads += 1;
                    self.flash.read_raw(addr, &mut rx_data);
                }
            }
            // Page Program (3B or 4B)
            0x02 | 0x12 => {
                let (addr, hdr) = self.addr_from_fifo(cmd == 0x12);
                let payload_len = tx.saturating_sub(hdr);
                if tx >= hdr && payload_len > 0 {
                    if self.config.require_wren && !self.flash.wel() {
                        self.regs[0x02] |= 1 << 5;
                        self.stats.illegal_accesses += 1;
                        self.violations
                            .push(SpiViolation::WriteWithoutWren { opcode: cmd, addr });
                    } else if self.check_write_bounds(addr, payload_len as u32) {
                        self.stats.programs += 1;
                        let data = self.regs[0x80 + hdr..0x80 + hdr + payload_len].to_vec();
                        self.flash.start_program(addr, &data);
                        self.trace_events.push(format!(
                            "SPI100 PP(0x{cmd:02x}) addr={addr:#x} len={payload_len}"
                        ));
                    }
                }
                self.flash.set_wel(false);
            }
            // 4 KiB Sector Erase (3B or 4B)
            0x20 | 0x21 => {
                let (addr, hdr) = self.addr_from_fifo(cmd == 0x21);
                if tx >= hdr {
                    if self.config.require_wren && !self.flash.wel() {
                        self.regs[0x02] |= 1 << 5;
                        self.stats.illegal_accesses += 1;
                        self.violations
                            .push(SpiViolation::WriteWithoutWren { opcode: cmd, addr });
                    } else {
                        if !addr.is_multiple_of(4096) {
                            self.violations.push(SpiViolation::UnalignedErase {
                                addr,
                                size: 4096,
                                granularity: 4096,
                            });
                        }
                        if self.check_write_bounds(addr & !0xfff, 4096) {
                            self.stats.erases_4k += 1;
                            self.flash.start_erase(addr, Erase::Sector4K);
                            self.trace_events
                                .push(format!("SPI100 SE4K(0x{cmd:02x}) addr={addr:#x}"));
                        }
                    }
                }
                self.flash.set_wel(false);
            }
            // 64 KiB Block Erase (3B or 4B)
            0xd8 | 0xdc => {
                let (addr, hdr) = self.addr_from_fifo(cmd == 0xdc);
                if tx >= hdr {
                    if self.config.require_wren && !self.flash.wel() {
                        self.regs[0x02] |= 1 << 5;
                        self.stats.illegal_accesses += 1;
                        self.violations
                            .push(SpiViolation::WriteWithoutWren { opcode: cmd, addr });
                    } else {
                        if !addr.is_multiple_of(65536) {
                            self.violations.push(SpiViolation::UnalignedErase {
                                addr,
                                size: 65536,
                                granularity: 65536,
                            });
                        }
                        if self.check_write_bounds(addr & !0xffff, 65536) {
                            self.stats.erases_64k += 1;
                            self.flash.start_erase(addr, Erase::Block64K);
                            self.trace_events
                                .push(format!("SPI100 BE64K(0x{cmd:02x}) addr={addr:#x}"));
                        }
                    }
                }
                self.flash.set_wel(false);
            }
            _ => {}
        }

        let complete_at_ns = self.clock.now().saturating_add(self.config.cycle_delay_ns);
        self.pending = Some(PendingAmdCmd {
            complete_at_ns,
            rx_offset: 0x80 + tx,
            rx_data,
        });
        if self.config.cycle_delay_ns == 0 {
            self.poll_pending();
        }
    }

    fn rom_range2_reg(&self) -> u32 {
        if self.config.rom_range2_len == 0 || self.config.rom_range2_base == 0 {
            return 0;
        }
        let start = self.config.rom_range2_base;
        let end = start.saturating_add(self.config.rom_range2_len.saturating_sub(1));
        ((start >> 16) & 0xffff) | (end & 0xffff_0000)
    }
}

/// Shared handle to an AMD FCH SPI100 controller implementing [`MmioPeripheral`].
#[derive(Clone)]
pub struct AmdSpi100Controller {
    state: Rc<RefCell<AmdSpi100State>>,
}

impl AmdSpi100Controller {
    pub fn new(config: AmdSpi100Config, flash: NorFlash, clock: Clock) -> Self {
        flash.set_clock(clock.clone());
        Self {
            state: Rc::new(RefCell::new(AmdSpi100State::new(config, flash, clock))),
        }
    }

    pub fn mmio_window(&self) -> (u64, u64) {
        (
            u64::from(self.state.borrow().config.spibar_addr & !0xff),
            AMD_SPI100_MMIO_LEN,
        )
    }

    /// Whether the access that follows comes from SMM, which alone opens the
    /// write protection once it is locked.
    pub fn set_smm(&self, smm: bool) {
        self.state.borrow_mut().smm = smm;
    }

    /// The ROM protect registers in the LPC bridge's configuration space.
    pub fn rom_protect(&self) -> RomProtect {
        RomProtect(self.clone())
    }

    pub fn stats(&self) -> AmdSpi100Stats {
        self.state.borrow().stats
    }

    pub fn tick(&self) {
        self.state.borrow_mut().poll_pending();
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        self.state
            .borrow()
            .pending
            .as_ref()
            .map(|p| p.complete_at_ns)
    }

    /// What the controller and the flash behind it object to.
    pub fn take_violations(&self) -> Vec<SpiViolation> {
        let mut state = self.state.borrow_mut();
        let mut violations = std::mem::take(&mut state.violations);
        violations.extend(state.flash.take_violations());
        violations
    }

    pub fn take_trace_events(&self) -> Vec<String> {
        std::mem::take(&mut self.state.borrow_mut().trace_events)
    }

    pub fn set_write_protected(&self, locked: bool) {
        let mut s = self.state.borrow_mut();
        if s.config.write_protected != locked {
            s.config.write_protected = locked;
            s.trace_events.push(format!(
                "SPI100 write_protected={locked} (ROM Armor / LockSpi)"
            ));
        }
    }

    pub fn is_write_protected(&self) -> bool {
        self.state.borrow().config.write_protected
    }

    pub fn set_protected_ranges(&self, ranges: Vec<(String, Range<u32>)>) {
        self.state.borrow_mut().config.protected_ranges = ranges;
    }

    pub fn add_protected_range(&self, name: impl Into<String>, range: Range<u32>) {
        self.state
            .borrow_mut()
            .config
            .protected_ranges
            .push((name.into(), range));
    }

    /// Current `SPI_ROM_PAGE` (`SPIx5C`) 16 MiB bank selector for ROM2 and ROM3.
    pub fn rom_page(&self) -> u8 {
        self.state.borrow().regs[0x5c] & 0x03
    }

    /// Engages ROM Armor write lockdown (`SpiHostAccessRomEn=0`, write/erase blocked).
    pub fn enable_rom_armor(&self, reason: &str) {
        let mut s = self.state.borrow_mut();
        s.config.write_protected = true;
        s.regs[0x02] &= !0x80;
        s.trace_events
            .push(format!("SPI100 ROM_ARMOR enabled ({reason})"));
    }

    /// Returns the name of the first protected flash range overlapping `[addr, addr + len)`.
    pub fn check_protected_range(&self, addr: usize, len: usize) -> Option<String> {
        self.state
            .borrow()
            .protected_hit(addr as u64, len as u64)
            .map(|(name, _)| name.to_owned())
    }

    pub fn flash(&self) -> NorFlash {
        self.state.borrow().flash.clone()
    }

    /// Handles PCI config reads for AMD FCH SMBus (`00:14.0` `1022:790b`) and LPC (`00:14.3` `1022:790e`).
    pub fn pci_read(&self, bdf: Bdf, reg: u64, width: Width) -> Option<u64> {
        let s = self.state.borrow();
        let is_smbus = bdf == Bdf::new(0, 0x14, 0);
        let is_lpc = bdf == Bdf::new(0, 0x14, 3);
        if !is_smbus && !is_lpc {
            return None;
        }
        let spibar_reg = (s.config.spibar_addr & !0xff) | (1 << 1); // SpiRomEnable = 1
        let rom_range2 = s.rom_range2_reg();
        let mut out = 0u64;
        for i in 0..width.bytes() as usize {
            let off = reg as usize + i;
            let b = if is_smbus {
                match off {
                    0x00 => 0x22,
                    0x01 => 0x10,
                    0x02 => 0x0b, // 0x790b FCH SMBus
                    0x03 => 0x79,
                    0x08 => s.config.smbus_rev,
                    0x0a => 0x05,
                    0x0b => 0x0c, // SMBus controller
                    0x0e => 0x80, // multi-function
                    _ => 0,
                }
            } else {
                match off {
                    0x00 => 0x22,
                    0x01 => 0x10,
                    0x02 => 0x0e, // 0x790e FCH LPC
                    0x03 => 0x79,
                    0x08 => 0x51,
                    0x0a => 0x01,
                    0x0b => 0x06, // ISA/LPC bridge
                    0x0e => 0x80,
                    0x6c..=0x6f => (rom_range2 >> ((off - 0x6c) * 8)) as u8,
                    0xa0..=0xa3 => (spibar_reg >> ((off - 0xa0) * 8)) as u8,
                    _ => 0,
                }
            };
            out |= u64::from(b) << (i * 8);
        }
        Some(out)
    }
}

/// LPC bridge `+50h..60h`, the FCH's four ROM protect ranges.
pub struct RomProtect(AmdSpi100Controller);

impl Device for RomProtect {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let s = self.0.state.borrow();
        let range = s.rom_protect[(offset / 4) as usize & 3];
        u64::from(range) >> (8 * (offset & 3)) & width.mask()
    }

    /// A range that is set stays while the protection is locked, but for SMM.
    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let mut s = self.0.state.borrow_mut();
        let locked = s.protect_locked();
        let range = &mut s.rom_protect[(offset / 4) as usize & 3];
        if locked && *range != 0 {
            return;
        }
        let shift = 8 * (offset & 3);
        let mask = (width.mask() << shift) as u32;
        *range = *range & !mask | (value << shift) as u32 & mask;
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("rom_protect[{}]", offset / 4))
    }
}

impl Device for AmdSpi100Controller {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut s = self.state.borrow_mut();
        s.poll_pending();
        let mut val = 0u64;
        for i in 0..width.bytes() as usize {
            let off = offset as usize + i;
            let b = s.regs.get(off).copied().unwrap_or(0);
            val |= u64::from(b) << (i * 8);
        }
        val
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let mut s = self.state.borrow_mut();
        s.poll_pending();
        let mut trigger = false;
        for i in 0..width.bytes() as usize {
            let off = offset as usize + i;
            let b = ((value >> (i * 8)) & 0xff) as u8;
            if off < s.regs.len() {
                if off == 0x02 {
                    // ILLEGAL_ACCESS (bit 5) is W1C; SpiAccessMacRomEn (bit 6) and
                    // SpiHostAccessRomEn (bit 7) are write-0-only lockdown bits.
                    // SMM can set those two again (MSI FlashDriverSmm 0x46ab).
                    s.regs[0x02] &= !(b & (1 << 5));
                    s.regs[0x02] &= b | 0x3f;
                    if s.smm {
                        s.regs[0x02] |= b & 0xc0;
                    }
                } else if off == ALT_SPI_CS && s.protect_locked() {
                    const LOCKED: u8 = 0x38;
                    s.regs[off] = s.regs[off] & LOCKED | b & !LOCKED;
                } else if off == REG_SPI_CNTRL0_BYTE3 {
                    // Bit 7 (SPI_CNTRL0.BUSY) is read-only.
                    s.regs[REG_SPI_CNTRL0_BYTE3] =
                        (s.regs[REG_SPI_CNTRL0_BYTE3] & SPI_CNTRL0_BUSY) | (b & !SPI_CNTRL0_BUSY);
                } else if REG_SPI_STATUS_RANGE.contains(&off) {
                    // SPI_STATUS (0x4c..=0x4f) is read-only.
                } else if (0x04..0x0c).contains(&off)
                    && (s.config.write_protected || s.regs[0x02] & 0xc0 == 0 && !s.smm)
                {
                    // The restricted opcodes are locked once SPI write protection
                    // is active, or once the host has lost its ROM access: MSI's
                    // SMM driver takes that back before it changes them.
                } else {
                    if off == 0x5c && (s.regs[0x5c] & 0x03) != (b & 0x03) {
                        s.trace_events
                            .push(format!("SPI100 rom_page <= {}", b & 0x03));
                    }
                    s.regs[off] = b;
                    if off == 0x47 && (b & 0x80) != 0 {
                        trigger = true;
                    }
                }
            }
        }
        if trigger {
            s.execute();
        }
    }
}

impl MmioPeripheral for AmdSpi100Controller {
    fn label(&self) -> &'static str {
        "amd_spi100"
    }

    fn tick(&mut self, _dma: &mut DmaPort<'_>) {
        AmdSpi100Controller::tick(self);
    }

    fn next_event_ns(&self) -> Option<u64> {
        AmdSpi100Controller::next_event_ns(self)
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        AmdSpi100Controller::take_violations(self)
            .into_iter()
            .map(|v| Box::new(v) as Box<dyn DeviceViolation>)
            .collect()
    }
}
