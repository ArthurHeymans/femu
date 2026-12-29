//! Strict Intel ICH9 / PCH100 (Sunrise Point) / PCH300 (Cannon Point) SPI flash controllers.
//!
//! Models real hardware & Linux `spi-intel.c` / `rflasher` quirks:
//! - Legacy RCBA (`00:1f.0` `0xF0` -> `RCBA + 0x3800`) vs PCH100+ PCI `00:1f.5` (`SPIBAR` at `0x10`)
//! - Hidden SPI PCI function (`00:1f.5` vendor/device IDs masked to `0xFFFF_FFFF` while `SPIBAR` and `BIOS_CNTL` remain accessible)
//! - `BIOS_CNTL` (`0xDC`): `BWE`/`WPD` (bit 0), write-once `BLE` (bit 1), `SMM_BWP`/`EISS` (bit 5)
//! - Hardware sequencing (`HSFS`/`HSFC`/`FADDR`/`FDATA`) vs Software sequencing (`SSFS`/`SSFC`/`PREOP`/`OPTYPE`/`OPMENU`)
//! - 4 KiB and 64 KiB erase granularity & alignment enforcement
//! - Protected Ranges (`PR0..PR4` / `FPR0..FPR4` + `GPR0`) for read and write protection
//! - Deterministic virtual-clock `SCIP` -> `FDONE` cycle timing

use std::cell::RefCell;
use std::ops::Range;
use std::rc::Rc;

use femu_bus::{Clock, Device, DeviceViolation, DmaPort, MmioPeripheral, Width};
use femu_pci::Bdf;

use crate::chip::Erase;
use crate::flash::NorFlash;
use crate::layout::DescriptorMap;
use crate::violation::SpiViolation;

/// Intel SPI controller MMIO window size (4 KiB).
pub const INTEL_SPI_MMIO_LEN: u64 = 0x1000;

/// Intel `BIOS_CNTL` bit definitions (PCI offset `0xDC`).
pub const BIOS_CNTL_BWE: u8 = 1 << 0;
pub const BIOS_CNTL_BLE: u8 = 1 << 1;
pub const BIOS_CNTL_SMM_BWP: u8 = 1 << 5;

/// Intel PCH/ICH SPI controller personality.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntelSpiPersonality {
    /// ICH9R (`8086:2916` at `00:1f.0`): RCBA at `0xF0`, SPI at `RCBA + 0x3800`, `BIOS_CNTL` on `00:1f.0`.
    Ich9,
    /// Sunrise Point-LP (`8086:9d24`) visible SPI controller at `00:1f.5`, `SPIBAR` at `0x10`.
    Pch100Visible,
    /// Sunrise Point-LP LPC (`8086:9d48` at `00:1f.0`) + hidden SPI function at `00:1f.5`
    /// (PCI offset `0x00` reads `0xFFFF_FFFF` while `0x10` SPIBAR and `0xDC` BIOS_CNTL remain live).
    Pch100Hidden,
    /// Cannon Point-H LPC (`8086:a3c8` at `00:1f.0`) + hidden SPI function at `00:1f.5`.
    Pch300Hidden,
}

impl IntelSpiPersonality {
    pub fn is_pch100(self) -> bool {
        !matches!(self, Self::Ich9)
    }

    pub fn is_hidden_spi(self) -> bool {
        matches!(self, Self::Pch100Hidden | Self::Pch300Hidden)
    }
}

/// Hardware Protected Range (`PR0..PR4` on ICH9, `FPR0..FPR4` on PCH100+).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ProtectedRange {
    pub base: u32,
    pub limit: u32,
    pub read_protect: bool,
    pub write_protect: bool,
}

impl ProtectedRange {
    pub const fn new(base: u32, limit: u32, read_protect: bool, write_protect: bool) -> Self {
        Self {
            base,
            limit,
            read_protect,
            write_protect,
        }
    }

    /// Encodes into the 32-bit `PRx` / `FPRx` hardware register format.
    pub const fn encode(self) -> u32 {
        let b = (self.base >> 12) & 0x7fff;
        let l = (self.limit >> 12) & 0x7fff;
        let rp = if self.read_protect { 1u32 << 15 } else { 0 };
        let wp = if self.write_protect { 1u32 << 31 } else { 0 };
        b | rp | (l << 16) | wp
    }

    /// Decodes from a 32-bit `PRx` / `FPRx` register value.
    pub const fn decode(raw: u32) -> Self {
        let base = (raw & 0x7fff) << 12;
        let limit = (((raw >> 16) & 0x7fff) << 12) | 0xfff;
        Self {
            base,
            limit,
            read_protect: raw & (1 << 15) != 0,
            write_protect: raw & (1 << 31) != 0,
        }
    }

    pub const fn active(self) -> bool {
        (self.read_protect || self.write_protect) && self.limit >= self.base
    }

    pub const fn overlaps(self, addr: u32, len: u32) -> bool {
        if !self.active() || len == 0 {
            return false;
        }
        let end = addr.saturating_add(len - 1);
        addr <= self.limit && end >= self.base
    }
}

/// Configuration for [`IntelSpiController`].
#[derive(Debug, Clone)]
pub struct IntelSpiConfig {
    pub personality: IntelSpiPersonality,
    /// Physical base address of SPIBAR (for PCH100+) or RCBA (for ICH9; SPI is at `rcba + 0x3800`).
    pub base_addr: u32,
    /// Initial `BIOS_CNTL` byte (`0xDC`): bit 0 = BWE, bit 1 = BLE, bit 5 = SMM_BWP.
    pub bios_cntl_init: u8,
    /// If true and `BLE=1`, writing `BWE=1` triggers a simulated SMM lock that clears `BWE` back to `0`.
    pub ble_reverts_bwe: bool,
    /// Whether `HSFS.FLOCKDN` is latched at boot.
    pub flockdn: bool,
    /// Whether PCH100+ `DLOCK.SSEQ_LOCKDN` (bit 16) is set.
    pub sseq_lockdn: bool,
    /// ICH9 `HSFS.BERASE` encoding: `1` = 4 KiB, `3` = 64 KiB.
    pub ich9_berase: u8,
    /// Initial `PR0..PR4` protected ranges.
    pub protected_ranges: [ProtectedRange; 5],
    /// Deterministic virtual-clock delay before `SCIP` clears and `FDONE` sets (nanoseconds).
    pub cycle_delay_ns: u64,
    /// Record a violation when a write/erase is attempted against a protected range.
    pub strict_protected_violation: bool,
    /// Record a violation when a write/erase is attempted while `BIOS_CNTL` blocks writes.
    pub strict_write_protect_violation: bool,
    /// Whether the CPU is currently executing inside SMM (allows `SMM_BWP=1` writes).
    pub in_smm: bool,
}

impl IntelSpiConfig {
    pub fn pch100_visible() -> Self {
        Self {
            personality: IntelSpiPersonality::Pch100Visible,
            base_addr: 0xfe01_0000,
            bios_cntl_init: 0x00,
            ble_reverts_bwe: false,
            flockdn: true,
            sseq_lockdn: true,
            ich9_berase: 1,
            protected_ranges: [ProtectedRange::default(); 5],
            cycle_delay_ns: 2_000,
            strict_protected_violation: false,
            strict_write_protect_violation: false,
            in_smm: false,
        }
    }

    pub fn pch100_hidden() -> Self {
        Self {
            personality: IntelSpiPersonality::Pch100Hidden,
            ..Self::pch100_visible()
        }
    }

    pub fn pch300_hidden() -> Self {
        Self {
            personality: IntelSpiPersonality::Pch300Hidden,
            ..Self::pch100_visible()
        }
    }

    pub fn ich9() -> Self {
        Self {
            personality: IntelSpiPersonality::Ich9,
            base_addr: 0xfed1_c000, // RCBA; SPIBAR is at RCBA + 0x3800
            bios_cntl_init: 0x00,
            ble_reverts_bwe: false,
            flockdn: false,
            sseq_lockdn: false,
            ich9_berase: 1, // 4 KiB
            protected_ranges: [ProtectedRange::default(); 5],
            cycle_delay_ns: 2_000,
            strict_protected_violation: false,
            strict_write_protect_violation: false,
            in_smm: false,
        }
    }
}

/// Statistics and observability counters for [`IntelSpiController`].
#[derive(Debug, Default, Clone, Copy)]
pub struct IntelSpiStats {
    pub hw_reads: u64,
    pub hw_writes: u64,
    pub hw_erases_4k: u64,
    pub hw_erases_64k: u64,
    pub sw_cycles: u64,
    pub blocked_writes: u64,
    pub blocked_reads: u64,
    pub hidden_pci_probes: u64,
}

const HSFS_SCIP: u16 = 0x0020;
const SSFS_SCIP: u8 = 0x01;
/// Atomic cycle sequence: prefix, command, and status reads until it is done.
const SSFC_ACS: u32 = 1 << 2;
const OP_PAGE_PROGRAM: u8 = 0x02;
const OP_READ: u8 = 0x03;
const OP_SECTOR_ERASE_4K: u8 = 0x20;
const OP_BLOCK_ERASE_64K: u8 = 0xd8;
const ERASE_4K_BYTES: u32 = 4 * 1024;
const ERASE_64K_BYTES: u32 = 64 * 1024;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CycleKind {
    Hw,
    Sw,
}

#[derive(Debug, Clone)]
struct PendingCycle {
    complete_at_ns: u64,
    fcerr: bool,
    ael: bool,
    read_data: Option<Vec<u8>>,
}

struct IntelSpiState {
    config: IntelSpiConfig,
    flash: NorFlash,
    clock: Clock,
    // PCI config registers
    bios_cntl: u8,
    rcba: u32,
    spibar_pci: u32,
    // MMIO SPI registers
    bfpr: u32,
    hsfs: u16,
    hsfc: u16,
    faddr: u32,
    dlock: u32,
    fdata: [u8; 64],
    frap: u32,
    freg: [u32; 6],
    pr: [u32; 6], // PR0..PR4 (+ GPR0 at index 5 on PCH100+)
    ssfs: u8,
    ssfc: u32, // 24-bit control in low bits
    preop: u16,
    optype: u16,
    opmenu: [u8; 8],
    fdoc: u32,
    lvscc: u32,
    uvscc: u32,
    strap_lock: u8,
    reset_ctrl: u32,
    reset_data: u32,
    /// Hardware and software sequencing each have their own status.
    pending_hw: Option<PendingCycle>,
    pending_sw: Option<PendingCycle>,
    stats: IntelSpiStats,
    violations: Vec<SpiViolation>,
}

/// `FLVALSIG` of a PCH descriptor.
const DESCRIPTOR: usize = 0x10;

impl IntelSpiState {
    fn new(config: IntelSpiConfig, flash: NorFlash, clock: Clock) -> Self {
        let mut freg = [0x0000_7fffu32; 6];
        let mut fdv = false;
        // Parse IFD if present at 0x10
        if let Some(map) = DescriptorMap::read(&flash, DESCRIPTOR) {
            fdv = true;
            for (i, slot) in freg.iter_mut().enumerate() {
                if let Some(val) = map.region(&flash, i) {
                    *slot = val;
                }
            }
        } else {
            // Default single BIOS region covering whole flash
            let limit_pages = ((flash.len().saturating_sub(1)) >> 12) as u32;
            freg[1] = limit_pages << 16;
        }

        let mut hsfs: u16 = 0;
        if fdv {
            hsfs |= (1 << 14) | (1 << 13); // FDV | FDOPSS
        }
        if config.flockdn {
            hsfs |= 1 << 15; // FLOCKDN
        }
        if !config.personality.is_pch100() {
            hsfs |= (u16::from(config.ich9_berase) & 0x3) << 3; // BERASE
        }

        let mut dlock: u32 = 0;
        if config.sseq_lockdn {
            dlock |= 1 << 16; // SSEQ_LOCKDN
        }
        if config.flockdn {
            dlock |= 0x1f << 8; // PR0..PR4 lock-down
        }

        let mut pr = [0u32; 6];
        for (i, range) in config.protected_ranges.iter().enumerate() {
            pr[i] = range.encode();
        }

        let rcba = if config.personality == IntelSpiPersonality::Ich9 {
            (config.base_addr & !0x3fff) | 1
        } else {
            0
        };
        let spibar_pci = if config.personality.is_pch100() {
            config.base_addr & 0xffff_f000
        } else {
            0
        };

        // LVSCC/UVSCC: bit 0..1 = 0b01 (4KiB erase), bit 2 = 1 (64B write gran), bits 15:8 = 0x20 (4KiB opcode)
        let vscc = 0x0000_2005;

        Self {
            bios_cntl: config.bios_cntl_init,
            config,
            flash,
            clock,
            rcba,
            spibar_pci,
            bfpr: freg[1],
            hsfs,
            hsfc: 0,
            faddr: 0,
            dlock,
            fdata: [0; 64],
            frap: 0x0000_0b0b,
            freg,
            pr,
            ssfs: 0,
            ssfc: 0,
            preop: 0x5006, // EWSR, WREN
            optype: 0,
            opmenu: [0; 8],
            fdoc: 0,
            lvscc: vscc,
            uvscc: vscc,
            strap_lock: 0,
            reset_ctrl: 0,
            reset_data: 0,
            pending_hw: None,
            pending_sw: None,
            stats: IntelSpiStats::default(),
            violations: Vec::new(),
        }
    }

    fn locked(&self) -> bool {
        self.hsfs & (1 << 15) != 0
    }

    fn sseq_locked(&self) -> bool {
        self.locked() || (self.config.personality.is_pch100() && self.dlock & (1 << 16) != 0)
    }

    fn pr_locked(&self, idx: usize) -> bool {
        if self.locked() {
            return true;
        }
        if self.config.personality.is_pch100() {
            // HSFS.PRR34_LOCKDN (bit 12) locks PR3 and PR4 (coreboot fast_spi_def.h:75).
            if matches!(idx, 3 | 4) && self.hsfs & (1 << 12) != 0 {
                return true;
            }
            if idx < 5 && self.dlock & (1 << (8 + idx)) != 0 {
                return true;
            }
        }
        false
    }

    fn write_bios_cntl(&mut self, value: u8) {
        let old = self.bios_cntl;
        // BLE (bit 1) is write-once (cannot be cleared once set).
        let ble = (old | value) & BIOS_CNTL_BLE;
        // SMM_BWP (bit 5) is write-once once BLE is set (or on PCH100+ once set).
        let smm_bwp = if (old & BIOS_CNTL_SMM_BWP) != 0
            && (ble != 0 || self.config.personality.is_pch100())
        {
            BIOS_CNTL_SMM_BWP
        } else {
            value & BIOS_CNTL_SMM_BWP
        };
        let mut bwe = value & BIOS_CNTL_BWE;
        // Simulate BIOS Lock Enable SMI handler reverting BWE=1 -> 0 when BLE=1.
        if ble != 0 && bwe != 0 && self.config.ble_reverts_bwe && !self.config.in_smm {
            bwe = 0;
        }
        let rest = value & !(BIOS_CNTL_BWE | BIOS_CNTL_BLE | BIOS_CNTL_SMM_BWP);
        self.bios_cntl = rest | smm_bwp | ble | bwe;
    }

    fn bios_region(&self) -> Range<u32> {
        let base = (self.freg[1] & 0x7fff) << 12;
        let limit = (((self.freg[1] >> 16) & 0x7fff) << 12) | 0xfff;
        if limit >= base {
            base..limit.saturating_add(1)
        } else {
            // In Intel IFD, limit < base marks the region unused/disabled.
            0..0
        }
    }

    fn check_write_allowed(&mut self, addr: u32, len: u32) -> Result<(), (bool, bool)> {
        // 1. Check Protected Ranges (PR0..PR4 / FPR0..FPR4 + GPR0)
        for (idx, &raw) in self.pr.iter().enumerate() {
            let pr = ProtectedRange::decode(raw);
            if pr.write_protect && pr.overlaps(addr, len) {
                self.stats.blocked_writes += 1;
                if self.config.strict_protected_violation {
                    self.violations.push(SpiViolation::ProtectedRangeAccess {
                        range_index: idx,
                        addr,
                        write: true,
                    });
                }
                return Err((true, true));
            }
        }

        // 2. Check BIOS_CNTL (BWE & SMM_BWP) for accesses touching the BIOS region
        let bios = self.bios_region();
        let end = addr.saturating_add(len.saturating_sub(1));
        let in_bios = len > 0 && addr < bios.end && end >= bios.start;
        if in_bios {
            if self.bios_cntl & BIOS_CNTL_BWE == 0 {
                self.stats.blocked_writes += 1;
                if self.config.strict_write_protect_violation {
                    self.violations.push(SpiViolation::WriteWhileProtected {
                        addr,
                        reason: "BIOS_CNTL.BWE=0",
                    });
                }
                return Err((true, true));
            }
            if (self.bios_cntl & BIOS_CNTL_SMM_BWP != 0) && !self.config.in_smm {
                self.stats.blocked_writes += 1;
                if self.config.strict_write_protect_violation {
                    self.violations.push(SpiViolation::WriteWhileProtected {
                        addr,
                        reason: "BIOS_CNTL.SMM_BWP=1 outside SMM",
                    });
                }
                return Err((true, true));
            }
        }
        Ok(())
    }

    fn check_read_allowed(&mut self, addr: u32, len: u32) -> Result<(), (bool, bool)> {
        for (idx, &raw) in self.pr.iter().enumerate() {
            let pr = ProtectedRange::decode(raw);
            if pr.read_protect && pr.overlaps(addr, len) {
                self.stats.blocked_reads += 1;
                if self.config.strict_protected_violation {
                    self.violations.push(SpiViolation::ProtectedRangeAccess {
                        range_index: idx,
                        addr,
                        write: false,
                    });
                }
                return Err((true, true));
            }
        }
        Ok(())
    }

    fn read_fdod(&self) -> u32 {
        DescriptorMap::read(&self.flash, DESCRIPTOR)
            .and_then(|map| map.observed(&self.flash, self.fdoc))
            .unwrap_or(0xffff_ffff)
    }

    fn schedule_cycle(
        &mut self,
        kind: CycleKind,
        fcerr: bool,
        ael: bool,
        read_data: Option<Vec<u8>>,
    ) {
        // Writes in hardware sequencing and atomic cycles go on until the chip
        // is done. After others, software has to ask it.
        let waits = match kind {
            CycleKind::Hw => matches!(self.hw_cycle(), 2 | 3 | 4 | 7),
            CycleKind::Sw => self.ssfc & SSFC_ACS != 0,
        };
        let chip_done = if waits && !fcerr {
            self.flash.busy_until()
        } else {
            0
        };
        let cycle_done = self.clock.now().saturating_add(self.config.cycle_delay_ns);
        let cycle = PendingCycle {
            complete_at_ns: cycle_done.max(chip_done),
            fcerr,
            ael,
            read_data,
        };
        match kind {
            CycleKind::Hw => self.pending_hw = Some(cycle),
            CycleKind::Sw => self.pending_sw = Some(cycle),
        }
        if self.config.cycle_delay_ns == 0 {
            self.poll_pending();
        }
    }

    /// `HSFC.FCYCLE`.
    fn hw_cycle(&self) -> u16 {
        let mask = if self.config.personality.is_pch100() {
            0xf
        } else {
            0x3
        };
        self.hsfc >> 1 & mask
    }

    fn start_hw_cycle(&mut self) {
        if self.hsfs & HSFS_SCIP != 0 {
            return;
        }
        let addr_mask = if self.config.personality.is_pch100() {
            0x07ff_ffff
        } else {
            0x01ff_ffff
        };
        let addr = self.faddr & addr_mask;
        let count = (((self.hsfc >> 8) & 0x3f) as usize) + 1;
        let fcycle = self.hw_cycle();

        // Clear previous status flags and assert SCIP (bit 5).
        self.hsfs &= !0x0007;
        self.hsfs |= 1 << 5; // SCIP
        self.hsfc &= !1; // clear FGO

        let mut fcerr = false;
        let mut ael = false;
        let mut read_data = None;

        match fcycle {
            // Read
            0 => {
                self.stats.hw_reads += 1;
                if let Err((e, a)) = self.check_read_allowed(addr, count as u32) {
                    fcerr = e;
                    ael = a;
                } else {
                    let mut buf = vec![0xffu8; count];
                    if !self.flash.ignores(OP_READ) {
                        self.flash.read_raw(addr, &mut buf);
                    }
                    read_data = Some(buf);
                }
            }
            // Write
            2 => {
                self.stats.hw_writes += 1;
                if let Err((e, a)) = self.check_write_allowed(addr, count as u32) {
                    fcerr = e;
                    ael = a;
                } else if self.flash.enable_write(OP_PAGE_PROGRAM) {
                    self.flash.start_program(addr, &self.fdata[..count]);
                }
            }
            // Erase (ICH9: BERASE; PCH100+: 4 KiB)
            3 => {
                let block_size: u32 = if self.config.personality.is_pch100() {
                    4 * 1024
                } else {
                    match (self.hsfs >> 3) & 0x3 {
                        0 => 256,
                        1 => 4 * 1024,
                        2 => 8 * 1024,
                        _ => 64 * 1024,
                    }
                };
                if block_size == 64 * 1024 {
                    self.stats.hw_erases_64k += 1;
                } else {
                    self.stats.hw_erases_4k += 1;
                }
                if !addr.is_multiple_of(block_size) {
                    self.violations.push(SpiViolation::UnalignedErase {
                        addr,
                        size: block_size,
                        granularity: block_size,
                    });
                }
                if let Err((e, a)) = self.check_write_allowed(addr & !(block_size - 1), block_size)
                {
                    fcerr = e;
                    ael = a;
                } else if self.flash.enable_write(OP_SECTOR_ERASE_4K) {
                    match block_size {
                        0x1000 => self.flash.start_erase(addr, Erase::Sector4K),
                        0x1_0000 => self.flash.start_erase(addr, Erase::Block64K),
                        // No chip in this model has these blocks.
                        size => {
                            self.flash.erase_raw(addr, size as usize);
                            None
                        }
                    };
                }
            }
            // PCH100+ 64 KiB erase
            4 if self.config.personality.is_pch100() => {
                let block_size = 64 * 1024u32;
                self.stats.hw_erases_64k += 1;
                if !addr.is_multiple_of(block_size) {
                    self.violations.push(SpiViolation::UnalignedErase {
                        addr,
                        size: block_size,
                        granularity: block_size,
                    });
                }
                if let Err((e, a)) = self.check_write_allowed(addr & !(block_size - 1), block_size)
                {
                    fcerr = e;
                    ael = a;
                } else if self.flash.enable_write(OP_BLOCK_ERASE_64K) {
                    self.flash.start_erase(addr, Erase::Block64K);
                }
            }
            // PCH100+ Read SFDP
            5 if self.config.personality.is_pch100() => {
                let mut buf = vec![0u8; count];
                self.flash.read_sfdp(addr, &mut buf);
                read_data = Some(buf);
            }
            // PCH100+ Read JEDEC ID
            6 if self.config.personality.is_pch100() => {
                let id = self.flash.jedec_id();
                let mut buf = vec![0xffu8; count];
                for (i, slot) in buf.iter_mut().enumerate() {
                    if let Some(&b) = id.get(i) {
                        *slot = b;
                    }
                }
                read_data = Some(buf);
            }
            // PCH100+ Write Status
            7 if self.config.personality.is_pch100() => {
                if self.hsfs & (1 << 11) != 0 {
                    // WRSDIS
                    fcerr = true;
                } else if !self.flash.ignores(0x01) {
                    self.flash.start_write_status(self.fdata[0]);
                }
            }
            // PCH100+ Read Status
            8 if self.config.personality.is_pch100() => {
                read_data = Some(vec![self.flash.status_now(); count]);
            }
            _ => {
                fcerr = true;
            }
        }

        self.schedule_cycle(CycleKind::Hw, fcerr, ael, read_data);
    }

    fn start_sw_cycle(&mut self) {
        if self.ssfs & SSFS_SCIP != 0 {
            return;
        }
        let ssfc = self.ssfc;
        let acs = ssfc & (1 << 2) != 0;
        let spop = ssfc & (1 << 3) != 0;
        let cop = ((ssfc >> 4) & 7) as usize;
        let dbc = ((ssfc >> 8) & 0x3f) as usize;
        let ds = ssfc & (1 << 14) != 0;
        let opcode = self.opmenu[cop];
        let optype = (self.optype >> (2 * cop)) & 3;
        let is_write = optype & 1 != 0;
        let count = if ds { dbc + 1 } else { 0 };
        let addr_mask = if self.config.personality.is_pch100() {
            0x07ff_ffff
        } else {
            0x01ff_ffff
        };
        let addr = self.faddr & addr_mask;

        self.stats.sw_cycles += 1;
        self.ssfs = 1 << 0; // SCIP
        self.ssfc &= !(1 << 1); // clear SCGO

        if self.sseq_locked() && self.config.personality.is_pch100() {
            self.violations
                .push(SpiViolation::SoftwareSeqWhileLocked { opcode });
            self.schedule_cycle(CycleKind::Sw, true, false, None);
            return;
        }

        if acs {
            let prefix = if spop {
                (self.preop >> 8) as u8
            } else {
                self.preop as u8
            };
            // EWSR (50h) only allows a write of the status register.
            if prefix == 0x06 && !self.flash.ignores(prefix) {
                self.flash.set_wel(true);
            }
        }

        let mut fcerr = false;
        let mut ael = false;
        let mut read_data = None;

        match opcode {
            _ if self.flash.ignores(opcode) => read_data = Some(vec![0xff; count]),
            0x9f => {
                let id = self.flash.jedec_id();
                let mut buf = vec![0xffu8; count];
                for (i, slot) in buf.iter_mut().enumerate() {
                    if let Some(&b) = id.get(i) {
                        *slot = b;
                    }
                }
                read_data = Some(buf);
            }
            0x05 => {
                read_data = Some(vec![self.flash.status_now(); count]);
            }
            0x06 => self.flash.set_wel(true),
            0x50 => {}
            0x04 => self.flash.set_wel(false),
            0x01 => {
                if count > 0 {
                    self.flash.start_write_status(self.fdata[0]);
                }
            }
            0x03 | 0x0b => {
                if let Err((e, a)) = self.check_read_allowed(addr, count as u32) {
                    fcerr = e;
                    ael = a;
                } else {
                    let mut buf = vec![0u8; count];
                    self.flash.read_raw(addr, &mut buf);
                    read_data = Some(buf);
                }
            }
            0x5a => {
                let mut buf = vec![0u8; count];
                self.flash.read_sfdp(addr, &mut buf);
                read_data = Some(buf);
            }
            OP_PAGE_PROGRAM => {
                if !self.flash.wel() {
                    fcerr = true;
                } else if let Err((e, a)) =
                    self.check_write_allowed(addr, u32::try_from(count).unwrap_or(u32::MAX))
                {
                    fcerr = e;
                    ael = a;
                } else {
                    self.flash.start_program(addr, &self.fdata[..count]);
                }
                self.flash.set_wel(false);
            }
            OP_SECTOR_ERASE_4K | OP_BLOCK_ERASE_64K => {
                let block_size = if opcode == OP_SECTOR_ERASE_4K {
                    ERASE_4K_BYTES
                } else {
                    ERASE_64K_BYTES
                };
                if !self.flash.wel() {
                    fcerr = true;
                } else {
                    if !addr.is_multiple_of(block_size) {
                        self.violations.push(SpiViolation::UnalignedErase {
                            addr,
                            size: block_size,
                            granularity: block_size,
                        });
                    }
                    if let Err((e, a)) =
                        self.check_write_allowed(addr & !(block_size - 1), block_size)
                    {
                        fcerr = e;
                        ael = a;
                    } else {
                        let erase = if opcode == OP_SECTOR_ERASE_4K {
                            Erase::Sector4K
                        } else {
                            Erase::Block64K
                        };
                        self.flash.start_erase(addr, erase);
                    }
                }
                self.flash.set_wel(false);
            }
            _ if !is_write => {
                read_data = Some(vec![0xffu8; count]);
            }
            _ => {
                fcerr = true;
            }
        }

        self.schedule_cycle(CycleKind::Sw, fcerr, ael, read_data);
    }

    fn poll_pending(&mut self) {
        let now = self.clock.now();
        let done = |cycle: &mut PendingCycle| now >= cycle.complete_at_ns;
        if let Some(cycle) = self.pending_hw.take_if(done) {
            self.hsfs &= !HSFS_SCIP;
            self.hsfs |= 1 << 0; // FDONE
            if cycle.fcerr {
                self.hsfs |= 1 << 1; // FCERR
            }
            if cycle.ael {
                self.hsfs |= 1 << 2; // AEL
            }
            self.receive(cycle.read_data);
        }
        if let Some(cycle) = self.pending_sw.take_if(done) {
            self.ssfs &= !SSFS_SCIP;
            self.ssfs |= 1 << 2; // FDONE
            if cycle.fcerr {
                self.ssfs |= 1 << 3; // FCERR
            }
            if cycle.ael {
                self.ssfs |= 1 << 4; // AEL
            }
            self.receive(cycle.read_data);
        }
    }

    fn receive(&mut self, data: Option<Vec<u8>>) {
        for (slot, byte) in self.fdata.iter_mut().zip(data.unwrap_or_default()) {
            *slot = byte;
        }
    }

    fn read_mmio_byte(&mut self, offset: usize) -> u8 {
        self.poll_pending();
        let pch100 = self.config.personality.is_pch100();
        let pr_base = if pch100 { 0x84 } else { 0x74 };
        let pr_count = if pch100 { 6 } else { 5 };
        let freg_end = if pch100 { 0x6b } else { 0x67 };
        let ssfsc_base = if pch100 { 0xa0 } else { 0x90 };
        let preop_base = if pch100 { 0xa4 } else { 0x94 };
        let optype_base = if pch100 { 0xa6 } else { 0x96 };
        let opmenu_base = if pch100 { 0xa8 } else { 0x98 };
        let fdoc_base = if pch100 { 0xb4 } else { 0xb0 };
        let fdod_base = fdoc_base + 4;

        match offset {
            0x00..=0x03 => (self.bfpr >> (offset * 8)) as u8,
            0x04..=0x05 => (self.hsfs >> ((offset - 0x04) * 8)) as u8,
            0x06..=0x07 => (self.hsfc >> ((offset - 0x06) * 8)) as u8,
            0x08..=0x0b => (self.faddr >> ((offset - 0x08) * 8)) as u8,
            0x0c..=0x0f if pch100 => (self.dlock >> ((offset - 0x0c) * 8)) as u8,
            0x10..=0x4f => self.fdata[offset - 0x10],
            0x50..=0x53 => (self.frap >> ((offset - 0x50) * 8)) as u8,
            o if (0x54..=freg_end).contains(&o) => {
                let idx = (o - 0x54) / 4;
                let shift = ((o - 0x54) % 4) * 8;
                (self.freg[idx] >> shift) as u8
            }
            o if (pr_base..pr_base + pr_count * 4).contains(&o) => {
                let idx = (o - pr_base) / 4;
                let shift = ((o - pr_base) % 4) * 8;
                (self.pr[idx] >> shift) as u8
            }
            o if o == ssfsc_base => self.ssfs,
            o if (ssfsc_base + 1..ssfsc_base + 4).contains(&o) => {
                let shift = (o - (ssfsc_base + 1)) * 8;
                (self.ssfc >> shift) as u8
            }
            o if (preop_base..preop_base + 2).contains(&o) => {
                (self.preop >> ((o - preop_base) * 8)) as u8
            }
            o if (optype_base..optype_base + 2).contains(&o) => {
                (self.optype >> ((o - optype_base) * 8)) as u8
            }
            o if (opmenu_base..opmenu_base + 8).contains(&o) => self.opmenu[o - opmenu_base],
            o if (fdoc_base..fdoc_base + 4).contains(&o) => {
                (self.fdoc >> ((o - fdoc_base) * 8)) as u8
            }
            o if (fdod_base..fdod_base + 4).contains(&o) => {
                (self.read_fdod() >> ((o - fdod_base) * 8)) as u8
            }
            0xc4..=0xc7 => (self.lvscc >> ((offset - 0xc4) * 8)) as u8,
            0xc8..=0xcb => (self.uvscc >> ((offset - 0xc8) * 8)) as u8,
            0xf0 => self.strap_lock,
            0xf4..=0xf7 => (self.reset_ctrl >> ((offset - 0xf4) * 8)) as u8,
            0xf8..=0xfb => (self.reset_data >> ((offset - 0xf8) * 8)) as u8,
            _ => 0,
        }
    }

    fn write_mmio(&mut self, offset: usize, width: Width, value: u64) {
        self.poll_pending();
        let pch100 = self.config.personality.is_pch100();
        let pr_base = if pch100 { 0x84 } else { 0x74 };
        let pr_count = if pch100 { 6 } else { 5 };
        let ssfsc_base = if pch100 { 0xa0 } else { 0x90 };
        let preop_base = if pch100 { 0xa4 } else { 0x94 };
        let optype_base = if pch100 { 0xa6 } else { 0x96 };
        let opmenu_base = if pch100 { 0xa8 } else { 0x98 };

        let mut trigger_hw = false;
        let mut trigger_sw = false;

        for i in 0..width.bytes() as usize {
            let off = offset + i;
            let b = ((value >> (i * 8)) & 0xff) as u8;
            match off {
                // HSFS (0x04..=0x05): bits 2:0 W1C, bit 15 FLOCKDN write-1-to-lock
                0x04 => {
                    self.hsfs &= !u16::from(b & 0x07);
                }
                0x05 => {
                    let lock_mask = if pch100 { 0x98 } else { 0x80 };
                    self.hsfs |= u16::from(b & lock_mask) << 8;
                }
                // HSFC (0x06..=0x07)
                0x06 => {
                    self.hsfc = (self.hsfc & 0xff00) | u16::from(b);
                    if b & 1 != 0 {
                        trigger_hw = true;
                    }
                }
                0x07 => {
                    self.hsfc = (self.hsfc & 0x00ff) | (u16::from(b) << 8);
                }
                // FADDR (0x08..=0x0b)
                0x08..=0x0b => {
                    let shift = (off - 0x08) * 8;
                    self.faddr = (self.faddr & !(0xff << shift)) | (u32::from(b) << shift);
                }
                // DLOCK (0x0c..=0x0f) write-1-to-lock
                0x0c..=0x0f if pch100 => {
                    let shift = (off - 0x0c) * 8;
                    self.dlock |= u32::from(b) << shift;
                }
                // FDATA (0x10..=0x4f)
                0x10..=0x4f => {
                    self.fdata[off - 0x10] = b;
                }
                // PR0..PR4 (+ GPR0)
                o if (pr_base..pr_base + pr_count * 4).contains(&o) => {
                    let idx = (o - pr_base) / 4;
                    if !self.pr_locked(idx) {
                        let shift = ((o - pr_base) % 4) * 8;
                        self.pr[idx] = (self.pr[idx] & !(0xff << shift)) | (u32::from(b) << shift);
                    }
                }
                // SSFS (W1C bits 4:2)
                o if o == ssfsc_base => {
                    self.ssfs &= !(b & 0x1c);
                }
                // SSFC (24 bits)
                o if (ssfsc_base + 1..ssfsc_base + 4).contains(&o) => {
                    let shift = (o - (ssfsc_base + 1)) * 8;
                    self.ssfc = (self.ssfc & !(0xff << shift)) | (u32::from(b) << shift);
                    if o == ssfsc_base + 1 && (b & 0x02) != 0 {
                        trigger_sw = true;
                    }
                }
                o if (preop_base..preop_base + 2).contains(&o) => {
                    if !self.sseq_locked() {
                        let shift = (o - preop_base) * 8;
                        self.preop = (self.preop & !(0xff << shift)) | (u16::from(b) << shift);
                    }
                }
                o if (optype_base..optype_base + 2).contains(&o) => {
                    if !self.sseq_locked() {
                        let shift = (o - optype_base) * 8;
                        self.optype = (self.optype & !(0xff << shift)) | (u16::from(b) << shift);
                    }
                }
                o if (opmenu_base..opmenu_base + 8).contains(&o) => {
                    if !self.sseq_locked() {
                        self.opmenu[o - opmenu_base] = b;
                    }
                }
                o if (if pch100 { 0xb4..0xb8 } else { 0xb0..0xb4 }).contains(&o) => {
                    let fdoc_base = if pch100 { 0xb4 } else { 0xb0 };
                    let shift = (o - fdoc_base) * 8;
                    self.fdoc = (self.fdoc & !(0xff << shift)) | (u32::from(b) << shift);
                }
                0xc4..=0xcb => {
                    // VCL (VSCC0 bit 30 on PCH100+, bit 23 on ICH9/CPT) locks
                    // both VSCC0 and VSCC1 (coreboot fast_spi.c:195-201).
                    let vcl = if pch100 { 1u32 << 30 } else { 1u32 << 23 };
                    if self.lvscc & vcl == 0 {
                        if off < 0xc8 {
                            let shift = (off - 0xc4) * 8;
                            self.lvscc = (self.lvscc & !(0xff << shift)) | (u32::from(b) << shift);
                        } else {
                            let shift = (off - 0xc8) * 8;
                            self.uvscc = (self.uvscc & !(0xff << shift)) | (u32::from(b) << shift);
                        }
                    }
                }
                0xf0 => {
                    // SPIBAR_RESET_LOCK (write-once bit 0).
                    self.strap_lock |= b & 1;
                }
                0xf4..=0xf7 if self.strap_lock & 1 == 0 => {
                    // SPIBAR_RESET_CTRL (bit 0 = SSMS, survives platform reset).
                    let shift = (off - 0xf4) * 8;
                    self.reset_ctrl =
                        (self.reset_ctrl & !(0xff << shift)) | (u32::from(b) << shift);
                }
                0xf8..=0xfb if self.strap_lock & 1 == 0 => {
                    // SPIBAR_RESET_DATA (soft-strap override data, survives platform reset).
                    let shift = (off - 0xf8) * 8;
                    self.reset_data =
                        (self.reset_data & !(0xff << shift)) | (u32::from(b) << shift);
                }
                _ => {}
            }
        }

        if trigger_hw {
            self.start_hw_cycle();
        }
        if trigger_sw {
            self.start_sw_cycle();
        }
    }
}

/// Shared handle to an Intel ICH/PCH SPI host controller implementing [`MmioPeripheral`].
#[derive(Clone)]
pub struct IntelSpiController {
    state: Rc<RefCell<IntelSpiState>>,
}

impl IntelSpiController {
    pub fn new(config: IntelSpiConfig, flash: NorFlash, clock: Clock) -> Self {
        flash.set_clock(clock.clone());
        Self {
            state: Rc::new(RefCell::new(IntelSpiState::new(config, flash, clock))),
        }
    }

    /// Physical MMIO window `(base, len)` of the SPI register block.
    pub fn mmio_window(&self) -> (u64, u64) {
        let s = self.state.borrow();
        let base = match s.config.personality {
            IntelSpiPersonality::Ich9 => u64::from(s.rcba & !0x3fff) + 0x3800,
            _ => u64::from(s.spibar_pci & 0xffff_f000),
        };
        (base, INTEL_SPI_MMIO_LEN)
    }

    pub fn personality(&self) -> IntelSpiPersonality {
        self.state.borrow().config.personality
    }

    pub fn stats(&self) -> IntelSpiStats {
        self.state.borrow().stats
    }

    pub fn bios_cntl(&self) -> u8 {
        self.state.borrow().bios_cntl
    }

    pub fn set_spibar_pci(&self, bar0: u32) {
        self.state.borrow_mut().spibar_pci = bar0 & 0xffff_f000;
    }

    pub fn set_in_smm(&self, in_smm: bool) {
        self.state.borrow_mut().config.in_smm = in_smm;
    }

    pub fn tick(&self) {
        self.state.borrow_mut().poll_pending();
    }

    /// Resets controller registers while preserving the backing [`NorFlash`]
    /// and soft-strap reset override registers (`RESET_CTRL`/`RESET_DATA`).
    pub fn reset_registers(&self) {
        let mut s = self.state.borrow_mut();
        let (reset_ctrl, reset_data) = (s.reset_ctrl, s.reset_data);
        let mut fresh = IntelSpiState::new(s.config.clone(), s.flash.clone(), s.clock.clone());
        fresh.reset_ctrl = reset_ctrl;
        fresh.reset_data = reset_data;
        *s = fresh;
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        let state = self.state.borrow();
        let cycles = [&state.pending_hw, &state.pending_sw];
        let ends = cycles.into_iter().flatten().map(|p| p.complete_at_ns);
        ends.min()
    }

    /// What the controller and the flash behind it object to.
    pub fn take_violations(&self) -> Vec<SpiViolation> {
        let mut state = self.state.borrow_mut();
        let mut violations = std::mem::take(&mut state.violations);
        violations.extend(state.flash.take_violations());
        violations
    }

    /// Handles a PCI config read at `(bdf, reg)` if it belongs to this Intel chipset's LPC or SPI function.
    pub fn pci_read(&self, bdf: Bdf, reg: u64, width: Width) -> Option<u64> {
        let mut s = self.state.borrow_mut();
        let personality = s.config.personality;
        let is_lpc = bdf == Bdf::new(0, 0x1f, 0);
        let is_spi = bdf == Bdf::new(0, 0x1f, 5);

        let val_byte = |s: &mut IntelSpiState, off: usize| -> Option<u8> {
            match personality {
                IntelSpiPersonality::Ich9 if is_lpc => {
                    let b = match off {
                        0x00 => 0x86,
                        0x01 => 0x80,
                        0x02 => 0x16, // 0x2916 ICH9R (not QEMU 0x2918)
                        0x03 => 0x29,
                        0x04 => 0x07,
                        0x08 => 0x02,
                        0x09 => 0x00,
                        0x0a => 0x01,
                        0x0b => 0x06, // ISA/LPC bridge
                        0x0e => 0x80, // multi-function
                        0xdc => s.bios_cntl,
                        0xf0..=0xf3 => (s.rcba >> ((off - 0xf0) * 8)) as u8,
                        _ => 0,
                    };
                    Some(b)
                }
                IntelSpiPersonality::Pch100Visible if is_lpc => {
                    // Multi-function LPC bridge at 00:1f.0 so standard PCI enumeration scans 00:1f.5.
                    let b = match off {
                        0x00 => 0x86,
                        0x01 => 0x80,
                        0x02 => 0x01,
                        0x03 => 0x00,
                        0x04 => 0x07,
                        0x0a => 0x01,
                        0x0b => 0x06,
                        0x0e => 0x80, // multi-function
                        _ => 0,
                    };
                    Some(b)
                }
                IntelSpiPersonality::Pch100Visible if is_spi => {
                    let b = match off {
                        0x00 => 0x86,
                        0x01 => 0x80,
                        0x02 => 0x24, // 0x9d24 Sunrise Point-LP SPI
                        0x03 => 0x9d,
                        0x04 => 0x02,
                        0x08 => 0x21,
                        0x09 => 0x00,
                        0x0a => 0x80,
                        0x0b => 0x0c, // Serial bus controller
                        0x10..=0x13 => (s.spibar_pci >> ((off - 0x10) * 8)) as u8,
                        0xdc => s.bios_cntl,
                        _ => 0,
                    };
                    Some(b)
                }
                IntelSpiPersonality::Pch100Hidden | IntelSpiPersonality::Pch300Hidden if is_lpc => {
                    let did: u16 = if personality == IntelSpiPersonality::Pch100Hidden {
                        0x9d48 // Sunrise Point-LP LPC
                    } else {
                        0xa3c8 // Cannon Point-H LPC
                    };
                    let b = match off {
                        0x00 => 0x86,
                        0x01 => 0x80,
                        0x02 => did as u8,
                        0x03 => (did >> 8) as u8,
                        0x04 => 0x07,
                        0x08 => 0x21,
                        0x0a => 0x01,
                        0x0b => 0x06,
                        0x0e => 0x80,
                        _ => 0,
                    };
                    Some(b)
                }
                IntelSpiPersonality::Pch100Hidden | IntelSpiPersonality::Pch300Hidden if is_spi => {
                    // Hidden SPI function: offset 0x00..0x03 returns 0xFF (hides from OS PCI enumeration),
                    // while SPIBAR (0x10) and BIOS_CNTL (0xDC) remain accessible via raw Type-1 PCI access.
                    if off == 0x00 {
                        s.stats.hidden_pci_probes += 1;
                    }
                    let b = match off {
                        0x00..=0x03 => 0xff,
                        0x10..=0x13 => (s.spibar_pci >> ((off - 0x10) * 8)) as u8,
                        0xdc => s.bios_cntl,
                        _ => 0,
                    };
                    Some(b)
                }
                _ => None,
            }
        };

        let mut out = 0u64;
        for i in 0..width.bytes() as usize {
            let b = val_byte(&mut s, reg as usize + i)?;
            out |= u64::from(b) << (i * 8);
        }
        Some(out)
    }

    /// Handles a PCI config write at `(bdf, reg)` if it belongs to this Intel chipset.
    pub fn pci_write(&self, bdf: Bdf, reg: u64, width: Width, value: u64) -> bool {
        let mut s = self.state.borrow_mut();
        let personality = s.config.personality;
        let is_lpc = bdf == Bdf::new(0, 0x1f, 0);
        let is_spi = bdf == Bdf::new(0, 0x1f, 5);
        let handled = match personality {
            IntelSpiPersonality::Ich9 => is_lpc,
            IntelSpiPersonality::Pch100Visible => is_spi,
            IntelSpiPersonality::Pch100Hidden | IntelSpiPersonality::Pch300Hidden => {
                is_lpc || is_spi
            }
        };
        if !handled {
            return false;
        }
        let bios_cntl_here = match personality {
            IntelSpiPersonality::Ich9 => is_lpc,
            _ => is_spi,
        };
        for i in 0..width.bytes() as usize {
            let off = reg as usize + i;
            let b = ((value >> (i * 8)) & 0xff) as u8;
            if bios_cntl_here && off == 0xdc {
                s.write_bios_cntl(b);
            }
        }
        true
    }
}

impl Device for IntelSpiController {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut s = self.state.borrow_mut();
        let mut out = 0u64;
        for i in 0..width.bytes() as usize {
            let b = s.read_mmio_byte(offset as usize + i);
            out |= u64::from(b) << (i * 8);
        }
        out
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.state
            .borrow_mut()
            .write_mmio(offset as usize, width, value);
    }
}

impl MmioPeripheral for IntelSpiController {
    fn label(&self) -> &'static str {
        "intel_spi"
    }

    fn tick(&mut self, _dma: &mut DmaPort<'_>) {
        IntelSpiController::tick(self);
    }

    fn next_event_ns(&self) -> Option<u64> {
        IntelSpiController::next_event_ns(self)
    }

    fn take_violations(&mut self) -> Vec<Box<dyn DeviceViolation>> {
        IntelSpiController::take_violations(self)
            .into_iter()
            .map(|v| Box::new(v) as Box<dyn DeviceViolation>)
            .collect()
    }
}
