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

use femu_bus::{Clock, Device, DeviceViolation, DmaContext, MmioPeripheral, Width};
use femu_pci::Bdf;

use crate::flash::NorFlash;
use crate::layout::IFD_SIGNATURE;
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
    /// Sunrise Point-H Q170 LPC and visible SPI function.
    Pch100H,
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

    // Sunrise Point inserts a register before the descriptor window.
    fn fdoc(self) -> usize {
        if self.is_pch100() { 0xb4 } else { 0xb0 }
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

/// ICH9 HSFS.BERASE and VSCC erase-size encoding.
#[derive(Clone, Copy, Debug)]
#[repr(u8)]
pub enum EraseSize {
    Bytes256,
    KiB4,
    KiB8,
    KiB64,
}

impl EraseSize {
    fn vscc(self) -> u32 {
        let opcode = match self {
            Self::KiB4 => 0x20,
            Self::KiB64 => 0xd8,
            _ => 0,
        };
        (opcode << 8) | 4 | self as u32
    }
}

/// First page of the upper ICH9 partition, in units of 4 KiB.
#[derive(Clone, Copy, Debug)]
pub struct UpperPartition {
    page: u16,
    erase: EraseSize,
}
impl UpperPartition {
    pub fn new(page: u16, erase: EraseSize) -> Option<Self> {
        (1..=0x1fff).contains(&page).then_some(Self { page, erase })
    }
}

/// Host permissions indexed by descriptor region, as exposed in FRAP.
#[derive(Clone, Copy, Debug)]
pub struct RegionGrants {
    pub read: u8,
    pub write: u8,
}

impl Default for RegionGrants {
    fn default() -> Self {
        Self {
            read: 0x0b,
            write: 0x0b,
        }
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
    /// Uniform size, or lower partition size on a partitioned ICH9.
    pub ich9_berase: EraseSize,
    pub ich9_upper: Option<UpperPartition>,
    /// Initial `PR0..PR4` protected ranges.
    pub protected_ranges: [ProtectedRange; 5],
    /// Host read and write grants for descriptor regions 0 through 4.
    pub grants: RegionGrants,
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
            ich9_berase: EraseSize::KiB4,
            ich9_upper: None,
            grants: RegionGrants::default(),
            protected_ranges: [ProtectedRange::default(); 5],
            cycle_delay_ns: 2_000,
            strict_protected_violation: false,
            strict_write_protect_violation: false,
            in_smm: false,
        }
    }

    pub fn pch100_h() -> Self {
        Self {
            personality: IntelSpiPersonality::Pch100H,
            ..Self::pch100_visible()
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
            grants: RegionGrants::default(),
            ich9_berase: EraseSize::KiB4,
            ich9_upper: None,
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
    /// Hardware cycles started, including failed attempts.
    pub hw_cycles: u64,
    pub hw_reads: u64,
    pub hw_writes: u64,
    pub hw_erases_4k: u64,
    pub hw_erases_64k: u64,
    pub sw_cycles: u64,
    pub blocked_writes: u64,
    pub blocked_reads: u64,
    pub hidden_pci_probes: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CycleKind {
    Hw,
    Sw,
}

#[derive(Debug, Clone)]
struct PendingCycle {
    kind: CycleKind,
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
    fail_at: Option<u64>,
    freg: [u32; 5],
    pr: [u32; 6], // PR0..PR4 (+ GPR0 at index 5 on PCH100+)
    ssfs: u8,
    ssfc: u32, // 24-bit control in low bits
    preop: u16,
    optype: u16,
    opmenu: [u8; 8],
    fdoc: u32,
    lvscc: u32,
    uvscc: u32,
    pending: Option<PendingCycle>,
    stats: IntelSpiStats,
    violations: Vec<SpiViolation>,
}

impl IntelSpiState {
    fn new(config: IntelSpiConfig, flash: NorFlash, clock: Clock) -> Self {
        let mut freg = [0x0000_7fffu32; 5];
        let mut fdv = false;
        // Parse IFD if present at 0x10
        let sig_bytes = flash.snapshot(0x10, 4);
        if sig_bytes.len() == 4
            && u32::from_le_bytes(sig_bytes.try_into().unwrap()) == IFD_SIGNATURE
        {
            fdv = true;
            let flmap0 = u32::from_le_bytes(flash.snapshot(0x14, 4).try_into().unwrap());
            let frba = (((flmap0 >> 16) & 0xff) as usize) << 4;
            for (i, slot) in freg.iter_mut().enumerate() {
                let bytes = flash.snapshot(frba + i * 4, 4);
                if bytes.len() == 4 {
                    *slot = u32::from_le_bytes(bytes.try_into().unwrap());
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
            hsfs |= (config.ich9_berase as u16) << 3;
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

        let (lvscc, uvscc) = if config.personality.is_pch100() {
            (EraseSize::KiB4.vscc(), EraseSize::KiB4.vscc())
        } else {
            let lower = config.ich9_berase.vscc();
            (lower, config.ich9_upper.map_or(lower, |p| p.erase.vscc()))
        };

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
            fail_at: None,
            freg,
            pr,
            ssfs: 0,
            ssfc: 0,
            preop: 0x5006, // EWSR, WREN
            optype: 0,
            opmenu: [0; 8],
            fdoc: 0,
            lvscc,
            uvscc,
            pending: None,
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
        if self.config.personality.is_pch100() && idx < 5 {
            return self.dlock & (1 << (8 + idx)) != 0;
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
            0..self.flash.len() as u32
        }
    }

    fn denied_by_descriptor(&self, addr: u32, len: u32, grants: u8) -> bool {
        const FDV_FDOPSS: u16 = (1 << 14) | (1 << 13);
        len > 0
            && self.hsfs & FDV_FDOPSS == FDV_FDOPSS
            && self.freg.iter().enumerate().any(|(i, &reg)| {
                let base = (reg & 0x7fff) << 12;
                let limit = ((reg >> 16 & 0x7fff) << 12) | 0xfff;
                grants & (1 << i) == 0
                    && base <= limit
                    && addr <= limit
                    && addr.saturating_add(len) > base
            })
    }

    fn check_write_allowed(&mut self, addr: u32, len: u32) -> Result<(), (bool, bool)> {
        if self.denied_by_descriptor(addr, len, self.config.grants.write) {
            self.stats.blocked_writes += 1;
            return Err((true, true));
        }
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
        if self.denied_by_descriptor(addr, len, self.config.grants.read) {
            self.stats.blocked_reads += 1;
            return Err((true, true));
        }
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
        let sig_bytes = self.flash.snapshot(0x10, 4);
        if sig_bytes.len() != 4
            || u32::from_le_bytes(sig_bytes.try_into().unwrap()) != IFD_SIGNATURE
        {
            return 0xffff_ffff;
        }
        let flmap0 = u32::from_le_bytes(self.flash.snapshot(0x14, 4).try_into().unwrap());
        let flmap1 = u32::from_le_bytes(self.flash.snapshot(0x18, 4).try_into().unwrap());
        let section = (self.fdoc >> 12) & 0x7;
        let index = ((self.fdoc >> 2) & 0x3ff) as usize;
        let base = match section {
            0 => 0x10usize,
            1 => ((flmap0 & 0xff) as usize) << 4,
            2 => (((flmap0 >> 16) & 0xff) as usize) << 4,
            3 => ((flmap1 & 0xff) as usize) << 4,
            4 => (((flmap1 >> 16) & 0xff) as usize) << 4,
            _ => return 0xffff_ffff,
        };
        let bytes = self.flash.snapshot(base + index * 4, 4);
        if bytes.len() == 4 {
            u32::from_le_bytes(bytes.try_into().unwrap())
        } else {
            0xffff_ffff
        }
    }

    fn schedule_cycle(
        &mut self,
        kind: CycleKind,
        fcerr: bool,
        ael: bool,
        read_data: Option<Vec<u8>>,
    ) {
        let complete_at_ns = self.clock.now().saturating_add(self.config.cycle_delay_ns);
        self.pending = Some(PendingCycle {
            kind,
            complete_at_ns,
            fcerr,
            ael,
            read_data,
        });
        if self.config.cycle_delay_ns == 0 {
            self.poll_pending();
        }
    }

    fn start_hw_cycle(&mut self) {
        let addr_mask = if self.config.personality.is_pch100() {
            0x07ff_ffff
        } else {
            0x01ff_ffff
        };
        let addr = self.faddr & addr_mask;
        let count = (((self.hsfc >> 8) & 0x3f) as usize) + 1;
        let fcycle = if self.config.personality.is_pch100() {
            (self.hsfc >> 1) & 0xf
        } else {
            (self.hsfc >> 1) & 0x3
        };

        // Clear previous status flags and assert SCIP (bit 5).
        self.hsfs &= !0x0007;
        self.hsfs |= 1 << 5; // SCIP
        self.hsfc &= !1; // clear FGO

        let mut fcerr = false;
        let mut ael = false;
        let mut read_data = None;

        self.stats.hw_cycles += 1;
        if self.fail_at == Some(self.stats.hw_cycles) {
            self.fail_at = None;
            self.schedule_cycle(CycleKind::Hw, true, false, None);
            return;
        }

        match fcycle {
            // Read
            0 => {
                self.stats.hw_reads += 1;
                if let Err((e, a)) = self.check_read_allowed(addr, count as u32) {
                    fcerr = e;
                    ael = a;
                } else {
                    let mut buf = vec![0u8; count];
                    self.flash.read_raw(addr, &mut buf);
                    read_data = Some(buf);
                }
            }
            // Write
            2 => {
                self.stats.hw_writes += 1;
                if let Err((e, a)) = self.check_write_allowed(addr, count as u32) {
                    fcerr = e;
                    ael = a;
                } else {
                    self.flash.program_raw(addr, &self.fdata[..count]);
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
                } else {
                    self.flash.erase_raw(addr, block_size as usize);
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
                } else {
                    self.flash.erase_raw(addr, block_size as usize);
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
                } else {
                    self.flash.write_status(self.fdata[0]);
                }
            }
            // PCH100+ Read Status
            8 if self.config.personality.is_pch100() => {
                read_data = Some(vec![self.flash.status(); count]);
            }
            _ => {
                fcerr = true;
            }
        }

        self.schedule_cycle(CycleKind::Hw, fcerr, ael, read_data);
    }

    fn start_sw_cycle(&mut self) {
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
            if matches!(prefix, 0x06 | 0x50) {
                self.flash.set_wel(true);
            }
        }

        let mut fcerr = false;
        let mut ael = false;
        let mut read_data = None;

        match opcode {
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
                read_data = Some(vec![self.flash.status(); count]);
            }
            0x06 | 0x50 => self.flash.set_wel(true),
            0x04 => self.flash.set_wel(false),
            0x01 => {
                if count > 0 {
                    self.flash.write_status(self.fdata[0]);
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
            0x02 => {
                if let Err((e, a)) = self.check_write_allowed(addr, count as u32) {
                    fcerr = e;
                    ael = a;
                } else {
                    self.flash.program_raw(addr, &self.fdata[..count]);
                }
                self.flash.set_wel(false);
            }
            0x20 | 0xd8 => {
                let block_size = if opcode == 0x20 { 4 * 1024 } else { 64 * 1024 };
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
                } else {
                    self.flash.erase_raw(addr, block_size as usize);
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
        let ready = self
            .pending
            .as_ref()
            .is_some_and(|p| self.clock.now() >= p.complete_at_ns);
        if !ready {
            return;
        }
        let Some(p) = self.pending.take() else {
            return;
        };
        if let Some(bytes) = p.read_data {
            for (i, &b) in bytes.iter().enumerate().take(64) {
                self.fdata[i] = b;
            }
        }
        match p.kind {
            CycleKind::Hw => {
                self.hsfs &= !(1 << 5); // clear SCIP
                self.hsfs |= 1 << 0; // FDONE
                if p.fcerr {
                    self.hsfs |= 1 << 1; // FCERR
                }
                if p.ael {
                    self.hsfs |= 1 << 2; // AEL
                }
            }
            CycleKind::Sw => {
                self.ssfs &= !(1 << 0); // clear SCIP
                self.ssfs |= 1 << 2; // FDONE
                if p.fcerr {
                    self.ssfs |= 1 << 3; // FCERR
                }
                if p.ael {
                    self.ssfs |= 1 << 4; // AEL
                }
            }
        }
    }

    fn read_mmio_byte(&mut self, offset: usize) -> u8 {
        let fdoc = self.config.personality.fdoc();
        self.poll_pending();
        let pch100 = self.config.personality.is_pch100();
        let pr_base = if pch100 { 0x84 } else { 0x74 };
        let pr_count = if pch100 { 6 } else { 5 };
        let ssfsc_base = if pch100 { 0xa0 } else { 0x90 };
        let preop_base = if pch100 { 0xa4 } else { 0x94 };
        let optype_base = if pch100 { 0xa6 } else { 0x96 };
        let opmenu_base = if pch100 { 0xa8 } else { 0x98 };

        match offset {
            0x00..=0x03 => (self.bfpr >> (offset * 8)) as u8,
            0x04..=0x05 => (self.hsfs >> ((offset - 0x04) * 8)) as u8,
            0x06..=0x07 => (self.hsfc >> ((offset - 0x06) * 8)) as u8,
            0x08..=0x0b => (self.faddr >> ((offset - 0x08) * 8)) as u8,
            0x0c..=0x0f if pch100 => (self.dlock >> ((offset - 0x0c) * 8)) as u8,
            0x10..=0x4f => self.fdata[offset - 0x10],
            0x50 => self.config.grants.read,
            0x51 => self.config.grants.write,
            0x54..=0x67 => {
                let idx = (offset - 0x54) / 4;
                let shift = ((offset - 0x54) % 4) * 8;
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
            o if (fdoc..fdoc + 4).contains(&o) => (self.fdoc >> ((o - fdoc) * 8)) as u8,
            o if (fdoc + 4..fdoc + 8).contains(&o) => {
                (self.read_fdod() >> ((o - fdoc - 4) * 8)) as u8
            }
            0xc4..=0xc7 => (self.lvscc >> ((offset - 0xc4) * 8)) as u8,
            0xc8..=0xcb => (self.uvscc >> ((offset - 0xc8) * 8)) as u8,
            0xd0..=0xd1 if !pch100 => self
                .config
                .ich9_upper
                .map_or(0, |p| p.page.to_le_bytes()[offset - 0xd0]),
            _ => 0,
        }
    }

    fn write_mmio(&mut self, offset: usize, width: Width, value: u64) {
        let fdoc = self.config.personality.fdoc();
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
                    if b & 0x80 != 0 {
                        self.hsfs |= 1 << 15;
                    }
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
                    if !pch100 && let Some(upper) = self.config.ich9_upper {
                        let code = if self.faddr & 0x01ff_ffff >= u32::from(upper.page) << 12 {
                            upper.erase
                        } else {
                            self.config.ich9_berase
                        };
                        self.hsfs = (self.hsfs & !(3 << 3)) | ((code as u16) << 3);
                    }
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
                o if (fdoc..fdoc + 4).contains(&o) => {
                    let shift = (off - fdoc) * 8;
                    self.fdoc = (self.fdoc & !(0xff << shift)) | (u32::from(b) << shift);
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

    /// Complete one hardware cycle with FCERR before it touches the flash.
    /// Zero skips no cycles, so the very next cycle fails.
    pub fn fail_hw_cycle_after(&self, skip: u64) {
        let mut state = self.state.borrow_mut();
        state.fail_at = Some(
            state
                .stats
                .hw_cycles
                .checked_add(skip)
                .and_then(|n| n.checked_add(1))
                .expect("cycle index overflow"),
        );
    }

    pub fn stats(&self) -> IntelSpiStats {
        self.state.borrow().stats
    }

    pub fn bios_cntl(&self) -> u8 {
        self.state.borrow().bios_cntl
    }

    pub fn set_in_smm(&self, in_smm: bool) {
        self.state.borrow_mut().config.in_smm = in_smm;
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

    pub fn take_violations(&self) -> Vec<SpiViolation> {
        std::mem::take(&mut self.state.borrow_mut().violations)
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
                IntelSpiPersonality::Pch100Visible | IntelSpiPersonality::Pch100H if is_lpc => {
                    // Multi-function LPC bridge at 00:1f.0 so standard PCI enumeration scans 00:1f.5.
                    let b = match off {
                        0x00 => 0x86,
                        0x01 => 0x80,
                        0x02 if personality == IntelSpiPersonality::Pch100H => 0x46,
                        0x03 if personality == IntelSpiPersonality::Pch100H => 0xa1,
                        0x02 => 0x48,
                        0x03 => 0x9d,
                        0x04 => 0x07,
                        0x0a => 0x01,
                        0x0b => 0x06,
                        0x0e => 0x80, // multi-function
                        _ => 0,
                    };
                    Some(b)
                }
                IntelSpiPersonality::Pch100Visible | IntelSpiPersonality::Pch100H if is_spi => {
                    let b = match off {
                        0x00 => 0x86,
                        0x01 => 0x80,
                        0x02 => 0x24,
                        0x03 if personality == IntelSpiPersonality::Pch100H => 0xa1,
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
            IntelSpiPersonality::Pch100Visible | IntelSpiPersonality::Pch100H => is_spi,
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

    fn tick(&mut self, _dma: &mut DmaContext<'_>) {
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
