//! Unified PCI / PCIe fabric: single endpoint registry, CAM + segment-checked
//! ECAM routing, ancestor-chain Type-1 bridge forwarding, BME-gated DMA, and
//! typed config-space violation & post-handoff quiesce tracking.

use std::any::Any;
use std::collections::BTreeMap;
use std::fmt;

use std::ops::Range;

use femu_bus::block::overlap;
use femu_bus::{Clock, Device, DmaViolation, Hit, NextTick, Ram, Width};

use crate::{BAR_BYTES, BAR_COUNT, Bdf, ConfigAddress, Header, Identity, PcieFunction};

const COMMAND_RANGE: Range<u64> = 0x04..0x06;
const BAR_OFFSET: u64 = 0x10;
const BAR_RANGE: Range<u64> = BAR_OFFSET..BAR_OFFSET + (BAR_COUNT as u64) * BAR_BYTES;
const BROKEN_BAR5_INDEX: usize = 5;
const BROKEN_BAR5_VALUE: u32 = 0x0000_0004;
const CARDBUS_CIS_RANGE: Range<u64> = 0x28..0x2c;
const CARDBUS_CIS_TRAP_VALUE: u32 = 0xdead_bee0;
const CONFIG_SPACE_LEN: u64 = 0x1000;
const ECAM_BUS_STRIDE: u64 = 1024 * 1024;

/// PCI Status register W1C bit mask (bits 15, 14, 13, 12, 11, 8).
pub const STATUS_W1C_MASK: u16 = 0xf900;

/// PCI Command register bit masks.
pub const CMD_IO_ENABLE: u16 = 1 << 0;
pub const CMD_MEM_ENABLE: u16 = 1 << 1;
pub const CMD_BUS_MASTER: u16 = 1 << 2;
pub const CMD_INTX_DISABLE: u16 = 1 << 10;

/// PCIe Configuration Request Retry Status (CRS) Software Visibility sentinel
/// returned on Vendor/Device ID (`0x00`) reads while a function is still
/// initializing.
pub const PCI_CRS_ID: u32 = 0xffff_0001;

/// PCI config-space or fabric protocol violation detected by strict emulation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PciViolation {
    /// A 32-bit write to Command (`0x04`) carried `1` bits in the upper half
    /// that cleared sticky W1C bits in Status (`0x06`).
    W1cStatusClobbered {
        bdf: Bdf,
        offset: u64,
        width: Width,
        clobbered_bits: u16,
    },
    /// Firmware wrote to the Command register (`0x04`) of a function whose
    /// Command register returned `0xFFFF` (absent/unresponsive).
    InvalidCommandWrite {
        bdf: Bdf,
        offset: u64,
        width: Width,
        value: u64,
    },
    /// Firmware attempted a destructive all-ones BAR sizing write while
    /// `forbid_bar_writes` was armed.
    BarSizingWrite {
        bdf: Bdf,
        bar_index: usize,
        value: u32,
    },
    /// Firmware treated an illegal 64-bit BAR5 as consuming offset `0x28`
    /// (CardBus CIS pointer).
    CardbusCisReadAsBar { bdf: Bdf },
    /// Firmware issued an unaligned config-space access.
    UnalignedConfigAccess { bdf: Bdf, offset: u64, width: Width },
    /// Firmware issued a config-space access past the backend's limit.
    OutOfBoundsConfigAccess {
        bdf: Bdf,
        offset: u64,
        width: Width,
        limit: u64,
    },
}

impl fmt::Display for PciViolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::W1cStatusClobbered {
                bdf,
                offset,
                width,
                clobbered_bits,
            } => write!(
                f,
                "{bdf}: W1C Status clobbered by {width:?} write at {offset:#x} (cleared {clobbered_bits:#06x})"
            ),
            Self::InvalidCommandWrite {
                bdf,
                offset,
                width,
                value,
            } => write!(
                f,
                "{bdf}: wrote {value:#x} ({width:?}) to invalid (0xFFFF) Command at {offset:#x}"
            ),
            Self::BarSizingWrite {
                bdf,
                bar_index,
                value,
            } => write!(
                f,
                "{bdf}: destructive BAR{bar_index} sizing write ({value:#010x}) during read-only enumeration"
            ),
            Self::CardbusCisReadAsBar { bdf } => {
                write!(f, "{bdf}: read CardBus CIS (0x28) as upper dword of BAR5")
            }
            Self::UnalignedConfigAccess { bdf, offset, width } => {
                write!(f, "{bdf}: unaligned {width:?} config access at {offset:#x}")
            }
            Self::OutOfBoundsConfigAccess {
                bdf,
                offset,
                width,
                limit,
            } => write!(
                f,
                "{bdf}: out-of-bounds {width:?} config access at {offset:#x} (limit {limit:#x})"
            ),
        }
    }
}

/// Trait implemented by device-specific typed violations (e.g. `femu_usb::Violation`)
/// so violations stay typed through the fabric sink instead of stringifying early.
pub use femu_bus::DeviceViolation;

/// Typed violation collected from any endpoint in [`PciFabric`].
#[derive(Debug)]
pub enum EndpointViolation {
    Pci(PciViolation),
    Dma {
        bdf: Bdf,
        violation: DmaViolation,
    },
    Device {
        bdf: Bdf,
        label: &'static str,
        detail: Box<dyn DeviceViolation>,
    },
}

impl EndpointViolation {
    /// Reports what the endpoint at `bdf` recorded, with DMA violations apart
    /// from the device's own.
    pub fn from_device<V: DeviceViolation>(
        bdf: Bdf,
        label: &'static str,
        violations: Vec<V>,
    ) -> Vec<Self> {
        violations
            .into_iter()
            .map(|violation| match violation.dma() {
                Some(dma) => Self::Dma {
                    bdf,
                    violation: dma.clone(),
                },
                None => Self::Device {
                    bdf,
                    label,
                    detail: Box::new(violation),
                },
            })
            .collect()
    }
}

impl fmt::Display for EndpointViolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Pci(v) => write!(f, "{v}"),
            Self::Dma { bdf, violation } => write!(f, "{bdf}: {violation}"),
            Self::Device { bdf, label, detail } => write!(f, "{bdf} ({label}): {detail}"),
        }
    }
}

/// Expected state of a PCI function after `ExitBootServices`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum QuiescePolicy {
    /// Bus Master Enable (`Command` bit 2) must be cleared after handoff.
    #[default]
    MustDisableBme,
    /// Display controller (`class 0x03`) or bridge leading to one: `BME` and
    /// initial `MEM`/`IO` decode bits must stay enabled after handoff.
    MustKeepDisplayEnabled,
    /// Unresponsive/absent-command function or host bridge exempt from BME audit.
    Ignore,
}

/// Typed post-`ExitBootServices` quiesce failure.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum QuiesceIssue {
    BusMasterEnabled {
        bdf: Bdf,
        command: u16,
    },
    DisplayLostBme {
        bdf: Bdf,
        command: u16,
    },
    DisplayLostDecode {
        bdf: Bdf,
        initial: u16,
        current: u16,
    },
    StickyStatusLost {
        bdf: Bdf,
        expected: u16,
        current: u16,
        lost: u16,
    },
    ControllerStillRunning {
        bdf: Bdf,
        label: &'static str,
        detail: String,
    },
}

impl QuiesceIssue {
    /// One issue for each reason the controller at `bdf` is not quiet.
    pub fn still_running<S: Into<String>>(
        bdf: Bdf,
        label: &'static str,
        quiesced: Result<(), Vec<S>>,
    ) -> Vec<Self> {
        quiesced
            .err()
            .into_iter()
            .flatten()
            .map(|detail| Self::ControllerStillRunning {
                bdf,
                label,
                detail: detail.into(),
            })
            .collect()
    }
}

impl fmt::Display for QuiesceIssue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::BusMasterEnabled { bdf, command } => write!(
                f,
                "{bdf}: Bus Master Enable still set after handoff (cmd={command:#06x})"
            ),
            Self::DisplayLostBme { bdf, command } => write!(
                f,
                "{bdf}: display path lost Bus Master Enable after handoff (cmd={command:#06x})"
            ),
            Self::DisplayLostDecode {
                bdf,
                initial,
                current,
            } => write!(
                f,
                "{bdf}: display path lost MEM/IO decode (initial={initial:#06x}, now={current:#06x})"
            ),
            Self::StickyStatusLost {
                bdf,
                expected,
                current,
                lost,
            } => write!(
                f,
                "{bdf}: sticky W1C Status bits lost (expected {expected:#06x}, now {current:#06x}, lost {lost:#06x})"
            ),
            Self::ControllerStillRunning { bdf, label, detail } => {
                write!(f, "{bdf} ({label}): {detail}")
            }
        }
    }
}

/// What an endpoint is lent for its DMA. It is closed unless the endpoint and
/// all bridges above it are bus masters.
pub type PciDma<'a> = femu_bus::DmaPort<'a>;

/// Unified interface implemented by every PCI / PCIe function in [`PciFabric`]:
/// host bridge, Type-1 PCIe bridges, strict quirk functions, and live controllers.
pub trait PciEndpoint: Any {
    fn label(&self) -> &'static str;

    /// Immutable access to the standard 64-byte PCI configuration header.
    fn config(&self) -> &Header;

    /// Mutable config-space [`Device`] handling CAM/ECAM reads and writes.
    fn config_mut(&mut self) -> &mut dyn Device;

    /// Active MMIO BAR decode window `(base, len)` when `Command.MEM` is set.
    fn mmio_window(&self) -> Option<(u64, u64)> {
        None
    }

    /// All active MMIO BAR decode windows `(bar_index, base, len)` when `Command.MEM` is set.
    fn mmio_windows(&self) -> Vec<(u8, u64, u64)> {
        self.mmio_window()
            .map(|(base, len)| vec![(0, base, len)])
            .unwrap_or_default()
    }

    /// Active I/O BAR decode window `(base, len)` when `Command.IO` is set.
    fn io_window(&self) -> Option<(u16, u16)> {
        None
    }

    /// All active I/O BAR decode windows `(bar_index, base, len)` when `Command.IO` is set.
    fn io_windows(&self) -> Vec<(u8, u16, u16)> {
        self.io_window()
            .map(|(base, len)| vec![(0, base, len)])
            .unwrap_or_default()
    }

    /// Register-space [`Device`] backing active MMIO or I/O BAR hits.
    fn bar_device(&mut self) -> Option<&mut dyn Device> {
        None
    }

    /// Register-space [`Device`] backing a specific BAR index.
    fn bar_device_for(&mut self, _bar: u8) -> Option<&mut dyn Device> {
        self.bar_device()
    }

    /// Optional offset bias added to I/O BAR accesses forwarded to `bar_device_for(bar)`.
    fn io_bar_offset(&self, _bar: u8) -> u64 {
        0
    }

    /// Reads from an enabled BAR at `offset`.
    fn bar_read(&mut self, _is_io: bool, offset: u64, width: Width) -> u64 {
        self.bar_device()
            .map_or_else(|| width.mask(), |dev| dev.read(offset, width))
    }

    /// Writes to an enabled BAR at `offset`.
    fn bar_write(&mut self, _is_io: bool, offset: u64, width: Width, value: u64) {
        if let Some(dev) = self.bar_device() {
            dev.write(offset, width, value);
        }
    }

    /// Assigns initial BAR addresses from the fabric's MMIO32 / PIO pools.
    fn assign_bars(&mut self, _next_mmio32: &mut u64, _next_io: &mut u16) {}

    /// Advances device time and performs DMA through `dma`.
    ///
    /// Always called even when Bus Master Enable is cleared on the endpoint or
    /// an ancestor bridge; DMA permission is enforced at the [`PciDma`] boundary.
    fn tick(&mut self, _dma: &mut PciDma<'_>) {}

    /// When [`tick`](Self::tick) next has work. A chipset may leave out the
    /// ticks before, except for the first one after an access to the
    /// configuration space or a BAR.
    fn next_tick(&self) -> NextTick {
        NextTick::Every
    }

    /// Address and data of an interrupt message that waits to be sent.
    fn pending_msi(&self) -> Option<(u64, u16)> {
        None
    }

    /// The message from [`pending_msi`](Self::pending_msi) reached a processor.
    fn msi_sent(&mut self) {}

    /// The time worth moving the clock to when nothing else goes on. This is
    /// a hint. An endpoint gives its own if that is not when its next tick is
    /// due, such as one that polls memory on every tick.
    fn next_event_ns(&self) -> Option<u64> {
        self.next_tick().deadline()
    }

    /// Drains any typed violations recorded by this endpoint.
    fn take_violations(&mut self, _bdf: Bdf) -> Vec<EndpointViolation> {
        Vec::new()
    }

    /// Arms post-`ExitBootServices` handoff traps.
    fn arm_handoff(&mut self) {}

    /// Audits post-`ExitBootServices` quiesce invariants.
    fn check_quiesced(&mut self, _bdf: Bdf) -> Vec<QuiesceIssue> {
        Vec::new()
    }

    /// Resets endpoint configuration and BAR state on platform warm reset.
    fn reset_endpoint(&mut self) {
        self.config_mut().reset();
        if let Some(dev) = self.bar_device() {
            dev.reset();
        }
    }

    fn as_any(&self) -> &dyn Any;
    fn as_any_mut(&mut self) -> &mut dyn Any;
}

/// PCIe Configuration Request Retry Status (CRS) Software Visibility policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Crs {
    /// Function responds immediately with its real Vendor/Device ID.
    #[default]
    Off,
    /// Function returns [`PCI_CRS_ID`] on Vendor/Device ID reads until the given
    /// number of virtual nanoseconds has elapsed since creation or the last reset.
    UntilNs(u64),
    /// Function always returns [`PCI_CRS_ID`] on Vendor/Device ID reads.
    Forever,
}

/// Hardware quirks and strictness checks attached to a [`StrictPcieFunction`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct StrictFunctionConfig {
    /// Pre-set W1C bits in `Status` (`0x06`, masked by [`STATUS_W1C_MASK`]).
    pub sticky_status: u16,
    /// Bitmask of BAR indices (`0..6`) that always read as `0xFFFF_FFFF`.
    pub all_ones_bars: u8,
    /// Command register (`0x04`) reads as `0xFFFF` and flags any write as a violation.
    pub invalid_command: bool,
    /// Virtual-time PCIe CRS (`0xFFFF_0001`) response policy on offset `0x00`.
    pub crs: Crs,
    /// BAR5 (`0x24`) advertises an illegal 64-bit memory BAR (`0x0000_0004`);
    /// reading `0x28` (CardBus CIS) flags [`PciViolation::CardbusCisReadAsBar`].
    pub broken_bar5_64bit: bool,
    /// Flag `0xFFFF_FFFF` writes to any BAR as [`PciViolation::BarSizingWrite`].
    pub forbid_bar_writes: bool,
    /// Post-`ExitBootServices` quiesce expectation.
    pub quiesce_policy: QuiescePolicy,
}

impl StrictFunctionConfig {
    fn sticky_status_bits(self) -> u16 {
        self.sticky_status & STATUS_W1C_MASK
    }
}

/// A 4 KiB PCIe function with strict W1C, BAR, CRS, and quiesce enforcement.
pub struct StrictPcieFunction {
    /// Live configuration. Use the strict function's setup methods to set
    /// the pre-firmware Command, BAR addresses, and extended reset values.
    pub inner: PcieFunction,
    bdf: Bdf,
    config: StrictFunctionConfig,
    clock: Clock,
    crs_started_ns: u64,
    crs_sv_visible: bool,
    initial_command: u16,
    initial_config: BTreeMap<u64, (Width, u64)>,
    violations: Vec<PciViolation>,
    reads: u64,
    writes: u64,
    ext_reads: u64,
    ext_writes: u64,
}

impl StrictPcieFunction {
    pub fn new(bdf: Bdf, identity: Identity, config: StrictFunctionConfig) -> Self {
        Self::with_clock(bdf, identity, config, Clock::new())
    }

    pub fn with_clock(
        bdf: Bdf,
        identity: Identity,
        config: StrictFunctionConfig,
        clock: Clock,
    ) -> Self {
        let mut inner = PcieFunction::new(identity);
        let status = inner.header.status.get() | config.sticky_status_bits();
        inner.header.status.set(status);
        Self {
            inner,
            bdf,
            config,
            crs_started_ns: clock.now(),
            clock,
            crs_sv_visible: true,
            initial_command: 0,
            initial_config: BTreeMap::new(),
            violations: Vec::new(),
            reads: 0,
            writes: 0,
            ext_reads: 0,
            ext_writes: 0,
        }
    }

    pub fn set_crs_sv_visible(&mut self, visible: bool) {
        self.crs_sv_visible = visible;
    }

    fn pending_crs_deadline(&self) -> Option<u64> {
        let Crs::UntilNs(duration_ns) = self.config.crs else {
            return None;
        };
        let deadline = self.crs_started_ns.saturating_add(duration_ns);
        (self.clock.now() < deadline).then_some(deadline)
    }

    pub fn bdf(&self) -> Bdf {
        self.bdf
    }

    pub fn strict_config(&self) -> StrictFunctionConfig {
        self.config
    }

    /// Sets the initial pre-firmware PCI Command register without triggering violation checks.
    pub fn set_initial_command(&mut self, cmd: u16) {
        self.inner.header.command.set(cmd);
        self.initial_command = cmd;
    }

    /// Configures and assigns a 32-bit MMIO BAR.
    pub fn set_mmio32_bar(&mut self, index: usize, base: u32, size: u32) {
        self.inner.header.set_mmio_bar(index, size);
        let offset = BAR_OFFSET + index as u64 * BAR_BYTES;
        self.write_initial_config(offset, Width::B4, u64::from(base));
    }

    /// Configures and assigns a 64-bit MMIO BAR (`index` and `index + 1`).
    pub fn set_mmio64_bar(&mut self, index: usize, base: u64, size: u32, prefetchable: bool) {
        self.inner.header.set_mmio64_bar(index, size, prefetchable);
        let offset = BAR_OFFSET + index as u64 * BAR_BYTES;
        self.write_initial_config(offset, Width::B4, base & 0xffff_ffff);
        self.write_initial_config(offset + BAR_BYTES, Width::B4, base >> 32);
    }

    /// Configures and assigns an I/O BAR.
    pub fn set_io_bar(&mut self, index: usize, base: u16, size: u32) {
        self.inner.header.set_io_bar(index, size);
        let offset = BAR_OFFSET + index as u64 * BAR_BYTES;
        self.write_initial_config(offset, Width::B4, u64::from(base));
    }

    /// Configures a Type-1 bridge's 16-bit I/O Base/Limit window (`0x1c`).
    pub fn set_bridge_io_window(&mut self, io_base: u16, io_limit: u16) {
        let base_byte = (io_base >> 8) & 0xf0;
        let limit_byte = (io_limit >> 8) & 0xf0;
        let reg = base_byte | (limit_byte << 8);
        self.write_initial_config(0x1c, Width::B2, u64::from(reg));
    }

    /// Populates a 32-bit register in PCIe extended config space (`0x100..=0xffc`).
    pub fn set_ext_dword(&mut self, offset: u64, value: u32) {
        assert!((0x100..=0xffc).contains(&offset) && offset.is_multiple_of(4));
        self.write_initial_config(offset, Width::B4, u64::from(value));
    }

    fn write_initial_config(&mut self, offset: u64, width: Width, value: u64) {
        self.inner.write(offset, width, value);
        self.initial_config.insert(offset, (width, value));
    }

    pub fn command(&self) -> u16 {
        self.inner.header.command.get()
    }

    pub fn status(&self) -> u16 {
        self.inner.header.status.get()
    }

    pub fn reads(&self) -> u64 {
        self.reads
    }

    pub fn writes(&self) -> u64 {
        self.writes
    }

    pub fn ext_reads(&self) -> u64 {
        self.ext_reads
    }

    pub fn ext_writes(&self) -> u64 {
        self.ext_writes
    }

    pub fn take_pci_violations(&mut self) -> Vec<PciViolation> {
        std::mem::take(&mut self.violations)
    }

    /// Audits post-`ExitBootServices` quiesce invariants and sticky W1C status preservation.
    pub fn check_quiesce(&self) -> Vec<QuiesceIssue> {
        let mut issues = Vec::new();
        let cmd = self.command();
        match self.config.quiesce_policy {
            QuiescePolicy::MustDisableBme => {
                if cmd & CMD_BUS_MASTER != 0 {
                    issues.push(QuiesceIssue::BusMasterEnabled {
                        bdf: self.bdf,
                        command: cmd,
                    });
                }
            }
            QuiescePolicy::MustKeepDisplayEnabled => {
                if cmd & CMD_BUS_MASTER == 0 {
                    issues.push(QuiesceIssue::DisplayLostBme {
                        bdf: self.bdf,
                        command: cmd,
                    });
                }
                let required_decode = self.initial_command & (CMD_IO_ENABLE | CMD_MEM_ENABLE);
                if cmd & required_decode != required_decode {
                    issues.push(QuiesceIssue::DisplayLostDecode {
                        bdf: self.bdf,
                        initial: self.initial_command,
                        current: cmd,
                    });
                }
            }
            QuiescePolicy::Ignore => {}
        }

        let sticky = self.config.sticky_status_bits();
        if sticky != 0 {
            let status = self.status();
            let lost = sticky & !status;
            if lost != 0 {
                issues.push(QuiesceIssue::StickyStatusLost {
                    bdf: self.bdf,
                    expected: sticky,
                    current: status,
                    lost,
                });
            }
        }

        issues
    }

    fn quirk_byte(&self, addr: u64, cis_trap: bool) -> Option<u8> {
        let lane = usize::try_from(addr % BAR_BYTES).unwrap_or(0);
        if self.config.invalid_command && COMMAND_RANGE.contains(&addr) {
            return Some(u8::MAX);
        }
        if BAR_RANGE.contains(&addr) {
            let bar_index = usize::try_from((addr - BAR_OFFSET) / BAR_BYTES).ok()?;
            if self.config.all_ones_bars & (1u8 << bar_index) != 0 {
                return Some(u8::MAX);
            }
            if bar_index == BROKEN_BAR5_INDEX && self.config.broken_bar5_64bit {
                return Some(BROKEN_BAR5_VALUE.to_le_bytes()[lane]);
            }
        }
        if cis_trap && CARDBUS_CIS_RANGE.contains(&addr) {
            return Some(CARDBUS_CIS_TRAP_VALUE.to_le_bytes()[lane]);
        }
        None
    }

    fn slice_dword(dword: u32, offset: u64, width: Width) -> u64 {
        let shift = (offset & 3) * 8;
        (u64::from(dword) >> shift) & width.mask()
    }
}

impl Device for StrictPcieFunction {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.reads += 1;
        if offset >= 0x100 {
            self.ext_reads += 1;
        }
        let w = width.bytes();
        if !offset.is_multiple_of(w) {
            self.violations.push(PciViolation::UnalignedConfigAccess {
                bdf: self.bdf,
                offset,
                width,
            });
        }
        if offset
            .checked_add(w)
            .is_none_or(|end| end > CONFIG_SPACE_LEN)
        {
            self.violations.push(PciViolation::OutOfBoundsConfigAccess {
                bdf: self.bdf,
                offset,
                width,
                limit: CONFIG_SPACE_LEN,
            });
            return width.mask();
        }

        // PCIe CRS Software Visibility applies only to reads that include both
        // Vendor ID bytes (0x00..0x02) when the upstream Root Port / Root Complex
        // has CRS Software Visibility enabled.
        let includes_vendor_id = offset == 0 && matches!(width, Width::B2 | Width::B4);
        if includes_vendor_id
            && self.crs_sv_visible
            && (self.config.crs == Crs::Forever || self.pending_crs_deadline().is_some())
        {
            return Self::slice_dword(PCI_CRS_ID, offset, width);
        }

        let cis_trap = self.config.broken_bar5_64bit
            && overlap(
                offset,
                width,
                CARDBUS_CIS_RANGE.start,
                CARDBUS_CIS_RANGE.end - CARDBUS_CIS_RANGE.start,
            )
            .is_some();
        if cis_trap {
            self.violations
                .push(PciViolation::CardbusCisReadAsBar { bdf: self.bdf });
        }

        // Overlay per-byte quirks so multi-dword/unaligned reads (e.g. B8 at BAR4)
        // cannot bypass invalid Command, all-ones BARs, broken BAR5, or CIS traps.
        let mut bytes = self.inner.read(offset, width).to_le_bytes();
        for (slot, addr) in bytes[..width as usize].iter_mut().zip(offset..) {
            if let Some(replacement) = self.quirk_byte(addr, cis_trap) {
                *slot = replacement;
            }
        }
        u64::from_le_bytes(bytes)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.writes += 1;
        if offset >= 0x100 {
            self.ext_writes += 1;
        }
        let w = width.bytes();
        if !offset.is_multiple_of(w) {
            self.violations.push(PciViolation::UnalignedConfigAccess {
                bdf: self.bdf,
                offset,
                width,
            });
        }
        if offset
            .checked_add(w)
            .is_none_or(|end| end > CONFIG_SPACE_LEN)
        {
            self.violations.push(PciViolation::OutOfBoundsConfigAccess {
                bdf: self.bdf,
                offset,
                width,
                limit: CONFIG_SPACE_LEN,
            });
            return;
        }

        // Reject writes overlapping invalid (0xFFFF) Command register.
        let hits_command = overlap(
            offset,
            width,
            COMMAND_RANGE.start,
            COMMAND_RANGE.end - COMMAND_RANGE.start,
        )
        .is_some();
        if self.config.invalid_command && hits_command {
            self.violations.push(PciViolation::InvalidCommandWrite {
                bdf: self.bdf,
                offset,
                width,
                value,
            });
            return;
        }

        // Flag 32-bit RMW writes to Command (0x04) that clobber W1C Status bits (0x06).
        if offset == 0x04 && width == Width::B4 {
            let upper = ((value >> 16) & 0xffff) as u16;
            let clobbered = upper & self.inner.header.status.get() & STATUS_W1C_MASK;
            if clobbered != 0 {
                self.violations.push(PciViolation::W1cStatusClobbered {
                    bdf: self.bdf,
                    offset,
                    width,
                    clobbered_bits: clobbered,
                });
            }
        }

        // Flag destructive all-ones BAR sizing writes when armed.
        if self.config.forbid_bar_writes
            && (0x10..0x28).contains(&offset)
            && width == Width::B4
            && value as u32 == u32::MAX
        {
            let bar_index = ((offset - 0x10) / 4) as usize;
            self.violations.push(PciViolation::BarSizingWrite {
                bdf: self.bdf,
                bar_index,
                value: value as u32,
            });
        }

        self.inner.write(offset, width, value);
    }

    fn reset(&mut self) {
        // Keep violation history so a firmware reset cannot hide its errors.

        // Initialization can return CRS again following Conventional Reset
        // (PCIe r3.0 §§2.3.1, 6.6.1).
        self.crs_started_ns = self.clock.now();
        self.inner.reset();
        // Header reset discards guest Command and Interrupt Line (PCIe r3.0
        // §§7.5.1.1, 7.5.1.5). The strict topology overlays its configured
        // pre-firmware state on those hardware defaults.
        self.inner.header.command.set(self.initial_command);
        let status = self.inner.header.status.get() | self.config.sticky_status_bits();
        self.inner.header.status.set(status);
        for (&offset, &(width, value)) in &self.initial_config {
            self.inner.write(offset, width, value);
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        self.inner.name(offset)
    }
}

impl PciEndpoint for StrictPcieFunction {
    fn label(&self) -> &'static str {
        if self.inner.header.header_type.get() & 0x7f == 1 {
            "pcie_bridge"
        } else {
            "pcie_function"
        }
    }

    fn config(&self) -> &Header {
        &self.inner.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        self
    }

    fn next_tick(&self) -> NextTick {
        self.pending_crs_deadline()
            .map_or(NextTick::OnAccess, NextTick::At)
    }

    fn take_violations(&mut self, _bdf: Bdf) -> Vec<EndpointViolation> {
        self.take_pci_violations()
            .into_iter()
            .map(EndpointViolation::Pci)
            .collect()
    }

    fn check_quiesced(&mut self, _bdf: Bdf) -> Vec<QuiesceIssue> {
        self.check_quiesce()
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

/// Memory-mapped PCIe ECAM (MMCFG) window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EcamWindow {
    pub base: u64,
    pub segment: u16,
    pub bus_start: u8,
    pub bus_end: u8,
}

impl EcamWindow {
    pub const fn new(base: u64, segment: u16, bus_start: u8, bus_end: u8) -> Self {
        Self {
            base,
            segment,
            bus_start,
            bus_end,
        }
    }

    pub const fn byte_len(&self) -> u64 {
        match self.bus_end.checked_sub(self.bus_start) {
            // `From::from` is not yet stable in `const fn`; widening u8 -> u64 is lossless.
            Some(span) => (span as u64 + 1) * ECAM_BUS_STRIDE,
            None => 0,
        }
    }

    /// Decodes a physical MMIO address inside this ECAM window into `(Bdf, reg_offset)`.
    pub const fn decode(&self, addr: u64) -> Option<(Bdf, u64)> {
        if addr < self.base {
            return None;
        }
        let rel = addr - self.base;
        if rel >= self.byte_len() {
            return None;
        }
        let bus = self.bus_start + ((rel >> 20) as u8);
        let device = ((rel >> 15) & 0x1f) as u8;
        let function = ((rel >> 12) & 0x07) as u8;
        let reg = rel & 0xfff;
        Some((Bdf::new(bus, device, function), reg))
    }
}

/// Quiet sink for absent PCI/PCIe config functions (reads all ones, ignores writes).
#[derive(Default)]
struct AbsentConfig;

impl Device for AbsentConfig {
    fn read(&mut self, _offset: u64, width: Width) -> u64 {
        width.mask()
    }

    fn write(&mut self, _offset: u64, _width: Width, _value: u64) {}
}

/// Summary counters from a [`PciFabric`] run.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PciFabricStats {
    pub cam_accesses: u64,
    pub ecam_accesses: u64,
    pub extended_accesses: u64,
    pub endpoint_count: usize,
}

/// Single unified PCI / PCIe fabric routing legacy CF8/CFC, segment-checked ECAM,
/// Type-1 bridge windows, MMIO/PIO BARs, and BME-gated DMA through one registry.
pub struct PciFabric {
    segment: u16,
    clock: Clock,
    pci_addr: ConfigAddress,
    ecam: Vec<EcamWindow>,
    endpoints: BTreeMap<Bdf, Box<dyn PciEndpoint>>,
    absent: AbsentConfig,
    violations: Vec<EndpointViolation>,
    handoff_armed: bool,
    root_complex_crs_sv: bool,
    next_mmio32: u64,
    next_io: u16,
    cam_accesses: u64,
    ecam_accesses: u64,
    extended_accesses: u64,
}

impl Default for PciFabric {
    fn default() -> Self {
        Self::new()
    }
}

impl PciFabric {
    /// Creates a segment-0 PCI fabric with a standard host bridge at `00:00.0`.
    pub fn new() -> Self {
        Self::for_segment(0)
    }

    /// Creates a PCI fabric for the given PCI segment group with a host bridge at `00:00.0`.
    pub fn for_segment(segment: u16) -> Self {
        Self::with_clock(segment, Clock::new())
    }

    /// Creates a PCI fabric driven by `clock` (for virtual-time CRS and endpoints).
    pub fn with_clock(segment: u16, clock: Clock) -> Self {
        let mut fabric = Self {
            segment,
            clock,
            pci_addr: ConfigAddress::default(),
            ecam: Vec::new(),
            endpoints: BTreeMap::new(),
            absent: AbsentConfig,
            violations: Vec::new(),
            handoff_armed: false,
            root_complex_crs_sv: true,
            next_mmio32: 0xe000_0000,
            next_io: 0xc000,
            cam_accesses: 0,
            ecam_accesses: 0,
            extended_accesses: 0,
        };
        fabric.add_function(
            Bdf::new(0, 0, 0),
            Identity {
                vendor: 0x8086,
                device: 0x29c0,
                revision: 0x00,
                class: 0x06_00_00,
                header_type: 0x00,
            },
            StrictFunctionConfig {
                quiesce_policy: QuiescePolicy::Ignore,
                ..StrictFunctionConfig::default()
            },
        );
        fabric
    }

    pub fn segment(&self) -> u16 {
        self.segment
    }

    /// Configures whether Root Complex-integrated endpoints on bus 0 expose
    /// CRS Software Visibility (`0x0001` Vendor ID) when no upstream bridge exists.
    pub fn set_root_complex_crs_sv(&mut self, enabled: bool) {
        self.root_complex_crs_sv = enabled;
    }

    /// Returns whether CRS Software Visibility is enabled for `bus`, gated by
    /// the upstream Root Port's `Root Capabilities` (bit 0) and `Root Control`
    /// (bit 4) when behind a bridge, or `root_complex_crs_sv` on bus 0.
    pub fn crs_sv_enabled_for_bus(&self, bus: u8) -> bool {
        if bus == 0 {
            return self.root_complex_crs_sv;
        }
        let Some(chain) = self.ancestor_bridges(bus) else {
            return false;
        };
        let Some(&root_port_bdf) = chain.first() else {
            return self.root_complex_crs_sv;
        };
        self.strict_function(root_port_bdf)
            .is_some_and(|rp| rp.inner.crs_sv_enabled())
    }

    /// Replaces any configured ECAM windows with a single `window`.
    pub fn set_ecam(&mut self, window: EcamWindow) {
        self.ecam.clear();
        self.ecam.push(window);
    }

    /// Adds an ECAM window to the fabric (segment-checked on access).
    pub fn add_ecam(&mut self, window: EcamWindow) {
        self.ecam.push(window);
    }

    pub fn ecam_windows(&self) -> &[EcamWindow] {
        &self.ecam
    }

    /// Mounts a live [`PciEndpoint`] at `bdf`, assigning its BARs from the fabric's pools.
    pub fn add_endpoint(&mut self, bdf: Bdf, mut endpoint: Box<dyn PciEndpoint>) {
        endpoint.assign_bars(&mut self.next_mmio32, &mut self.next_io);
        self.endpoints.insert(bdf, endpoint);
    }

    /// Mounts a [`PciEndpoint`] at `bdf` without auto-assigning BARs.
    pub fn insert_endpoint(&mut self, bdf: Bdf, endpoint: Box<dyn PciEndpoint>) {
        self.endpoints.insert(bdf, endpoint);
    }

    /// Adds a Type-1 PCI-to-PCI bridge forwarding `secondary..=subordinate` and
    /// `[mmio_base, mmio_limit]` (with I/O window `0xc000..=0xcfff` by default).
    pub fn add_bridge(
        &mut self,
        bdf: Bdf,
        secondary: u8,
        subordinate: u8,
        mmio_base: u32,
        mmio_limit: u32,
        config: StrictFunctionConfig,
    ) -> &mut StrictPcieFunction {
        let mut func = StrictPcieFunction::with_clock(
            bdf,
            Identity {
                vendor: 0x8086,
                device: 0x2940,
                revision: 0x00,
                class: 0x06_04_00,
                header_type: 0x01,
            },
            config,
            self.clock.clone(),
        );
        func.inner.header.configure_type1_bridge();
        let bus_reg =
            u32::from(bdf.bus) | (u32::from(secondary) << 8) | (u32::from(subordinate) << 16);
        func.write_initial_config(0x18, Width::B4, u64::from(bus_reg));
        func.set_bridge_io_window(0xc000, 0xcfff);
        let mem_reg = ((mmio_base >> 16) & 0xfff0) | (mmio_limit & 0xfff0_0000);
        func.write_initial_config(0x20, Width::B4, u64::from(mem_reg));
        func.set_initial_command(CMD_IO_ENABLE | CMD_MEM_ENABLE | CMD_BUS_MASTER);
        self.endpoints.insert(bdf, Box::new(func));
        self.strict_function_mut(bdf).unwrap()
    }

    /// Adds a strict PCI/PCIe function at `bdf`.
    pub fn add_function(
        &mut self,
        bdf: Bdf,
        identity: Identity,
        config: StrictFunctionConfig,
    ) -> &mut StrictPcieFunction {
        let func = StrictPcieFunction::with_clock(bdf, identity, config, self.clock.clone());
        self.endpoints.insert(bdf, Box::new(func));
        self.strict_function_mut(bdf).unwrap()
    }

    pub fn endpoint(&self, bdf: Bdf) -> Option<&dyn PciEndpoint> {
        self.endpoints.get(&bdf).map(Box::as_ref)
    }

    pub fn endpoint_mut(&mut self, bdf: Bdf) -> Option<&mut dyn PciEndpoint> {
        match self.endpoints.get_mut(&bdf) {
            Some(ep) => Some(ep.as_mut()),
            None => None,
        }
    }

    pub fn remove_endpoint(&mut self, bdf: Bdf) -> Option<Box<dyn PciEndpoint>> {
        self.endpoints.remove(&bdf)
    }

    pub fn bdfs(&self) -> Vec<Bdf> {
        self.endpoints.keys().copied().collect()
    }

    pub fn reset_endpoints(&mut self) {
        self.violations.clear();
        self.handoff_armed = false;
        for ep in self.endpoints.values_mut() {
            ep.reset_endpoint();
        }
    }

    pub fn strict_function(&self, bdf: Bdf) -> Option<&StrictPcieFunction> {
        self.endpoints
            .get(&bdf)
            .and_then(|ep| ep.as_any().downcast_ref::<StrictPcieFunction>())
    }

    pub fn strict_function_mut(&mut self, bdf: Bdf) -> Option<&mut StrictPcieFunction> {
        let crs_sv = self.crs_sv_enabled_for_bus(bdf.bus);
        let func = self
            .endpoints
            .get_mut(&bdf)
            .and_then(|ep| ep.as_any_mut().downcast_mut::<StrictPcieFunction>())?;
        func.set_crs_sv_visible(crs_sv);
        Some(func)
    }

    /// Walks from root bus 0 down through Type-1 bridges whose `(secondary..=subordinate)`
    /// covers `target_bus`, returning the cycle-free ancestor chain (`[]` for bus 0),
    /// or `None` if `target_bus` is unreachable.
    pub fn ancestor_bridges(&self, target_bus: u8) -> Option<Vec<Bdf>> {
        if target_bus == 0 {
            return Some(Vec::new());
        }
        let mut chain = Vec::new();
        let mut current_bus = 0u8;
        for _ in 0..=u8::MAX {
            let next = self.endpoints.iter().find_map(|(&bdf, ep)| {
                if bdf.bus != current_bus {
                    return None;
                }
                let hdr = ep.config();
                if hdr.header_type.get() & 0x7f != 1 {
                    return None;
                }
                let bus_reg = hdr.bar[2].get();
                let sec = ((bus_reg >> 8) & 0xff) as u8;
                let sub = ((bus_reg >> 16) & 0xff) as u8;
                (sec != 0 && sec <= sub && (sec..=sub).contains(&target_bus)).then_some((bdf, sec))
            });
            let (bridge_bdf, sec) = next?;
            if chain.contains(&bridge_bdf) {
                return None;
            }
            chain.push(bridge_bdf);
            if sec == target_bus {
                return Some(chain);
            }
            current_bus = sec;
        }
        None
    }

    /// Checks whether `bus` is reachable from bus 0 via a valid Type-1 bridge chain.
    pub fn bus_reachable(&self, bus: u8) -> bool {
        self.ancestor_bridges(bus).is_some()
    }

    /// Checks whether every ancestor bridge on the path to `bus` has Bus Master Enable set.
    pub fn bme_forwarded(&self, bus: u8) -> bool {
        self.ancestor_bridges(bus).is_some_and(|chain| {
            chain.iter().all(|bdf| {
                self.endpoints
                    .get(bdf)
                    .is_some_and(|ep| ep.config().command.get() & CMD_BUS_MASTER != 0)
            })
        })
    }

    /// Checks whether MMIO address `addr` on `bus` is forwarded by every ancestor bridge.
    pub fn mmio_forwarded(&self, bus: u8, addr: u64) -> bool {
        self.ancestor_bridges(bus).is_some_and(|chain| {
            chain.iter().all(|bdf| {
                self.endpoints
                    .get(bdf)
                    .is_some_and(|ep| bridge_forwards_mmio(ep.config(), addr))
            })
        })
    }

    /// Checks whether I/O port `port` on `bus` is forwarded by every ancestor bridge.
    pub fn io_forwarded(&self, bus: u8, port: u16) -> bool {
        self.ancestor_bridges(bus).is_some_and(|chain| {
            chain.iter().all(|bdf| {
                self.endpoints
                    .get(bdf)
                    .is_some_and(|ep| bridge_forwards_io(ep.config(), port))
            })
        })
    }

    /// Handles legacy CF8/CFC port accesses through the unified endpoint registry.
    pub fn cam_hit(&mut self, port: u16, width: Width) -> Option<Hit<'_>> {
        if port == ConfigAddress::PORT && width == Width::B4 {
            return Some(Hit::new(&mut self.pci_addr, 0, "pci_addr").quiet());
        }
        if !(ConfigAddress::DATA..ConfigAddress::DATA + 4).contains(&port) {
            return None;
        }
        let (bdf, reg) = self.pci_addr.target(port)?;
        self.cam_accesses += 1;
        if !self.bus_reachable(bdf.bus) {
            return Some(Hit::new(&mut self.absent, 0, "cam_unreachable").quiet());
        }
        let crs_sv = self.crs_sv_enabled_for_bus(bdf.bus);
        if let Some(ep) = self.endpoints.get_mut(&bdf) {
            if let Some(func) = ep.as_any_mut().downcast_mut::<StrictPcieFunction>() {
                func.set_crs_sv_visible(crs_sv);
            }
            return Some(Hit::new(ep.config_mut(), reg, "pci_cam").quiet());
        }
        Some(Hit::new(&mut self.absent, 0, "cam_absent").quiet())
    }

    /// Handles segment-checked ECAM MMIO accesses through the unified endpoint registry.
    pub fn ecam_hit(&mut self, addr: u64) -> Option<Hit<'_>> {
        let (window, (bdf, reg)) = self
            .ecam
            .iter()
            .find_map(|w| w.decode(addr).map(|decoded| (*w, decoded)))?;
        self.ecam_accesses += 1;
        if reg >= 0x100 {
            self.extended_accesses += 1;
        }
        if window.segment != self.segment || !self.bus_reachable(bdf.bus) {
            return Some(Hit::new(&mut self.absent, 0, "ecam_unreachable").quiet());
        }
        let crs_sv = self.crs_sv_enabled_for_bus(bdf.bus);
        if let Some(ep) = self.endpoints.get_mut(&bdf) {
            if let Some(func) = ep.as_any_mut().downcast_mut::<StrictPcieFunction>() {
                func.set_crs_sv_visible(crs_sv);
            }
            return Some(Hit::new(ep.config_mut(), reg, "pci_ecam").quiet());
        }
        Some(Hit::new(&mut self.absent, 0, "ecam_absent").quiet())
    }

    /// Routes an MMIO BAR access, enforcing endpoint decode and ancestor bridge windows.
    pub fn mmio_hit(&mut self, addr: u64) -> Option<Hit<'_>> {
        self.mmio_hit_except(addr, |_| false)
    }

    fn reachable_except(&self, bdf: Bdf, skip: &impl Fn(Bdf) -> bool) -> bool {
        if skip(bdf) {
            return false;
        }
        self.ancestor_bridges(bdf.bus)
            .is_some_and(|chain| chain.into_iter().all(|bridge| !skip(bridge)))
    }

    /// Routes an MMIO BAR access, skipping endpoints matched by `skip` (or behind
    /// a skipped ancestor bridge).
    pub fn mmio_hit_except(&mut self, addr: u64, skip: impl Fn(Bdf) -> bool) -> Option<Hit<'_>> {
        let target = self.endpoints.iter().find_map(|(&bdf, ep)| {
            if !self.reachable_except(bdf, &skip) || ep.config().command.get() & CMD_MEM_ENABLE == 0
            {
                return None;
            }
            let (bar, off) = ep.mmio_windows().into_iter().find_map(|(bar, base, len)| {
                let off = addr.checked_sub(base).filter(|o| *o < len)?;
                Some((bar, off))
            })?;
            self.mmio_forwarded(bdf.bus, addr)
                .then_some((bdf, bar, off))
        });
        let (bdf, bar, off) = target?;
        let ep = self.endpoints.get_mut(&bdf)?;
        let label = ep.label();
        let dev = ep.bar_device_for(bar)?;
        Some(Hit::new(dev, off, label))
    }

    /// Routes an I/O BAR access, enforcing endpoint decode and ancestor bridge I/O windows.
    pub fn pio_hit(&mut self, port: u16) -> Option<Hit<'_>> {
        self.pio_hit_except(port, |_| false)
    }

    /// Routes an I/O BAR access, skipping endpoints matched by `skip` (or behind
    /// a skipped ancestor bridge).
    pub fn pio_hit_except(&mut self, port: u16, skip: impl Fn(Bdf) -> bool) -> Option<Hit<'_>> {
        let target = self.endpoints.iter().find_map(|(&bdf, ep)| {
            if !self.reachable_except(bdf, &skip) || ep.config().command.get() & CMD_IO_ENABLE == 0
            {
                return None;
            }
            let (bar, off) = ep.io_windows().into_iter().find_map(|(bar, base, len)| {
                let off = port.checked_sub(base).filter(|o| *o < len)?;
                Some((bar, u64::from(off)))
            })?;
            self.io_forwarded(bdf.bus, port).then_some((bdf, bar, off))
        });
        let (bdf, bar, off) = target?;
        let ep = self.endpoints.get_mut(&bdf)?;
        let label = ep.label();
        let bias = ep.io_bar_offset(bar);
        let dev = ep.bar_device_for(bar)?;
        Some(Hit::new(dev, bias + off, label))
    }

    /// Routes a memory access to ECAM first, then active MMIO BARs.
    pub fn memory_hit(&mut self, addr: u64) -> Option<Hit<'_>> {
        if self.ecam.iter().any(|w| w.decode(addr).is_some()) {
            return self.ecam_hit(addr);
        }
        self.mmio_hit(addr)
    }

    /// Routes an I/O port access to legacy CAM (`0xCF8`/`0xCFC..=0xCFF`) first,
    /// then active I/O BARs.
    pub fn port_hit(&mut self, port: u16, width: Width) -> Option<Hit<'_>> {
        if (port == ConfigAddress::PORT && width == Width::B4)
            || ((ConfigAddress::DATA..ConfigAddress::DATA + 4).contains(&port)
                && self.pci_addr.target(port).is_some())
        {
            return self.cam_hit(port, width);
        }
        self.pio_hit(port)
    }

    /// Ticks every endpoint in the fabric, ALWAYS advancing device time while
    /// enforcing endpoint + ancestor-bridge BME permission at the [`PciDma`] boundary.
    pub fn tick_all(&mut self, ram: &mut Ram) {
        self.tick_all_except(ram, |_| false);
    }

    /// Ticks every endpoint not matched by `skip`, keeping endpoint time running
    /// even when an ancestor bridge's bus number is unconfigured, while gating
    /// BME at the [`PciDma`] boundary.
    pub fn tick_all_except(&mut self, ram: &mut Ram, skip: impl Fn(Bdf) -> bool) {
        let bdfs: Vec<(Bdf, bool)> = self
            .endpoints
            .iter()
            .filter(|&(&bdf, _)| !skip(bdf))
            .map(|(&bdf, ep)| {
                let ep_bme = ep.config().command.get() & CMD_BUS_MASTER != 0;
                let ancestor_ok = self.reachable_except(bdf, &skip);
                let allowed = ep_bme && ancestor_ok && self.bme_forwarded(bdf.bus);
                (bdf, allowed)
            })
            .collect();

        for (bdf, bme_allowed) in bdfs {
            if let Some(ep) = self.endpoints.get_mut(&bdf) {
                let mut dma = PciDma::new(ram, bme_allowed);
                ep.tick(&mut dma);
            }
        }
    }

    /// Earliest scheduled event timestamp across all endpoints.
    pub fn next_event_ns(&self) -> Option<u64> {
        self.endpoints
            .values()
            .filter_map(|ep| ep.next_event_ns())
            .min()
    }

    /// Arms post-`ExitBootServices` handoff traps on the fabric and every endpoint.
    pub fn arm_handoff(&mut self) {
        self.handoff_armed = true;
        for ep in self.endpoints.values_mut() {
            ep.arm_handoff();
        }
    }

    /// Audits post-`ExitBootServices` quiesce invariants across all endpoints.
    pub fn check_quiesced(&mut self) -> Vec<QuiesceIssue> {
        let mut issues = Vec::new();
        for (&bdf, ep) in &mut self.endpoints {
            issues.extend(ep.check_quiesced(bdf));
        }
        issues
    }

    /// Drains all typed violations from the fabric and every endpoint.
    pub fn take_violations(&mut self) -> Vec<EndpointViolation> {
        let mut out = std::mem::take(&mut self.violations);
        for (&bdf, ep) in &mut self.endpoints {
            out.extend(ep.take_violations(bdf));
        }
        out
    }

    pub fn stats(&self) -> PciFabricStats {
        PciFabricStats {
            cam_accesses: self.cam_accesses,
            ecam_accesses: self.ecam_accesses,
            extended_accesses: self.extended_accesses,
            endpoint_count: self.endpoints.len(),
        }
    }
}

pub fn bridge_forwards_mmio(hdr: &Header, addr: u64) -> bool {
    if hdr.command.get() & CMD_MEM_ENABLE == 0 {
        return false;
    }
    // Non-prefetchable 32-bit Memory Base/Limit at 0x20 (bar[4]).
    let mem_reg = hdr.bar[4].get();
    let base = u64::from((mem_reg & 0xfff0) << 16);
    let limit = u64::from(mem_reg & 0xfff0_0000) | 0x000f_ffff;
    if base <= limit && (base..=limit).contains(&addr) {
        return true;
    }
    // Prefetchable Memory Base/Limit at 0x24 (bar[5]) + upper 32-bit base/limit (0x28/0x2c).
    let pref_reg = hdr.bar[5].get();
    let pref_base_lo = u64::from((pref_reg & 0xfff0) << 16);
    let pref_limit_lo = u64::from(pref_reg & 0xfff0_0000) | 0x000f_ffff;
    let is_64 = pref_reg & 0x000f == 1;
    let pref_base = if is_64 {
        pref_base_lo | (u64::from(hdr.cardbus_cis.get()) << 32)
    } else {
        pref_base_lo
    };
    let pref_limit = if is_64 {
        pref_limit_lo | (u64::from(hdr.subsystem.get()) << 32)
    } else {
        pref_limit_lo
    };
    pref_base <= pref_limit && (pref_base..=pref_limit).contains(&addr)
}

fn bridge_forwards_io(hdr: &Header, port: u16) -> bool {
    if hdr.command.get() & CMD_IO_ENABLE == 0 {
        return false;
    }
    // I/O Base (0x1c) / I/O Limit (0x1d) live in the lower 16 bits of bar[3].
    let io_reg = hdr.bar[3].get();
    let io_base = ((io_reg & 0x00f0) << 8) as u16;
    let io_limit = (((io_reg >> 8) & 0x00f0) << 8) as u16 | 0x0fff;
    io_base <= io_limit && (io_base..=io_limit).contains(&port)
}

#[cfg(test)]
mod tests {
    use super::*;
    use femu_bus::DmaBus;

    struct DmaProbeEndpoint {
        dma: DmaBus,
        pci: PcieFunction,
        ticks: u64,
        dma_writes_succeeded: u64,
    }

    impl DmaProbeEndpoint {
        fn new() -> Self {
            let mut pci = PcieFunction::new(Identity {
                vendor: 0x1234,
                device: 0x5678,
                class: 0x0c_03_30,
                ..Identity::default()
            });
            pci.header.command.set(CMD_MEM_ENABLE | CMD_BUS_MASTER);
            Self {
                dma: DmaBus::default(),
                pci,
                ticks: 0,
                dma_writes_succeeded: 0,
            }
        }
    }

    impl PciEndpoint for DmaProbeEndpoint {
        fn label(&self) -> &'static str {
            "dma_probe"
        }
        fn config(&self) -> &Header {
            &self.pci.header
        }
        fn config_mut(&mut self) -> &mut dyn Device {
            &mut self.pci
        }
        fn tick(&mut self, dma: &mut PciDma<'_>) {
            self.ticks += 1;
            if self.dma.write_u32(dma, "probe", 0x100, 4, 0xcafe_babe) {
                self.dma_writes_succeeded += 1;
            }
        }
        fn as_any(&self) -> &dyn Any {
            self
        }
        fn as_any_mut(&mut self) -> &mut dyn Any {
            self
        }
    }

    #[test]
    fn ancestor_chain_enforces_nested_bridges_and_ticks_even_when_bme_blocked() {
        let mut fabric = PciFabric::new();
        // Root port 00:01.0 -> bus 1..=2
        fabric.add_bridge(
            Bdf::new(0, 1, 0),
            1,
            2,
            0xe000_0000,
            0xefff_ffff,
            StrictFunctionConfig::default(),
        );
        // Switch bridge 01:00.0 -> bus 2..=2
        fabric.add_bridge(
            Bdf::new(1, 0, 0),
            2,
            2,
            0xe000_0000,
            0xe0ff_ffff,
            StrictFunctionConfig::default(),
        );
        // Endpoint on bus 2
        let ep_bdf = Bdf::new(2, 0, 0);
        fabric.insert_endpoint(ep_bdf, Box::new(DmaProbeEndpoint::new()));

        assert_eq!(
            fabric.ancestor_bridges(2),
            Some(vec![Bdf::new(0, 1, 0), Bdf::new(1, 0, 0)])
        );
        // Bus 3 has no bridge forwarding it
        assert!(!fabric.bus_reachable(3));
        // MMIO inside both bridge windows is forwarded; outside inner bridge is not.
        assert!(fabric.mmio_forwarded(2, 0xe000_1000));
        assert!(!fabric.mmio_forwarded(2, 0xe100_1000));

        // Disable BME on the root port: endpoint must STILL tick, but DMA must be blocked.
        let mut ram = Ram::new(4096);
        fabric
            .strict_function_mut(Bdf::new(0, 1, 0))
            .unwrap()
            .write(0x04, Width::B2, u64::from(CMD_MEM_ENABLE));
        fabric.tick_all(&mut ram);

        let ep = fabric
            .endpoint(ep_bdf)
            .unwrap()
            .as_any()
            .downcast_ref::<DmaProbeEndpoint>()
            .unwrap();
        assert_eq!(ep.ticks, 1);
        assert_eq!(ep.dma_writes_succeeded, 0);
        assert_eq!(ram.read(0x100, Width::B4), 0);

        // Re-enable BME on root port: next tick writes RAM.
        fabric
            .strict_function_mut(Bdf::new(0, 1, 0))
            .unwrap()
            .write(0x04, Width::B2, u64::from(CMD_MEM_ENABLE | CMD_BUS_MASTER));
        fabric.tick_all(&mut ram);
        let ep = fabric
            .endpoint(ep_bdf)
            .unwrap()
            .as_any()
            .downcast_ref::<DmaProbeEndpoint>()
            .unwrap();
        assert_eq!(ep.ticks, 2);
        assert_eq!(ep.dma_writes_succeeded, 1);
        assert_eq!(ram.read(0x100, Width::B4), 0xcafe_babe);
    }

    #[test]
    fn ecam_checks_segment_and_w1c_status_clobber() {
        let mut fabric = PciFabric::for_segment(0);
        fabric.add_ecam(EcamWindow::new(0xb000_0000, 0, 0, 1));
        fabric.add_ecam(EcamWindow::new(0xc000_0000, 1, 0, 1));

        let bdf = Bdf::new(0, 3, 0);
        let dev = fabric.add_function(
            bdf,
            Identity {
                vendor: 0x8086,
                device: 0x15b7,
                class: 0x02_00_00,
                ..Identity::default()
            },
            StrictFunctionConfig {
                sticky_status: 0x8100,
                ..StrictFunctionConfig::default()
            },
        );
        dev.set_initial_command(CMD_MEM_ENABLE | CMD_BUS_MASTER);

        // Segment 0 ECAM hits the function.
        let hit = fabric.ecam_hit(0xb000_0000 + (3 << 15)).unwrap();
        assert_eq!(hit.device.read(hit.offset, Width::B4), 0x15b7_8086);

        // Segment 1 ECAM does not match segment 0 fabric -> all ones.
        let miss = fabric.ecam_hit(0xc000_0000 + (3 << 15)).unwrap();
        assert_eq!(miss.device.read(miss.offset, Width::B4), 0xffff_ffff);

        // 32-bit write to Command clobbering W1C Status records typed PciViolation.
        let cmd_hit = fabric.ecam_hit(0xb000_0000 + (3 << 15) + 0x04).unwrap();
        cmd_hit.device.write(cmd_hit.offset, Width::B4, 0x8100_0002);
        let violations = fabric.take_violations();
        assert_eq!(violations.len(), 1);
        assert!(matches!(
            violations[0],
            EndpointViolation::Pci(PciViolation::W1cStatusClobbered {
                clobbered_bits: 0x8100,
                ..
            })
        ));
    }

    #[test]
    fn reset_endpoints_restores_strict_function_configuration() {
        let mut fabric = PciFabric::new();
        let ecam = 0xb000_0000;
        fabric.set_ecam(EcamWindow::new(ecam, 0, 0, 1));
        let bridge = Bdf::new(0, 0x1c, 0);
        fabric.add_bridge(
            bridge,
            1,
            1,
            0xe800_0000,
            0xefff_ffff,
            StrictFunctionConfig::default(),
        );
        let dev = fabric.add_function(
            Bdf::new(0, 2, 0),
            Identity::intel(0x3e9b, 0, 0x03_00_00, 0),
            StrictFunctionConfig {
                sticky_status: 0x8900,
                ..StrictFunctionConfig::default()
            },
        );
        dev.set_mmio64_bar(0, 0x1_e800_0000, 0x0100_0000, true);
        dev.set_mmio32_bar(2, 0xe000_0000, 0x1_0000);
        dev.set_io_bar(4, 0x3000, 64);
        dev.set_ext_dword(0x100, 0x0001_0001); // AER extended capability header
        dev.set_initial_command(CMD_IO_ENABLE | CMD_MEM_ENABLE | CMD_BUS_MASTER);

        let writes = [
            (0x04, Width::B4, 0x8900_0000), // clear Command and the W1C Status bits
            (0x3c, Width::B1, 11),          // Interrupt Line
            (0x10, Width::B8, 0x2_d000_0000),
            (0x18, Width::B4, 0xd100_0000),
            (0x20, Width::B4, 0x4000),
            (0x100, Width::B4, 0),
            (0x108, Width::B4, 1),
        ];
        let cfg = ecam + (2 << 15);
        let read_config = |fabric: &mut PciFabric| {
            writes.map(|(reg, width, _)| {
                let hit = fabric.ecam_hit(cfg + reg).unwrap();
                hit.device.read(hit.offset, width)
            })
        };
        let initial = read_config(&mut fabric);
        for (reg, width, value) in writes {
            let hit = fabric.ecam_hit(cfg + reg).unwrap();
            hit.device.write(hit.offset, width, value);
        }
        // Firmware also deconfigures the bridge; reset must make bus 1 reachable again.
        fabric
            .endpoint_mut(bridge)
            .unwrap()
            .config_mut()
            .write(0x18, Width::B4, 0);
        fabric.reset_endpoints();
        assert_eq!(read_config(&mut fabric), initial);
        assert!(fabric.mmio_forwarded(1, 0xe800_0000));
        assert!(fabric.io_forwarded(1, 0xc000));
    }

    #[test]
    fn crs_virtual_time_until_ns_and_forever() {
        let clock = Clock::new();
        let mut fabric = PciFabric::with_clock(0, clock.clone());
        let timed_bdf = Bdf::new(0, 4, 0);
        let identity = Identity {
            vendor: 0x1b21,
            device: 0x2142,
            class: 0x0c_03_30,
            ..Identity::default()
        };
        let config = StrictFunctionConfig {
            crs: Crs::UntilNs(50_000_000),
            ..StrictFunctionConfig::default()
        };
        fabric.add_function(timed_bdf, identity, config);
        let stuck_bdf = Bdf::new(0, 5, 0);
        fabric.add_function(
            stuck_bdf,
            Identity {
                vendor: 0x1b21,
                device: 0x2143,
                class: 0x0c_03_30,
                ..Identity::default()
            },
            StrictFunctionConfig {
                crs: Crs::Forever,
                ..StrictFunctionConfig::default()
            },
        );

        assert_eq!(fabric.next_event_ns(), Some(50_000_000));

        // Repeated reads before virtual-time expiry must all return PCI_CRS_ID.
        for _ in 0..5 {
            let dev = fabric.strict_function_mut(timed_bdf).unwrap();
            assert_eq!(dev.read(0x00, Width::B4), u64::from(PCI_CRS_ID));
            assert_eq!(dev.read(0x00, Width::B2), 0x0001);
        }

        // Advancing past 50 ms transitions timed function to real Vendor/Device ID.
        clock.advance(50_000_000);
        assert_eq!(fabric.next_event_ns(), None);
        assert_eq!(
            fabric
                .strict_function_mut(timed_bdf)
                .unwrap()
                .read(0x00, Width::B4),
            0x2142_1b21
        );

        fabric.reset_endpoints();
        let read_id = |fabric: &mut PciFabric| {
            fabric
                .strict_function_mut(timed_bdf)
                .unwrap()
                .read(0, Width::B4)
        };
        assert_eq!(read_id(&mut fabric), u64::from(PCI_CRS_ID));
        assert_eq!(fabric.next_event_ns(), Some(100_000_000));
        clock.advance(49_999_999);
        assert_eq!(read_id(&mut fabric), u64::from(PCI_CRS_ID));
        clock.advance(1);
        assert_eq!(read_id(&mut fabric), 0x2142_1b21);
        assert_eq!(fabric.next_event_ns(), None);

        // Starting a new function after power-on also gets a full window.
        fabric.add_function(timed_bdf, identity, config);
        assert_eq!(read_id(&mut fabric), u64::from(PCI_CRS_ID));
        assert_eq!(fabric.next_event_ns(), Some(150_000_000));

        // Crs::Forever still returns PCI_CRS_ID.
        assert_eq!(
            fabric
                .strict_function_mut(stuck_bdf)
                .unwrap()
                .read(0x00, Width::B4),
            u64::from(PCI_CRS_ID)
        );
    }

    #[test]
    fn invalid_command_all_ones_bars_and_broken_bar5_trap() {
        let mut fabric = PciFabric::new();
        let bdf = Bdf::new(0, 5, 0);
        fabric.add_function(
            bdf,
            Identity {
                vendor: 0x10de,
                device: 0x0001,
                class: 0x02_00_00,
                ..Identity::default()
            },
            StrictFunctionConfig {
                all_ones_bars: 0b00_0011,
                invalid_command: true,
                broken_bar5_64bit: true,
                forbid_bar_writes: true,
                quiesce_policy: QuiescePolicy::Ignore,
                ..StrictFunctionConfig::default()
            },
        );

        let dev = fabric.strict_function_mut(bdf).unwrap();
        assert_eq!(dev.read(0x04, Width::B2), 0xffff);
        assert_eq!(dev.read(0x10, Width::B4), 0xffff_ffff);
        assert_eq!(dev.read(0x14, Width::B4), 0xffff_ffff);
        assert_eq!(dev.read(0x24, Width::B4), 0x0000_0004);
        assert_eq!(dev.read(0x28, Width::B4), 0xdead_bee0);
        dev.write(0x04, Width::B2, 0xfffb);
        dev.write(0x18, Width::B4, u64::from(u32::MAX));

        let violations = fabric.take_violations();
        assert_eq!(violations.len(), 3);
        assert!(matches!(
            violations[0],
            EndpointViolation::Pci(PciViolation::CardbusCisReadAsBar { bdf: b }) if b == bdf
        ));
        assert!(matches!(
            violations[1],
            EndpointViolation::Pci(PciViolation::InvalidCommandWrite { bdf: b, value: 0xfffb, .. }) if b == bdf
        ));
        assert!(matches!(
            violations[2],
            EndpointViolation::Pci(PciViolation::BarSizingWrite { bdf: b, bar_index: 2, .. }) if b == bdf
        ));
    }

    #[test]
    fn quiesce_audit_enforces_bme_clear_and_display_preservation() {
        let mut fabric = PciFabric::new();
        let disp_bdf = Bdf::new(0, 2, 0);
        let disp = fabric.add_function(
            disp_bdf,
            Identity {
                vendor: 0x8086,
                device: 0x3e9b,
                class: 0x03_00_00,
                ..Identity::default()
            },
            StrictFunctionConfig {
                quiesce_policy: QuiescePolicy::MustKeepDisplayEnabled,
                ..StrictFunctionConfig::default()
            },
        );
        disp.set_initial_command(CMD_IO_ENABLE | CMD_MEM_ENABLE | CMD_BUS_MASTER);

        let hidden_bdf = Bdf::new(0, 9, 3);
        let hidden = fabric.add_function(
            hidden_bdf,
            Identity {
                vendor: 0x8086,
                device: 0x9999,
                class: 0x02_00_00,
                ..Identity::default()
            },
            StrictFunctionConfig {
                quiesce_policy: QuiescePolicy::MustDisableBme,
                ..StrictFunctionConfig::default()
            },
        );
        hidden.set_initial_command(CMD_MEM_ENABLE | CMD_BUS_MASTER);

        assert!(!fabric.check_quiesced().is_empty());

        fabric.strict_function_mut(hidden_bdf).unwrap().write(
            0x04,
            Width::B2,
            u64::from(CMD_MEM_ENABLE),
        );
        assert!(fabric.check_quiesced().is_empty());

        fabric.strict_function_mut(disp_bdf).unwrap().write(
            0x04,
            Width::B2,
            u64::from(CMD_IO_ENABLE | CMD_MEM_ENABLE),
        );
        assert!(matches!(
            fabric.check_quiesced().as_slice(),
            [QuiesceIssue::DisplayLostBme { bdf, .. }] if *bdf == disp_bdf
        ));
    }
}
