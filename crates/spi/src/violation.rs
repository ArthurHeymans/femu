//! Strict SPI flash controller and layout contract violations.

use std::any::Any;
use std::fmt;

use femu_bus::DeviceViolation;

/// Any SPI flash controller or layout violation caught during emulation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SpiViolation {
    /// Erase issued at an address or length not aligned to the active erase granularity.
    UnalignedErase {
        addr: u32,
        size: u32,
        granularity: u32,
    },
    /// NOR flash program attempted to flip a 0-bit back to 1 without erasing the sector first.
    ProgramWithoutErase { addr: u32, old: u8, new: u8 },
    /// Read or write overlapped an active Intel Protected Range (`PR0..PR4` / `FPR0..FPR4`).
    ProtectedRangeAccess {
        range_index: usize,
        addr: u32,
        write: bool,
    },
    /// Write or erase attempted while hardware write protection (`BIOS_CNTL` / `SMM_BWP` / ROM Armor) blocked it.
    WriteWhileProtected { addr: u32, reason: &'static str },
    /// Software-sequencing cycle triggered while software sequencing is locked (`FLOCKDN` / `DLOCK.SSEQ_LOCKDN`).
    SoftwareSeqWhileLocked { opcode: u8 },
    /// AMD SPI100 FIFO transfer exceeded the 71-byte hardware FIFO capacity (`tx + rx > 71`).
    AmdFifoOverflow { tx: usize, rx: usize, limit: usize },
    /// Program or erase issued without setting `WREN` (0x06) first.
    WriteWithoutWren { opcode: u8, addr: u32 },
    /// Command sent while a program or erase was running. The chip ignores
    /// all but reads of its status.
    CommandWhileBusy { opcode: u8 },
    /// A page program went on past the end of its 256-byte page. The rest of
    /// the data lands at the start of the page.
    ProgramCrossesPage { addr: u32, len: usize },
    /// CPU attempted a direct MMIO write to the read-only SPI flash memory-mapped window.
    AliasedMmapWrite { addr: u64 },
    /// Firmware write/erase violated a protected flash range.
    SlotBoundsViolation { range: String, addr: u32, len: u32 },
}

impl DeviceViolation for SpiViolation {
    fn as_any(&self) -> &dyn Any {
        self
    }
}

impl fmt::Display for SpiViolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::UnalignedErase {
                addr,
                size,
                granularity,
            } => write!(
                f,
                "unaligned SPI erase: addr={addr:#x} size={size:#x} granularity={granularity:#x}"
            ),
            Self::ProgramWithoutErase { addr, old, new } => write!(
                f,
                "SPI NOR program without erase at {addr:#x}: old={old:#04x} new={new:#04x} (cannot set 0->1)"
            ),
            Self::ProtectedRangeAccess {
                range_index,
                addr,
                write,
            } => write!(
                f,
                "SPI PR{range_index} {} blocked at {addr:#x}",
                if *write { "write/erase" } else { "read" }
            ),
            Self::WriteWhileProtected { addr, reason } => {
                write!(f, "SPI write/erase at {addr:#x} while protected ({reason})")
            }
            Self::SoftwareSeqWhileLocked { opcode } => {
                write!(
                    f,
                    "Intel SPI software-sequencing opcode {opcode:#04x} while locked"
                )
            }
            Self::AmdFifoOverflow { tx, rx, limit } => {
                write!(f, "AMD SPI100 FIFO overflow: tx={tx} rx={rx} limit={limit}")
            }
            Self::WriteWithoutWren { opcode, addr } => {
                write!(f, "SPI opcode {opcode:#04x} at {addr:#x} without WREN")
            }
            Self::CommandWhileBusy { opcode } => write!(
                f,
                "SPI opcode {opcode:#04x} while the flash is busy with a program or erase"
            ),
            Self::ProgramCrossesPage { addr, len } => write!(
                f,
                "SPI program of {len} bytes at {addr:#x} wraps inside its 256-byte page"
            ),
            Self::AliasedMmapWrite { addr } => {
                write!(f, "write to read-only SPI mmap window at {addr:#x}")
            }
            Self::SlotBoundsViolation { range, addr, len } => write!(
                f,
                "protected flash range '{range}' bounds violation: addr={addr:#x} len={len:#x}"
            ),
        }
    }
}
