//! Strict AHCI host-controller and protocol contract violations.

use std::any::Any;
use std::fmt;

use femu_bus::{DmaViolation, LoanViolation};
use femu_pci::DeviceViolation;

/// Any AHCI hardware, PCI, or protocol contract violation caught during emulation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AhciViolation {
    Dma(DmaViolation),
    /// Driver accessed a decoy BAR (BAR0..BAR4) instead of BAR5 (ABAR).
    WrongBarAccess {
        bar: u8,
        offset: u64,
        write: bool,
    },
    /// Driver attempted HBA reset or port start while BOHC.BOS (BIOS Owned) was still set.
    BiosOwnedActive,
    /// Driver accessed a port register while GHC.AE == 0 on a CAP.SAM == 0 controller.
    PortAccessWithoutAhciEnable {
        port: u8,
        offset: u64,
        write: bool,
    },
    /// Driver wrote to an unimplemented port (bit not set in HBA.PI).
    UnimplementedPortAccess {
        port: u8,
        offset: u64,
        write: bool,
    },
    /// AHCI 1.3.1 §10.1.2: PxCLB/PxCLBU written while PxCMD.ST or PxCMD.CR is set.
    ClbWriteWhileRunning {
        port: u8,
    },
    /// AHCI 1.3.1 §10.1.2: PxFB/PxFBU written while PxCMD.FRE or PxCMD.FR is set.
    FbWriteWhileRunning {
        port: u8,
    },
    /// AHCI 1.3.1 §10.3.1: PxCMD.ST set to 1 while PxCMD.FRE is 0.
    StartWithoutFre {
        port: u8,
    },
    /// AHCI 1.3.1 §10.3.1: PxCMD.ST set to 1 while PxCMD.CR is still 1.
    StartWhileCrActive {
        port: u8,
    },
    /// AHCI 1.3.1 §10.3.1: PxCMD.ST set to 1 while PxTFD.BSY or PxTFD.DRQ is set.
    StartWhileDeviceBusy {
        port: u8,
        tfd: u32,
    },
    /// AHCI 1.3.1 §10.3.2: PxCMD.FRE cleared while PxCMD.ST or PxCMD.CR is set.
    ClearFreWhileRunning {
        port: u8,
    },
    /// PxCI written with non-zero bits while PxCMD.ST is 0.
    CommandIssuedWhileStopped {
        port: u8,
        ci: u32,
    },
    /// Malformed command header, FIS, or PRDT entry.
    InvalidCommand {
        port: u8,
        slot: u8,
        reason: &'static str,
    },
    /// Software touched memory of a command that was still running.
    CommandMemoryInUse {
        port: u8,
        slot: u8,
        access: LoanViolation,
    },
}

impl fmt::Display for AhciViolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Dma(ref v) => write!(f, "{v}"),
            Self::WrongBarAccess { bar, offset, write } => write!(
                f,
                "AHCI decoy BAR{bar} {} at offset {offset:#x} (ABAR is BAR5)",
                if write { "write" } else { "read" }
            ),
            Self::BiosOwnedActive => write!(
                f,
                "AHCI operation attempted while BOHC.BOS (BIOS Owned Semaphore) is still set"
            ),
            Self::PortAccessWithoutAhciEnable {
                port,
                offset,
                write,
            } => write!(
                f,
                "AHCI port {port} {} at {offset:#x} while GHC.AE == 0",
                if write { "write" } else { "read" }
            ),
            Self::UnimplementedPortAccess {
                port,
                offset,
                write,
            } => write!(
                f,
                "AHCI unimplemented port {port} {} at {offset:#x}",
                if write { "write" } else { "read" }
            ),
            Self::ClbWriteWhileRunning { port } => write!(
                f,
                "AHCI port {port}: PxCLB/PxCLBU written while ST or CR is active (AHCI §10.1.2)"
            ),
            Self::FbWriteWhileRunning { port } => write!(
                f,
                "AHCI port {port}: PxFB/PxFBU written while FRE or FR is active (AHCI §10.1.2)"
            ),
            Self::StartWithoutFre { port } => write!(
                f,
                "AHCI port {port}: PxCMD.ST set while PxCMD.FRE == 0 (AHCI §10.3.1)"
            ),
            Self::StartWhileCrActive { port } => write!(
                f,
                "AHCI port {port}: PxCMD.ST set while PxCMD.CR == 1 (AHCI §10.3.1)"
            ),
            Self::StartWhileDeviceBusy { port, tfd } => write!(
                f,
                "AHCI port {port}: PxCMD.ST set while BSY/DRQ active (PxTFD={tfd:#x}, AHCI §10.3.1)"
            ),
            Self::ClearFreWhileRunning { port } => write!(
                f,
                "AHCI port {port}: PxCMD.FRE cleared while ST or CR is active (AHCI §10.3.2)"
            ),
            Self::CommandIssuedWhileStopped { port, ci } => write!(
                f,
                "AHCI port {port}: PxCI written ({ci:#x}) while PxCMD.ST == 0"
            ),
            Self::InvalidCommand { port, slot, reason } => {
                write!(f, "AHCI port {port} slot {slot}: invalid command: {reason}")
            }
            Self::CommandMemoryInUse {
                port,
                slot,
                ref access,
            } => write!(f, "AHCI port {port} slot {slot}: {access}"),
        }
    }
}

impl DeviceViolation for AhciViolation {
    fn as_any(&self) -> &dyn Any {
        self
    }

    fn dma(&self) -> Option<&DmaViolation> {
        match self {
            Self::Dma(violation) => Some(violation),
            _ => None,
        }
    }
}
