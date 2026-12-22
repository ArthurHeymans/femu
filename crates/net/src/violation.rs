//! Hardware protocol violations detected by the Intel GbE model.

use std::fmt;

use femu_bus::{DeviceViolation, DmaViolation};

/// Strict hardware/protocol violation recorded by [`crate::IntelGbE`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum NetViolation {
    /// Underlying DMA bus violation (BME off, unmapped/quiesced DMA, etc.).
    Dma(DmaViolation),
    NoEeprom,
    UnsupportedRxFormat(u32),
    /// SPT transmitted without the data corruption and request limit workarounds.
    SptTxErrata {
        iosfpc: u32,
        tarc: u32,
    },
    /// I219 reset with a retained descriptor cache requires PCI reset to recover.
    ResetWithRetainedDescriptors,
    /// PHY MDIC or MAC reset performed on ICH/PCH/SPT without holding `EXTCNF_CTRL.SWFLAG`.
    MissingSwFlag {
        operation: &'static str,
    },
    /// Software cleared `EXTCNF_CTRL.SWFLAG` without holding it.
    SpuriousSwFlagRelease,
    /// MDIO access targeted an invalid PHY address for this controller/register.
    WrongPhyAddress {
        phy_addr: u8,
        reg: u8,
    },
    /// `CTRL.PHY_RST` asserted while `FWSM.RSPCIPHY` is 0 (blocked by ME/AMT).
    PhyResetBlockedByMe,
    /// Descriptor ring base address is not 16-byte aligned.
    UnalignedRingBase {
        engine: &'static str,
        base: u64,
    },
    /// Descriptor ring length is zero or not a multiple of 128 bytes.
    InvalidRingLength {
        engine: &'static str,
        len: u32,
    },
    /// Ring head or tail index is outside the configured descriptor count.
    InvalidRingIndex {
        engine: &'static str,
        which: &'static str,
        index: u32,
        entries: u32,
    },
    /// TX descriptor requested unsupported hardware offload / segmentation or unknown DTYP.
    UnsupportedTxOffload {
        dtyp: u8,
        flags: u8,
    },
    /// TX packet exceeded maximum frame length or failed buffer DMA.
    MalformedTxFrame {
        reason: &'static str,
    },
    /// Flash cycle started while a previous flash cycle was still in progress.
    FlashBusyCollision,
    /// Flash read/write/erase offset exceeded the GbE region limit.
    FlashOutOfRange {
        offset: u32,
        limit: u32,
    },
}

impl fmt::Display for NetViolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::SptTxErrata { iosfpc, tarc } => write!(
                f,
                "SPT TX at risk of corruption or hang: IOSFPC={iosfpc:#x}, TARC0={tarc:#x}"
            ),
            Self::ResetWithRetainedDescriptors => {
                write!(f, "I219 reset with FLUSH_DESC_REQUIRED set")
            }
            Self::NoEeprom => write!(f, "EERD requested on flashless controller"),
            Self::UnsupportedRxFormat(v) => write!(f, "unsupported igb SRRCTL {v:#x}"),
            Self::Dma(v) => write!(f, "DMA violation: {v}"),
            Self::MissingSwFlag { operation } => {
                write!(f, "{operation} performed without EXTCNF_CTRL.SWFLAG")
            }
            Self::SpuriousSwFlagRelease => {
                write!(f, "EXTCNF_CTRL.SWFLAG cleared while not held by software")
            }
            Self::WrongPhyAddress { phy_addr, reg } => {
                write!(f, "invalid MDIO PHY address {phy_addr} for reg {reg}")
            }
            Self::PhyResetBlockedByMe => {
                write!(f, "CTRL.PHY_RST asserted while FWSM.RSPCIPHY=0")
            }
            Self::UnalignedRingBase { engine, base } => {
                write!(f, "{engine} ring base {base:#x} is not 16-byte aligned")
            }
            Self::InvalidRingLength { engine, len } => {
                write!(f, "{engine} ring length {len:#x} is invalid")
            }
            Self::InvalidRingIndex {
                engine,
                which,
                index,
                entries,
            } => write!(
                f,
                "{engine} ring {which} {index} out of range (entries={entries})"
            ),
            Self::UnsupportedTxOffload { dtyp, flags } => {
                write!(
                    f,
                    "unsupported TX offload/descriptor (dtyp={dtyp:#x}, flags={flags:#x})"
                )
            }
            Self::MalformedTxFrame { reason } => {
                write!(f, "malformed TX frame: {reason}")
            }
            Self::FlashBusyCollision => write!(f, "GbE flash cycle started while SCIP=1"),
            Self::FlashOutOfRange { offset, limit } => {
                write!(
                    f,
                    "GbE flash access at {offset:#x} exceeds region limit {limit:#x}"
                )
            }
        }
    }
}

impl DeviceViolation for NetViolation {
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn dma(&self) -> Option<&DmaViolation> {
        match self {
            Self::Dma(violation) => Some(violation),
            _ => None,
        }
    }
}
