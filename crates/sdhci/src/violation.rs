//! Protocol and DMA contract violations recorded by the strict SDHCI model.

use std::any::Any;
use std::fmt;

use femu_bus::{DeviceViolation, DmaViolation};

/// A hardware or protocol contract violation observed on an SDHCI controller.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Violation {
    /// Command issued while `PRESENT_STATE.CMD_INHIBIT` was set.
    CommandWhileCmdInhibit { cmd: u8 },
    /// Data command (or R1b) issued while `PRESENT_STATE.DAT_INHIBIT` was set.
    CommandWhileDatInhibit { cmd: u8 },
    /// Command issued while SD bus power (`POWER_CONTROL.BUS_POWER`) was off.
    CommandWithoutBusPower { cmd: u8 },
    /// Command issued while SD clock (`CLOCK_CONTROL.SD_CLK_EN`) was disabled or unstable.
    CommandWithoutSdClock { cmd: u8 },
    /// `CLOCK_CONTROL.SD_CLK_EN` enabled before `INTERNAL_CLK_STABLE` became 1.
    SdClockEnabledBeforeStable,
    /// `POWER_CONTROL` selected a bus voltage not advertised in `CAPABILITIES`.
    UnsupportedBusVoltage { voltage_field: u8 },
    /// SDHCI v2.0 divider value in `CLOCK_CONTROL` is not zero or a power of two.
    InvalidV2ClockDivider { raw_div: u8 },
    /// DMA transfer requested when controller does not support the selected DMA mode.
    UnsupportedDmaMode { dma_select: u8 },
    /// SDMA transfer attempted without PCI Bus Master Enable (for PCI controllers).
    DmaWithoutBusMaster { cmd: u8 },
    /// Invalid or malformed ADMA2 descriptor.
    InvalidAdma2Descriptor { addr: u64, attr: u16 },
    /// PIO buffer port accessed when no PIO transfer was ready.
    UnexpectedBufferPortAccess { write: bool },
    /// Card received a command invalid in its current state.
    InvalidCardState { cmd: u8, state: &'static str },
    /// Underlying `DmaBus` contract violation (alignment, 32-bit limit, OOB, post-handoff).
    Dma(DmaViolation),
}

impl DeviceViolation for Violation {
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

impl From<DmaViolation> for Violation {
    fn from(v: DmaViolation) -> Self {
        Self::Dma(v)
    }
}

impl fmt::Display for Violation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::CommandWhileCmdInhibit { cmd } => {
                write!(f, "CMD{cmd} issued while PRESENT_STATE.CMD_INHIBIT is set")
            }
            Self::CommandWhileDatInhibit { cmd } => {
                write!(f, "CMD{cmd} issued while PRESENT_STATE.DAT_INHIBIT is set")
            }
            Self::CommandWithoutBusPower { cmd } => {
                write!(f, "CMD{cmd} issued with POWER_CONTROL.BUS_POWER=0")
            }
            Self::CommandWithoutSdClock { cmd } => {
                write!(f, "CMD{cmd} issued with SD clock disabled or unstable")
            }
            Self::SdClockEnabledBeforeStable => {
                write!(
                    f,
                    "CLOCK_CONTROL.SD_CLK_EN set before INTERNAL_CLK_STABLE=1"
                )
            }
            Self::UnsupportedBusVoltage { voltage_field } => {
                write!(
                    f,
                    "POWER_CONTROL selected unsupported bus voltage field {voltage_field:#x}"
                )
            }
            Self::InvalidV2ClockDivider { raw_div } => {
                write!(
                    f,
                    "SDHCI v2.0 clock divider {raw_div:#x} is not zero or a power of two"
                )
            }
            Self::UnsupportedDmaMode { dma_select } => {
                write!(f, "HOST_CONTROL selected unsupported DMA mode {dma_select}")
            }
            Self::DmaWithoutBusMaster { cmd } => {
                write!(f, "DMA transfer on CMD{cmd} with PCI Command.BME=0")
            }
            Self::InvalidAdma2Descriptor { addr, attr } => {
                write!(
                    f,
                    "invalid ADMA2 descriptor at {addr:#x} (attr={attr:#06x})"
                )
            }
            Self::UnexpectedBufferPortAccess { write } => {
                write!(
                    f,
                    "BUFFER_DATA {} when no PIO block is ready",
                    if *write { "write" } else { "read" }
                )
            }
            Self::InvalidCardState { cmd, state } => {
                write!(f, "CMD{cmd} invalid in card state {state}")
            }
            Self::Dma(v) => write!(f, "{v}"),
        }
    }
}
