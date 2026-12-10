//! Strict hardware and protocol violations for DesignWare I2C and I2C slaves.

use std::any::Any;
use std::fmt;

use femu_bus::DeviceViolation;

/// Any hardware or protocol contract violation caught during I2C emulation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum I2cViolation {
    /// DesignWare I2C configuration register written while `IC_ENABLE_STATUS.IC_EN == 1`.
    ConfigWhileEnabled {
        reg: &'static str,
        offset: u64,
        value: u32,
    },
    /// `IC_DATA_CMD` written while `IC_ENABLE_STATUS.IC_EN == 0`.
    DataCmdWhileDisabled { value: u32 },
    /// `IC_DATA_CMD` written when TX FIFO is full (`IC_STATUS.TFNF == 0`).
    TxFifoOverflow { value: u32 },
    /// `IC_DATA_CMD` read when RX FIFO is empty (`IC_STATUS.RFNE == 0`).
    RxFifoUnderflow,
    /// `IC_DATA_CMD` written while `TX_ABRT` is still pending (not cleared via `IC_CLR_TX_ABRT`).
    DataCmdWhileTxAbortPending { value: u32 },
    /// Shared-bus speed mismatch: controller programmed with a different speed than configured.
    SpeedMismatch { expected_hz: u32, actual_hz: u32 },
}

impl DeviceViolation for I2cViolation {
    fn as_any(&self) -> &dyn Any {
        self
    }
}

impl fmt::Display for I2cViolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ConfigWhileEnabled { reg, offset, value } => write!(
                f,
                "DesignWare I2C write to {reg} ({offset:#x}) = {value:#x} while IC_ENABLE_STATUS.IC_EN == 1"
            ),
            Self::DataCmdWhileDisabled { value } => write!(
                f,
                "DesignWare I2C IC_DATA_CMD write {value:#x} while IC_ENABLE_STATUS.IC_EN == 0"
            ),
            Self::TxFifoOverflow { value } => {
                write!(f, "DesignWare I2C TX FIFO overflow on write {value:#x}")
            }
            Self::RxFifoUnderflow => {
                write!(f, "DesignWare I2C RX FIFO underflow on IC_DATA_CMD read")
            }
            Self::DataCmdWhileTxAbortPending { value } => write!(
                f,
                "DesignWare I2C IC_DATA_CMD write {value:#x} while TX_ABRT is pending (clear IC_CLR_TX_ABRT first)"
            ),
            Self::SpeedMismatch {
                expected_hz,
                actual_hz,
            } => write!(
                f,
                "DesignWare I2C shared-bus speed mismatch: expected {expected_hz} Hz, programmed {actual_hz} Hz"
            ),
        }
    }
}
