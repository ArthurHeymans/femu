//! Unified USB host-controller and bus specification violations.

use std::fmt;

use femu_bus::DmaViolation;

/// Any USB hardware or protocol contract violation caught during emulation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Violation {
    Dma(DmaViolation),
    /// Two or more enabled devices on the same controller bus are simultaneously at address 0.
    AddressZeroCollision {
        count: usize,
    },
    /// EHCI 1.0 §3.6.2: S-Mask must be 0 for Queue Heads in the Async Schedule.
    EhciAsyncNonZeroSMask {
        qh_addr: u64,
        s_mask: u8,
    },
    /// EHCI 1.0 §3.6.2: Split-transaction Async QH missing Hub Addr or Port Number.
    EhciAsyncSplitMissingHub {
        qh_addr: u64,
        hub_addr: u8,
        port_num: u8,
    },
    /// EHCI 1.0 §3.6.2: RL (NAK Count Reload) must be 0 in the Periodic Schedule.
    EhciPeriodicNonZeroRl {
        qh_addr: u64,
        rl: u8,
    },
    /// EHCI 1.0 §3.6.2: Periodic QH must have a non-zero S-Mask.
    EhciPeriodicZeroSMask {
        qh_addr: u64,
    },
    /// EHCI 1.0 §3.6.2: Split-transaction Periodic QH missing C-Mask, Hub Addr, or Port.
    EhciPeriodicSplitInvalid {
        qh_addr: u64,
        c_mask: u8,
        hub_addr: u8,
        port_num: u8,
    },
    /// EHCI port reset attempted while PP=0 on a PPC=1 controller.
    EhciResetUnpoweredPort {
        port: u8,
    },
    /// xHCI PORTSC write set PED=1 alongside W1C change bits (disables port on silicon).
    XhciPortscPedClobber {
        port: u8,
        value: u32,
    },
    /// xHCI hub slot configured without Hub=1 and NumberOfPorts > 0.
    XhciHubSlotContextInvalid {
        slot_id: u8,
        hub_flag: bool,
        num_ports: u8,
    },
    /// xHCI LS/FS device behind HS hub missing TT Hub Slot ID or TT Port Number.
    XhciSplitDeviceMissingTt {
        slot_id: u8,
        tt_hub_slot_id: u8,
        tt_port_num: u8,
    },
    /// xHCI doorbell rung while USBCMD.RS == 0.
    XhciDoorbellWhileHalted {
        slot_id: u8,
        target: u8,
    },
    /// xHCI unknown or unsupported command TRB type.
    XhciUnknownCommandTrb {
        trb_type: u32,
    },
}

impl fmt::Display for Violation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Dma(v) => write!(f, "{v}"),
            Self::AddressZeroCollision { count } => {
                write!(f, "USB address 0 collision: {count} enabled devices at address 0")
            }
            Self::EhciAsyncNonZeroSMask { qh_addr, s_mask } => write!(
                f,
                "EHCI async QH {qh_addr:#x} has non-zero S-Mask {s_mask:#x} (EHCI 1.0 §3.6.2)"
            ),
            Self::EhciAsyncSplitMissingHub {
                qh_addr,
                hub_addr,
                port_num,
            } => write!(
                f,
                "EHCI async split QH {qh_addr:#x} missing hub/port (hub={hub_addr}, port={port_num})"
            ),
            Self::EhciPeriodicNonZeroRl { qh_addr, rl } => write!(
                f,
                "EHCI periodic QH {qh_addr:#x} has non-zero RL={rl} (EHCI 1.0 §3.6.2)"
            ),
            Self::EhciPeriodicZeroSMask { qh_addr } => write!(
                f,
                "EHCI periodic QH {qh_addr:#x} has S-Mask=0 (EHCI 1.0 §3.6.2)"
            ),
            Self::EhciPeriodicSplitInvalid {
                qh_addr,
                c_mask,
                hub_addr,
                port_num,
            } => write!(
                f,
                "EHCI periodic split QH {qh_addr:#x} invalid (c_mask={c_mask:#x}, hub={hub_addr}, port={port_num})"
            ),
            Self::EhciResetUnpoweredPort { port } => {
                write!(f, "EHCI port {port} reset attempted while PP=0 (PPC=1)")
            }
            Self::XhciPortscPedClobber { port, value } => write!(
                f,
                "xHCI PORTSC[{port}] write {value:#x} sets PED=1 while clearing change bits"
            ),
            Self::XhciHubSlotContextInvalid {
                slot_id,
                hub_flag,
                num_ports,
            } => write!(
                f,
                "xHCI hub slot {slot_id} configured with hub={hub_flag}, num_ports={num_ports}"
            ),
            Self::XhciSplitDeviceMissingTt {
                slot_id,
                tt_hub_slot_id,
                tt_port_num,
            } => write!(
                f,
                "xHCI LS/FS slot {slot_id} behind HS hub missing TT (tt_slot={tt_hub_slot_id}, tt_port={tt_port_num})"
            ),
            Self::XhciDoorbellWhileHalted { slot_id, target } => write!(
                f,
                "xHCI doorbell({slot_id}, {target}) rung while USBCMD.RS == 0"
            ),
            Self::XhciUnknownCommandTrb { trb_type } => {
                write!(f, "xHCI unknown command TRB type {trb_type}")
            }
        }
    }
}
