//! Unified USB host-controller and bus specification violations.

use std::fmt;

use femu_bus::{DmaViolation, Width};

/// Any USB hardware or protocol contract violation caught during emulation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Violation {
    Dma(DmaViolation),
    /// A write to part of a register that has to be written whole. The model
    /// ignores it.
    PartialRegisterWrite {
        register: &'static str,
        offset: u64,
        width: Width,
    },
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
    /// EHCI 1.0 §2.3.1: HCRESET must not be asserted while USBCMD.RS == 1.
    EhciHcresetWhileRunning,
    /// EHCI 1.0 §4.8: Async Schedule must be a circular QH ring (T=1 is illegal).
    EhciAsyncNotCircular {
        qh_addr: u64,
    },
    /// EHCI split-transaction QH Hub Addr / Port Number does not match the actual HS hub.
    EhciSplitWrongHubOrPort {
        qh_addr: u64,
        dev_addr: u8,
        expected_hub: u8,
        expected_port: u8,
        actual_hub: u8,
        actual_port: u8,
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
    /// xHCI LS/FS device behind HS hub has wrong TT Hub Slot ID or TT Port Number.
    XhciSplitWrongTt {
        slot_id: u8,
        expected_slot: u8,
        expected_port: u8,
        actual_slot: u8,
        actual_port: u8,
    },
    /// xHCI Address Device EP0 Max Packet Size is invalid for the device speed.
    XhciWrongEp0Mps {
        slot_id: u8,
        expected: u16,
        actual: u16,
    },
    /// xHCI endpoint command issued in an illegal endpoint state.
    XhciInvalidEndpointState {
        slot_id: u8,
        dci: u8,
        cmd: &'static str,
        halted: bool,
    },
    /// xHCI event ring wrapped onto unread events because ERDP was never advanced.
    XhciEventRingFull {
        enqueue: u32,
        erdp: u64,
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
    /// xHCI started (`USBCMD.RS=1`) with `MaxScratchpadBufs > 0` but missing/unaligned `DCBAA[0]` scratchpad array.
    XhciMissingScratchpad {
        expected: u16,
        array_ptr: u64,
    },
    /// xHCI started (USBCMD.RS=1) while USBLEGSUP BIOS_OWNED semaphore was still set.
    XhciBiosOwnedActive,
    /// The host sent or asked for a packet with the wrong DATA0/DATA1. One side
    /// then takes it for a retry and drops it.
    DataToggleMismatch {
        address: u8,
        endpoint: u8,
        expected: bool,
    },
    /// An OHCI ED became another endpoint in the frame that it was used in. The
    /// controller may hold it until the next frame (OHCI 1.0a, 5.2.7.1.2).
    OhciLiveEdReused {
        ed_addr: u32,
        old: u32,
        new: u32,
    },
    /// OHCI TD has Buffer End < Current Buffer Pointer on the same 4 KiB page.
    OhciMalformedTd {
        td_addr: u64,
        cbp: u32,
        be: u32,
    },
}

impl fmt::Display for Violation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Dma(v) => write!(f, "{v}"),
            Self::PartialRegisterWrite {
                register,
                offset,
                width,
            } => write!(
                f,
                "{}-byte write at {offset:#x} covers only part of {register}, which has to be written whole",
                width.bytes()
            ),
            Self::AddressZeroCollision { count } => {
                write!(
                    f,
                    "USB address 0 collision: {count} enabled devices at address 0"
                )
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
            Self::EhciHcresetWhileRunning => {
                write!(
                    f,
                    "EHCI HCRESET written while USBCMD.RS == 1 (EHCI 1.0 §2.3.1)"
                )
            }
            Self::EhciAsyncNotCircular { qh_addr } => {
                write!(
                    f,
                    "EHCI async QH {qh_addr:#x} has T=1 horizontal link (EHCI 1.0 §4.8)"
                )
            }
            Self::EhciSplitWrongHubOrPort {
                qh_addr,
                dev_addr,
                expected_hub,
                expected_port,
                actual_hub,
                actual_port,
            } => write!(
                f,
                "EHCI split QH {qh_addr:#x} for dev {dev_addr}: expected hub={expected_hub} port={expected_port}, got hub={actual_hub} port={actual_port}"
            ),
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
            Self::XhciSplitWrongTt {
                slot_id,
                expected_slot,
                expected_port,
                actual_slot,
                actual_port,
            } => write!(
                f,
                "xHCI slot {slot_id} wrong TT: expected slot={expected_slot} port={expected_port}, got slot={actual_slot} port={actual_port}"
            ),
            Self::XhciWrongEp0Mps {
                slot_id,
                expected,
                actual,
            } => write!(
                f,
                "xHCI slot {slot_id} invalid EP0 MPS: expected {expected}, got {actual}"
            ),
            Self::XhciInvalidEndpointState {
                slot_id,
                dci,
                cmd,
                halted,
            } => write!(
                f,
                "xHCI {cmd} on slot {slot_id} dci {dci} in invalid state (halted={halted})"
            ),
            Self::XhciEventRingFull { enqueue, erdp } => write!(
                f,
                "xHCI event ring wrapped onto unread ERDP {erdp:#x} at enqueue {enqueue}"
            ),
            Self::XhciDoorbellWhileHalted { slot_id, target } => write!(
                f,
                "xHCI doorbell({slot_id}, {target}) rung while USBCMD.RS == 0"
            ),
            Self::XhciUnknownCommandTrb { trb_type } => {
                write!(f, "xHCI unknown command TRB type {trb_type}")
            }
            Self::XhciMissingScratchpad {
                expected,
                array_ptr,
            } => write!(
                f,
                "xHCI started with MaxScratchpadBufs={expected} but invalid DCBAA[0] scratchpad array {array_ptr:#x}"
            ),
            Self::XhciBiosOwnedActive => write!(
                f,
                "xHCI started (USBCMD.RS=1) while USBLEGSUP BIOS_OWNED semaphore was still set"
            ),
            Self::DataToggleMismatch {
                address,
                endpoint,
                expected,
            } => write!(
                f,
                "USB device {address} endpoint {endpoint:#04x}: host is at DATA{}, device at DATA{}",
                u8::from(!expected),
                u8::from(*expected)
            ),
            Self::OhciLiveEdReused { ed_addr, old, new } => write!(
                f,
                "OHCI ED {ed_addr:#x} reused ({old:#010x} -> {new:#010x}) in the same frame"
            ),
            Self::OhciMalformedTd { td_addr, cbp, be } => write!(
                f,
                "OHCI malformed TD {td_addr:#x}: BE ({be:#x}) < CBP ({cbp:#x}) on same page"
            ),
        }
    }
}

impl femu_pci::DeviceViolation for Violation {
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
