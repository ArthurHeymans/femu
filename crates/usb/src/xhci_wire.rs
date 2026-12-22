//! Typed xHCI 1.1 wire layouts: TRBs, Slot/Endpoint Contexts, and DCI offsets.

use femu_bus::Reg;
use tock_registers::register_bitfields;
use zerocopy::little_endian::{U32, U64};
use zerocopy::{FromBytes, FromZeros, Immutable, IntoBytes, KnownLayout};

// TRB type IDs (xHCI §6.4.6).
pub(crate) const TRB_NORMAL: u32 = 1;
pub(crate) const TRB_SETUP: u32 = 2;
pub(crate) const TRB_DATA: u32 = 3;
pub(crate) const TRB_STATUS: u32 = 4;
pub(crate) const TRB_LINK: u32 = 6;
pub(crate) const TRB_ENABLE_SLOT: u32 = 9;
pub(crate) const TRB_DISABLE_SLOT: u32 = 10;
pub(crate) const TRB_ADDRESS_DEVICE: u32 = 11;
pub(crate) const TRB_CONFIGURE_EP: u32 = 12;
pub(crate) const TRB_EVALUATE_CTX: u32 = 13;
pub(crate) const TRB_RESET_EP: u32 = 14;
pub(crate) const TRB_STOP_EP: u32 = 15;
pub(crate) const TRB_SET_TR_DEQ: u32 = 16;
pub(crate) const TRB_RESET_DEVICE: u32 = 17;
pub(crate) const TRB_NOOP_CMD: u32 = 23;
pub(crate) const TRB_TRANSFER_EVENT: u32 = 32;
pub(crate) const TRB_CMD_COMPLETION: u32 = 33;
pub(crate) const TRB_PORT_STATUS_CHANGE: u32 = 34;

register_bitfields![u32,
    pub(crate) UsbCmd [
        RS OFFSET(0) NUMBITS(1) [],
        HCRST OFFSET(1) NUMBITS(1) [],
        INTE OFFSET(2) NUMBITS(1) [],
    ],
    pub(crate) UsbSts [
        HCH OFFSET(0) NUMBITS(1) [],
        HSE OFFSET(2) NUMBITS(1) [],
        EINT OFFSET(3) NUMBITS(1) [],
        PCD OFFSET(4) NUMBITS(1) [],
    ],
    pub(crate) Iman [
        IP OFFSET(0) NUMBITS(1) [],
        IE OFFSET(1) NUMBITS(1) [],
    ],
    pub(crate) TrbControl [
        CYCLE OFFSET(0) NUMBITS(1) [],
        TC OFFSET(1) NUMBITS(1) [],
        ISP OFFSET(2) NUMBITS(1) [],
        CH OFFSET(4) NUMBITS(1) [],
        IOC OFFSET(5) NUMBITS(1) [],
        BSR OFFSET(9) NUMBITS(1) [],
        TRB_TYPE OFFSET(10) NUMBITS(6) [],
        DIR_IN OFFSET(16) NUMBITS(1) [],
        EP_ID OFFSET(16) NUMBITS(5) [],
        SLOT_ID OFFSET(24) NUMBITS(8) [],
    ],
    pub(crate) TrbStatus [
        TRANSFER_LEN OFFSET(0) NUMBITS(17) [],
        RESIDUAL OFFSET(0) NUMBITS(24) [],
        COMPLETION_CODE OFFSET(24) NUMBITS(8) [],
    ],
    pub(crate) SlotCtx0 [
        ROUTE_STRING OFFSET(0) NUMBITS(20) [],
        SPEED OFFSET(20) NUMBITS(4) [],
        HUB OFFSET(26) NUMBITS(1) [],
        CONTEXT_ENTRIES OFFSET(27) NUMBITS(5) [],
    ],
    pub(crate) SlotCtx1 [
        ROOT_PORT OFFSET(16) NUMBITS(8) [],
        NUM_PORTS OFFSET(24) NUMBITS(8) [],
    ],
    pub(crate) SlotCtx2 [
        TT_HUB_SLOT OFFSET(0) NUMBITS(8) [],
        TT_PORT OFFSET(8) NUMBITS(8) [],
    ],
    pub(crate) SlotCtx3 [
        DEV_ADDR OFFSET(0) NUMBITS(8) [],
        SLOT_STATE OFFSET(27) NUMBITS(5) [
            Disabled = 0,
            Default = 1,
            Addressed = 2,
            Configured = 3,
        ],
    ],
    pub(crate) EpCtx0 [
        EP_STATE OFFSET(0) NUMBITS(3) [
            Disabled = 0,
            Running = 1,
            Halted = 2,
            Stopped = 3,
        ],
    ],
    pub(crate) EpCtx1 [
        MAX_PACKET_SIZE OFFSET(16) NUMBITS(16) [],
    ],
];

/// xHCI §6.4.5 completion codes used by this controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub(crate) enum CompletionCode {
    Success = 1,
    Babble = 3,
    UsbXactErr = 4,
    TrbError = 5,
    Stall = 6,
    NoSlots = 9,
    SlotNotEnabled = 11,
    ShortPacket = 13,
}

/// Validated xHCI Device Context Index (`1..=31`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) struct Dci(u8);

impl Dci {
    pub(crate) const EP0: Self = Self(1);

    pub(crate) fn new(raw: u8) -> Option<Self> {
        (1..=31).contains(&raw).then_some(Self(raw))
    }

    pub(crate) fn get(self) -> u8 {
        self.0
    }

    pub(crate) fn is_in(self) -> bool {
        self.0 & 1 != 0
    }

    pub(crate) fn ep_num(self) -> u8 {
        self.0 / 2
    }

    /// Input Context endpoint offset (index 0 = Input Control Context, index 1 = Slot).
    pub(crate) fn input_offset(self, input_ctx: u64, stride: u64) -> u64 {
        input_ctx + stride * (u64::from(self.0) + 1)
    }

    /// Output Device Context endpoint offset (index 0 = Slot, index `dci` = endpoint `dci`).
    pub(crate) fn output_offset(self, out_ctx: u64, stride: u64) -> u64 {
        out_ctx + stride * u64::from(self.0)
    }
}

/// Raw 16-byte xHCI Transfer Request Block (xHCI §4.11).
#[derive(Clone, Copy, FromBytes, IntoBytes, Immutable, KnownLayout)]
#[repr(C)]
pub(crate) struct Trb {
    pub(crate) dw0: U32,
    pub(crate) dw1: U32,
    pub(crate) dw2: U32,
    pub(crate) dw3: U32,
}

impl Trb {
    pub(crate) fn param(self) -> u64 {
        (u64::from(self.dw1.get()) << 32) | u64::from(self.dw0.get())
    }

    pub(crate) fn control(self) -> Reg<u32, TrbControl::Register> {
        Reg::new(self.dw3.get())
    }

    pub(crate) fn status(self) -> u32 {
        self.dw2.get()
    }

    pub(crate) fn kind(self) -> u32 {
        self.control().read(TrbControl::TRB_TYPE)
    }

    pub(crate) fn cycle(self) -> bool {
        self.control().is_set(TrbControl::CYCLE)
    }

    pub(crate) fn link_target(self) -> (u64, bool) {
        (self.param() & !0xf, self.control().is_set(TrbControl::TC))
    }

    pub(crate) fn setup_bytes(self) -> [u8; 8] {
        let mut raw = [0u8; 8];
        raw[..4].copy_from_slice(&self.dw0.get().to_le_bytes());
        raw[4..].copy_from_slice(&self.dw1.get().to_le_bytes());
        raw
    }
}

/// Typed Event Ring TRB written to guest memory.
#[derive(Debug, Clone, Copy)]
pub(crate) enum EventTrb {
    Transfer {
        trb_addr: u64,
        cc: CompletionCode,
        residual: u32,
        slot_id: u8,
        dci: Dci,
    },
    CommandCompletion {
        trb_addr: u64,
        cc: CompletionCode,
        slot_id: u8,
    },
    PortStatusChange {
        port_id: u8,
    },
}

impl EventTrb {
    pub(crate) fn into_trb(self, cycle: bool) -> Trb {
        let c = u32::from(cycle);
        match self {
            Self::Transfer {
                trb_addr,
                cc,
                residual,
                slot_id,
                dci,
            } => Trb {
                dw0: U32::new(trb_addr as u32),
                dw1: U32::new((trb_addr >> 32) as u32),
                dw2: U32::new(
                    (TrbStatus::COMPLETION_CODE.val(cc as u32) + TrbStatus::RESIDUAL.val(residual))
                        .value,
                ),
                dw3: U32::new(
                    (TrbControl::TRB_TYPE.val(TRB_TRANSFER_EVENT)
                        + TrbControl::EP_ID.val(u32::from(dci.get()))
                        + TrbControl::SLOT_ID.val(u32::from(slot_id))
                        + TrbControl::CYCLE.val(c))
                    .value,
                ),
            },
            Self::CommandCompletion {
                trb_addr,
                cc,
                slot_id,
            } => Trb {
                dw0: U32::new(trb_addr as u32),
                dw1: U32::new((trb_addr >> 32) as u32),
                dw2: U32::new(TrbStatus::COMPLETION_CODE.val(cc as u32).value),
                dw3: U32::new(
                    (TrbControl::TRB_TYPE.val(TRB_CMD_COMPLETION)
                        + TrbControl::SLOT_ID.val(u32::from(slot_id))
                        + TrbControl::CYCLE.val(c))
                    .value,
                ),
            },
            Self::PortStatusChange { port_id } => Trb {
                dw0: U32::new(u32::from(port_id) << 24),
                dw1: U32::new(0),
                dw2: U32::new(
                    TrbStatus::COMPLETION_CODE
                        .val(CompletionCode::Success as u32)
                        .value,
                ),
                dw3: U32::new(
                    (TrbControl::TRB_TYPE.val(TRB_PORT_STATUS_CHANGE) + TrbControl::CYCLE.val(c))
                        .value,
                ),
            },
        }
    }
}

/// First four dwords of an xHCI Slot Context (xHCI §6.2.2).
#[derive(Clone, Copy, FromBytes, IntoBytes, Immutable, KnownLayout)]
#[repr(C)]
pub(crate) struct SlotContext {
    pub(crate) dw0: U32,
    pub(crate) dw1: U32,
    pub(crate) dw2: U32,
    pub(crate) dw3: U32,
}

impl SlotContext {
    pub(crate) fn new(
        dw0: u32,
        dw1: u32,
        dw2: u32,
        addr: u8,
        state: SlotCtx3::SLOT_STATE::Value,
    ) -> Self {
        Self {
            dw0: U32::new(dw0),
            dw1: U32::new(dw1),
            dw2: U32::new(dw2),
            dw3: U32::new(
                (SlotCtx3::DEV_ADDR.val(u32::from(addr)) + SlotCtx3::SLOT_STATE.val(state as u32))
                    .value,
            ),
        }
    }
}

/// First five dwords of an xHCI Endpoint Context (xHCI §6.2.3).
#[derive(Clone, Copy, FromBytes, IntoBytes, Immutable, KnownLayout)]
#[repr(C)]
pub(crate) struct EndpointContext {
    pub(crate) dw0: U32,
    pub(crate) dw1: U32,
    pub(crate) tr: U64,
    pub(crate) dw4: U32,
}

impl EndpointContext {
    pub(crate) fn disabled() -> Self {
        Self::new_zeroed()
    }

    /// Returns a copy of this context with only `EP_STATE` (DW0[2:0]) replaced.
    pub(crate) fn with_state(mut self, state: EpCtx0::EP_STATE::Value) -> Self {
        let mut dw0 = Reg::<u32, EpCtx0::Register>::new(self.dw0.get());
        dw0.modify(EpCtx0::EP_STATE.val(state as u32));
        self.dw0 = U32::new(dw0.get());
        self
    }

    pub(crate) fn max_packet_size(self) -> u16 {
        (self.dw1.get() >> 16) as u16
    }
}

/// Pending Output Device Context update produced by Configure Endpoint.
pub(crate) struct EpUpdate {
    pub(crate) dci: Dci,
    pub(crate) ctx: EndpointContext,
}

/// Replace `Context Entries` (DW0[31:27]) in a Slot Context word.
pub(crate) fn with_context_entries(sc0: u32, entries: u8) -> u32 {
    let mut r = Reg::<u32, SlotCtx0::Register>::new(sc0);
    r.modify(SlotCtx0::CONTEXT_ENTRIES.val(u32::from(entries)));
    r.get()
}

/// Clear the highest non-zero nibble of an xHCI route string to yield the parent hub's route.
pub(crate) fn parent_route_string(route_string: u32) -> u32 {
    for shift in (0..=16).rev().step_by(4) {
        let mask = 0xfu32 << shift;
        if route_string & mask != 0 {
            return route_string & !mask;
        }
    }
    0
}
