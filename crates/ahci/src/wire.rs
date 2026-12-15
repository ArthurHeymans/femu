//! AHCI 1.3.1 command list, physical region descriptors and SATA FIS layouts.

use tock_registers::register_bitfields;
use zerocopy::little_endian::{U16, U32, U64};
use zerocopy::{FromBytes, FromZeros, Immutable, IntoBytes};

use crate::device::ATA_STS_DRDY;

register_bitfields![u16,
    pub(crate) HeaderFlags [
        CFL OFFSET(0) NUMBITS(5) [],
        ATAPI OFFSET(5) NUMBITS(1) [],
        WRITE OFFSET(6) NUMBITS(1) [],
        CLEAR_BUSY OFFSET(10) NUMBITS(1) []
    ]
];
register_bitfields![u32,
    pub(crate) RegionFlags [
        BYTE_COUNT OFFSET(0) NUMBITS(22) [],
        INTERRUPT OFFSET(31) NUMBITS(1) []
    ]
];

#[derive(FromBytes, IntoBytes, Immutable)]
#[repr(C)]
pub(crate) struct CommandHeader {
    pub flags: U16,
    pub prdt_length: U16,
    pub bytes_transferred: U32,
    pub table_address: U64,
    _reserved: [U32; 4],
}

#[derive(FromBytes, IntoBytes, Immutable)]
#[repr(C)]
pub(crate) struct PhysicalRegion {
    pub data_address: U64,
    _reserved: U32,
    pub flags: U32,
}

#[derive(FromBytes, IntoBytes, Immutable)]
#[repr(C)]
pub(crate) struct RegisterH2d {
    pub kind: u8,
    pub flags: u8,
    pub command: u8,
    pub features: u8,
    pub lba: [u8; 3],
    pub device: u8,
    pub lba_exp: [u8; 3],
    features_exp: u8,
    pub count: U16,
    icc: u8,
    pub control: u8,
    _reserved: U32,
}

#[derive(FromBytes, IntoBytes, Immutable)]
#[repr(C)]
pub(crate) struct RegisterD2h {
    kind: u8,
    flags: u8,
    status: u8,
    error: u8,
    lba: [u8; 3],
    device: u8,
    lba_exp: [u8; 3],
    _reserved: u8,
    count: U16,
    _tail: [u8; 6],
}

impl RegisterD2h {
    pub fn new(status: u8, error: u8, count: u8) -> Self {
        Self {
            kind: 0x34,
            flags: 0x40, // Interrupt
            status,
            error,
            count: u16::from(count).into(),
            ..Self::new_zeroed()
        }
    }

    pub fn reset(signature: u32) -> Self {
        let [count, low, mid, high] = signature.to_le_bytes();
        Self {
            lba: [low, mid, high],
            ..Self::new(ATA_STS_DRDY, 0x01, count) // Diagnostic passed
        }
    }
}

#[derive(IntoBytes, Immutable)]
#[repr(C)]
pub(crate) struct PioSetup {
    kind: u8,
    flags: u8,
    status: u8,
    error: u8,
    _task_file: [u8; 11],
    end_status: u8,
    transfer_count: U16,
    _reserved: U16,
}

impl PioSetup {
    pub fn new(status: u8, transferred: usize, read: bool) -> Self {
        Self {
            kind: 0x5f,
            flags: if read { 0x60 } else { 0 }, // Interrupt and direction
            status,
            error: 0,
            _task_file: [0; 11],
            end_status: status,
            transfer_count: (transferred.min(512) as u16).into(),
            _reserved: U16::ZERO,
        }
    }
}

const _: () = {
    assert!(size_of::<CommandHeader>() == 32);
    assert!(size_of::<PhysicalRegion>() == 16);
    assert!(size_of::<RegisterH2d>() == 20);
    assert!(size_of::<RegisterD2h>() == 20);
    assert!(size_of::<PioSetup>() == 20);
};
