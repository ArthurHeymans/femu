//! Fixed-format SCSI responses shared by ATAPI and USB bulk-only transport.

use zerocopy::big_endian::U32;
use zerocopy::{FromBytes, IntoBytes, KnownLayout, Unaligned};

use crate::response;

#[derive(FromBytes, IntoBytes, KnownLayout, Unaligned)]
#[repr(C)]
struct FixedSense {
    response_code: u8,
    segment: u8,
    sense_key: u8,
    information: U32,
    additional_length: u8,
    command_specific: U32,
    asc: u8,
    ascq: u8,
    fru: u8,
    sense_specific: [u8; 3],
}

pub fn request_sense((key, asc, ascq): (u8, u8, u8)) -> Vec<u8> {
    response(|sense: &mut FixedSense| {
        sense.response_code = 0x70;
        sense.sense_key = key;
        sense.additional_length = 10;
        sense.asc = asc;
        sense.ascq = ascq;
    })
}

#[derive(FromBytes, IntoBytes, KnownLayout, Unaligned)]
#[repr(C)]
struct ReadCapacity10 {
    last_lba: U32,
    block_length: U32,
}

pub fn read_capacity_10(last_lba: u32, block_length: u32) -> Vec<u8> {
    response(|capacity: &mut ReadCapacity10| {
        capacity.last_lba.set(last_lba);
        capacity.block_length.set(block_length);
    })
}

const _: () = {
    assert!(size_of::<FixedSense>() == 18);
    assert!(size_of::<ReadCapacity10>() == 8);
};
