//! Intel Yonah (family 6, model 14), the processor of the 945GM platform.
//!
//! The values are a dump of a stepping C0 part (signature 06E8h, a
//! single-core Celeron M 215) published by the InstLatx64 project. A dual-core
//! part differs in the core counts and in the Enhanced SpeedStep bit.

use std::collections::BTreeMap;

pub const SIGNATURE: u32 = 0x6e8;

/// `(leaf, subleaf)` to EAX, EBX, ECX, EDX.
const CPUID: &[((u32, u32), [u32; 4])] = &[
    (
        (0x0, 0),
        [0x0000_000a, 0x756e_6547, 0x6c65_746e, 0x4965_6e69],
    ),
    ((0x1, 0), [SIGNATURE, 0x0001_0800, 0x0000_c109, 0xafe9_fbff]),
    (
        (0x2, 0),
        [0x02b3_b001, 0x0000_00f0, 0x0000_0000, 0x2c04_307f],
    ),
    (
        (0x4, 0),
        [0x0000_0121, 0x01c0_003f, 0x0000_003f, 0x0000_0001],
    ),
    (
        (0x4, 1),
        [0x0000_0122, 0x01c0_003f, 0x0000_003f, 0x0000_0001],
    ),
    (
        (0x4, 2),
        [0x0000_0143, 0x0040_003f, 0x0000_0fff, 0x0000_0001],
    ),
    (
        (0x5, 0),
        [0x0000_0040, 0x0000_0040, 0x0000_0003, 0x0000_0010],
    ),
    (
        (0x6, 0),
        [0x0000_0001, 0x0000_0002, 0x0000_0001, 0x0000_0000],
    ),
    (
        (0xa, 0),
        [0x0728_0201, 0x0000_0000, 0x0000_0000, 0x0000_0000],
    ),
    ((0x8000_0000, 0), [0x8000_0008, 0, 0, 0]),
    ((0x8000_0001, 0), [0, 0, 0, 0x0010_0000]),
    (
        (0x8000_0002, 0),
        [0x6574_6e49, 0x2952_286c, 0x6c65_4320, 0x6e6f_7265],
    ),
    (
        (0x8000_0003, 0),
        [0x2029_5228, 0x2055_5043, 0x2020_2020, 0x2020_2020],
    ),
    (
        (0x8000_0004, 0),
        [0x3531_3220, 0x2040_2020, 0x3333_2e31, 0x007a_4847],
    ),
    ((0x8000_0006, 0), [0, 0, 0x0200_2040, 0]),
    ((0x8000_0008, 0), [0x0000_2020, 0, 0, 0]),
];

const MAX_BASIC: u32 = 0xa;
const MAX_EXTENDED: u32 = 0x8000_0008;

pub fn cpuid(leaf: u32, subleaf: u32) -> [u32; 4] {
    // A leaf past the maximum reads as the highest basic leaf.
    let leaf = match leaf {
        0x8000_0000.. if leaf > MAX_EXTENDED => MAX_BASIC,
        ..0x8000_0000 if leaf > MAX_BASIC => MAX_BASIC,
        _ => leaf,
    };
    // Only the cache leaf has subleaves.
    let subleaf = if leaf == 4 { subleaf } else { 0 };
    let entry = CPUID.iter().find(|(key, _)| *key == (leaf, subleaf));
    entry.map_or([0; 4], |(_, regs)| *regs)
}

/// The model-specific registers present in the dump. They hold what a running
/// system read back, not reset values, except that no microcode update is
/// loaded yet (8Bh).
pub fn msrs() -> BTreeMap<u32, u64> {
    BTreeMap::from([
        (0x17, 0x0018_0000_ef06_852c),
        (0x1b, 0x0000_0000_fee0_0900),
        (0x2a, 0x0000_0000_4288_0000),
        (0x8b, 0),
        (0xcd, 0x0000_0000_0000_0101),
        (0xce, 0x2c2c_0a00_6c6c_0000),
        (0xee, 0xf800_0000_02b9_4352),
        (0x11e, 0x0000_0000_be74_2103),
        (0x198, 0x0a2c_0a2c_0600_0a2c),
        (0x199, 0x0000_0000_0000_0a2c),
        (0x19a, 0x0000_0000_0000_0002),
        (0x19b, 0),
        (0x19c, 0x0000_0000_8843_0000),
        (0x19d, 0x0000_0000_0000_062c),
        (0x1a0, 0x0000_0000_6084_3488),
    ])
}
