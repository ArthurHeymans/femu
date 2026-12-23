//! AMD Zen / EPYC platform models: PSP pre-x86 boot image loading (BIOS
//! directory entry 0x62), synthetic APOB V1/V2, SMN register fabric,
//! PSP/SMU/MPIO mailboxes, FCH blocks, and chipset models for Phoenix,
//! Zeppelin, SP3 (Rome/Milan), AM4, and Venice (SP7).

#![forbid(unsafe_code)]

use femu_bus::Ram;
use femu_spi::{AmdSpi100Controller, NorFlash};
use tock_registers::{LocalRegisterCopy, register_bitfields};
use zerocopy::little_endian::{U32, U64};
use zerocopy::{FromBytes, Immutable, KnownLayout};

pub mod am4;
pub mod am4_topology;
pub mod apob;
pub mod apob_v2;
mod brand;
mod dxio;
pub mod fabric;
pub mod fch;
pub mod gpio;
pub mod iommu;
pub mod phoenix;
pub mod promontory;
pub mod psp_boot;
pub mod smn;
pub mod sp3;
pub mod venice;
pub mod venice_smn;
pub mod zeppelin;

register_bitfields![u64,
    MmioConfBase [
        ENABLE OFFSET(0) NUMBITS(1) [],
        BUS_RANGE OFFSET(2) NUMBITS(4) []
    ]
];

const DEFAULT_MMCONF_BUS_BITS: u8 = 8;
const ECAM_BUS_SHIFT: u32 = 20;
const PA_MASK_48: u64 = 0x0000_ffff_fff0_0000;
const PA_MASK_52: u64 = 0x000f_ffff_fff0_0000;

const ARMOR_INVALID_PARAM: u32 = 1;
const ARMOR_TX_READ: u32 = 1;
const ARMOR_TX_WRITE: u32 = 2;
const ARMOR_TX_ERASE: u32 = 3;
const ARMOR_ERASE_4K: usize = 4096;
const ARMOR_ERASE_64K: usize = 65_536;

#[repr(C)]
#[derive(Clone, Copy, FromBytes, Immutable, KnownLayout)]
struct ArmorSpiTxHeader {
    total_size: U32,
    status: U32,
    tx: U32,
    ptr: U64,
    off: U32,
    len: U32,
}

/// Chipset-specific `MSR_MMIO_CONF_BASE` decoding rules.
#[derive(Clone, Copy)]
pub(crate) enum MmconfProfile {
    /// 48-bit PA, up to 8 bus bits; `BusRange == 0` means 1 bus (unaligned base).
    Zeppelin,
    /// 48-bit PA, up to 8 bus bits; `BusRange == 0` means 1 bus (base aligned to `len`).
    Am4,
    /// 48-bit PA, up to 12 bus bits; `BusRange == 0` defaults to 8 (256 buses).
    Sp3,
    /// 52-bit PA, up to 12 bus bits; `BusRange == 0` defaults to 8 (256 buses).
    Zen4Plus,
}

/// Decoded `MSR_MMIO_CONF_BASE` (`0xc001_0058`) fields.
pub(crate) struct MmconfConfig {
    pub(crate) enabled: bool,
    pub(crate) base: u64,
    pub(crate) bus_bits: u8,
    pub(crate) len: u64,
}

/// Parses `MSR_MMIO_CONF_BASE` according to the chipset's [`MmconfProfile`].
pub(crate) fn parse_mmio_conf_base(value: u64, profile: MmconfProfile) -> MmconfConfig {
    let (max_bus_bits, pa_mask, zero_bus_bits, align_to_len) = match profile {
        MmconfProfile::Zeppelin => (8, PA_MASK_48, 0, false),
        MmconfProfile::Am4 => (8, PA_MASK_48, 0, true),
        MmconfProfile::Sp3 => (12, PA_MASK_48, DEFAULT_MMCONF_BUS_BITS, false),
        MmconfProfile::Zen4Plus => (12, PA_MASK_52, DEFAULT_MMCONF_BUS_BITS, false),
    };
    let reg = LocalRegisterCopy::<u64, MmioConfBase::Register>::new(value);
    let raw_bits = u8::try_from(reg.read(MmioConfBase::BUS_RANGE)).unwrap_or(u8::MAX);
    let bus_bits = if raw_bits == 0 {
        zero_bus_bits
    } else {
        raw_bits.min(max_bus_bits)
    };
    let len = 1u64
        .checked_shl(ECAM_BUS_SHIFT + u32::from(bus_bits))
        .unwrap_or(u64::MAX);
    let raw_base = value & pa_mask;
    let base = if align_to_len {
        raw_base & !(len - 1)
    } else {
        raw_base
    };
    MmconfConfig {
        enabled: reg.is_set(MmioConfBase::ENABLE),
        base,
        bus_bits,
        len,
    }
}

/// Copies `bytes` into guest `ram` starting at `addr`, clamping to the end of RAM.
pub(crate) fn write_ram(ram: &mut Ram, addr: u64, bytes: &[u8]) {
    let Ok(start) = usize::try_from(addr) else {
        return;
    };
    let Some(dst) = ram.as_mut_slice().get_mut(start..) else {
        return;
    };
    let len = dst.len().min(bytes.len());
    dst[..len].copy_from_slice(&bytes[..len]);
}

/// Executes an AMD ROM Armor `0x51` SPI transaction (`READ=1`, `WRITE=2`,
/// `ERASE=3`) after verifying ROM Armor activation, buffer/flash/RAM bounds,
/// protected ranges, and erase alignment.
pub(crate) fn exec_armor_spi_tx(
    ram: &mut Ram,
    flash: &NorFlash,
    spi: &AmdSpi100Controller,
    rom_armor_active: bool,
    buf: u64,
    min_buf_bytes: u64,
    strict_erase_sizes: bool,
) -> (u32, String) {
    let min_bytes = min_buf_bytes.max(u64::try_from(size_of::<ArmorSpiTxHeader>()).unwrap_or(0));
    let (Ok(buf_start), Ok(buf_len)) = (usize::try_from(buf), usize::try_from(min_bytes)) else {
        return (ARMOR_INVALID_PARAM, "bad_armor_buf".into());
    };
    if !rom_armor_active || buf == 0 {
        return (ARMOR_INVALID_PARAM, "bad_armor_buf".into());
    }
    let slice = ram.as_mut_slice();
    let Some(req_bytes) = buf_start
        .checked_add(buf_len)
        .and_then(|end| slice.get(buf_start..end))
    else {
        return (ARMOR_INVALID_PARAM, "bad_armor_buf".into());
    };
    let Ok((hdr, _)) = ArmorSpiTxHeader::read_from_prefix(req_bytes) else {
        return (ARMOR_INVALID_PARAM, "bad_armor_buf".into());
    };
    if u64::from(hdr.total_size.get()) < min_bytes {
        return (ARMOR_INVALID_PARAM, "bad_armor_buf".into());
    }

    let tx = hdr.tx.get();
    let ptr = hdr.ptr.get();
    let off = hdr.off.get();
    let len = usize::try_from(hdr.len.get()).unwrap_or(usize::MAX);
    let off_usize = usize::try_from(off).unwrap_or(usize::MAX);
    let flash_ok = off_usize
        .checked_add(len)
        .is_some_and(|end| end <= flash.len());
    let ram_range = (ptr != 0)
        .then(|| usize::try_from(ptr).ok())
        .flatten()
        .and_then(|start| start.checked_add(len).map(|end| start..end))
        .filter(|range| range.end <= slice.len());

    if matches!(tx, ARMOR_TX_WRITE | ARMOR_TX_ERASE)
        && let Some(region) = spi.check_protected_range(off_usize, len)
    {
        return (
            ARMOR_INVALID_PARAM,
            format!("BLOCKED tx={tx} off={off:#x} len={len:#x} protected={region}"),
        );
    }

    match (tx, ram_range) {
        (ARMOR_TX_READ, Some(range)) if flash_ok => {
            flash.read_raw(off, &mut slice[range]);
            (0, format!("op=READ off={off:#x} len={len:#x} ptr={ptr:#x}"))
        }
        (ARMOR_TX_WRITE, Some(range)) if flash_ok => {
            flash.program_raw(off, &slice[range]);
            (
                0,
                format!("op=WRITE off={off:#x} len={len:#x} ptr={ptr:#x}"),
            )
        }
        (ARMOR_TX_ERASE, _)
            if flash_ok
                && len > 0
                && len.is_multiple_of(ARMOR_ERASE_4K)
                && off_usize.is_multiple_of(ARMOR_ERASE_4K)
                && (!strict_erase_sizes
                    || (matches!(len, ARMOR_ERASE_4K | ARMOR_ERASE_64K)
                        && off_usize.is_multiple_of(len)))
                && (len != ARMOR_ERASE_64K || off_usize.is_multiple_of(ARMOR_ERASE_64K)) =>
        {
            if strict_erase_sizes {
                flash.erase_raw(off, len);
            } else {
                for delta in (0..len).step_by(ARMOR_ERASE_4K) {
                    if let Some(sector) = u32::try_from(delta).ok().and_then(|d| off.checked_add(d))
                    {
                        flash.erase_raw(sector, ARMOR_ERASE_4K);
                    }
                }
            }
            (
                0,
                format!("op=ERASE off={off:#x} len={len:#x} ptr={ptr:#x}"),
            )
        }
        _ => (
            ARMOR_INVALID_PARAM,
            format!("op=INVALID off={off:#x} len={len:#x} ptr={ptr:#x}"),
        ),
    }
}

/// Count successful mailbox acknowledgements that did not implement the
/// requested operation. The command space is bounded by the mailbox decoder.
#[derive(Default)]
struct Assumptions(std::collections::BTreeMap<(&'static str, u32), u64>);

impl Assumptions {
    fn record(&mut self, mailbox: &'static str, command: u32) {
        *self.0.entry((mailbox, command)).or_default() += 1;
    }

    fn report(&self, audit: &mut femu_pc::Audit) {
        for ((mailbox, command), count) in &self.0 {
            *audit
                .gaps
                .entry(format!("AssumedSuccess {mailbox} {command:#04x}"))
                .or_default() += count;
        }
    }
}
