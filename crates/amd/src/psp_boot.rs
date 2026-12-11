//! AMD PSP pre-x86 boot loader emulation.
//!
//! On AMD Family 17h/19h platforms, the Platform Security Processor (PSP)
//! parses the Embedded Firmware Structure (EFS), traverses `$PSP` -> ISH ->
//! `$PL2` -> `$BL2` (or `$BHD`), decompresses and copies BIOS directory entry
//! `0x62` (the x86 reset image) into DRAM, copies the `$BL2` directory table
//! directly after it, populates APOB at entry `0x61`'s destination, and
//! releases x86 with `CS.base` pointing at the top 64 KiB of the reset image.

use std::fmt;

const EFS_SIGNATURE: u32 = 0x55aa_55aa;

const PSP_COOKIE: &[u8; 4] = b"$PSP";
const PL2_COOKIE: &[u8; 4] = b"$PL2";
const BHD_COOKIE: &[u8; 4] = b"$BHD";
const BL2_COOKIE: &[u8; 4] = b"$BL2";
const COMBO_BHD_COOKIE: &[u8; 4] = b"2BHD";

/// AMD SP3 CPU generation (determines EFS generation bit and BIOS directory slot).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sp3Gen {
    /// EPYC 7002 "Rome" (SSP, Family 17h Model 31h, EFS gen bit 0 = 0, bios_dir @ EFS+0x28).
    Rome,
    /// EPYC 7003 "Milan" (GN, Family 19h Model 01h, EFS gen bit 1 = 0, bios_dir @ EFS+0x28).
    Milan,
}

impl Sp3Gen {
    /// EFS+0x24 generation bit mask (0 = enabled for this silicon).
    pub const fn efs_gen_mask(self) -> u32 {
        match self {
            Self::Rome => 1 << 0,
            Self::Milan => 1 << 1,
        }
    }

    /// EFS offset of the BIOS directory pointer for SP3 (bios3 at +0x28).
    pub const fn efs_bios_dir_off(self) -> usize {
        0x28
    }

    /// Upper 24 bits of PSP chip ID used in `2BHD` combo BIOS directory entries.
    pub const fn psp_id_prefix(self) -> u32 {
        match self {
            Self::Rome => 0xbc0b_0d00,
            Self::Milan => 0xbc0c_0000,
        }
    }
}

const PSP_ENTRY_RECOVERY_A: u8 = 0x48;
const PSP_ENTRY_BIOS_TABLE: u8 = 0x49;
const PSP_ENTRY_RECOVERY_B: u8 = 0x4a;
const PSP_ENTRY_LEVEL2: u8 = 0x40;

const BIOS_ENTRY_APOB: u8 = 0x61;
const BIOS_ENTRY_RESET_IMAGE: u8 = 0x62;
const BIOS_ENTRY_LEVEL2: u8 = 0x70;

const BIOS_FLAG_RESET: u8 = 1 << 0;
const BIOS_FLAG_COMPRESSED: u8 = 1 << 3;

/// Which PSP boot slot was selected by pre-x86 flash parsing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PspBootSlot {
    /// Legacy / single-slot Gen1 (`$BHD`/`$BL2`) or non-A/B `$PSP`.
    Single,
    /// A/B Recovery Slot A (ISH entry `0x48`).
    SlotA,
    /// A/B Recovery Slot B (ISH entry `0x4a`).
    SlotB,
}

/// Result of PSP's pre-x86 flash parsing and reset-image preparation.
#[derive(Debug, Clone)]
pub struct PspBootImage {
    /// Decompressed (or raw) x86 reset image bytes (entry `0x62`).
    pub reset_image: Vec<u8>,
    /// Physical RAM destination address of the reset image.
    pub reset_dst: u64,
    /// Initial `CS.base` programmed by PSP before releasing x86.
    pub reset_cs_base: u64,
    /// Physical RAM address where PSP copies the `$BL2` table (`reset_dst + len`).
    pub bl2_ram_addr: u64,
    /// Raw `$BL2` directory header + entries bytes.
    pub bl2_bytes: Vec<u8>,
    /// Physical RAM address where PSP places the APOB (entry `0x61` destination).
    pub apob_dst: Option<u64>,
    /// Which boot slot was selected (`Single`, `SlotA`, or `SlotB`).
    pub boot_slot: PspBootSlot,
    /// Flash offset of the selected `$BL2`/`$BHD` BIOS directory.
    pub bios_dir_off: usize,
    /// Selected `SPI_ROM_PAGE` (`SPIx5C`) 16 MiB bank (`0` or `1` on 32 MiB dual-half images).
    pub rom_page: u8,
    /// Absolute flash offset of the selected EFS header.
    pub efs_off: usize,
}

#[derive(Debug)]
pub struct BootError(pub String);

impl fmt::Display for BootError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for BootError {}

fn read_u32(data: &[u8], off: usize) -> Result<u32, BootError> {
    let bytes: [u8; 4] = data
        .get(off..off + 4)
        .ok_or_else(|| BootError(format!("flash read out of bounds at {off:#x}")))?
        .try_into()
        .unwrap();
    Ok(u32::from_le_bytes(bytes))
}

fn read_u64(data: &[u8], off: usize) -> Result<u64, BootError> {
    let bytes: [u8; 8] = data
        .get(off..off + 8)
        .ok_or_else(|| BootError(format!("flash read out of bounds at {off:#x}")))?
        .try_into()
        .unwrap();
    Ok(u64::from_le_bytes(bytes))
}

/// Resolves an AMD directory entry address (bits 63:62 encode the address mode).
fn resolve_addr(raw: u64, dir_offset: usize, flash_len: usize) -> Result<usize, BootError> {
    let mode = (raw >> 62) & 3;
    let addr = (raw & 0x3fff_ffff_ffff_ffff) as usize;
    let resolved = match mode {
        // Mode 0: x86 physical address below 4 GiB (or raw flash offset if < flash_len).
        0 => {
            if addr < flash_len {
                addr
            } else if let Some(from_top) = 0x1_0000_0000usize.checked_sub(addr) {
                flash_len
                    .checked_sub(from_top)
                    .ok_or_else(|| BootError(format!("mode 0 address {raw:#x} outside flash")))?
            } else {
                return Err(BootError(format!("mode 0 address {raw:#x} outside 4 GiB")));
            }
        }
        // Mode 1: offset from start of BIOS flash.
        1 => addr,
        // Mode 2: offset relative to the containing directory header.
        2 => dir_offset.checked_add(addr).ok_or_else(|| {
            BootError(format!(
                "mode 2 offset overflow at {dir_offset:#x}+{addr:#x}"
            ))
        })?,
        _ => {
            return Err(BootError(format!(
                "unsupported AMD address mode {mode} ({raw:#x})"
            )));
        }
    };
    if resolved >= flash_len {
        return Err(BootError(format!(
            "resolved flash offset {resolved:#x} exceeds flash size {flash_len:#x}"
        )));
    }
    Ok(resolved)
}

fn find_efs(flash: &[u8]) -> Result<usize, BootError> {
    // Standard AMD EFS search offsets (plus 64 KiB scan fallback).
    for &off in &[0x2_0000usize, 0x22_0000, 0x42_0000, 0x82_0000, 0x102_0000] {
        if off + 64 <= flash.len() && read_u32(flash, off)? == EFS_SIGNATURE {
            return Ok(off);
        }
    }
    for off in (0..flash.len().saturating_sub(64)).step_by(0x1_0000) {
        if read_u32(flash, off)? == EFS_SIGNATURE {
            return Ok(off);
        }
    }
    Err(BootError(
        "AMD EFS signature (0x55aa55aa) not found in flash".into(),
    ))
}

const MAX_DIR_DEPTH: usize = 4;
const MAX_RESET_IMAGE_LEN: usize = 64 * 1024 * 1024;

fn find_bl2_from_psp(
    flash: &[u8],
    psp_off: usize,
    depth: usize,
    preferred_slot: Option<PspBootSlot>,
) -> Result<(usize, PspBootSlot), BootError> {
    if depth >= MAX_DIR_DEPTH {
        return Err(BootError(format!(
            "PSP directory recursion limit reached at {psp_off:#x}"
        )));
    }
    let cookie = psp_off
        .checked_add(4)
        .and_then(|end| flash.get(psp_off..end))
        .ok_or_else(|| BootError(format!("PSP directory out of bounds at {psp_off:#x}")))?;
    if cookie != PSP_COOKIE && cookie != PL2_COOKIE {
        return Err(BootError(format!(
            "unexpected PSP cookie {:?} at {psp_off:#x}",
            cookie
        )));
    }
    let count = read_u32(flash, psp_off + 8)? as usize;
    let table_end = count
        .checked_mul(16)
        .and_then(|bytes| psp_off.checked_add(16)?.checked_add(bytes))
        .ok_or_else(|| BootError(format!("PSP directory size overflow at {psp_off:#x}")))?;
    if table_end > flash.len() {
        return Err(BootError(format!(
            "PSP directory truncated at {psp_off:#x} ({count} entries)"
        )));
    }

    // First look for BIOS_TABLE (0x49) directly in this directory.
    for i in 0..count {
        let eoff = psp_off + 16 + i * 16;
        let kind = flash[eoff];
        let raw_addr = read_u64(flash, eoff + 8)?;
        if kind == PSP_ENTRY_BIOS_TABLE {
            return Ok((
                resolve_addr(raw_addr, psp_off, flash.len())?,
                PspBootSlot::Single,
            ));
        }
    }

    // Build ordered list of A/B ISH entries (0x48 = Slot A, 0x4a = Slot B).
    let slot_order = match preferred_slot {
        Some(PspBootSlot::SlotB) => [
            (PSP_ENTRY_RECOVERY_B, PspBootSlot::SlotB),
            (PSP_ENTRY_RECOVERY_A, PspBootSlot::SlotA),
        ],
        _ => [
            (PSP_ENTRY_RECOVERY_A, PspBootSlot::SlotA),
            (PSP_ENTRY_RECOVERY_B, PspBootSlot::SlotB),
        ],
    };
    for (entry_kind, slot) in slot_order {
        for i in 0..count {
            let eoff = psp_off + 16 + i * 16;
            let kind = flash[eoff];
            if kind != entry_kind {
                continue;
            }
            let raw_addr = read_u64(flash, eoff + 8)?;
            if let Ok(ish_off) = resolve_addr(raw_addr, psp_off, flash.len())
                && let Ok(raw_pl2_u32) = read_u32(flash, ish_off + 0x10)
                && raw_pl2_u32 != 0
                && raw_pl2_u32 != u32::MAX
                && let Ok(pl2_off) = resolve_addr(u64::from(raw_pl2_u32), ish_off, flash.len())
                && let Ok((bl2, _)) = find_bl2_from_psp(flash, pl2_off, depth + 1, preferred_slot)
            {
                return Ok((bl2, slot));
            }
        }
    }

    // Otherwise follow LEVEL2 (0x40).
    for i in 0..count {
        let eoff = psp_off + 16 + i * 16;
        let kind = flash[eoff];
        let raw_addr = read_u64(flash, eoff + 8)?;
        if kind == PSP_ENTRY_LEVEL2 {
            let pl2_off = resolve_addr(raw_addr, psp_off, flash.len())?;
            if let Ok((bl2, slot)) = find_bl2_from_psp(flash, pl2_off, depth + 1, preferred_slot) {
                return Ok((bl2, slot));
            }
        }
    }

    Err(BootError(format!(
        "no BIOS directory found from PSP table at {psp_off:#x}"
    )))
}

/// Parses an AMD flash image and extracts the x86 reset image (entry `0x62`),
/// `$BL2` table, and APOB destination (entry `0x61`).
pub fn load_psp_boot_image(flash: &[u8]) -> Result<PspBootImage, BootError> {
    load_psp_boot_image_with_slot(flash, None)
}

/// Same as [`load_psp_boot_image`], with an optional preferred A/B slot
/// (`Some(PspBootSlot::SlotB)` tries slot B before falling back to slot A).
pub fn load_psp_boot_image_with_slot(
    flash: &[u8],
    preferred_slot: Option<PspBootSlot>,
) -> Result<PspBootImage, BootError> {
    let efs_off = find_efs(flash)?;
    // EFS +0x14 is the primary PSP directory pointer (L1A).
    let raw_psp_ptr = read_u32(flash, efs_off + 0x14)?;
    let psp_result = if raw_psp_ptr != 0 && raw_psp_ptr != u32::MAX {
        resolve_addr(u64::from(raw_psp_ptr), efs_off, flash.len())
            .and_then(|psp_ptr| find_bl2_from_psp(flash, psp_ptr, 0, preferred_slot))
    } else {
        Err(BootError("EFS PSP directory pointer absent".into()))
    };

    // On Gen1 Zen1 (Zeppelin) and non-multi-level SoCs, `$PSP` has no 0x49
    // BIOS_TABLE entry; instead EFS bios0..3 (0x18, 0x1c, 0x20, 0x28) point
    // directly to `$BHD` / `$BL2`. Validate the directory cookie before accepting.
    let (bios_dir_off, boot_slot) = match psp_result {
        Ok(found) => found,
        Err(psp_err) => {
            let mut fallback = None;
            for &efs_field in &[0x1cusize, 0x20usize, 0x18usize, 0x28usize] {
                if let Ok(raw_bios) = read_u32(flash, efs_off + efs_field)
                    && raw_bios != 0
                    && raw_bios != u32::MAX
                    && let Ok(off) = resolve_addr(u64::from(raw_bios), efs_off, flash.len())
                    && let Some(c) = off.checked_add(4).and_then(|end| flash.get(off..end))
                    && (c == BHD_COOKIE || c == BL2_COOKIE)
                {
                    fallback = Some((off, PspBootSlot::Single));
                    break;
                }
            }
            fallback.ok_or(psp_err)?
        }
    };

    load_from_bios_dir(flash, bios_dir_off, boot_slot, 0, efs_off)
}

/// Parses an AMD SP3 (Rome or Milan) flash image, selecting the matching 16 MiB
/// bank (`SPIx5C` `rom_page`), resolving `2BHD` combo directories if present,
/// and extracting entry `0x62` (reset image), `$BL2`, and APOB destination (`0x61`).
pub fn load_sp3_boot_image(flash: &[u8], generation: Sp3Gen) -> Result<PspBootImage, BootError> {
    const BANK_16M: usize = 16 * 1024 * 1024;
    const SP3_EFS_OFFSETS: &[usize] = &[
        0xfa_0000, 0xf2_0000, 0xe2_0000, 0xc2_0000, 0x82_0000, 0x02_0000,
    ];

    let find_matching_efs = |slice: &[u8]| -> Option<usize> {
        for &off in SP3_EFS_OFFSETS {
            if off + 0x40 <= slice.len()
                && read_u32(slice, off).ok() == Some(EFS_SIGNATURE)
                && let Ok(efs_gen) = read_u32(slice, off + 0x24)
                && (efs_gen & generation.efs_gen_mask()) == 0
            {
                return Some(off);
            }
        }
        None
    };

    // Per AMD #55758 §4.1.7: search the lower 16 MiB first; if no EFS matches
    // the CPU's generation bit and flash is 32 MiB, swap halves (SPIx5C = 1)
    // and search the upper 16 MiB.
    let (rom_page, base, window_len, efs_rel) = if let Some(efs_rel) =
        find_matching_efs(&flash[..flash.len().min(BANK_16M)])
    {
        let is_dual = flash.len() >= 2 * BANK_16M
            && read_u32(flash, BANK_16M + 0x2_0000).ok() == Some(EFS_SIGNATURE);
        let window_len = if is_dual { BANK_16M } else { flash.len() };
        (0u8, 0usize, window_len, efs_rel)
    } else if flash.len() >= 2 * BANK_16M
        && let Some(efs_rel) = find_matching_efs(&flash[BANK_16M..2 * BANK_16M])
    {
        (1u8, BANK_16M, BANK_16M, efs_rel)
    } else {
        return Err(BootError(format!(
            "no matching SP3 {generation:?} EFS (gen bit {:#x} clear) found in {:#x}-byte flash",
            generation.efs_gen_mask(),
            flash.len()
        )));
    };

    let window = &flash[base..base + window_len];
    let raw_bios_ptr = read_u32(window, efs_rel + generation.efs_bios_dir_off())?;
    let (mut bios_dir_off, boot_slot) = if raw_bios_ptr != 0 && raw_bios_ptr != u32::MAX {
        (
            resolve_addr(u64::from(raw_bios_ptr), efs_rel, window.len())?,
            PspBootSlot::Single,
        )
    } else {
        let psp_ptr = read_u32(window, efs_rel + 0x14)? as usize;
        find_bl2_from_psp(window, psp_ptr, 0, None)?
    };

    // Resolve `2BHD` combo BIOS directory by PSP chip ID if present.
    if window.get(bios_dir_off..bios_dir_off + 4) == Some(COMBO_BHD_COOKIE.as_slice()) {
        let count = read_u32(window, bios_dir_off + 8)? as usize;
        let mut matched = None;
        for i in 0..count {
            let eoff = bios_dir_off + 32 + i * 16;
            if eoff + 16 > window.len() {
                break;
            }
            let psp_id = read_u32(window, eoff + 4)?;
            let dir_ptr = read_u64(window, eoff + 8)?;
            if (psp_id & 0xffff_ff00) == generation.psp_id_prefix() {
                matched = Some(resolve_addr(dir_ptr, bios_dir_off, window.len())?);
                break;
            }
        }
        bios_dir_off = matched.ok_or_else(|| {
            BootError(format!(
                "2BHD combo directory at {:#x} has no entry for {generation:?}",
                base + bios_dir_off
            ))
        })?;
    }

    load_from_bios_dir(window, bios_dir_off, boot_slot, rom_page, base + efs_rel)
}

fn load_from_bios_dir(
    flash: &[u8],
    mut bios_dir_off: usize,
    boot_slot: PspBootSlot,
    rom_page: u8,
    efs_off: usize,
) -> Result<PspBootImage, BootError> {
    let cookie = bios_dir_off
        .checked_add(4)
        .and_then(|end| flash.get(bios_dir_off..end))
        .ok_or_else(|| BootError(format!("BIOS directory out of bounds at {bios_dir_off:#x}")))?;
    if cookie != BHD_COOKIE && cookie != BL2_COOKIE {
        return Err(BootError(format!(
            "unexpected BIOS directory cookie {:?} at {bios_dir_off:#x}",
            cookie
        )));
    }

    // If we landed on $BHD (L1), follow entry 0x70 to $BL2 if present.
    if cookie == BHD_COOKIE {
        let count = read_u32(flash, bios_dir_off + 8)? as usize;
        let table_end = count
            .checked_mul(24)
            .and_then(|bytes| bios_dir_off.checked_add(16)?.checked_add(bytes))
            .ok_or_else(|| BootError(format!("$BHD size overflow at {bios_dir_off:#x}")))?;
        if table_end > flash.len() {
            return Err(BootError(format!(
                "$BHD table truncated at {bios_dir_off:#x}"
            )));
        }
        for i in 0..count {
            let eoff = bios_dir_off + 16 + i * 24;
            if flash[eoff] == BIOS_ENTRY_LEVEL2 {
                let raw_src = read_u64(flash, eoff + 8)?;
                bios_dir_off = resolve_addr(raw_src, bios_dir_off, flash.len())?;
                break;
            }
        }
    }

    let count = read_u32(flash, bios_dir_off + 8)? as usize;
    let bl2_len = count
        .checked_mul(24)
        .and_then(|bytes| 16usize.checked_add(bytes))
        .ok_or_else(|| BootError(format!("$BL2 size overflow at {bios_dir_off:#x}")))?;
    let bl2_bytes = bios_dir_off
        .checked_add(bl2_len)
        .and_then(|end| flash.get(bios_dir_off..end))
        .ok_or_else(|| BootError(format!("$BL2 table truncated at {bios_dir_off:#x}")))?
        .to_vec();

    let mut apob_dst = None;
    let mut reset_entry = None;

    for i in 0..count {
        let eoff = bios_dir_off + 16 + i * 24;
        let kind = flash[eoff];
        let flags = flash[eoff + 2];
        let size = read_u32(flash, eoff + 4)? as usize;
        let src = read_u64(flash, eoff + 8)?;
        let dst = read_u64(flash, eoff + 16)?;

        if kind == BIOS_ENTRY_APOB && apob_dst.is_none() && dst != u64::MAX {
            apob_dst = Some(dst);
        }
        if kind == BIOS_ENTRY_RESET_IMAGE && (flags & BIOS_FLAG_RESET != 0) && reset_entry.is_none()
        {
            reset_entry = Some((flags, size, src, dst));
        }
    }

    let (flags, expected_size, raw_src, reset_dst) =
        reset_entry.ok_or_else(|| BootError("BIOS directory has no 0x62 reset image".into()))?;
    let src_off = resolve_addr(raw_src, bios_dir_off, flash.len())?;

    let reset_image = if flags & BIOS_FLAG_COMPRESSED != 0 {
        // AMD compressed BIOS images carry a 0x100-byte header followed by a zlib stream.
        let zlib_off = src_off
            .checked_add(0x100)
            .filter(|&o| o <= flash.len())
            .ok_or_else(|| {
                BootError(format!(
                    "compressed 0x62 header out of bounds at {src_off:#x}"
                ))
            })?;
        let compressed_len = read_u32(flash, src_off + 0x14)? as usize;
        let compressed = if compressed_len > 0 {
            zlib_off
                .checked_add(compressed_len)
                .and_then(|end| flash.get(zlib_off..end))
                .unwrap_or(&flash[zlib_off..])
        } else {
            &flash[zlib_off..]
        };
        let limit = if expected_size > 0 {
            expected_size.min(MAX_RESET_IMAGE_LEN)
        } else {
            MAX_RESET_IMAGE_LEN
        };
        let decompressed = miniz_oxide::inflate::decompress_to_vec_zlib_with_limit(
            compressed, limit,
        )
        .map_err(|e| {
            BootError(format!(
                "zlib decompress 0x62 at {zlib_off:#x} failed: {e:?}"
            ))
        })?;
        if expected_size != 0 && decompressed.len() != expected_size {
            return Err(BootError(format!(
                "0x62 decompressed size {:#x} != directory size {expected_size:#x}",
                decompressed.len()
            )));
        }
        decompressed
    } else {
        src_off
            .checked_add(expected_size)
            .and_then(|end| flash.get(src_off..end))
            .ok_or_else(|| BootError(format!("raw 0x62 image out of bounds at {src_off:#x}")))?
            .to_vec()
    };

    if reset_image.len() < 0x1_0000 {
        return Err(BootError(format!(
            "reset image smaller than 64 KiB ({:#x} bytes)",
            reset_image.len()
        )));
    }
    let end = reset_dst
        .checked_add(reset_image.len() as u64)
        .ok_or_else(|| BootError("reset image end overflow".into()))?;
    let bl2_end = end
        .checked_add(bl2_bytes.len() as u64)
        .ok_or_else(|| BootError("$BL2 copy end overflow".into()))?;
    if bl2_end > crate::phoenix::DEFAULT_TOM {
        return Err(BootError(format!(
            "reset image + $BL2 ({reset_dst:#x}..{bl2_end:#x}) exceeds DRAM ({:#x})",
            crate::phoenix::DEFAULT_TOM
        )));
    }
    if let Some(apob) = apob_dst
        && apob >= crate::phoenix::DEFAULT_TOM
    {
        return Err(BootError(format!(
            "APOB destination {apob:#x} exceeds DRAM ({:#x})",
            crate::phoenix::DEFAULT_TOM
        )));
    }
    let reset_cs_base = end - 0x1_0000;

    Ok(PspBootImage {
        reset_image,
        reset_dst,
        reset_cs_base,
        bl2_ram_addr: end,
        bl2_bytes,
        apob_dst,
        boot_slot,
        bios_dir_off,
        rom_page,
        efs_off,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_truncated_and_recursive_directories() {
        // Recursive $PSP pointing to itself via LEVEL2 (0x40) must error, not stack-overflow.
        let mut flash = vec![0xffu8; 0x3_0000];
        flash[0x2_0000..0x2_0004].copy_from_slice(&EFS_SIGNATURE.to_le_bytes());
        flash[0x2_0014..0x2_0018].copy_from_slice(&0x1_0000u32.to_le_bytes());
        flash[0x1_0000..0x1_0004].copy_from_slice(PSP_COOKIE);
        flash[0x1_0008..0x1_000c].copy_from_slice(&1u32.to_le_bytes());
        flash[0x1_0010] = PSP_ENTRY_LEVEL2;
        flash[0x1_0018..0x1_0020].copy_from_slice(&0x1_0000u64.to_le_bytes());
        assert!(load_psp_boot_image(&flash).is_err());

        // Inflated entry count past end of flash must error, not panic.
        flash[0x1_0008..0x1_000c].copy_from_slice(&0x10_0000u32.to_le_bytes());
        assert!(load_psp_boot_image(&flash).is_err());
    }

    #[test]
    fn ab_slot_selection_and_fallback_when_slot_a_is_erased() {
        // Build a synthetic 1 MiB A/B flash with ISH A (0x48) and ISH B (0x4a).
        let mut flash = vec![0xffu8; 0x10_0000];
        // EFS at 0x20000 pointing to $PSP at 0x30000
        flash[0x2_0000..0x2_0004].copy_from_slice(&EFS_SIGNATURE.to_le_bytes());
        flash[0x2_0014..0x2_0018].copy_from_slice(&0x3_0000u32.to_le_bytes());

        // $PSP at 0x30000 with 2 entries: 0x48 -> ISH_A (0x40000), 0x4a -> ISH_B (0x41000)
        flash[0x3_0000..0x3_0004].copy_from_slice(PSP_COOKIE);
        flash[0x3_0008..0x3_000c].copy_from_slice(&2u32.to_le_bytes());
        flash[0x3_0010] = PSP_ENTRY_RECOVERY_A;
        flash[0x3_0018..0x3_0020].copy_from_slice(&0x4_0000u64.to_le_bytes());
        flash[0x3_0020] = PSP_ENTRY_RECOVERY_B;
        flash[0x3_0028..0x3_0030].copy_from_slice(&0x4_1000u64.to_le_bytes());

        // Helper to populate a slot's ISH -> $PL2 -> $BL2 -> 0x62 reset image
        let mut write_slot = |ish: usize, pl2: usize, bl2: usize, img: usize, marker: u8| {
            flash[ish + 0x10..ish + 0x14].copy_from_slice(&(pl2 as u32).to_le_bytes());
            flash[pl2..pl2 + 4].copy_from_slice(PL2_COOKIE);
            flash[pl2 + 8..pl2 + 12].copy_from_slice(&1u32.to_le_bytes());
            flash[pl2 + 16] = PSP_ENTRY_BIOS_TABLE;
            flash[pl2 + 24..pl2 + 32].copy_from_slice(&(bl2 as u64).to_le_bytes());
            flash[bl2..bl2 + 4].copy_from_slice(BL2_COOKIE);
            flash[bl2 + 8..bl2 + 12].copy_from_slice(&1u32.to_le_bytes());
            flash[bl2 + 16] = BIOS_ENTRY_RESET_IMAGE;
            flash[bl2 + 18] = BIOS_FLAG_RESET;
            flash[bl2 + 20..bl2 + 24].copy_from_slice(&0x1_0000u32.to_le_bytes());
            flash[bl2 + 24..bl2 + 32].copy_from_slice(&(img as u64).to_le_bytes());
            flash[bl2 + 32..bl2 + 40].copy_from_slice(&0x76ff_0000u64.to_le_bytes());
            flash[img..img + 0x1_0000].fill(marker);
        };
        write_slot(0x4_0000, 0x5_0000, 0x6_0000, 0x8_0000, 0xaa);
        write_slot(0x4_1000, 0x5_1000, 0x6_1000, 0x9_0000, 0xbb);

        // Default selects Slot A
        let boot_a = load_psp_boot_image_with_slot(&flash, None).unwrap();
        assert_eq!(boot_a.boot_slot, PspBootSlot::SlotA);
        assert_eq!(boot_a.reset_image[0], 0xaa);

        // Explicit Slot B selects Slot B
        let boot_b = load_psp_boot_image_with_slot(&flash, Some(PspBootSlot::SlotB)).unwrap();
        assert_eq!(boot_b.boot_slot, PspBootSlot::SlotB);
        assert_eq!(boot_b.reset_image[0], 0xbb);

        // Erase Slot A's ISH -> default automatically falls back to Slot B!
        flash[0x4_0000..0x4_0100].fill(0xff);
        let fallback = load_psp_boot_image_with_slot(&flash, None).unwrap();
        assert_eq!(fallback.boot_slot, PspBootSlot::SlotB);
        assert_eq!(fallback.reset_image[0], 0xbb);
    }

    #[test]
    fn gen1_efs_bhd_fallback_skips_non_bhd_pointers() {
        let mut flash = vec![0xffu8; 0x10_0000];
        flash[0x2_0000..0x2_0004].copy_from_slice(&EFS_SIGNATURE.to_le_bytes());
        // Stale non-BHD pointer at 0x1c, valid $BHD at 0x18 -> 0x40000
        flash[0x2_001c..0x2_0020].copy_from_slice(&0x3_0000u32.to_le_bytes());
        flash[0x2_0018..0x2_001c].copy_from_slice(&0x4_0000u32.to_le_bytes());
        flash[0x4_0000..0x4_0004].copy_from_slice(BHD_COOKIE);
        flash[0x4_0008..0x4_000c].copy_from_slice(&1u32.to_le_bytes());
        flash[0x4_0010] = BIOS_ENTRY_RESET_IMAGE;
        flash[0x4_0012] = BIOS_FLAG_RESET;
        flash[0x4_0014..0x4_0018].copy_from_slice(&0x1_0000u32.to_le_bytes());
        flash[0x4_0018..0x4_0020].copy_from_slice(&0x6_0000u64.to_le_bytes());
        flash[0x4_0020..0x4_0028].copy_from_slice(&0x76ff_0000u64.to_le_bytes());
        flash[0x6_0000..0x7_0000].fill(0x5a);

        let boot = load_psp_boot_image(&flash).unwrap();
        assert_eq!(boot.boot_slot, PspBootSlot::Single);
        assert_eq!(boot.bios_dir_off, 0x4_0000);
        assert_eq!(boot.reset_image[0], 0x5a);
    }
}
