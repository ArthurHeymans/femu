//! Fast sparse compressed snapshot save/load for [`femu_arm::Machine<Ast2500>`].

use std::fs;
use std::path::Path;

use femu_arm::Machine;
use femu_bus::Device;

use crate::ast2600::Ast2600;
use crate::{Ast2500, Chip};

const MAGIC_AST2600_V1: &[u8; 8] = b"FEMU2601";

const MAGIC_V1: &[u8; 8] = b"FEMUBMC1";
const MAGIC_V2: &[u8; 8] = b"FEMUBMC2";
const MAGIC_V3: &[u8; 8] = b"FEMUBMC3";
const MAGIC_V4: &[u8; 8] = b"FEMUBMC4";
const MAGIC_V5: &[u8; 8] = b"FEMUBMC5";
const MAGIC_V6: &[u8; 8] = b"FEMUBMC6";
const MAGIC_V7: &[u8; 8] = b"FEMUBMC7";
const MAGIC_V8: &[u8; 8] = b"FEMUBMC8";
const MAGIC_V9: &[u8; 8] = b"FEMUBMC9";
const MAGIC_V10: &[u8; 8] = b"FEMUBMCA";
const PAGE: usize = 4096;

pub(crate) fn w32(out: &mut Vec<u8>, v: u32) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn w64(out: &mut Vec<u8>, v: u64) {
    out.extend_from_slice(&v.to_le_bytes());
}

pub(crate) fn r32(d: &mut &[u8]) -> Result<u32, String> {
    if d.len() < 4 {
        return Err("truncated snapshot (u32)".into());
    }
    let v = u32::from_le_bytes(d[..4].try_into().unwrap());
    *d = &d[4..];
    Ok(v)
}

fn r64(d: &mut &[u8]) -> Result<u64, String> {
    if d.len() < 8 {
        return Err("truncated snapshot (u64)".into());
    }
    let v = u64::from_le_bytes(d[..8].try_into().unwrap());
    *d = &d[8..];
    Ok(v)
}

fn rbool(d: &mut &[u8]) -> Result<bool, String> {
    if d.is_empty() {
        return Err("truncated snapshot (bool)".into());
    }
    let v = d[0] != 0;
    *d = &d[1..];
    Ok(v)
}

/// Saves a full AST2500 or AST2400 BMC machine state to `path` in V10 format.
pub fn save(machine: &Machine<Ast2500>, path: &Path) -> Result<(), String> {
    let mut raw = Vec::with_capacity(64 * 1024);
    // V9: the chip and the size of its SDRAM, which a machine has to match.
    w32(&mut raw, machine.soc.chip() as u32);
    w64(&mut raw, machine.soc.sdram.len() as u64);
    w64(&mut raw, machine.clock.now());
    w64(&mut raw, machine.instructions);
    machine.cpu.save_state(&mut raw);

    let soc = &machine.soc;
    // VIC
    for v in [
        soc.vic.edge_latched,
        soc.vic.soft,
        soc.vic.enable,
        soc.vic.select,
        soc.vic.sense,
        soc.vic.event,
        soc.vic.dual_edge,
    ] {
        w64(&mut raw, v);
    }
    // Timers
    w32(&mut raw, soc.timers.ctrl1);
    w32(&mut raw, soc.timers.ctrl2);
    for c in &soc.timers.ch {
        w32(&mut raw, c.status);
        w32(&mut raw, c.reload);
        w32(&mut raw, c.match1);
        w32(&mut raw, c.match2);
        raw.push(u8::from(c.enabled));
        raw.push(u8::from(c.ext_clk));
        raw.push(u8::from(c.overflow_irq_en));
        w64(&mut raw, c.last_tick_ns);
    }
    // SCU, SDMC, WDT, AHBC
    raw.push(u8::from(soc.scu.borrow().unlocked));
    w32(&mut raw, soc.scu.borrow().rng);
    for &r in &soc.scu.borrow().regs {
        w32(&mut raw, r);
    }
    raw.push(u8::from(soc.sdmc.unlocked));
    for &r in &soc.sdmc.regs {
        w32(&mut raw, r);
    }
    for &r in &soc.wdt.regs {
        w32(&mut raw, r);
    }
    for &t in &soc.wdt.last_ns {
        w64(&mut raw, t);
    }
    raw.push(u8::from(soc.ahbc.unlocked));
    for &r in &soc.ahbc.regs {
        w32(&mut raw, r);
    }
    // LPC, GPIO, FMC
    for &r in &soc.lpc.regs {
        w32(&mut raw, r);
    }
    for r in &soc.gpio.regs {
        w32(&mut raw, *r);
    }
    soc.fmc.save_regs(&mut raw);
    // SRAM
    let sram = soc.sram.bytes().unwrap();
    w32(&mut raw, sram.len() as u32);
    raw.extend_from_slice(sram);

    // Sparse non-zero 4 KiB pages of SDRAM
    let sdram = soc.sdram.bytes().unwrap();
    let mut nonzero_pages = Vec::new();
    for (idx, chunk) in sdram.as_chunks::<PAGE>().0.iter().enumerate() {
        if chunk.iter().any(|&b| b != 0) {
            nonzero_pages.push(idx as u32);
        }
    }
    w32(&mut raw, nonzero_pages.len() as u32);
    for idx in nonzero_pages {
        w32(&mut raw, idx);
        let off = idx as usize * PAGE;
        raw.extend_from_slice(&sdram[off..off + PAGE]);
    }
    soc.fmc.save_dirty_flash(&mut raw);
    // V3 extended peripheral state: UART1..5, I2C, SPI1 regs, KCS3/KCS4 channels.
    soc.uart1.save_state(&mut raw);
    soc.uart2.save_state(&mut raw);
    soc.uart3.save_state(&mut raw);
    soc.uart4.save_state(&mut raw);
    soc.uart5.save_state(&mut raw);
    soc.i2c.save_state(&mut raw);
    soc.spi1.save_regs(&mut raw);
    // V10 adds KCS2 after the two channels present since V3.
    for kcs in [&soc.lpc.kcs3, &soc.lpc.kcs4, &soc.lpc.kcs2] {
        match kcs {
            Some(k) => {
                raw.push(1);
                k.save_state(&mut raw);
            }
            None => raw.push(0),
        }
    }
    // V4: CP15 Vector Base Address Register (appended to keep V1..V3 CPU layout intact).
    w32(&mut raw, machine.cpu.cp15.vbar);
    // V5: Ethernet MACs (registers, ring pointers, PHY).
    soc.mac1.save_state(&mut raw);
    soc.mac2.save_state(&mut raw);

    // V6: extended FMC registers (seg12, write filters, lock, flag status).
    soc.fmc.save_ext_regs(&mut raw);
    // V7: high-priority TX ring assembly state.
    soc.mac1.save_hp_tx(&mut raw);
    soc.mac2.save_hp_tx(&mut raw);
    // V8: ADC and fan controller registers, and the parts on the I2C buses.
    for register in soc.adc.regs.iter().chain(&soc.fans.regs) {
        w32(&mut raw, *register);
    }
    soc.i2c.save_parts(&mut raw);

    let compressed = miniz_oxide::deflate::compress_to_vec(&raw, 1);
    let mut file_bytes = Vec::with_capacity(MAGIC_V10.len() + compressed.len());
    file_bytes.extend_from_slice(MAGIC_V10);
    file_bytes.extend_from_slice(&compressed);
    fs::write(path, file_bytes).map_err(|e| format!("{}: {e}", path.display()))
}

/// Restores a previously saved AST2500 or AST2400 BMC machine state from `path`.
pub fn load(machine: &mut Machine<Ast2500>, path: &Path) -> Result<(), String> {
    let bytes = fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    restore(machine, &bytes).map_err(|e| format!("{}: {e}", path.display()))
}

/// Restores a machine from the bytes of a snapshot file.
pub fn restore(machine: &mut Machine<Ast2500>, bytes: &[u8]) -> Result<(), String> {
    if bytes.len() < MAGIC_V10.len() {
        return Err("invalid BMC snapshot magic".into());
    }
    let version: u8 = match &bytes[..8] {
        m if m == MAGIC_V10 => 10,
        m if m == MAGIC_V9 => 9,
        m if m == MAGIC_V8 => 8,
        m if m == MAGIC_V7 => 7,
        m if m == MAGIC_V6 => 6,
        m if m == MAGIC_V5 => 5,
        m if m == MAGIC_V4 => 4,
        m if m == MAGIC_V3 => 3,
        m if m == MAGIC_V2 => 2,
        m if m == MAGIC_V1 => 1,
        _ => return Err("invalid BMC snapshot magic".into()),
    };
    let raw = miniz_oxide::inflate::decompress_to_vec(&bytes[8..])
        .map_err(|e| format!("inflate failed: {e:?}"))?;
    let mut d = raw.as_slice();

    // Before V9 there was only the AST2500, with 512 MiB.
    let (chip, sdram_len) = if version >= 9 {
        (r32(&mut d)?, r64(&mut d)?)
    } else {
        (Chip::Ast2500 as u32, crate::SDRAM_SIZE as u64)
    };
    let soc = &machine.soc;
    if (chip, sdram_len) != (soc.chip() as u32, soc.sdram.len() as u64) {
        return Err(format!(
            "snapshot is of another machine than the {:?} with {} MiB of SDRAM",
            soc.chip(),
            soc.sdram.len() >> 20
        ));
    }

    let clock_ns = r64(&mut d)?;
    let now = machine.clock.now();
    if clock_ns < now {
        return Err(format!(
            "snapshot clock ({clock_ns} ns) is behind machine clock ({now} ns)"
        ));
    }
    if clock_ns > now {
        machine.clock.advance(clock_ns - now);
    }
    machine.instructions = r64(&mut d)?;
    machine.cpu.load_state(&mut d)?;

    let soc = &mut machine.soc;
    soc.vic.edge_latched = r64(&mut d)?;
    soc.vic.soft = r64(&mut d)?;
    soc.vic.enable = r64(&mut d)?;
    soc.vic.select = r64(&mut d)?;
    soc.vic.sense = r64(&mut d)?;
    soc.vic.event = r64(&mut d)?;
    soc.vic.dual_edge = r64(&mut d)?;

    soc.timers.ctrl1 = r32(&mut d)?;
    soc.timers.ctrl2 = r32(&mut d)?;
    for c in &mut soc.timers.ch {
        c.status = r32(&mut d)?;
        c.reload = r32(&mut d)?;
        c.match1 = r32(&mut d)?;
        c.match2 = r32(&mut d)?;
        c.enabled = rbool(&mut d)?;
        c.ext_clk = rbool(&mut d)?;
        c.overflow_irq_en = rbool(&mut d)?;
        c.last_tick_ns = r64(&mut d)?;
    }

    soc.scu.borrow_mut().unlocked = rbool(&mut d)?;
    soc.scu.borrow_mut().rng = r32(&mut d)?;
    for r in &mut soc.scu.borrow_mut().regs {
        *r = r32(&mut d)?;
    }
    soc.sdmc.unlocked = rbool(&mut d)?;
    for r in &mut soc.sdmc.regs {
        *r = r32(&mut d)?;
    }
    for r in &mut soc.wdt.regs {
        *r = r32(&mut d)?;
    }
    for t in &mut soc.wdt.last_ns {
        *t = r64(&mut d)?;
    }
    soc.ahbc.unlocked = rbool(&mut d)?;
    for r in &mut soc.ahbc.regs {
        *r = r32(&mut d)?;
    }

    for r in &mut soc.lpc.regs {
        *r = r32(&mut d)?;
    }
    soc.lpc.regs[0x84 / 4] &= !0x3; // Clear any stale W1C HICR6 snoop status bits
    soc.lpc.sync_kcs_irq_enables();
    for r in &mut soc.gpio.regs {
        *r = r32(&mut d)?;
    }
    soc.fmc.load_regs(&mut d)?;

    let sram_len = r32(&mut d)? as usize;
    if d.len() < sram_len {
        return Err("truncated sram in snapshot".into());
    }
    let sram_dst = soc.sram.as_mut_slice();
    if sram_len > sram_dst.len() {
        return Err(format!(
            "snapshot SRAM length ({sram_len}) exceeds target SRAM size ({})",
            sram_dst.len()
        ));
    }
    sram_dst[..sram_len].copy_from_slice(&d[..sram_len]);
    d = &d[sram_len..];

    let page_count = r32(&mut d)? as usize;
    let sdram = soc.sdram.as_mut_slice();
    sdram.fill(0);
    for _ in 0..page_count {
        let idx = r32(&mut d)? as usize;
        if d.len() < PAGE {
            return Err("truncated sdram page in snapshot".into());
        }
        let off = idx.checked_mul(PAGE);
        if let Some(off) = off
            && off.checked_add(PAGE).is_some_and(|end| end <= sdram.len())
        {
            sdram[off..off + PAGE].copy_from_slice(&d[..PAGE]);
        }
        d = &d[PAGE..];
    }
    if version >= 2 {
        soc.fmc.load_dirty_flash(&mut d)?;
    }
    if version >= 3 {
        soc.uart1.load_state(&mut d)?;
        soc.uart2.load_state(&mut d)?;
        soc.uart3.load_state(&mut d)?;
        soc.uart4.load_state(&mut d)?;
        soc.uart5.load_state(&mut d)?;
        soc.i2c.load_state(&mut d)?;
        soc.spi1.load_regs(&mut d)?;
        for kcs in [&mut soc.lpc.kcs3, &mut soc.lpc.kcs4]
            .into_iter()
            .chain((version >= 10).then_some(&mut soc.lpc.kcs2))
        {
            let present = rbool(&mut d)?;
            if present {
                if let Some(k) = kcs {
                    k.load_state(&mut d)?;
                } else {
                    if d.len() < 4 {
                        return Err("truncated KCS state in snapshot".into());
                    }
                    d = &d[4..];
                }
            }
        }
    }
    if version >= 4 {
        machine.cpu.cp15.vbar = r32(&mut d)?;
    }
    if version >= 5 {
        soc.mac1.load_state(&mut d)?;
        soc.mac2.load_state(&mut d)?;
    }
    if version >= 6 {
        soc.fmc.load_ext_regs(&mut d)?;
    }
    if version >= 7 {
        soc.mac1.load_hp_tx(&mut d)?;
        soc.mac2.load_hp_tx(&mut d)?;
    }
    if version >= 8 {
        for register in soc.adc.regs.iter_mut().chain(&mut soc.fans.regs) {
            *register = r32(&mut d)?;
        }
        soc.i2c.load_parts(&mut d)?;
    }
    if !d.is_empty() {
        return Err(format!("{} trailing bytes after snapshot decode", d.len()));
    }
    Ok(())
}

/// Saves a full Cortex-A7 + AST2600 BMC machine state to `path`.
pub fn save_ast2600(machine: &Machine<Ast2600>, path: &Path) -> Result<(), String> {
    let mut raw = Vec::with_capacity(64 * 1024);
    w64(&mut raw, machine.clock.now());
    w64(&mut raw, machine.instructions);
    machine.cpu.save_state(&mut raw);
    // Cortex-A7 / ARMv7-A extras
    w32(&mut raw, machine.cpu.cp15.vbar);
    w32(&mut raw, machine.cpu.cp15.prrr);
    w32(&mut raw, machine.cpu.cp15.nmrr);
    w32(&mut raw, machine.cpu.cp15.csselr);
    w32(&mut raw, machine.cpu.cp15.cntfrq);
    w64(&mut raw, machine.cpu.cp15.cntp_cval);
    w32(&mut raw, machine.cpu.cp15.cntp_ctl);
    w64(&mut raw, machine.cpu.cp15.cntv_cval);
    w32(&mut raw, machine.cpu.cp15.cntv_ctl);
    for &d in &machine.cpu.vfp.d {
        w64(&mut raw, d);
    }
    w32(&mut raw, machine.cpu.vfp.fpscr);
    w32(&mut raw, machine.cpu.vfp.fpexc);

    let soc = &machine.soc;
    soc.gic.save_state(&mut raw);
    // Timers
    w32(&mut raw, soc.timers.ctrl1);
    w32(&mut raw, soc.timers.ctrl2);
    for c in &soc.timers.ch {
        w32(&mut raw, c.status);
        w32(&mut raw, c.reload);
        w32(&mut raw, c.match1);
        w32(&mut raw, c.match2);
        raw.push(u8::from(c.enabled));
        raw.push(u8::from(c.ext_clk));
        raw.push(u8::from(c.overflow_irq_en));
        w64(&mut raw, c.last_tick_ns);
    }
    // SCU, SDMC, WDT
    raw.push(u8::from(soc.scu.unlocked));
    w32(&mut raw, soc.scu.rng);
    for &r in &soc.scu.regs {
        w32(&mut raw, r);
    }
    raw.push(u8::from(soc.sdmc.unlocked));
    for &r in &soc.sdmc.regs {
        w32(&mut raw, r);
    }
    for ch in &soc.wdt.regs {
        for &r in ch {
            w32(&mut raw, r);
        }
    }
    for &t in &soc.wdt.last_ns {
        w64(&mut raw, t);
    }
    // LPC & GPIO0/1
    for &r in &soc.lpc.regs {
        w32(&mut raw, r);
    }
    for &r in soc.gpio0.regs.iter().chain(&soc.gpio1.regs) {
        w32(&mut raw, r);
    }
    soc.fmc.save_regs(&mut raw);
    soc.fmc.save_ext_regs(&mut raw);
    soc.spi1.save_regs(&mut raw);

    // SRAM
    let sram = soc.sram.bytes().unwrap();
    w32(&mut raw, sram.len() as u32);
    raw.extend_from_slice(sram);

    // Sparse non-zero 4 KiB SDRAM pages
    let sdram = soc.sdram.bytes().unwrap();
    let total_pages = sdram.len() / PAGE;
    let count_pos = raw.len();
    w32(&mut raw, 0);
    let mut non_zero = 0u32;
    for page_idx in 0..total_pages {
        let slice = &sdram[page_idx * PAGE..(page_idx + 1) * PAGE];
        if slice.iter().any(|&b| b != 0) {
            w32(&mut raw, page_idx as u32);
            raw.extend_from_slice(slice);
            non_zero += 1;
        }
    }
    raw[count_pos..count_pos + 4].copy_from_slice(&non_zero.to_le_bytes());

    soc.fmc.save_dirty_flash(&mut raw);
    soc.uart1.save_state(&mut raw);
    soc.uart2.save_state(&mut raw);
    soc.uart3.save_state(&mut raw);
    soc.uart4.save_state(&mut raw);
    soc.uart5.save_state(&mut raw);
    soc.i2c.save_state(&mut raw);
    soc.i2c.save_parts(&mut raw);
    for kcs in [&soc.lpc.kcs2, &soc.lpc.kcs3, &soc.lpc.kcs4] {
        if let Some(k) = kcs {
            raw.push(1);
            k.save_state(&mut raw);
        } else {
            raw.push(0);
        }
    }
    for mac in [&soc.mac0, &soc.mac1, &soc.mac2, &soc.mac3] {
        mac.save_state(&mut raw);
        mac.save_hp_tx(&mut raw);
    }
    for &r in soc
        .adc0
        .regs
        .iter()
        .chain(&soc.adc1.regs)
        .chain(&soc.fans.regs)
    {
        w32(&mut raw, r);
    }

    let compressed = miniz_oxide::deflate::compress_to_vec(&raw, 1);
    let mut out = Vec::with_capacity(8 + compressed.len());
    out.extend_from_slice(MAGIC_AST2600_V1);
    out.extend_from_slice(&compressed);
    fs::write(path, out).map_err(|e| format!("{}: {e}", path.display()))
}

/// Loads an AST2600 BMC snapshot from `path` into `machine`.
pub fn load_ast2600(machine: &mut Machine<Ast2600>, path: &Path) -> Result<(), String> {
    let bytes = fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    restore_ast2600(machine, &bytes)
}

/// Restores an AST2600 BMC snapshot from in-memory `bytes` into `machine`.
pub fn restore_ast2600(machine: &mut Machine<Ast2600>, bytes: &[u8]) -> Result<(), String> {
    if bytes.len() < 8 || &bytes[..8] != MAGIC_AST2600_V1 {
        return Err("invalid AST2600 BMC snapshot magic".into());
    }
    let raw = miniz_oxide::inflate::decompress_to_vec(&bytes[8..])
        .map_err(|e| format!("AST2600 snapshot inflate: {e:?}"))?;
    let mut d: &[u8] = &raw;

    let clock_ns = r64(&mut d)?;
    let now = machine.clock.now();
    if clock_ns < now {
        return Err(format!(
            "AST2600 snapshot clock ({clock_ns} ns) is behind machine clock ({now} ns)"
        ));
    }
    if clock_ns > now {
        machine.clock.advance(clock_ns - now);
    }
    machine.instructions = r64(&mut d)?;
    machine.cpu.load_state(&mut d)?;
    machine.cpu.cp15.vbar = r32(&mut d)?;
    machine.cpu.cp15.prrr = r32(&mut d)?;
    machine.cpu.cp15.nmrr = r32(&mut d)?;
    machine.cpu.cp15.csselr = r32(&mut d)?;
    machine.cpu.cp15.cntfrq = r32(&mut d)?;
    machine.cpu.cp15.cntp_cval = r64(&mut d)?;
    machine.cpu.cp15.cntp_ctl = r32(&mut d)?;
    machine.cpu.cp15.cntv_cval = r64(&mut d)?;
    machine.cpu.cp15.cntv_ctl = r32(&mut d)?;
    machine.cpu.cp15.tick_timers(clock_ns);
    for reg in &mut machine.cpu.vfp.d {
        *reg = r64(&mut d)?;
    }
    machine.cpu.vfp.fpscr = r32(&mut d)?;
    machine.cpu.vfp.fpexc = r32(&mut d)?;

    let soc = &mut machine.soc;
    soc.gic.load_state(&mut d)?;
    soc.timers.ctrl1 = r32(&mut d)?;
    soc.timers.ctrl2 = r32(&mut d)?;
    for c in &mut soc.timers.ch {
        c.status = r32(&mut d)?;
        c.reload = r32(&mut d)?;
        c.match1 = r32(&mut d)?;
        c.match2 = r32(&mut d)?;
        c.enabled = rbool(&mut d)?;
        c.ext_clk = rbool(&mut d)?;
        c.overflow_irq_en = rbool(&mut d)?;
        c.last_tick_ns = r64(&mut d)?;
    }
    soc.scu.unlocked = rbool(&mut d)?;
    soc.scu.rng = r32(&mut d)?;
    for r in &mut soc.scu.regs {
        *r = r32(&mut d)?;
    }
    soc.sdmc.unlocked = rbool(&mut d)?;
    for r in &mut soc.sdmc.regs {
        *r = r32(&mut d)?;
    }
    if (soc.sdmc.regs[1] & 0x3) != soc.sdmc.size.mcr04_bits() {
        return Err(format!(
            "AST2600 snapshot SDRAM size does not match target ({} MiB)",
            soc.sdmc.size.bytes() >> 20
        ));
    }
    for ch in &mut soc.wdt.regs {
        for r in ch {
            *r = r32(&mut d)?;
        }
    }
    for t in &mut soc.wdt.last_ns {
        *t = r64(&mut d)?;
    }
    for r in &mut soc.lpc.regs {
        *r = r32(&mut d)?;
    }
    soc.lpc.regs[0x84 / 4] &= !0x3;
    soc.lpc.sync_kcs_irq_enables();
    for r in soc.gpio0.regs.iter_mut().chain(&mut soc.gpio1.regs) {
        *r = r32(&mut d)?;
    }
    soc.fmc.load_regs(&mut d)?;
    soc.fmc.load_ext_regs(&mut d)?;
    soc.spi1.load_regs(&mut d)?;

    let sram_len = r32(&mut d)? as usize;
    if d.len() < sram_len {
        return Err("truncated sram in AST2600 snapshot".into());
    }
    let sram_dst = soc.sram.as_mut_slice();
    if sram_len > sram_dst.len() {
        return Err("AST2600 snapshot SRAM exceeds target size".into());
    }
    sram_dst[..sram_len].copy_from_slice(&d[..sram_len]);
    d = &d[sram_len..];

    let page_count = r32(&mut d)? as usize;
    let sdram = soc.sdram.as_mut_slice();
    sdram.fill(0);
    for _ in 0..page_count {
        let idx = r32(&mut d)? as usize;
        if d.len() < PAGE {
            return Err("truncated sdram page in AST2600 snapshot".into());
        }
        let off = idx
            .checked_mul(PAGE)
            .filter(|&off| off.checked_add(PAGE).is_some_and(|end| end <= sdram.len()))
            .ok_or_else(|| "AST2600 snapshot SDRAM page exceeds target size".to_string())?;
        sdram[off..off + PAGE].copy_from_slice(&d[..PAGE]);
        d = &d[PAGE..];
    }
    soc.fmc.load_dirty_flash(&mut d)?;
    soc.uart1.load_state(&mut d)?;
    soc.uart2.load_state(&mut d)?;
    soc.uart3.load_state(&mut d)?;
    soc.uart4.load_state(&mut d)?;
    soc.uart5.load_state(&mut d)?;
    soc.i2c.load_state(&mut d)?;
    soc.i2c.load_parts(&mut d)?;
    for kcs in [&mut soc.lpc.kcs2, &mut soc.lpc.kcs3, &mut soc.lpc.kcs4] {
        let present = rbool(&mut d)?;
        if present {
            if let Some(k) = kcs {
                k.load_state(&mut d)?;
            } else {
                if d.len() < 4 {
                    return Err("truncated KCS state in AST2600 snapshot".into());
                }
                d = &d[4..];
            }
        }
    }
    for mac in [&mut soc.mac0, &mut soc.mac1, &mut soc.mac2, &mut soc.mac3] {
        mac.load_state(&mut d)?;
        mac.load_hp_tx(&mut d)?;
    }
    for r in soc
        .adc0
        .regs
        .iter_mut()
        .chain(&mut soc.adc1.regs)
        .chain(&mut soc.fans.regs)
    {
        *r = r32(&mut d)?;
    }
    if !d.is_empty() {
        return Err(format!(
            "{} trailing bytes after AST2600 snapshot decode",
            d.len()
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use femu_bus::{Clock, Width};
    use femu_core::{KcsChannel, Trace};
    use femu_i2c::I2cBus;
    use femu_i2c::server::{RegisterSlave, Tmp75, reading};

    #[test]
    fn a_snapshot_keeps_the_devices_a_driver_set_up() {
        // A sensor behind a switch, as the driver last selected it.
        let sensor_bus = |soc: &mut Ast2500| {
            let mut channel = I2cBus::new();
            let sensor = Tmp75::new(reading(30_000));
            channel.attach(Box::new(RegisterSlave::new(0x4c, sensor)));
            let bus = soc.i2c.bus(4.try_into().unwrap());
            bus.attach_switch(0x71, vec![I2cBus::new(), channel]);
        };
        let clock = Clock::new();
        let bmc_flash = vec![0xffu8; 8192];
        let mut soc = Ast2500::mj11(
            bmc_flash.clone(),
            None,
            clock.clone(),
            Box::new(std::io::sink()),
            None,
            None,
        );
        let kcs_ch = KcsChannel::new(soc.lpc_irq_line());
        soc.lpc.attach_kcs3(kcs_ch.bmc_side());
        sensor_bus(&mut soc);
        let mut m1 = Machine::new(soc, clock, Trace::discard());

        // Mutate UART5, I2C, LPC HICR2, KCS3, and SDRAM.
        m1.soc.uart5.write(4, Width::B1, 0x03); // IER
        m1.soc.i2c.write(0x30c, Width::B4, 0x1f); // bus 7 intr_ctrl
        m1.soc.lpc.write(0x08, Width::B4, 0x08); // HICR2 IBFIE3
        m1.soc.lpc.write(0x100, Width::B4, 1 << 6); // HICRB iLPC2AHB lock
        m1.soc.sdram.as_mut_slice()[0x2000] = 0x5a;
        m1.soc.adc.write(0, Width::B4, 0xffff_000f);
        let bus = m1.soc.i2c.bus(4.try_into().unwrap());
        bus.start(0x71, false, 0).unwrap();
        bus.write_byte(0x71, 1 << 1, 0).unwrap();
        bus.stop(0x71, 0);
        bus.start(0x4c, false, 0).unwrap();
        bus.write_byte(0x4c, 1, 0).unwrap(); // configuration
        bus.write_byte(0x4c, 0x60, 0).unwrap();
        bus.stop(0x4c, 0);
        m1.cpu.r[0] = 0x1234_5678;
        m1.cpu.cp15.vbar = 0x8001_0000;

        let path = std::env::temp_dir().join(format!("femu-snap-test-{}.snap", std::process::id()));
        save(&m1, &path).expect("save");

        let clock2 = Clock::new();
        let mut soc2 = Ast2500::mj11(
            bmc_flash,
            None,
            clock2.clone(),
            Box::new(std::io::sink()),
            None,
            None,
        );
        let kcs_ch2 = KcsChannel::new(soc2.lpc_irq_line());
        soc2.lpc.attach_kcs3(kcs_ch2.bmc_side());
        sensor_bus(&mut soc2);
        let mut m2 = Machine::new(soc2, clock2, Trace::discard());

        load(&mut m2, &path).expect("load");
        let _ = fs::remove_file(&path);

        assert_eq!(m2.cpu.r[0], 0x1234_5678);
        assert_eq!(m2.cpu.cp15.vbar, 0x8001_0000);
        assert_eq!(m2.soc.sdram.as_mut_slice()[0x2000], 0x5a);
        assert_eq!(m2.soc.uart5.read(4, Width::B1), 0x03);
        assert_eq!(m2.soc.i2c.read(0x30c, Width::B4), 0x1f);
        assert_eq!(m2.soc.lpc.read(0x08, Width::B4), 0x08);
        assert!(m2.soc.ilpc2ahb().disabled.get());
        assert_eq!(m2.soc.adc.read(0, Width::B4), 0xffff_010f);
        let bus = m2.soc.i2c.bus(4.try_into().unwrap());
        bus.start(0x4c, false, 0).unwrap();
        bus.write_byte(0x4c, 1, 0).unwrap();
        assert_eq!(bus.start(0x4c, true, 0), Ok(0));
        assert_eq!(bus.read_byte(0x4c, 0), Ok((0x60, 0)));
    }

    #[test]
    fn a_snapshot_loads_only_into_the_chip_it_came_from() {
        use crate::Ast2500Config;

        let machine = |config: Ast2500Config| {
            let clock = Clock::new();
            let chip = config.chip;
            let soc = Ast2500::new(
                config,
                vec![0xff; 8192],
                None,
                clock.clone(),
                Box::new(std::io::sink()),
                None,
                None,
            );
            match chip {
                Chip::Ast2400 => Machine::new_arm926(soc, clock, Trace::discard()),
                Chip::Ast2500 => Machine::new(soc, clock, Trace::discard()),
            }
        };
        let path = std::env::temp_dir().join(format!("femu-chip-test-{}.snap", std::process::id()));
        for (from, to) in [
            (Ast2500Config::leopard(), Ast2500Config::mj11()),
            (Ast2500Config::mj11(), Ast2500Config::leopard()),
        ] {
            save(&machine(from), &path).expect("save");
            assert!(
                load(&mut machine(to), &path)
                    .unwrap_err()
                    .contains("another machine")
            );
            load(&mut machine(from), &path).expect("load");
        }
        let _ = fs::remove_file(&path);
    }

    #[test]
    fn ast2600_snapshot_roundtrip() {
        use crate::ast2600::{Ast2600Config, GIC_BASE};

        let clock = Clock::new();
        let bmc_flash = vec![0xffu8; 8192];
        let soc = Ast2600::new(
            Ast2600Config::s8040(),
            bmc_flash.clone(),
            None,
            clock.clone(),
            Box::new(std::io::sink()),
            None,
            None,
        );
        let mut m1 = Machine::new_cortex_a7(soc, clock, Trace::discard(), GIC_BASE);
        m1.soc.attach_cpu_timers(&mut m1.cpu);
        m1.cpu.r[0] = 0xdead_beef;
        m1.cpu.cp15.vbar = 0x8002_0000;
        m1.cpu.cp15.cntp_cval = 0x0000_0012_3456_789a;
        m1.cpu.cp15.cntp_ctl = 1;
        m1.cpu.vfp.d[3] = 0x4009_21fb_5444_2d18;
        m1.cpu.vfp.fpexc = 1 << 30;
        m1.soc.sdram.as_mut_slice()[0x3000] = 0xa5;
        m1.soc.i2c.write(0x780 + 0x0c, Width::B4, 0x1f); // bus 14 intr_ctrl

        let path =
            std::env::temp_dir().join(format!("femu-ast2600-snap-{}.snap", std::process::id()));
        save_ast2600(&m1, &path).expect("save_ast2600");

        let clock2 = Clock::new();
        let soc2 = Ast2600::new(
            Ast2600Config::s8040(),
            bmc_flash,
            None,
            clock2.clone(),
            Box::new(std::io::sink()),
            None,
            None,
        );
        let mut m2 = Machine::new_cortex_a7(soc2, clock2, Trace::discard(), GIC_BASE);
        m2.soc.attach_cpu_timers(&mut m2.cpu);
        load_ast2600(&mut m2, &path).expect("load_ast2600");
        let _ = fs::remove_file(&path);

        assert_eq!(m2.cpu.r[0], 0xdead_beef);
        assert_eq!(m2.cpu.cp15.vbar, 0x8002_0000);
        assert_eq!(m2.cpu.cp15.cntp_cval, 0x0000_0012_3456_789a);
        assert_eq!(m2.cpu.cp15.cntp_ctl & 1, 1);
        assert_eq!(m2.cpu.vfp.d[3], 0x4009_21fb_5444_2d18);
        assert_eq!(m2.cpu.vfp.fpexc, 1 << 30);
        assert_eq!(m2.soc.sdram.as_mut_slice()[0x3000], 0xa5);
        assert_eq!(m2.soc.i2c.read(0x780 + 0x0c, Width::B4), 0x1f);
    }
}
