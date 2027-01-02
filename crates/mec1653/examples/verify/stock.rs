//! Lenovo N24HT37W: where strict mode stops, the frontier undriven inputs
//! cannot move, the flash checksum, and the TPS65988 driver.

use std::collections::{BTreeSet, HashMap};

use femu_core::{Pc, Runnable};
use femu_mec1653::pd::{Adapter, PdEvent};
use femu_mec1653::{Access, Fill, Machine};
use sha2::{Digest, Sha256};

use crate::charge::IIN_HOST;
use crate::{MS, TE_PATH, advance, exploring, settle_or};

const STOCK: &str = "befcb425b9f2a83b959c0ef3ee490420b7c5e5ffa2a792fda821d0ff355e77cf";
/// Matching normalized MMIO accesses across all stock fills (measured).
/// The last one reads GPIO173's Pin Control word while the pin is still an
/// unconfigured input. Its net, USB_ON1, only reaches the TPS2069C enable
/// (NM-B501 sheets 40, 56), so the pad bit stock tests is undefined.
const FRONTIER_MMIO: usize = 1107;
/// Every explored trace reaches its accesses well before this.
const TRACE_LIMIT_NS: u64 = 200 * MS;
/// TPS65988 IntMask1 and IntClear1.
const PD_INT_MASK1: u8 = 0x16;
const PD_INT_CLEAR1: u8 = 0x18;
/// Pin Control of an idle SMB05 line: GPIO output, open drain, high.
const SMB05_IDLE: u32 = 0x1_0100;

pub fn run(flash: &[u8]) -> Result<(), String> {
    strict_stop(flash)?;
    checksum_negative(flash)?;
    frontier(flash)
}

fn strict_stop(flash: &[u8]) -> Result<(), String> {
    ensure_eq!(format!("{:x}", Sha256::digest(flash)), STOCK);
    let mut m = Machine::new(flash.to_owned())?;
    let error = loop {
        ensure!(m.now_ns() < 80 * MS, "stock observation deadline");
        if let Err(e) = m.step_once() {
            break e;
        }
    };
    // Strict mode rejects the first read with bits no model drives: the
    // pad bits (16, 24) of GPIO165's Pin Control word.
    let stop = Access {
        pc: 0x13214,
        addr: 0xf0c5d4,
        size: 4,
        write: None,
    };
    if m.fault() != Some(stop) || m.mmio_count() != 2 {
        m.dump_state();
        return Err(format!("stock strict stop moved: {error}"));
    }
    println!("Stock strict stop: {error}");
    Ok(())
}

/// Stock's TPS65988 IntMask1: soft/hard reset, plug, VDM, contracts, source
/// caps, power path, power/status/PD status updates, Cmd1 complete, and
/// bits 56..64 (Lenovo/TI specific, not decoded).
const STOCK_PD_MASK: [u8; 11] = [0x0b, 0x78, 0x80, 0x4d, 0, 0, 0, 0xcf, 0x01, 0, 0];

type PdWrite = (usize, u8, Vec<u8>);

/// Stock's TPS65988 init: mask, then clear all events, port 0 then port 1.
fn stock_pd_init() -> Vec<PdWrite> {
    [0, 1]
        .into_iter()
        .flat_map(|p| {
            [
                (p, PD_INT_MASK1, STOCK_PD_MASK.to_vec()),
                (p, PD_INT_CLEAR1, vec![0xff; 11]),
            ]
        })
        .collect()
}

fn pd_writes(m: &mut Machine) -> Vec<PdWrite> {
    m.battery()
        .pd()
        .log()
        .iter()
        .filter_map(|e| match e {
            PdEvent::Write {
                port, reg, data, ..
            } => Some((*port, *reg, data.clone())),
            _ => None,
        })
        .collect()
}

/// What any firmware driving the TPS65988 like stock does: stock's init
/// first, no 4CC command (no SRDY: the controller closes the sink switch
/// itself), and SMB05 released between transfers.
pub fn check_stock_pd_driver(m: &mut Machine) -> Result<(), String> {
    let writes = pd_writes(m);
    ensure!(
        writes.starts_with(&stock_pd_init()),
        "PD init {writes:02x?}"
    );
    let pd = m.battery().pd();
    let cmd = pd
        .log()
        .iter()
        .find(|e| matches!(e, PdEvent::Command { .. }));
    ensure!(cmd.is_none(), "4CC command sent: {cmd:x?}");
    // A poll may be under way.
    settle_or(
        m,
        20 * MS,
        |m| {
            [0o141, 0o142]
                .iter()
                .all(|&pin| m.pin_control(pin) == SMB05_IDLE)
        },
        "SMB05 not released",
    )
}

/// Stock's TPS65988 driver with undriven inputs as ones (with zeros stock
/// never reaches it), and the BQ25700A IIN_HOST it derives from the
/// contract: 0x3e00 (3150 mA) from 20 V/3.25 A, 0x2a00 (2150 mA) from
/// 20 V/2.25 A.
pub fn pd(flash: &[u8]) -> Result<(), String> {
    ensure_eq!(format!("{:x}", Sha256::digest(flash)), STOCK);
    for (watts, iin) in [(65, 0x3e00u16), (45, 0x2a00)] {
        let mut m = exploring(flash, Fill::Ones)?;
        advance(&mut m, 1_000 * MS)?;
        let writes = pd_writes(&mut m);
        ensure_eq!(writes, stock_pd_init(), "stock PD init");
        let attach = m.now_ns();
        m.battery().pd().attach(1, Adapter::watts(watts));
        advance(&mut m, attach + 500 * MS)?;
        check_stock_pd_driver(&mut m)?;
        let c = m.battery().charger();
        let first = c
            .writes
            .iter()
            .find(|&&(t, reg, _)| t > attach && reg == IIN_HOST);
        ensure_eq!(first.map(|w| w.2), Some(iin), "{watts} W: IIN_HOST");
        println!("Stock PD {watts} W: IIN_HOST {iin:#06x} after attach, no 4CC commands");
    }
    Ok(())
}

/// One MMIO transaction with the undriven bits cleared.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct Row {
    pc: u32,
    addr: u32,
    size: u8,
    write: bool,
    value: u32,
    ns: u64,
}

/// Stock milestones counted up to the first VCI latch-reset read.
#[derive(Debug, Default, Eq, PartialEq)]
struct Checkpoints {
    sums: u32,
    entered: bool,
    eeprom_reads: u32,
    timer_irqs: u64,
}

/// Hash the first `n` distinct stock accesses, with undriven bits as zeros,
/// the way the QEMU fixture modeled them. A run of equal accesses counts
/// once: how often stock polls the clock lock depends on the EC clock, which
/// the fixture did not model. a Pin Control read returned the stored
/// word, so bit 24 reads 0 and bit 16 the last value written (every reset
/// value has it clear).
fn qemu_view(flash: &[u8], n: usize) -> Result<String, String> {
    let mut m = exploring(flash, Fill::Zeros)?;
    let mut hash = Sha256::new();
    let mut written = HashMap::new();
    let mut done = 0;
    let mut last = String::new();
    while done < n {
        ensure!(m.now_ns() < TRACE_LIMIT_NS, "only {done} of {n} accesses");
        let before = m.mmio_count();
        m.step_once()?;
        if m.mmio_count() == before {
            continue;
        }
        let (a, mut value) = m.last_mmio().expect("completed MMIO access");
        let pin_control = (0xf0c400..0xf0c700).contains(&a.addr) && a.size == 4;
        match a.write {
            Some(v) if pin_control => {
                written.insert(a.addr, v);
            }
            None if pin_control => {
                let stored = written.get(&a.addr).copied().unwrap_or(0);
                value = value & !(1 << 24 | 1 << 16) | stored & 1 << 16;
            }
            _ => {}
        }
        let op = if a.write.is_some() { "write" } else { "read" };
        let line = format!("{op} {:#x}/{} {value:#x}\n", a.addr, a.size);
        if line != last {
            hash.update(&line);
            done += 1;
            last = line;
        }
    }
    Ok(format!("{:x}", hash.finalize()))
}

fn explore(
    flash: &[u8],
    fill: Fill,
    until: u64,
) -> Result<(Machine, Vec<Row>, Checkpoints), String> {
    let mut m = exploring(flash, fill)?;
    let mut rows = Vec::new();
    let mut seen = Checkpoints::default();
    let mut at_vci = None;
    while m.now_ns() < until {
        if at_vci.is_none() {
            match m.pc() {
                Pc::Flat(0x214e) => seen.sums += 1,
                Pc::Flat(0xc99c) => seen.entered = true,
                Pc::Flat(0x2d284) => seen.eeprom_reads += 1,
                _ => (),
            }
        }
        let before = m.mmio_count();
        m.step_once()?;
        if m.mmio_count() != before {
            let (a, v) = m.last_mmio().expect("completed MMIO access");
            if at_vci.is_none() && (a.addr, a.write) == (0xf0d008, None) {
                seen.timer_irqs = m.interrupts()[23];
                at_vci = Some(rows.len());
            }
            rows.push(Row {
                pc: a.pc,
                addr: a.addr,
                size: a.size,
                write: a.write.is_some(),
                value: v & !m.last_undetermined(),
                ns: m.now_ns(),
            });
        }
    }
    Ok((m, rows, seen))
}

/// Core registers (r0-r63, PC, STATUS32) and all of SRAM after the first `n`
/// MMIO accesses. Device state is not included.
fn state_after(flash: &[u8], fill: Fill, n: u64) -> Result<(Vec<u32>, Vec<u8>), String> {
    let mut m = exploring(flash, fill)?;
    while m.mmio_count() < n {
        ensure!(
            m.now_ns() < TRACE_LIMIT_NS,
            "only {} of {n} accesses",
            m.mmio_count()
        );
        m.step_once()?;
    }
    let mut sram = vec![0; 0x4000];
    ensure_eq!(m.peek_memory(0x80_0000, &mut sram), sram.len());
    let mut regs = m.cpu().regs.to_vec();
    regs.extend([m.cpu().pc, m.cpu().status32()]);
    Ok((regs, sram))
}

/// Run stock with undriven input bits as zeros, ones and four pseudo-random
/// streams. Up to the first difference, nothing the fills vary changed the
/// observed MMIO. That bounds, but does not prove, independence: a branch on
/// bits the fills happen to agree on, or a path that diverges and rejoins
/// between accesses, stays invisible.
fn frontier(flash: &[u8]) -> Result<(), String> {
    let until = TRACE_LIMIT_NS;
    let (mut zeros, a, seen) = explore(flash, Fill::Zeros, until)?;
    ensure_eq!(
        seen,
        Checkpoints {
            sums: 6,
            entered: true,
            eeprom_reads: 2,
            timer_irqs: 30,
        }
    );
    // Independent, uncapped QEMU reference trace up to the VCI read, which
    // returned zero for the bits these models now leave undriven. The hash
    // is a test oracle only, never device input.
    ensure_eq!(
        qemu_view(flash, 372)?,
        "1906c60a15ad49851104535b269a11631d0e7500152ea99c3e5d4713c18374d6"
    );
    ensure_eq!(zeros.power().register(TE_PATH), 0x90);
    ensure_eq!(zeros.power().register(0x105), 0xa7);
    let mut same = a.len();
    let fills = [
        Fill::Ones,
        Fill::Random(1),
        Fill::Random(2),
        Fill::Random(3),
        Fill::Random(4),
    ];
    for fill in fills {
        let (m, b, _) = explore(flash, fill, until)?;
        ensure_eq!(m.vci_effective_strobes(), 0);
        let n = a.iter().zip(&b).take_while(|(x, y)| x == y).count();
        // A trace that ends early has not diverged.
        ensure!(
            n < a.len() && n < b.len(),
            "{fill:?}: no difference in {n} accesses"
        );
        same = same.min(n);
    }
    ensure_eq!(same, FRONTIER_MMIO);
    // Matching MMIO alone could hide an undriven value parked in RAM or a
    // register. Before the diverging read SRAM must agree; registers that
    // still hold fill-dependent values are reported, since without liveness
    // nothing here shows whether they are dead.
    let before = u64::try_from(same - 1).expect("MMIO count fits u64");
    let (regs, sram) = state_after(flash, Fill::Zeros, before)?;
    let mut live = BTreeSet::new();
    for fill in fills {
        let (r, m) = state_after(flash, fill, before)?;
        ensure!(m == sram, "SRAM depends on undriven bits ({fill:?})");
        live.extend(
            r.iter()
                .zip(&regs)
                .enumerate()
                .filter(|(_, (x, y))| x != y)
                .map(|(i, _)| i),
        );
    }
    ensure_eq!(live.iter().copied().collect::<Vec<_>>(), [0, 9]);
    println!("Stock: SRAM equal under all fills; r0 and r9 hold fill-dependent values");
    let Row {
        pc,
        addr,
        size,
        write,
        ns,
        ..
    } = a[same - 1];
    println!(
        "Stock: {same} MMIO accesses to {ns} ns match under zeros, ones and 4 random fills; next differs after {addr:#x}/{size} {} at {pc:#x}",
        if write { "write" } else { "read" }
    );
    Ok(())
}

fn checksum_negative(flash: &[u8]) -> Result<(), String> {
    // In-memory negative control only. Never modify the supplied file.
    let mut damaged = flash.to_vec();
    damaged[0x30000] ^= 1;
    let mut m = Machine::new(damaged)?;
    advance(&mut m, 10 * MS)?;
    ensure_eq!(m.pc(), Pc::Flat(0x2166));
    let mut marker = [0; 4];
    ensure_eq!(m.peek_memory(0x803ffc, &mut marker), 4);
    ensure_eq!(marker, [0; 4]);
    Ok(())
}
