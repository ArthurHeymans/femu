//! Execute raw, unmodified EC images. No guest instrumentation, emulator
//! process, debugger, MMIO replay, or host clock. A frontier is not a boot.
use femu_core::{Pc, Runnable};
use femu_mec1653::pd::{Adapter, PdEvent};
use femu_mec1653::{Access, Fill, Machine, Reset};
use sha2::{Digest, Sha256};
use std::env;
use std::fs;

const MS: u64 = 1_000_000;
/// Matching normalized MMIO accesses across all stock fills (measured).
/// The last one reads GPIO173's Pin Control word while the pin is still an
/// unconfigured input. Its net, USB_ON1, only reaches the TPS2069C enable
/// (NM-B501 sheets 40, 56), so the pad bit stock tests is undefined.
const FRONTIER_MMIO: usize = 2515;
const STOCK: &str = "befcb425b9f2a83b959c0ef3ee490420b7c5e5ffa2a792fda821d0ff355e77cf";
const HIGH: (bool, bool, bool) = (true, true, true);
const LOW: (bool, bool, bool) = (false, false, false);

fn advance(m: &mut Machine, deadline: u64) -> Result<(), String> {
    m.advance_to(deadline).map_err(|e| {
        m.dump_state();
        format!("{}: {e}", m.pc())
    })
}

fn trace_step(m: &mut Machine, mmio: &mut Sha256) -> Result<(), String> {
    let before = m.mmio_count();
    m.step_once()?;
    if m.mmio_count() != before {
        assert_eq!(m.mmio_count(), before + 1, "missed MMIO access");
        let (access, value) = m.last_mmio().expect("completed MMIO access");
        let op = if access.write.is_some() {
            "write"
        } else {
            "read"
        };
        mmio.update(format!(
            "{op} {:#x}/{} {value:#x}\n",
            access.addr, access.size
        ));
    }
    Ok(())
}

/// Separate regression oracle: the build ID alone does not pin linked code.
/// Never apply the historical trace digest to a different firmware build.
/// A machine that fills undriven input bits instead of rejecting them.
fn exploring(flash: &[u8], fill: Fill) -> Result<Machine, String> {
    let mut m = Machine::new(flash.to_owned())?;
    m.explore_undetermined(fill);
    Ok(m)
}

fn rust_reference(flash: &[u8]) -> Result<(), String> {
    let mut m = exploring(flash, Fill::Zeros)?;
    m.thermal().set_temp(40);
    let mut mmio = Sha256::new();
    // Historical capture ends immediately before the 35th timer interrupt.
    while m.now_ns() < 35_157_968 {
        trace_step(&mut m, &mut mmio)?;
    }
    let hash = format!("{:x}", mmio.finalize());
    println!(
        "Rust no-host trace: {} transactions, sha256={hash}",
        m.mmio_count()
    );
    if format!("{:x}", Sha256::digest(flash))
        == "41a9c80f782e032d17c2664f4040bbea06dd8460d3b6708d7fdbd7bb3d43fd1a"
    {
        assert_eq!(m.mmio_count(), 22_074);
        // The QEMU capture hashed to f1aa4247... with fixed pack currents of
        // -850/-420 mA. The pack plant reports 0 mA on the idle path; that
        // word is the only difference.
        assert_eq!(
            hash,
            "b442fee5c6fcb04f30dc83dc9a318ab54ee95a529ce66f015bb1600f27a33fa6"
        );
    } else {
        println!("No frozen MMIO baseline for this build; checking live scenarios only");
    }
    Ok(())
}

fn stock(flash: &[u8]) -> Result<(), String> {
    assert_eq!(format!("{:x}", Sha256::digest(flash)), STOCK);
    let mut m = Machine::new(flash.to_owned())?;
    let error = loop {
        if m.now_ns() >= 80 * MS {
            return Err("stock observation deadline".into());
        }
        if let Err(e) = m.step_once() {
            break e;
        }
    };
    // Strict mode rejects the first read with bits no model drives: the
    // pad bits (16, 24) of GPIO154's Pin Control word.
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

/// Stock's TPS65988 driver with undriven inputs as ones (with zeros stock
/// never reaches it): its init writes, that it sends no 4CC command (no
/// SRDY: the controller closes the sink switch itself), that it releases
/// SMB05 between transfers, and the BQ25700A IIN_HOST it derives from the
/// contract: 3100 mA from 20 V/3.25 A, 2100 mA from 20 V/2.25 A.
fn stock_pd(flash: &[u8]) -> Result<(), String> {
    assert_eq!(format!("{:x}", Sha256::digest(flash)), STOCK);
    for (watts, iin) in [(65, 0x3e00u16), (45, 0x2a00)] {
        let mut m = exploring(flash, Fill::Ones)?;
        advance(&mut m, 1_000 * MS)?;
        let writes: Vec<(usize, u8, Vec<u8>)> = m
            .battery()
            .pd()
            .log()
            .iter()
            .filter_map(|e| match e {
                PdEvent::Write {
                    port, reg, data, ..
                } => Some((*port, *reg, data.clone())),
                _ => None,
            })
            .collect();
        let want: Vec<(usize, u8, Vec<u8>)> = [0, 1]
            .into_iter()
            .flat_map(|p| [(p, 0x16, STOCK_PD_MASK.to_vec()), (p, 0x18, vec![0xff; 11])])
            .collect();
        if writes != want {
            return Err(format!("stock PD init: {writes:02x?}"));
        }
        // Between transfers GPIO141/142 are GPIO outputs, open drain, high.
        for pin in [0o141, 0o142] {
            if m.pin_control(pin) != 0x1_0100 {
                return Err(format!("SMB05 pin {pin:o} {:#x}", m.pin_control(pin)));
            }
        }
        let attach = m.now_ns();
        m.battery().pd().attach(1, Adapter::watts(watts));
        advance(&mut m, attach + 500 * MS)?;
        let c = m.battery().charger();
        let first = c.writes.iter().find(|w| w.0 > attach && w.1 == 0x3f);
        if first.map(|w| w.2) != Some(iin) {
            return Err(format!("{watts} W: IIN_HOST {first:x?}, want {iin:#06x}"));
        }
        if let Some(cmd) = m
            .battery()
            .pd()
            .log()
            .iter()
            .find(|e| matches!(e, PdEvent::Command { .. }))
        {
            return Err(format!("stock sent a 4CC command: {cmd:x?}"));
        }
        println!("Stock PD {watts} W: IIN_HOST {iin:#06x} after attach, no 4CC commands");
    }
    Ok(())
}

/// One MMIO transaction with the bits that do not matter cleared.
type Row = (u32, u32, u8, bool, u32, u64);

/// Stock milestones counted up to the first VCI latch-reset read.
#[derive(Debug, Default, Eq, PartialEq)]
struct Checkpoints {
    sums: u32,
    entered: bool,
    eeprom_reads: u32,
    timer_irqs: u64,
}

/// Hash the first `n` stock accesses, with undriven bits as zeros, the way
/// the QEMU fixture modeled them: a Pin Control read returned the stored
/// word, so bit 24 reads 0 and bit 16 the last value written (every reset
/// value has it clear).
fn qemu_view(flash: &[u8], n: usize) -> Result<String, String> {
    let mut m = exploring(flash, Fill::Zeros)?;
    let mut hash = Sha256::new();
    let mut written = std::collections::HashMap::new();
    let mut done = 0;
    while done < n {
        let before = m.mmio_count();
        m.step_once()?;
        if m.mmio_count() == before {
            continue;
        }
        done += 1;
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
        hash.update(format!("{op} {:#x}/{} {value:#x}\n", a.addr, a.size));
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
            let v = v & !m.last_undetermined();
            rows.push((a.pc, a.addr, a.size, a.write.is_some(), v, m.now_ns()));
        }
    }
    Ok((m, rows, seen))
}

/// Core registers (r0-r63, PC, STATUS32) and all of SRAM after the first `n`
/// MMIO accesses. Device state is not included.
fn state_after(flash: &[u8], fill: Fill, n: u64) -> Result<(Vec<u32>, Vec<u8>), String> {
    let mut m = exploring(flash, fill)?;
    while m.mmio_count() < n {
        m.step_once()?;
    }
    let mut sram = vec![0; 0x4000];
    assert_eq!(m.peek_memory(0x80_0000, &mut sram), sram.len());
    let mut regs = m.cpu().regs.to_vec();
    regs.extend([m.cpu().pc, m.cpu().status32()]);
    Ok((regs, sram))
}

/// Run stock with undriven input bits as zeros, ones and four pseudo-random
/// streams. Up to the first difference, nothing the fills vary changed the
/// observed MMIO. That bounds, but does not prove, independence: a branch on
/// bits the fills happen to agree on, or a path that diverges and rejoins
/// between accesses, stays invisible.
fn stock_frontier(flash: &[u8]) -> Result<(), String> {
    let until = 200 * MS;
    let (mut zeros, a, seen) = explore(flash, Fill::Zeros, until)?;
    assert_eq!(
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
    assert_eq!(
        qemu_view(flash, 2455)?,
        "871448575a7cdd18aa75a9b13a99fd5306fd6fcc6409d6965e6c66fd558ac94f"
    );
    assert_eq!(zeros.power().register(0x101), 0x90);
    assert_eq!(zeros.power().register(0x105), 0xa7);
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
        assert_eq!(m.vci_effective_strobes(), 0);
        same = same.min(a.iter().zip(&b).take_while(|(x, y)| x == y).count());
    }
    // Matching MMIO alone could hide an undriven value parked in RAM or a
    // register. Before the diverging read SRAM must agree; registers that
    // still hold fill-dependent values are reported, since without liveness
    // nothing here shows whether they are dead.
    let (regs, sram) = state_after(flash, Fill::Zeros, same as u64 - 1)?;
    let mut live = std::collections::BTreeSet::new();
    for fill in fills {
        let (r, m) = state_after(flash, fill, same as u64 - 1)?;
        assert!(m == sram, "SRAM depends on undriven bits ({fill:?})");
        live.extend((0..r.len()).filter(|&i| r[i] != regs[i]));
    }
    assert_eq!(live.iter().copied().collect::<Vec<_>>(), [0, 9]);
    println!("Stock: SRAM equal under all fills; r0 and r9 hold fill-dependent values");
    let (pc, addr, size, write, _, ns) = a[same - 1];
    println!(
        "Stock: {same} MMIO accesses to {ns} ns match under zeros, ones and 4 random fills; next differs after {addr:#x}/{size} {} at {pc:#x}",
        if write { "write" } else { "read" }
    );
    assert_eq!(same, FRONTIER_MMIO);
    Ok(())
}

fn stock_checksum_negative(flash: &[u8]) -> Result<(), String> {
    // In-memory negative control only. Never modify the supplied file.
    let mut damaged = flash.to_vec();
    damaged[0x30000] ^= 1;
    let mut m = Machine::new(damaged)?;
    advance(&mut m, 10 * MS)?;
    assert_eq!(m.pc(), Pc::Flat(0x2166));
    let mut marker = [0; 4];
    assert_eq!(m.peek_memory(0x803ffc, &mut marker), 4);
    assert_eq!(marker, [0; 4]);
    Ok(())
}

fn wait_status(m: &mut Machine, bit: u8, high: bool) -> Result<(), String> {
    let end = m.now_ns() + 5 * MS;
    while (m.inb(0x66)? & bit != 0) != high {
        if m.now_ns() >= end {
            return Err(format!("EC0 status timeout bit {bit}"));
        }
        let next = m.now_ns() + 1024;
        advance(m, next)?;
    }
    Ok(())
}

fn ec_read(m: &mut Machine, offset: u8) -> Result<u8, String> {
    wait_status(m, 2, false)?;
    m.outb(0x66, 0x80)?;
    wait_status(m, 2, false)?;
    m.outb(0x62, offset)?;
    wait_status(m, 1, true)?;
    m.inb(0x62)
}

fn ec_write(m: &mut Machine, offset: u8, value: u8) -> Result<(), String> {
    for (port, byte) in [(0x66, 0x81), (0x62, offset), (0x62, value)] {
        wait_status(m, 2, false)?;
        m.outb(port, byte)?;
    }
    wait_status(m, 2, false)
}

fn next_event(m: &mut Machine) -> Result<u8, String> {
    wait_status(m, 2, false)?;
    m.outb(0x66, 0x84)?;
    wait_status(m, 1, true)?;
    m.inb(0x62)
}

fn identity(m: &mut Machine) -> Result<(), String> {
    for (offset, expected) in (0xf0..=0xf7).zip(*b"T480RS01") {
        assert_eq!(ec_read(m, offset)?, expected, "EC RAM {offset:#x}");
    }
    Ok(())
}

fn startup(m: &mut Machine) -> Result<(), String> {
    if !m.ec_ready() {
        m.dump_state();
        return Err("EC0 BAR closed".into());
    }
    wait_status(m, 1, true)?;
    assert_eq!(m.inb(0x62)?, 0x55);
    identity(m)
}

#[derive(Clone, Copy, Debug)]
enum Scenario {
    Cycle,
    Posted,
    Battery,
    Stalled,
    Thermal,
    ButtonReset,
    External,
    SuspendReset,
    Watchdog,
    FanStall,
    Inputs,
}

fn exercise(flash: &[u8], scenario: Scenario, fill: Fill) -> Result<(), String> {
    use Scenario::*;
    let mut m = exploring(flash, fill)?;
    m.power().set_delay(match scenario {
        Posted => 50_000,
        Battery | ButtonReset | Watchdog => 500_000,
        _ => 0,
    });
    if matches!(scenario, Battery | Stalled) {
        m.power().set_ac(false);
    }
    if matches!(scenario, Stalled) {
        m.battery().set_stalled(0, true);
        m.battery().set_stalled(1, true);
    }
    advance(&mut m, 30 * MS)?;
    startup(&mut m)?;
    advance(&mut m, 35 * MS)?;
    assert!(m.resets().is_empty());
    assert_eq!(m.power().presses(), 0);
    assert_eq!(m.power().rails(), LOW);
    assert!(m.kicks() > 4, "watchdog not serviced");
    assert_eq!(m.boot_count(), 1);
    m.power().wake(0, 2);
    advance(&mut m, 85 * MS)?;
    assert_eq!(m.power().register(0x4a) & 2, 0);
    let before_button_reset = m.kicks();
    if matches!(scenario, ButtonReset) {
        assert_eq!(m.power().presses(), 1);
        m.reset(Reset::External);
    }
    advance(&mut m, 150 * MS)?;
    if !matches!(scenario, Stalled | ButtonReset) {
        assert_eq!(m.power().rails(), HIGH);
        assert!(m.power().bpwrg());
        assert_eq!(m.power().register(0x44) & 2, 2);
        assert_eq!(m.power().presses(), 1);
        // On AC BT0 charges first (stock 0x4ac8); on battery the
        // removable BT1 carries the load (measured on stock).
        let want = if matches!(scenario, Battery) {
            0x96
        } else {
            0x99
        };
        assert_eq!(m.power().register(0x101), want);
        assert_eq!(ec_read(&mut m, 0x78)?, 55);
        assert_eq!(ec_read(&mut m, 0x38)? & 0x80, 0x80);
        assert_eq!(ec_read(&mut m, 0x39)? & 0x80, 0x80);
    }
    match scenario {
        Cycle | Battery | Posted => {
            if matches!(scenario, Battery) {
                // The selected pack carries the 1 A default load; the other
                // idles. Before the first path write no pack is connected,
                // which the plant reports rather than explains.
                assert_eq!(m.battery().pack(1).map(|p| p.2), Some(-1000));
                assert_eq!(m.battery().pack(0).map(|p| p.2), Some(0));
                let unexplained = m.battery().unexplained_ns();
                assert!(unexplained > 0 && unexplained < 150 * MS);
                println!("Battery: {unexplained} ns on battery before a pack was connected");
            }
            m.power().set_sleep(false, true);
            advance(&mut m, 165 * MS)?;
            assert_eq!(m.power().rails(), HIGH);
            assert!(!m.power().bpwrg());
            m.power().wake(0x10, 0);
            advance(&mut m, 235 * MS)?;
            assert_eq!(m.power().presses(), 2);
            assert_eq!(m.power().register(0x49) & 0x10, 0);
            assert!(m.power().bpwrg());
            m.power().set_sleep(false, false);
            advance(&mut m, 260 * MS)?;
            assert_eq!(m.power().rails(), LOW);
            assert_eq!(m.power().register(0x40) & 0x22, 0x22);
        }
        Inputs => {
            // No host RAM shortcuts: H8 masks, AC and lid changes through the guest.
            ec_write(&mut m, 0, 0x02)?;
            ec_write(&mut m, 0x14, 0xc0)?;
            ec_write(&mut m, 0x15, 0x0c)?;
            assert_eq!(ec_read(&mut m, 0x46)? & 0x14, 0x14);
            let mut initial = Vec::new();
            for _ in 0..8 {
                let event = next_event(&mut m)?;
                if event == 0 {
                    break;
                }
                initial.push(event);
            }
            assert!(
                initial.contains(&0x4b) && initial.contains(&0x4d),
                "{initial:?}"
            );
            for (ac, lid, event) in [
                (false, true, 0x27),
                (false, false, 0x2b),
                (true, false, 0x26),
                (true, true, 0x2a),
            ] {
                m.power().set_ac(ac);
                m.power().set_lid(lid);
                let end = m.now_ns() + 4 * MS;
                advance(&mut m, end)?;
                assert_eq!(
                    ec_read(&mut m, 0x46)? & 0x14,
                    u8::from(ac) * 16 + u8::from(lid) * 4
                );
                // Off AC BT1 at once; back on AC the path leaves BT1 for the
                // no-pack route and BT0 follows after the 60 ms dwell.
                assert_eq!(m.power().register(0x101), if ac { 0x90 } else { 0x96 });
                assert_eq!(next_event(&mut m)?, event);
                assert_eq!(next_event(&mut m)?, 0);
                assert!(m.power().bpwrg());
            }
            // Enable the 8042, then require a real matrix press and break sequence.
            m.outb(0x64, 0xae)?;
            for (down, expected) in [(true, &[0x0e][..]), (false, &[0xf0, 0x0e][..])] {
                m.key(0, 0, down);
                let end = m.now_ns() + 35 * MS;
                let mut bytes = Vec::new();
                while m.now_ns() < end {
                    let next = m.now_ns() + 100_000;
                    advance(&mut m, next)?;
                    if m.inb(0x64)? & 1 != 0 {
                        bytes.push(m.inb(0x60)?);
                    }
                }
                assert_eq!(bytes, expected);
            }
        }
        Stalled => {
            advance(&mut m, 1100 * MS)?;
            assert_eq!(m.power().register(0x101), 0);
            assert_eq!(m.power().presses(), 0);
            assert_eq!(m.power().rails(), LOW);
        }
        FanStall => {
            ec_write(&mut m, 0x2f, 0x40)?;
            advance(&mut m, 450 * MS)?;
            let rpm = u16::from_le_bytes([ec_read(&mut m, 0x84)?, ec_read(&mut m, 0x85)?]);
            assert!(m.thermal().rpm() > 1000 && rpm > 1000 && m.interrupts()[17] > 0);
            m.thermal().set_stalled(true);
            advance(&mut m, 750 * MS)?;
            assert_eq!(m.thermal().rpm(), 0);
            assert_eq!(ec_read(&mut m, 0x84)?, 0);
            assert_eq!(ec_read(&mut m, 0x85)?, 0);
            assert_eq!(m.thermal().duty(), 500);
        }
        Thermal => {
            m.thermal().set_temp(100);
            advance(&mut m, 165 * MS)?;
            assert_eq!(m.thermal().duty(), 500);
            advance(&mut m, 185 * MS)?;
            assert_eq!(m.power().rails(), LOW);
            assert_eq!(m.power().register(0x44) & 2, 0);
        }
        ButtonReset => {
            startup(&mut m)?;
            assert!(m.kicks() >= before_button_reset + 5);
            assert_eq!(m.power().rails(), LOW);
            assert_eq!(m.power().register(0x40) & 0x22, 0x22);
        }
        External | SuspendReset | Watchdog => {
            let suspended = matches!(scenario, SuspendReset);
            if suspended {
                m.power().set_sleep(false, true);
                advance(&mut m, 165 * MS)?;
            }
            let kicks = m.kicks();
            if matches!(scenario, Watchdog) {
                let before = m.now_ns();
                m.stall_cpu(5_100 * MS)?;
                assert!((5_000 * MS..5_100 * MS).contains(&(m.now_ns() - before)));
            } else {
                m.reset(Reset::External);
            }
            assert_eq!(m.power().rails(), HIGH);
            let end = m.now_ns() + 35 * MS;
            while m.now_ns() < end {
                m.step_once()?;
                assert_eq!(m.power().rails(), HIGH);
                assert_eq!(m.power().bpwrg(), !suspended);
            }
            startup(&mut m)?;
            assert!(m.kicks() >= kicks + 5);
            assert_eq!(m.power().presses(), 1);
        }
    }
    let expected = match scenario {
        External | ButtonReset | SuspendReset => Some(Reset::External),
        Watchdog => Some(Reset::Watchdog),
        _ => None,
    };
    assert!(m.resets().iter().map(|(_, cause)| *cause).eq(expected));
    assert_eq!(m.boot_count(), 1 + u32::from(expected.is_some()));
    assert_eq!(m.power().stale_reads(), 0);
    assert_eq!(m.power().overlaps(), 0);
    assert_eq!(m.battery().unmodeled_pack_writes(), 0);
    identity(&mut m)?;
    println!(
        "{scenario:?}: {} instructions, {} MMIO, {} watchdog kicks",
        m.instructions(),
        m.mmio_count(),
        m.kicks()
    );
    Ok(())
}

/// BQ25700A POR values (TI SLUSCQ8A §8.6, 3-cell strap) put through the
/// N24HT37W init table at flash 0x315c0: `{reg, keep mask, set}`; 0x3d and
/// 0x3e are written without a read. Stock also ORs ProchotOption0 bit 4
/// from GPIO062, an undriven input here, so that bit is not checked.
#[expect(
    clippy::identity_op,
    reason = "kept as POR & keep | set to match the stock init table"
)]
const CHARGER_INIT: [(u8, u16); 7] = [
    (0x12, (0xe20e & 0x7fde) | 0x0210),
    (0x30, 0x0211 & 0xfffe),
    (0x31, (0x02b7 & 0x3f7d) | 0xc000),
    (0x33, (0x4a54 & 0x01e7) | 0x4000),
    (0x34, (0x8120 & 0x0080) | 0x2638),
    (0x3d, 0),
    (0x3e, 0x2800),
];
const PATH_NONE: u8 = 0x90;
const PATH_BT0: u8 = 0x99;
const PATH_BT1: u8 = 0x96;

fn boot_s0(flash: &[u8], fill: Fill, setup: impl FnOnce(&mut Machine)) -> Result<Machine, String> {
    let mut m = exploring(flash, fill)?;
    setup(&mut m);
    advance(&mut m, 30 * MS)?;
    startup(&mut m)?;
    advance(&mut m, 35 * MS)?;
    m.power().wake(0, 2);
    advance(&mut m, 150 * MS)?;
    if !(m.power().bpwrg() && m.power().rails() == HIGH) {
        return Err("no S0".into());
    }
    Ok(m)
}

fn charge_pd(flash: &[u8], fill: Fill, watts: u32) -> Result<(), String> {
    // BT0 full: BT1 charges, asking 2700 mA, above the 1000 mA low cap.
    let mut m = boot_s0(flash, fill, |m| {
        m.battery().set_remaining(0, 2_400);
        m.battery().pd().attach(1, Adapter::watts(watts));
    })?;
    let (iin, iin_ma) = match watts {
        65 => (0x3c00, 3000),
        _ => (0x2900, 2050),
    };
    let full = settle(&mut m, 3_000 * MS, |m| {
        let c = m.battery().charger();
        c.charge_ma == 2688 && m.power().register(0x101) == PATH_BT1
    })?;
    let c = m.battery().charger();
    // Off before S0 the limit is the asleep one (3100 mA for 65 W).
    let first_iin = c.writes.iter().find(|w| w.1 == 0x3f).map(|w| w.0);
    let iin_at = c
        .writes
        .iter()
        .rev()
        .find(|w| w.1 == 0x3f)
        .map(|w| (w.0, w.2));
    let big_at = c
        .writes
        .iter()
        .find(|w| w.1 == 0x14 && w.2 > 1000)
        .map(|w| w.0);
    if !full || iin_at.map(|w| w.1) != Some(iin) {
        return Err(format!(
            "{watts} W: IIN_HOST {iin_at:x?}, charge {} mA, want {iin:#06x} then 2688 mA",
            c.charge_ma
        ));
    }
    if big_at.is_none_or(|t| first_iin.is_none_or(|i| t < i)) {
        return Err("charge above the low cap before IIN_HOST".into());
    }
    // Stock's init on both ports, then events cleared; no 4CC commands.
    let pd = m.battery().pd().log().to_vec();
    let writes: Vec<(usize, u8)> = pd
        .iter()
        .filter_map(|e| match e {
            PdEvent::Write {
                port, reg, data, ..
            } if *reg == 0x16 => (data[..] == STOCK_PD_MASK).then_some((*port, *reg)),
            PdEvent::Write { port, reg, .. } => Some((*port, *reg)),
            _ => None,
        })
        .take(4)
        .collect();
    if writes != [(0, 0x16), (0, 0x18), (1, 0x16), (1, 0x18)] {
        return Err(format!("PD init {writes:x?}"));
    }
    if pd.iter().any(|e| matches!(e, PdEvent::Command { .. })) {
        return Err("4CC command sent".into());
    }
    for pin in [0o141, 0o142] {
        if m.pin_control(pin) != 0x1_0100 {
            return Err(format!(
                "SMB05 pin {pin:o} left at {:#x}",
                m.pin_control(pin)
            ));
        }
    }
    charge_invariants(&mut m)?;
    let iin_now = |m: &mut Machine| {
        let c = m.battery().charger();
        c.writes.iter().rev().find(|w| w.1 == 0x3f).map(|w| w.2)
    };
    // Renegotiation on the same port, then a second adapter on the other:
    // the weaker contract sets the limit.
    let other = if watts == 65 { 45 } else { 65 };
    m.battery().pd().attach(1, Adapter::watts(other));
    m.battery().pd().attach(0, Adapter::watts(watts));
    let both = settle(&mut m, 3_000 * MS, |m| iin_now(m) == Some(0x2900))?;
    if !both || m.battery().charger().charge_ma != 2688 {
        return Err(format!("45 and 65 W: IIN_HOST {:x?}", iin_now(&mut m)));
    }
    m.battery().pd().detach(0);
    m.battery().pd().attach(1, Adapter::watts(watts));
    // The contract goes, AC stays (another source): stock's 450 mA and the
    // low cap.
    m.battery().pd().detach(1);
    let low = settle(&mut m, 3_000 * MS, |m| {
        m.battery().charger().charge_ma == 960 && iin_now(m) == Some(0x0900)
    })?;
    if !low {
        let ma = m.battery().charger().charge_ma;
        return Err(format!(
            "after detach: {ma} mA, IIN_HOST {:x?}",
            iin_now(&mut m)
        ));
    }
    charge_invariants(&mut m)?;
    // IIN_HOST never goes to POR while a current above the low cap is held
    // (a lower limit with a higher current is safe: input DPM cuts the
    // charge), and never above stock's largest limit.
    let c = m.battery().charger();
    let mut ma = 0u16;
    for &(t, reg, v) in &c.writes {
        match reg {
            0x14 => ma = v,
            0x3f if v > 0x3e00 && ma > 1000 => {
                return Err(format!("IIN_HOST {v:#06x} with {ma} mA held at {t} ns"));
            }
            _ => {}
        }
    }
    println!(
        "Pd({watts}) {fill:?}: IIN_HOST {iin_ma} mA, BT1 at 2688 mA; 2050 mA with both; 450 and 960 mA without contract"
    );
    Ok(())
}

/// Run until the charger and power path settle on `pack` (None: no charging).
fn wait_charging(m: &mut Machine, pack: Option<usize>, within_ns: u64) -> Result<(), String> {
    let path = match pack {
        Some(0) => PATH_BT0,
        Some(_) => PATH_BT1,
        None => PATH_NONE,
    };
    let done = settle(m, within_ns, |m| {
        let c = m.battery().charger();
        let charging = c.charge_ma > 0 && c.charge_option0 & 1 == 0;
        m.power().register(0x101) == path && charging == pack.is_some()
    })?;
    if done {
        Ok(())
    } else {
        let c = m.battery().charger();
        Err(format!(
            "expected {pack:?}: 0x101={:#x} charger {:#x}/{} mA, packs {:?} {:?}",
            m.power().register(0x101),
            c.charge_option0,
            c.charge_ma,
            m.battery().pack(0),
            m.battery().pack(1)
        ))
    }
}

/// Checks every charging scenario shares, on the timestamped histories of
/// charger writes and committed 0x101 routes.
fn charge_invariants(m: &mut Machine) -> Result<(), String> {
    let c = m.battery().charger();
    let paths = m.power().path_writes().to_vec();
    // Stock's init writes come before any charge current.
    let first_current = c.writes.iter().position(|&(_, r, v)| r == 0x14 && v != 0);
    if let Some(i) = first_current {
        for (reg, value) in CHARGER_INIT {
            let seen = c.writes[..i].iter().any(|&(_, r, v)| {
                let ignored = match reg {
                    0x33 => 0x10,   // GPIO062-dependent in stock
                    0x12 => 0x6001, // watchdog and inhibit: see below
                    _ => 0,
                };
                r == reg && v & !ignored == value & !ignored
            });
            if !seen {
                return Err(format!(
                    "init {reg:#x}={value:#06x} missing before charging"
                ));
            }
        }
        // SLUSCQ8A §8.6.4: write the voltage before the current.
        if !c.writes[..i].iter().any(|&(_, r, v)| r == 0x15 && v != 0) {
            return Err("ChargeCurrent written before MaxChargeVoltage".into());
        }
    }
    // Charger state as of time `t`: (inhibited, current) from the last
    // writes at or before `t`. POR is inhibited-unknown with 0 mA.
    let charger_at = |t: u64| {
        let last = |reg| {
            c.writes
                .iter()
                .rev()
                .find(|&&(w, r, _)| w <= t && r == reg)
                .map(|w| w.2)
        };
        (last(0x12).map(|v| v & 1 != 0), last(0x14).unwrap_or(0))
    };
    let route_at = |t: u64| paths.iter().rev().find(|&&(w, _)| w <= t).map(|p| p.1);
    for w in paths.windows(2) {
        let ((t0, from), (t1, to)) = (w[0], w[1]);
        let ac = m.power().ac_at(t1);
        // Stock's ladder 0x1d068: never directly between packs on AC.
        if matches!((from, to), (PATH_BT0, PATH_BT1) | (PATH_BT1, PATH_BT0)) && ac {
            return Err(format!("direct pack switch on AC at {t1} ns"));
        }
        // Attaching a pack on AC from the no-pack route: the charger
        // acknowledged an inhibit with 0 mA, and the route held for stock's
        // three 20-tick ladder steps.
        if from == PATH_NONE && to != PATH_NONE && ac {
            let (inhibited, ma) = charger_at(t1);
            if !(inhibited == Some(true) && ma == 0) {
                return Err(format!(
                    "pack attached at {t1} ns without an acknowledged inhibit"
                ));
            }
            if t1 - t0 < 60 * MS {
                return Err(format!(
                    "pack attached {} us after leaving another",
                    (t1 - t0) / 1000
                ));
            }
        }
    }
    // Every write that enables charge lands while a pack is routed.
    for &(t, r, v) in &c.writes {
        let enables = (r == 0x12 && v & 1 == 0) || (r == 0x14 && v != 0);
        if enables && !matches!(route_at(t), Some(PATH_BT0 | PATH_BT1)) {
            return Err(format!("charge enabled at {t} ns with no pack routed"));
        }
    }
    if m.battery().unmodeled_pack_writes() != 0 || m.power().stale_reads() != 0 {
        return Err("unmodeled pack write or stale ECSPI read".into());
    }
    Ok(())
}

/// SBS BatteryStatus bits (SBS 1.1 §5.1.21).
const SBS_OVER_CHARGED_ALARM: u16 = 0x8000;
const SBS_TERMINATE_CHARGE_ALARM: u16 = 0x4000;
const SBS_OVER_TEMP_ALARM: u16 = 0x1000;
const SBS_FULLY_CHARGED: u16 = 0x0020;
const SBS_FULLY_DISCHARGED: u16 = 0x0010;

#[derive(Clone, Copy, Debug)]
enum Charge {
    /// AC, BT0 at 75 % and BT1 at 48 %: charge BT0 first (stock 0x4ac8)
    /// at its request under the S0 cap, and tell the host.
    Order,
    /// BT0 charges until it reports full, then BT1, then stop.
    Switch,
    /// Each way a pack asks to stop, alone, stops charging it; clearing
    /// it resumes.
    StopRequests,
    /// The charging pack's replies all fail PEC: stop on stale data.
    BadPec,
    /// BT1 charging (BT0 full); BT0 then asks for charge again: keep
    /// charging BT1 while it asks (stock 0x5234).
    Sticky,
    /// On battery, BT1 reports empty: switch straight to BT0.
    BatterySwitch,
    /// AC removed while charging, then restored.
    Unplug,
    /// AC removed while idle on 0x90 with both packs full.
    UnplugIdle,
    /// 100 C while charging: stop charging.
    Hot,
    /// The charger does not answer: never route a pack to charge.
    NoCharger,
    /// Off (S5) on AC: charge, at the 2200 mA asleep cap, as stock does.
    Off,
    /// A 65 W or 45 W USB-PD contract on the USB-C port: IIN_HOST as stock
    /// derives it (3000 mA in S0, 2050 mA), then stock's full S0 cap of
    /// 3300 mA. Losing the contract puts IIN_HOST back to POR and the low
    /// cap back.
    Pd(u32),
    /// 70 s of charging: ChargeCurrent rewritten at most 60 s apart.
    Long,
}

/// Stopped charging `slot`: inhibited, 0 mA, or the pack no longer routed.
fn not_charging(m: &mut Machine, slot: usize) -> bool {
    let c = m.battery().charger();
    let path = if slot == 0 { PATH_BT0 } else { PATH_BT1 };
    c.charge_ma == 0 || c.charge_option0 & 1 != 0 || m.power().register(0x101) != path
}

fn charge(flash: &[u8], scenario: Charge, fill: Fill) -> Result<(), String> {
    use Charge::*;
    if let Off = scenario {
        let mut m = exploring(flash, fill)?;
        advance(&mut m, 30 * MS)?;
        startup(&mut m)?;
        wait_charging(&mut m, Some(0), 1_000 * MS)?;
        assert_eq!(m.power().rails(), LOW, "not off");
        // BT0 asks 1200 mA, under the 2200 mA asleep cap.
        assert_eq!(m.battery().charger().charge_ma, 1152);
        // Turning on keeps the same pack and drops to the S0 cap.
        m.power().wake(0, 2);
        let s0_cap = settle(&mut m, 500 * MS, |m| m.battery().charger().charge_ma == 960)?;
        if !s0_cap || m.power().register(0x101) != PATH_BT0 {
            return Err("S0 cap not applied after power-on".into());
        }
        charge_invariants(&mut m)?;
        println!("Off {fill:?}: charged BT0 in S5 at 1152 mA, then 960 mA in S0");
        return Ok(());
    }
    if let Pd(watts) = scenario {
        return charge_pd(flash, fill, watts);
    }
    let mut m = boot_s0(flash, fill, |m| match scenario {
        Switch => {
            m.battery().set_remaining(0, 2_300);
            m.battery().set_remaining(1, 2_000);
        }
        UnplugIdle => {
            m.battery().set_remaining(0, 2_400);
            m.battery().set_remaining(1, 2_400);
        }
        Sticky => m.battery().set_remaining(0, 2_400),
        BatterySwitch => m.power().set_ac(false),
        // BT1 full so BT0 is the only pack to charge; otherwise BT1 takes
        // over while BT0 is stopped and keeps charging until it is full.
        StopRequests | BadPec => m.battery().set_remaining(1, 2_400),
        NoCharger => m.battery().set_present(2, false),
        _ => {}
    })?;
    if !matches!(
        scenario,
        Switch | UnplugIdle | NoCharger | BatterySwitch | Sticky
    ) {
        // Stock 0x4ac8: with no pack charging, BT0 first.
        wait_charging(&mut m, Some(0), 500 * MS)?;
        let c = m.battery().charger();
        // 1200 mA request under the 1000 mA S0 cap, 64 mA steps; BT0 at
        // stock's fixed 12600 mV, 16 mV steps.
        assert_eq!((c.charge_ma, c.max_charge_mv), (960, 12592));
        let end = m.now_ns() + 100 * MS;
        advance(&mut m, end)?;
        assert!(m.battery().pack(0).unwrap().2 > 0, "BT0 not charging");
        assert_eq!(m.battery().pack(1).unwrap().2, 0, "BT1 not idle");
        // EC RAM 0x38/0x39 bit 5: charging (coreboot h8 battery.asl).
        assert_eq!(ec_read(&mut m, 0x38)? & 0x20, 0x20);
        assert_eq!(ec_read(&mut m, 0x39)? & 0x20, 0);
    }
    match scenario {
        Order => {}
        Switch => {
            // Packs report full (ChargingCurrent 0, FULLY_CHARGED); the CV
            // taper that leads there is minutes of simulated time.
            wait_charging(&mut m, Some(0), 500 * MS)?;
            m.battery().set_remaining(0, 2_400);
            wait_charging(&mut m, Some(1), 500 * MS)?;
            m.battery().set_remaining(1, 2_400);
            wait_charging(&mut m, None, 500 * MS)?;
            let paths: Vec<u8> = m.power().path_writes().iter().map(|p| p.1).collect();
            assert!(
                paths.ends_with(&[PATH_BT0, PATH_NONE, PATH_BT1, PATH_NONE]),
                "{paths:02x?}"
            );
        }
        StopRequests => {
            let cases = [
                ("FULLY_CHARGED", SBS_FULLY_CHARGED, None::<(u16, u16)>),
                ("OVER_CHARGED_ALARM", SBS_OVER_CHARGED_ALARM, None),
                ("TERMINATE_CHARGE_ALARM", SBS_TERMINATE_CHARGE_ALARM, None),
                ("OVER_TEMP_ALARM", SBS_OVER_TEMP_ALARM, None),
                ("ChargingCurrent 0", 0, Some((0, 12_600))),
                ("ChargingVoltage 0", 0, Some((2_700, 0))),
            ];
            for (what, bits, request) in cases {
                m.battery().set_status_report(0, bits);
                m.battery().set_request(0, request);
                if !settle(&mut m, 500 * MS, |m| not_charging(m, 0))? {
                    return Err(format!("still charging BT1 after {what}"));
                }
                m.battery().set_status_report(0, 0);
                m.battery().set_request(0, None);
                wait_charging(&mut m, Some(0), 1_000 * MS)
                    .map_err(|e| format!("not resumed after {what}: {e}"))?;
            }
        }
        BadPec => {
            m.battery().set_corrupt_pec(0, true);
            if !settle(&mut m, 3_000 * MS, |m| not_charging(m, 0))? {
                return Err("still charging BT1 on stale data".into());
            }
            m.battery().set_corrupt_pec(0, false);
            wait_charging(&mut m, Some(0), 1_000 * MS)?;
        }
        Sticky => {
            wait_charging(&mut m, Some(1), 500 * MS)?;
            m.battery().set_remaining(0, 2_000);
            let end = m.now_ns() + 2_000 * MS;
            advance(&mut m, end)?;
            let paths: Vec<u8> = m.power().path_writes().iter().map(|p| p.1).collect();
            assert!(!paths.contains(&PATH_BT0), "left BT1 for BT0: {paths:02x?}");
            assert!(m.battery().pack(1).unwrap().2 > 0, "BT1 not charging");
        }
        BatterySwitch => {
            if !settle(&mut m, 100 * MS, |m| m.power().register(0x101) == PATH_BT1)? {
                return Err("BT1 not carrying the load".into());
            }
            // Boot already spends ~67 ms on battery before routing a pack
            // (the Battery scenario); only the switch is checked here.
            let before = m.battery().unexplained_ns();
            m.battery().set_status_report(1, SBS_FULLY_DISCHARGED);
            if !settle(&mut m, 500 * MS, |m| m.power().register(0x101) == PATH_BT0)? {
                return Err("not switched to BT0 after BT1 reported empty".into());
            }
            let paths: Vec<u8> = m.power().path_writes().iter().map(|p| p.1).collect();
            assert!(paths.ends_with(&[PATH_BT1, PATH_BT0]), "{paths:02x?}");
            assert_eq!(m.battery().unexplained_ns(), before);
        }
        Unplug => {
            let t = m.now_ns();
            m.power().set_ac(false);
            let end = m.now_ns() + 50 * MS;
            advance(&mut m, end)?;
            // The firmware itself inhibits; the charger's own CHRG_OK reset
            // alone would satisfy a "0 mA" check.
            let c = m.battery().charger();
            if !c
                .writes
                .iter()
                .any(|&(w, r, v)| w > t && r == 0x12 && v & 1 != 0)
            {
                return Err("no inhibit written after unplug".into());
            }
            // On battery BT1 carries the load (measured on stock), switched
            // directly from BT0.
            assert_eq!(m.power().register(0x101), PATH_BT1);
            assert!(
                m.battery().pack(1).unwrap().2 < 0,
                "BT1 not carrying the load"
            );
            assert_eq!(m.battery().unexplained_ns(), 0);
            m.power().set_ac(true);
            wait_charging(&mut m, Some(0), 500 * MS)?;
        }
        UnplugIdle => {
            wait_charging(&mut m, None, 500 * MS)?;
            assert_eq!(m.power().register(0x101), PATH_NONE);
            m.power().set_ac(false);
            let routed = settle(&mut m, 10 * MS, |m| m.power().register(0x101) == PATH_BT1)?;
            if !routed {
                return Err("no pack routed within 10 ms of unplug".into());
            }
            // Stock idles on 0x90 too, so any firmware has a gap here: one
            // pass of its 1 ms loop plus the posted ECSPI write. Whether the
            // board's selector diodes carry the load across it is not
            // modeled (VSYS follows pack presence).
            let gap = m.battery().unexplained_ns();
            assert!(gap <= 2 * MS, "{gap} ns on battery with no pack routed");
            println!("UnplugIdle {fill:?}: {gap} ns on battery before a pack was routed");
        }
        Hot => {
            m.thermal().set_temp(100);
            if !settle(&mut m, 185 * MS, |m| not_charging(m, 0))? {
                return Err("still charging at 100 C".into());
            }
        }
        NoCharger => {
            let end = m.now_ns() + 500 * MS;
            advance(&mut m, end)?;
            if m.power().path_writes().iter().any(|&(_, p)| p != PATH_NONE) {
                return Err(format!(
                    "routed a pack with no charger: {:02x?}",
                    m.power().path_writes()
                ));
            }
            identity(&mut m)?;
        }
        Off | Pd(_) => unreachable!("handled before boot"),
        Long => {
            let end = m.now_ns() + 70_000 * MS;
            advance(&mut m, end)?;
            let c = m.battery().charger();
            let times: Vec<u64> = c
                .writes
                .iter()
                .filter(|&&(_, r, v)| r == 0x14 && v != 0)
                .map(|w| w.0)
                .collect();
            assert!(
                times.len() >= 2,
                "ChargeCurrent written {} times in 70 s",
                times.len()
            );
            let gap = times.windows(2).map(|w| w[1] - w[0]).max().unwrap();
            assert!(gap <= 61_000 * MS, "refresh gap {} ms", gap / MS);
            assert!(c.charge_ma > 0);
        }
    }
    charge_invariants(&mut m)?;
    let paths: Vec<u8> = m.power().path_writes().iter().map(|p| p.1).collect();
    let writes = m.battery().charger().writes.len();
    println!("{scenario:?} {fill:?}: path {paths:02x?}, {writes} charger writes");
    Ok(())
}

/// Deterministic xorshift64* stream; the seed alone reproduces a run.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }

    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Host {
    Off,
    S0,
    S3,
}

/// Advance until `done` holds or `within_ns` passes.
fn settle(
    m: &mut Machine,
    within_ns: u64,
    mut done: impl FnMut(&mut Machine) -> bool,
) -> Result<bool, String> {
    let end = m.now_ns() + within_ns;
    while m.now_ns() < end {
        if done(m) {
            return Ok(true);
        }
        let next = (m.now_ns() + 100_000).min(end);
        advance(m, next)?;
    }
    Ok(done(m))
}

/// One seeded run: valid random host transitions and board events over
/// about a second, checking after each event that:
/// - execution stays strict (no rejected access) and only injected resets happen,
/// - the watchdog keeps being serviced and ECSPI never reads stale data,
/// - S5->S0, S3->S0 and S0->S5 complete within fixed windows and S3 keeps
///   the suspend rails,
/// - an EC reset in settled S0 keeps S0,
/// - 100 C in S0 shuts the board down,
/// - EC RAM 0x46 reports AC and lid within 4 ms,
/// - the host interface still answers identity reads at the end.
fn random_run(flash: &[u8], seed: u64) -> Result<String, String> {
    let mut rng = Rng(seed | 1);
    // Undriven bits draw from their own stream, also fixed by the seed.
    let mut m = exploring(flash, Fill::Random(seed.rotate_left(17) | 1))?;
    advance(&mut m, 30 * MS)?;
    startup(&mut m)?;
    let (mut host, mut ac, mut lid, mut present) = (Host::Off, true, true, [true, true]);
    // Firmware and OS take far longer than this before a host can ask for
    // S3 or S5. Sooner requests land inside the 50 ms power-button pulse,
    // which the sequencer treats as a stuck sleep line and powers off.
    let mut awake_since = 0;
    const MIN_S0_NS: u64 = 200 * MS;
    let mut resets = 0;
    let mut log = Vec::new();
    for _ in 0..40 {
        let kicks = m.kicks();
        let gap = (5 + rng.below(35)) * MS;
        let next = m.now_ns() + gap;
        advance(&mut m, next)?;
        let event = rng.below(9);
        let fail =
            |what: &str, log: &[String]| Err(format!("seed {seed:#x}: {what} after {:?}", log));
        let state = |m: &mut Machine| {
            let p = m.power();
            format!(
                "rails={:?} bpwrg={} presses={} te44={:#x} te49={:#x} te4a={:#x} te101={:#x}",
                p.rails(),
                p.bpwrg(),
                p.presses(),
                p.register(0x44),
                p.register(0x49),
                p.register(0x4a),
                p.register(0x101)
            )
        };
        match (event, host) {
            (0 | 1, Host::S0) if m.now_ns() - awake_since < MIN_S0_NS => continue,
            (0, Host::Off) => {
                m.power().wake(0, 2);
                log.push(format!("{}ms button", m.now_ns() / MS));
                if !settle(&mut m, 150 * MS, |m| {
                    m.power().bpwrg() && m.power().rails() == HIGH
                })? {
                    return fail("S5->S0 incomplete", &log);
                }
                host = Host::S0;
                awake_since = m.now_ns();
            }
            (0, Host::S0) => {
                m.power().set_sleep(false, true);
                log.push(format!("{}ms S3", m.now_ns() / MS));
                // BPWRG drops with SLP_S3# in the board model, so it says
                // nothing about the firmware. The EC's part of S3 is to keep
                // the suspend rails up; the resume step checks the rest.
                let end = m.now_ns() + 30 * MS;
                while m.now_ns() < end {
                    let next = m.now_ns() + 100_000;
                    advance(&mut m, next)?;
                    if m.power().rails() != HIGH {
                        let now = state(&mut m);
                        return fail(&format!("suspend rails dropped in S3 ({now})"), &log);
                    }
                }
                host = Host::S3;
            }
            (0, Host::S3) => {
                m.power().wake(0x10, 0);
                log.push(format!("{}ms resume", m.now_ns() / MS));
                let before = state(&mut m);
                if !settle(&mut m, 150 * MS, |m| m.power().bpwrg())? {
                    let after = state(&mut m);
                    return fail(&format!("S3->S0 incomplete ({before} -> {after})"), &log);
                }
                host = Host::S0;
                awake_since = m.now_ns();
            }
            (1, Host::S0 | Host::S3) => {
                m.power().set_sleep(false, false);
                log.push(format!("{}ms S5", m.now_ns() / MS));
                if !settle(&mut m, 60 * MS, |m| m.power().rails() == LOW)? {
                    return fail("S0->S5 incomplete", &log);
                }
                host = Host::Off;
            }
            (2, _) if !ac || present.contains(&true) => {
                ac = !ac;
                m.power().set_ac(ac);
                log.push(format!("{}ms ac={ac}", m.now_ns() / MS));
            }
            (3, _) => {
                lid = !lid;
                m.power().set_lid(lid);
                log.push(format!("{}ms lid={lid}", m.now_ns() / MS));
            }
            (4, _) => {
                let (col, row) = (rng.below(16) as u8, rng.below(8) as u8);
                m.key(col, row, true);
                let end = m.now_ns() + 30 * MS;
                advance(&mut m, end)?;
                m.key(col, row, false);
                log.push(format!("{}ms key {col},{row}", m.now_ns() / MS));
            }
            (5, Host::S0) => {
                m.thermal().set_temp(100);
                log.push(format!("{}ms 100C", m.now_ns() / MS));
                let shut = settle(&mut m, 250 * MS, |m| m.power().rails() == LOW)?;
                m.thermal().set_temp(40);
                if !shut {
                    return fail("no thermal shutdown", &log);
                }
                host = Host::Off;
            }
            (6, _) => {
                let slot = rng.below(2) as usize;
                if ac || present[1 - slot] || !present[slot] {
                    present[slot] = !present[slot];
                    m.battery().set_present(slot, present[slot]);
                    m.power().set_battery(present.contains(&true));
                    log.push(format!("{}ms bat{slot}={}", m.now_ns() / MS, present[slot]));
                }
            }
            (7, _) => {
                let settled_s0 = host == Host::S0 && m.now_ns() - awake_since >= MIN_S0_NS;
                m.reset(Reset::External);
                resets += 1;
                log.push(format!("{}ms reset", m.now_ns() / MS));
                let end = m.now_ns() + 35 * MS;
                advance(&mut m, end)?;
                startup(&mut m)?;
                // The firmware keeps the rails only once S0 qualification has
                // retained them in VBAT; a reset during power-on turns the
                // board off by design. Read the host state back.
                let (rails, good) = (m.power().rails(), m.power().bpwrg());
                if settled_s0 && !(rails == HIGH && good) {
                    return fail("EC reset in S0 lost S0", &log);
                }
                host = match (rails == HIGH, good, host) {
                    (true, true, _) => Host::S0,
                    (true, false, Host::S3) => Host::S3,
                    (false, _, _) => Host::Off,
                    _ => return fail("EC reset left an unexpected power state", &log),
                };
            }
            _ => continue,
        }
        if m.resets().len() != resets || m.resets().iter().any(|r| r.1 != Reset::External) {
            return fail("unexpected reset", &log);
        }
        if m.power().stale_reads() != 0 || m.power().overlaps() != 0 {
            return fail("ECSPI stale read or overlap", &log);
        }
        let end = m.now_ns() + 4 * MS;
        advance(&mut m, end)?;
        if m.kicks() <= kicks && event != 7 {
            return fail("watchdog not serviced", &log);
        }
        let flags = ec_read(&mut m, 0x46)? & 0x14;
        if flags != u8::from(ac) * 16 + u8::from(lid) * 4 {
            return fail(
                &format!("EC RAM 0x46 = {flags:#x}, ac={ac} lid={lid}"),
                &log,
            );
        }
    }
    identity(&mut m)?;
    if m.battery().unmodeled_pack_writes() != 0 {
        return Err(format!(
            "seed {seed:#x}: pack write the model does not handle"
        ));
    }
    Ok(format!(
        "seed {seed:#x}: {} events, {} ms, final {host:?}",
        log.len(),
        m.now_ns() / MS
    ))
}

fn main() -> Result<(), String> {
    use Scenario::*;
    let args: Vec<_> = env::args().skip(1).collect();
    let [profile, path] = args.as_slice() else {
        return Err("usage: verify stock|release|random|charge|charge-long <raw EC image>".into());
    };
    let flash = fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    println!("{profile} sha256={:x}", Sha256::digest(&flash));
    match profile.as_str() {
        "stock" => {
            stock(&flash)?;
            stock_checksum_negative(&flash)?;
            stock_frontier(&flash)?;
        }
        "stock-pd" => stock_pd(&flash)?,
        "release" => {
            assert_eq!(flash.len(), 0x46000);
            rust_reference(&flash)?;
            for s in [
                Cycle,
                Inputs,
                Posted,
                Battery,
                Stalled,
                Thermal,
                FanStall,
                ButtonReset,
                External,
                SuspendReset,
                Watchdog,
            ] {
                // Every scenario must pass with undriven bits as 0 and as 1.
                for fill in [Fill::Zeros, Fill::Ones] {
                    exercise(&flash, s, fill).map_err(|e| format!("{s:?} {fill:?}: {e}"))?;
                }
            }
        }
        "random" => {
            // FEMU_RANDOM_SEEDS runs, starting at seed index FEMU_RANDOM_FIRST.
            let count = env::var("FEMU_RANDOM_SEEDS").map_or(Ok(32), |n| n.parse());
            let count: u64 = count.map_err(|e| format!("FEMU_RANDOM_SEEDS: {e}"))?;
            let first = env::var("FEMU_RANDOM_FIRST").map_or(Ok(1), |n| n.parse());
            let first: u64 = first.map_err(|e| format!("FEMU_RANDOM_FIRST: {e}"))?;
            if count == 0 {
                return Err("FEMU_RANDOM_SEEDS must be at least 1".into());
            }
            for seed in first..first + count {
                println!(
                    "{}",
                    random_run(&flash, seed.wrapping_mul(0x9e37_79b9_7f4a_7c15))?
                );
            }
            println!("random: {count} seeds passed");
        }
        "charge" | "charge-long" => {
            use Charge::*;
            let list: &[Charge] = if profile == "charge" {
                &[
                    Order,
                    Switch,
                    StopRequests,
                    BadPec,
                    Sticky,
                    BatterySwitch,
                    Unplug,
                    UnplugIdle,
                    Hot,
                    NoCharger,
                    Off,
                    Pd(65),
                    Pd(45),
                ]
            } else {
                &[Long]
            };
            // The refresh does not depend on undriven inputs, and 70 s of
            // simulated time costs about 6 minutes per fill.
            let fills: &[Fill] = if profile == "charge" {
                &[Fill::Zeros, Fill::Ones]
            } else {
                &[Fill::Zeros]
            };
            for &s in list {
                for &fill in fills {
                    charge(&flash, s, fill).map_err(|e| format!("{s:?} {fill:?}: {e}"))?;
                }
            }
        }
        _ => return Err("expected stock, release, random, charge or charge-long".into()),
    }
    Ok(())
}
