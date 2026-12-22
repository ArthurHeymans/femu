//! The host side of the EC0 ACPI embedded controller interface (ACPI 6.5
//! §12.2, §12.3) on ports 0x62/0x66.

use femu_core::Runnable;
use femu_mec1653::Machine;

use crate::{MS, advance};

const DATA: u16 = 0x62;
const COMMAND: u16 = 0x66;
/// EC_SC status bits.
const OBF: u8 = 1 << 0;
const IBF: u8 = 1 << 1;
const RD_EC: u8 = 0x80;
const WR_EC: u8 = 0x81;
const QR_EC: u8 = 0x84;

fn wait_status(m: &mut Machine, bit: u8, high: bool) -> Result<(), String> {
    let end = m.now_ns() + 5 * MS;
    while (m.inb(COMMAND)? & bit != 0) != high {
        ensure!(m.now_ns() < end, "EC0 status timeout bit {bit:#x}");
        let next = m.now_ns() + 1024;
        advance(m, next)?;
    }
    Ok(())
}

/// A reply left from an earlier transaction would answer this one.
fn no_stale_output(m: &mut Machine) -> Result<(), String> {
    let pending = m.inb(COMMAND)? & OBF != 0;
    ensure!(!pending, "EC0 output pending: {:#x}", m.inb(DATA)?);
    Ok(())
}

pub fn ec_read(m: &mut Machine, offset: u8) -> Result<u8, String> {
    wait_status(m, IBF, false)?;
    no_stale_output(m)?;
    m.outb(COMMAND, RD_EC)?;
    wait_status(m, IBF, false)?;
    m.outb(DATA, offset)?;
    wait_status(m, OBF, true)?;
    m.inb(DATA)
}

pub fn ec_write(m: &mut Machine, offset: u8, value: u8) -> Result<(), String> {
    for (port, byte) in [(COMMAND, WR_EC), (DATA, offset), (DATA, value)] {
        wait_status(m, IBF, false)?;
        m.outb(port, byte)?;
    }
    wait_status(m, IBF, false)
}

/// Next SCI query event, 0 when none is pending.
pub fn next_event(m: &mut Machine) -> Result<u8, String> {
    wait_status(m, IBF, false)?;
    no_stale_output(m)?;
    m.outb(COMMAND, QR_EC)?;
    wait_status(m, OBF, true)?;
    m.inb(DATA)
}

/// The H8 build ID at EC RAM 0xf0.
pub fn identity(m: &mut Machine) -> Result<(), String> {
    for (offset, expected) in (0xf0..=0xf7).zip(*b"T480RS01") {
        ensure_eq!(ec_read(m, offset)?, expected, "EC RAM {offset:#x}");
    }
    Ok(())
}

/// The EC opened its EC0 BAR, posted 0x55, and reports its build ID.
pub fn startup(m: &mut Machine) -> Result<(), String> {
    if !m.ec_ready() {
        m.dump_state();
    }
    ensure!(m.ec_ready(), "EC0 BAR closed");
    wait_status(m, OBF, true)?;
    ensure_eq!(m.inb(DATA)?, 0x55);
    identity(m)
}

/// AC and lid as the host sees them: EC RAM 0x46 bit 4 (AC) and bit 2
/// (lid open).
pub fn ac_lid(m: &mut Machine) -> Result<(bool, bool), String> {
    let flags = ec_read(m, 0x46)?;
    Ok((flags & 0x10 != 0, flags & 0x04 != 0))
}
