//! A PC with nothing on it yet: flash at the top of memory and open bus
//! everywhere else. Every access the firmware makes to something that is not
//! modelled is logged and answered the way an undriven bus would.

use std::collections::BTreeMap;
use std::io;

use femu_bus::{AddressMap, Overlap, Rom, Unmapped, Width};
use femu_x86::Env;

use crate::trace::Trace;
use crate::yonah;

const GIB4: u64 = 1 << 32;
/// The part of the flash that is also decoded just below 1 MiB.
const LEGACY_ROM: usize = 0x2_0000;
/// Time-stamp counter ticks per instruction. A stand-in until there is a
/// machine clock that devices share.
const TSC_PER_INSTRUCTION: u64 = 16;

fn suffix(width: Width) -> char {
    match width {
        Width::B1 => 'b',
        Width::B2 => 'w',
        Width::B4 => 'l',
        Width::B8 => 'q',
    }
}

pub struct Board {
    mem: AddressMap,
    io: AddressMap,
    msrs: BTreeMap<u32, u64>,
    pub trace: Trace,
    pub instructions: u64,
    /// Set when the processor fetched code from an address nothing decodes.
    pub fetched_unmapped: Option<u64>,
    /// The first failure to write the trace; execution stops on it.
    pub trace_error: Option<io::Error>,
}

impl Board {
    pub fn new(flash: Vec<u8>, trace: Trace) -> Result<Self, Overlap> {
        let rom = Rom::new(flash);
        let mut mem = AddressMap::new();
        let legacy = rom.len().min(LEGACY_ROM);
        mem.map(
            (1 << 20) - legacy as u64,
            legacy as u64,
            "flash (legacy)",
            rom.tail(legacy),
        )?;
        mem.map(GIB4 - rom.len() as u64, rom.len() as u64, "flash", rom)?;
        Ok(Self {
            mem,
            io: AddressMap::new(),
            msrs: yonah::msrs(),
            trace,
            instructions: 0,
            fetched_unmapped: None,
            trace_error: None,
        })
    }

    fn log(&mut self, what: std::fmt::Arguments<'_>) {
        if let Err(error) = self.trace.event(what) {
            self.trace_error.get_or_insert(error);
        }
    }

    fn read(&mut self, io: bool, addr: u64, width: Width) -> u64 {
        let (map, space) = if io {
            (&mut self.io, "IO ")
        } else {
            (&mut self.mem, "MEM")
        };
        let traced = map.region(addr).is_none_or(|region| !region.memory);
        let (value, note) = match map.read(addr, width) {
            Ok(value) => (value, ""),
            Err(Unmapped) => (width.mask(), " (unmapped)"),
        };
        if traced {
            let (s, digits) = (suffix(width), width.bytes() as usize * 2);
            self.log(format_args!(
                "{space} read{s}  {addr:08x} => {value:0digits$x}{note}"
            ));
        }
        value
    }

    fn write(&mut self, io: bool, addr: u64, width: Width, value: u64) {
        let (map, space) = if io {
            (&mut self.io, "IO ")
        } else {
            (&mut self.mem, "MEM")
        };
        let traced = map.region(addr).is_none_or(|region| !region.memory);
        let note = match map.write(addr, width, value) {
            Ok(()) => "",
            Err(Unmapped) => " (unmapped)",
        };
        if traced {
            let (s, digits) = (suffix(width), width.bytes() as usize * 2);
            self.log(format_args!(
                "{space} write{s} {addr:08x} <= {value:0digits$x}{note}"
            ));
        }
    }
}

impl Env for Board {
    fn mem_read(&mut self, addr: u64, width: Width) -> u64 {
        self.read(false, addr, width)
    }

    fn mem_write(&mut self, addr: u64, width: Width, value: u64) {
        self.write(false, addr, width, value);
    }

    fn fetch(&mut self, addr: u64, buf: &mut [u8]) {
        let mut done = 0;
        while done < buf.len() {
            let got = self.mem.peek(addr + done as u64, &mut buf[done..]);
            if got == 0 {
                break;
            }
            done += got;
        }
        if done == 0 {
            self.fetched_unmapped = Some(addr);
        }
        buf[done..].fill(0xff);
    }

    fn io_read(&mut self, port: u16, width: Width) -> u64 {
        self.read(true, port.into(), width)
    }

    fn io_write(&mut self, port: u16, width: Width, value: u64) {
        self.write(true, port.into(), width, value);
    }

    fn cpuid(&mut self, leaf: u32, subleaf: u32) -> [u32; 4] {
        let regs = yonah::cpuid(leaf, subleaf);
        let [a, b, c, d] = regs;
        self.log(format_args!(
            "CPUID {leaf:08x}.{subleaf:x} => {a:08x} {b:08x} {c:08x} {d:08x}"
        ));
        regs
    }

    fn rdmsr(&mut self, index: u32) -> Option<u64> {
        // A register the model does not know reads as zero and is flagged,
        // rather than faulting: firmware written for this processor only
        // touches registers that exist, so the gap is ours.
        let known = self.msrs.get(&index).copied();
        let (value, note) = match known {
            Some(value) => (value, ""),
            None => (0, " (unmodelled)"),
        };
        self.log(format_args!("MSR read   {index:08x} => {value:016x}{note}"));
        Some(value)
    }

    fn wrmsr(&mut self, index: u32, value: u64) -> Option<()> {
        let note = if self.msrs.insert(index, value).is_some() {
            ""
        } else {
            " (unmodelled)"
        };
        self.log(format_args!("MSR write  {index:08x} <= {value:016x}{note}"));
        Some(())
    }

    fn rdtsc(&mut self) -> u64 {
        self.instructions * TSC_PER_INSTRUCTION
    }
}
