//! The machine as the processor sees it, with every access that reaches a
//! device, or nothing, written to the access log.

use std::collections::BTreeMap;
use std::io;

use femu_bus::Width;
use femu_x86::Env;

use crate::trace::Trace;
use femu_intel::i945::I945Ich7;
use femu_intel::yonah;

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

#[derive(Clone, Copy)]
enum Space {
    Memory,
    Io,
}

pub struct Board {
    chipset: I945Ich7,
    msrs: BTreeMap<u32, u64>,
    pub trace: Trace,
    pub instructions: u64,
    /// Set when the processor fetched code from an address nothing decodes.
    pub fetched_unmapped: Option<u64>,
    /// The first failure to write the trace; execution stops on it.
    pub trace_error: Option<io::Error>,
}

impl Board {
    pub fn new(chipset: I945Ich7, trace: Trace) -> Self {
        Self {
            chipset,
            msrs: yonah::msrs(),
            trace,
            instructions: 0,
            fetched_unmapped: None,
            trace_error: None,
        }
    }

    fn log(&mut self, what: std::fmt::Arguments<'_>) {
        if let Err(error) = self.trace.event(what) {
            self.trace_error.get_or_insert(error);
        }
    }

    /// One read (`write` is `None`) or write. An access nothing decodes
    /// reads all ones, as an undriven bus does.
    fn access(&mut self, space: Space, addr: u64, width: Width, write: Option<u64>) -> u64 {
        let hit = match space {
            Space::Memory => self.chipset.memory(addr),
            Space::Io => self.chipset.port(addr as u16, width),
        };
        let (value, target) = match hit {
            Some(hit) => {
                let value = match write {
                    Some(value) => {
                        hit.device.write(hit.offset, width, value & width.mask());
                        value
                    }
                    None => hit.device.read(hit.offset, width),
                };
                if hit.quiet {
                    return value & width.mask();
                }
                let target = match hit.device.name(hit.offset) {
                    Some(register) => format!("{} {register}", hit.label),
                    None => format!("{} +{:x}", hit.label, hit.offset),
                };
                (value, target)
            }
            None => (write.unwrap_or(width.mask()), "(unmapped)".to_owned()),
        };
        let value = value & width.mask();
        let (name, digits) = match space {
            Space::Memory => ("MEM", 8),
            Space::Io => ("IO ", 4),
        };
        let (op, arrow) = if write.is_some() {
            ("write", "<=")
        } else {
            ("read", "=>")
        };
        let op = format!("{op}{}", suffix(width));
        let value_digits = width.bytes() as usize * 2;
        self.log(format_args!(
            "{name} {op:6} {addr:0digits$x} {arrow} {value:0value_digits$x}  {target}"
        ));
        value
    }
}

impl Env for Board {
    fn mem_read(&mut self, addr: u64, width: Width) -> u64 {
        self.access(Space::Memory, addr, width, None)
    }

    fn mem_write(&mut self, addr: u64, width: Width, value: u64) {
        self.access(Space::Memory, addr, width, Some(value));
    }

    fn fetch(&mut self, addr: u64, buf: &mut [u8]) {
        let mut done = 0;
        while done < buf.len() {
            let got = self.chipset.peek(addr + done as u64, &mut buf[done..]);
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
        self.access(Space::Io, port.into(), width, None)
    }

    fn io_write(&mut self, port: u16, width: Width, value: u64) {
        self.access(Space::Io, port.into(), width, Some(value));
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
            None => (0, "  (unmodelled)"),
        };
        self.log(format_args!("MSR read   {index:08x} => {value:016x}{note}"));
        Some(value)
    }

    fn wrmsr(&mut self, index: u32, value: u64) -> Option<()> {
        let note = if self.msrs.insert(index, value).is_some() {
            ""
        } else {
            "  (unmodelled)"
        };
        self.log(format_args!("MSR write  {index:08x} <= {value:016x}{note}"));
        Some(())
    }

    fn rdtsc(&mut self) -> u64 {
        self.instructions * TSC_PER_INSTRUCTION
    }
}
