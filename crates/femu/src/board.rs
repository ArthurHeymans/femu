//! The machine as the processor sees it, with every access that reaches a
//! device, or nothing, written to the access log.

use std::collections::BTreeMap;
use std::io;

use femu_bus::Width;
use femu_x86::Env;

use crate::car::{self, CacheAsRam};
use crate::trace::Trace;
use femu_intel::i945::{Hit, I945Ich7};
use femu_intel::lapic::LocalApic;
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
    local_apic: LocalApic,
    msrs: BTreeMap<u32, u64>,
    cr0: u64,
    cache: CacheAsRam,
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
            local_apic: LocalApic::new(),
            msrs: yonah::msrs(),
            // Caches are off after reset.
            cr0: 0x6000_0010,
            cache: CacheAsRam::default(),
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

    /// Re-evaluates cache-as-RAM after CR0 or a range register changed.
    fn update_cache(&mut self) {
        if self.cache.update(self.cr0, &self.msrs) {
            let spans: Vec<_> = self.cache.spans().collect();
            match spans.as_slice() {
                [] => self.log(format_args!("CAR off")),
                spans => {
                    for (first, last) in spans {
                        self.log(format_args!("CAR {first:08x}..={last:08x}"));
                    }
                }
            }
        }
    }

    /// An access to memory the cache holds because the bus cannot.
    fn cached(&mut self, addr: u64, width: Width, write: Option<u64>) -> u64 {
        let chipset = &self.chipset;
        let mut value = write.unwrap_or(0);
        for i in 0..width.bytes() {
            // Bytes the bus does not supply stay all ones.
            let backing = |base: u64, page: &mut [u8]| {
                chipset.peek(base, page);
            };
            match write {
                Some(written) => {
                    self.cache
                        .write(addr + i, (written >> (8 * i)) as u8, backing);
                }
                None => value |= u64::from(self.cache.read(addr + i, backing)) << (8 * i),
            }
        }
        value & width.mask()
    }

    /// One read (`write` is `None`) or write. An access nothing decodes
    /// reads all ones, as an undriven bus does.
    fn access(&mut self, space: Space, addr: u64, width: Width, write: Option<u64>) -> u64 {
        // The local APIC is part of the processor: IA32_APIC_BASE places and
        // enables its page, ahead of anything the chipset decodes.
        let apic_base = self.msrs.get(&0x1b).copied().unwrap_or(0);
        let apic_page = (apic_base & 1 << 11 != 0)
            .then(|| addr.checked_sub(apic_base & 0xf_ffff_f000))
            .flatten()
            .filter(|offset| *offset < LocalApic::LEN);
        let hit = match (space, apic_page) {
            (Space::Memory, Some(offset)) => Some(Hit::new(&mut self.local_apic, offset, "lapic")),
            (Space::Memory, None) => self.chipset.memory(addr),
            (Space::Io, _) => self.chipset.port(addr as u16, width),
        };
        let written_back = hit.as_ref().is_some_and(|hit| !hit.rom);
        if matches!(space, Space::Memory) && !written_back && self.cache.covers(addr) {
            return self.cached(addr, width, write);
        }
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
        if car::is_range_register(index) {
            self.update_cache();
        }
        Some(())
    }

    fn cr0_written(&mut self, cr0: u64) {
        self.cr0 = cr0;
        self.update_cache();
    }

    fn rdtsc(&mut self) -> u64 {
        self.instructions * TSC_PER_INSTRUCTION
    }
}

#[cfg(test)]
mod tests {
    use femu_pci::Identity;

    use super::*;

    const CAR: u64 = 0xfef0_0000;

    fn board() -> Board {
        let flash = (0..0x2_0000u32).map(|i| i as u8).collect();
        let chipset = I945Ich7::new(flash, Identity::default(), Identity::default(), []);
        Board::new(chipset, Trace::new(Box::new(io::sink())))
    }

    /// The sequence firmware uses: a write-back range, ranges on, cache on.
    fn enable(board: &mut Board, base: u64, len: u64) {
        board.wrmsr(0x200, base | 6);
        board.wrmsr(0x201, !(len - 1) & 0xf_ffff_f000 | 1 << 11);
        board.wrmsr(0x2ff, 1 << 11);
        board.cr0_written(0x0000_0011);
    }

    #[test]
    fn a_write_back_range_over_nothing_holds_data() {
        let mut board = board();
        board.mem_write(CAR, Width::B4, 0x1234_5678);
        assert_eq!(board.mem_read(CAR, Width::B4), 0xffff_ffff, "no cache yet");

        enable(&mut board, CAR, 0x8_0000);
        assert_eq!(board.mem_read(CAR + 0x10, Width::B4), 0xffff_ffff);
        board.mem_write(CAR + 0x7_fffc, Width::B4, 0x1234_5678);
        board.mem_write(CAR + 0xffe, Width::B4, 0xaabb_ccdd); // across two pages
        assert_eq!(board.mem_read(CAR + 0x7_fffc, Width::B4), 0x1234_5678);
        assert_eq!(board.mem_read(CAR + 0xffe, Width::B4), 0xaabb_ccdd);
        // One byte past the range is still open bus.
        board.mem_write(CAR + 0x8_0000, Width::B1, 0);
        assert_eq!(board.mem_read(CAR + 0x8_0000, Width::B1), 0xff);

        // Disabling the cache loses the contents, also once it is back on.
        board.cr0_written(0x4000_0011);
        assert_eq!(board.mem_read(CAR + 0x7_fffc, Width::B4), 0xffff_ffff);
        board.cr0_written(0x0000_0011);
        assert_eq!(board.mem_read(CAR + 0x7_fffc, Width::B4), 0xffff_ffff);
    }

    #[test]
    fn a_write_back_range_over_flash_reads_it_and_keeps_writes() {
        let mut board = board();
        let top = 0xffff_f000;
        enable(&mut board, top, 0x1000);
        assert_eq!(board.mem_read(top + 0x123, Width::B1), 0x23);
        board.mem_write(top + 0x123, Width::B1, 0x99);
        assert_eq!(board.mem_read(top + 0x123, Width::B1), 0x99);
        assert_eq!(board.mem_read(top + 0x124, Width::B1), 0x24);
        // Flash outside the range is still read-only.
        board.mem_write(top - 0x1000, Width::B1, 0x99);
        assert_eq!(board.mem_read(top - 0x1000, Width::B1), 0x00);
    }

    #[test]
    fn a_range_of_another_type_is_not_cache_as_ram() {
        let mut board = board();
        enable(&mut board, CAR, 0x8_0000);
        board.wrmsr(0x200, CAR | 5); // write-protect
        board.mem_write(CAR, Width::B1, 0x12);
        assert_eq!(board.mem_read(CAR, Width::B1), 0xff);
    }
}
