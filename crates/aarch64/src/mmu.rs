//! Stage 1 address translation (VMSAv8-64) and its software TLB.

use femu_bus::Width;

use crate::cpu::Cpu;
use crate::{Context, Env};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Read,
    Write,
    Fetch,
}

/// Where a virtual address leads.
#[derive(Clone, Copy, Debug)]
pub enum Place {
    /// An offset into the main memory.
    Ram(usize),
    /// A physical address in the secure or the non-secure space.
    Bus { address: u64, secure: bool },
}

impl Place {
    pub fn physical(self, env: &mut impl Env) -> u64 {
        match self {
            Self::Ram(offset) => env.ram().0 + offset as u64,
            Self::Bus { address, .. } => address,
        }
    }
}

/// Why a translation failed, as the fault status code of `ESR_ELx`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fault(pub u8);

impl Fault {
    fn address_size(level: u32) -> Self {
        Self(level as u8)
    }

    fn translation(level: u32) -> Self {
        Self(0b00_0100 | level as u8)
    }

    fn access_flag(level: u32) -> Self {
        Self(0b00_1000 | level as u8)
    }

    fn permission(level: u32) -> Self {
        Self(0b00_1100 | level as u8)
    }

    pub const ALIGNMENT: Self = Self(0b10_0001);
}

/// Which accesses a page allows, one bit for each kind and privilege.
#[derive(Clone, Copy, Debug, Default)]
struct Permissions(u8);

impl Permissions {
    fn bit(kind: Kind, el0: bool) -> u8 {
        1 << (kind as u8 + if el0 { 3 } else { 0 })
    }

    fn allows(self, kind: Kind, el0: bool) -> bool {
        self.0 & Self::bit(kind, el0) != 0
    }

    fn grant(&mut self, kind: Kind, el0: bool, granted: bool) {
        if granted {
            self.0 |= Self::bit(kind, el0);
        }
    }
}

const PAGE: u64 = 1 << 12;

#[derive(Clone, Copy)]
struct Entry {
    page: u64,
    /// The translation regime and, for addresses of a process, its ASID.
    context: u32,
    permissions: Permissions,
    in_ram: bool,
    secure: bool,
    /// The offset in the main memory or the physical address of the page.
    base: u64,
}

const EMPTY: Entry = Entry {
    page: u64::MAX,
    context: u32::MAX,
    permissions: Permissions(0),
    in_ram: false,
    secure: false,
    base: 0,
};

const ENTRIES: usize = 1 << 11;

pub struct Tlb {
    entries: Vec<Entry>,
    /// What [`Entry::context`] has to be in the lower and upper half.
    contexts: [u32; 2],
    /// The address bits that take part in translation in each half: all, or
    /// all but the tag in the top byte.
    masks: [u64; 2],
    enabled: bool,
}

impl Default for Tlb {
    fn default() -> Self {
        Self {
            entries: vec![EMPTY; ENTRIES],
            contexts: [0; 2],
            masks: [u64::MAX; 2],
            enabled: false,
        }
    }
}

impl Tlb {
    pub fn flush(&mut self) {
        self.entries.fill(EMPTY);
    }

    fn slot(page: u64) -> usize {
        // Keeps the two halves of the address space apart.
        (page ^ page >> 11 ^ page >> 43) as usize & (ENTRIES - 1)
    }
}

/// A walk's result, for one 4 KiB page.
struct Mapping {
    address: u64,
    permissions: Permissions,
    level: u32,
    global: bool,
    secure: bool,
}

fn half(va: u64) -> usize {
    (va >> 55 & 1) as usize
}

impl Cpu {
    /// The exception level whose registers control translation now.
    fn regime(&self) -> usize {
        usize::from(self.el.max(1))
    }

    /// Recomputes what depends on the exception level and the translation
    /// registers. Call it after any of them changed.
    pub(crate) fn update_translation(&mut self) {
        let regime = self.regime();
        let tcr = self.sys.tcr[regime];
        let base = (regime as u32) << 17 | u32::from(self.secure()) << 16;
        self.tlb.enabled = self.sys.sctlr[regime] & 1 != 0;
        self.tlb.contexts = if self.tlb.enabled {
            [base | u32::from(self.asid()), base | 1 << 20]
        } else {
            // No entry has this context, so every access takes the slow path.
            [u32::MAX - 1; 2]
        };
        let ignore_top = if regime == 1 {
            [tcr >> 37 & 1, tcr >> 38 & 1]
        } else {
            [tcr >> 20 & 1; 2]
        };
        self.tlb.masks = ignore_top.map(|ignore| u64::MAX >> (8 * ignore));
    }

    fn asid(&self) -> u16 {
        if self.regime() != 1 {
            return 0;
        }
        let from_ttbr1 = self.sys.tcr[1] >> 22 & 1 != 0;
        let ttbr = if from_ttbr1 {
            self.sys.ttbr1
        } else {
            self.sys.ttbr0[1]
        };
        let asid = (ttbr >> 48) as u16;
        // TCR_EL1.AS: whether it has 16 bits or 8.
        if self.sys.tcr[1] >> 36 & 1 != 0 {
            asid
        } else {
            asid & 0xff
        }
    }

    #[inline]
    pub(crate) fn translate(
        &mut self,
        env: &mut impl Env,
        va: u64,
        kind: Kind,
        el0: bool,
    ) -> Result<Place, Fault> {
        let half = half(va);
        let page = (va & self.tlb.masks[half]) >> 12;
        let entry = &self.tlb.entries[Tlb::slot(page)];
        if entry.page == page
            && entry.context == self.tlb.contexts[half]
            && entry.permissions.allows(kind, el0)
        {
            let address = entry.base | va & (PAGE - 1);
            return Ok(if entry.in_ram {
                Place::Ram(address as usize)
            } else {
                Place::Bus {
                    address,
                    secure: entry.secure,
                }
            });
        }
        self.translate_slow(env, va, kind, el0)
    }

    #[cold]
    fn translate_slow(
        &mut self,
        env: &mut impl Env,
        va: u64,
        kind: Kind,
        el0: bool,
    ) -> Result<Place, Fault> {
        let half = half(va);
        let masked = va & self.tlb.masks[half];
        if !self.tlb.enabled {
            // Without the MMU, addresses are physical and 40 bits wide.
            if masked >> 40 != 0 {
                return Err(Fault::address_size(0));
            }
            return Ok(place(env, masked, self.secure()));
        }
        let mapping = self.walk(env, va, masked)?;
        if !mapping.permissions.allows(kind, el0) {
            return Err(Fault::permission(mapping.level));
        }
        let found = place(env, mapping.address | va & (PAGE - 1), mapping.secure);
        // Upper-half entries carry no ASID, so only global ones may stay.
        if half == 0 || mapping.global {
            let (in_ram, base) = match found {
                Place::Ram(offset) => (true, offset as u64),
                Place::Bus { address, .. } => (false, address),
            };
            let page = masked >> 12;
            self.tlb.entries[Tlb::slot(page)] = Entry {
                page,
                context: self.tlb.contexts[half],
                permissions: mapping.permissions,
                in_ram,
                secure: mapping.secure,
                base: base & !(PAGE - 1),
            };
        }
        Ok(found)
    }

    /// How many bits a physical address has: what `TCR_ELx` says, up to the 40
    /// of the core.
    fn output_bits(&self, regime: usize) -> u32 {
        let size = self.sys.tcr[regime] >> if regime == 1 { 32 } else { 16 } & 7;
        match size {
            0 => 32,
            1 => 36,
            _ => 40,
        }
    }

    /// Walks the tables for `va`, whose tag is removed in `masked`.
    fn walk(&self, env: &mut impl Env, va: u64, masked: u64) -> Result<Mapping, Fault> {
        let regime = self.regime();
        let tcr = self.sys.tcr[regime];
        let upper = regime == 1 && half(va) == 1;

        let (size_offset, granule, disabled, ttbr) = if upper {
            let granule = match tcr >> 30 & 3 {
                1 => 14,
                2 => 12,
                _ => 16,
            };
            (tcr >> 16 & 0x3f, granule, tcr >> 23 & 1, self.sys.ttbr1)
        } else {
            let granule = match tcr >> 14 & 3 {
                0 => 12,
                1 => 16,
                _ => 14,
            };
            let disabled = if regime == 1 { tcr >> 7 & 1 } else { 0 };
            (tcr & 0x3f, granule, disabled, self.sys.ttbr0[regime])
        };
        let input_bits = 64 - (size_offset as u32).clamp(16, 39);
        // The bits above the input size have to be a copy of the half.
        let sign = if upper { self.tlb.masks[1] } else { 0 };
        if masked >> input_bits != sign >> input_bits || disabled != 0 {
            return Err(Fault::translation(0));
        }

        let stride = granule - 3;
        let levels = (input_bits - granule).div_ceil(stride);
        let mut level = 4 - levels;
        let output = 0x0000_ffff_ffff_f000;
        let index_bits = input_bits - granule - stride * (levels - 1);
        // The first table is aligned to its size, which can be a few entries.
        let alignment = index_bits + 3;
        let mut table = ttbr & 0xffff_ffff_ffff >> alignment << alignment;
        let output_bits = self.output_bits(regime);
        if table >> output_bits != 0 {
            return Err(Fault::address_size(0));
        }
        let mut secure = self.secure();
        let (mut no_el0, mut read_only) = (false, false);
        let (mut no_exec, mut no_exec_privileged) = (false, false);
        loop {
            let shift = granule + stride * (3 - level);
            let mut index = va >> shift & ((1 << stride) - 1);
            if level == 4 - levels {
                index &= (1 << index_bits) - 1;
            }
            let descriptor = read_table(
                env,
                table + 8 * index,
                Context {
                    secure,
                    ..self.context()
                },
            );
            let is_table = descriptor & 2 != 0;
            let valid_block = is_table || level == 2 || level == 1 && granule == 12;
            if descriptor & 1 == 0 || !valid_block || level == 3 && !is_table {
                return Err(Fault::translation(level));
            }
            if (descriptor & output) >> output_bits != 0 {
                return Err(Fault::address_size(level));
            }
            if is_table && level < 3 {
                // NSTable: the rest of the walk is in non-secure memory.
                secure &= descriptor >> 63 & 1 == 0;
                no_el0 |= descriptor >> 61 & 1 != 0;
                read_only |= descriptor >> 62 & 1 != 0;
                no_exec |= descriptor >> 60 & 1 != 0;
                no_exec_privileged |= descriptor >> 59 & 1 != 0;
                table = descriptor & output >> granule << granule;
                level += 1;
                continue;
            }
            if descriptor >> 10 & 1 == 0 {
                return Err(Fault::access_flag(level));
            }
            let offset = (1 << shift) - 1;
            let address = descriptor & output & !offset | va & offset & !(PAGE - 1);

            let el0 = regime == 1 && descriptor >> 6 & 1 != 0 && !no_el0;
            let write = descriptor >> 7 & 1 == 0 && !read_only;
            no_exec |= descriptor >> 54 & 1 != 0;
            no_exec_privileged |= descriptor >> 53 & 1 != 0;
            let write_implies_no_exec = self.sys.sctlr[regime] >> 19 & 1 != 0;
            secure &= descriptor >> 5 & 1 == 0;
            // Secure state may be kept from running non-secure memory.
            let foreign = self.secure() && !secure && self.sys.scr >> 9 & 1 != 0;
            let mut permissions = Permissions::default();
            permissions.grant(Kind::Read, false, true);
            permissions.grant(Kind::Write, false, write);
            permissions.grant(Kind::Read, true, el0);
            permissions.grant(Kind::Write, true, el0 && write);
            let privileged_exec = if regime == 1 {
                !no_exec_privileged && !(el0 && write)
            } else {
                !no_exec
            };
            let exec = |writable: bool| !(write_implies_no_exec && writable) && !foreign;
            permissions.grant(Kind::Fetch, false, privileged_exec && exec(write));
            // Without data access, this makes a page execute-only.
            let el0_exec = regime == 1 && !no_exec && exec(el0 && write);
            permissions.grant(Kind::Fetch, true, el0_exec);
            return Ok(Mapping {
                address,
                permissions,
                level,
                secure,
                global: regime != 1 || descriptor >> 11 & 1 == 0,
            });
        }
    }

    /// `AT`: translates and leaves the result in `PAR_EL1`.
    pub(crate) fn probe(&mut self, env: &mut impl Env, va: u64, el: u8, kind: Kind, el0: bool) {
        let current = std::mem::replace(&mut self.el, el);
        self.update_translation();
        let result = self.translate(env, va, kind, el0);
        self.sys.par = match result {
            Ok(place) => place.physical(env) & !(PAGE - 1) | 1 << 11,
            Err(fault) => 1 | u64::from(fault.0) << 1 | 1 << 11,
        };
        self.el = current;
        self.update_translation();
    }
}

fn place(env: &mut impl Env, address: u64, secure: bool) -> Place {
    let (base, ram) = env.ram();
    match address.checked_sub(base) {
        Some(offset) if offset < ram.len() as u64 => Place::Ram(offset as usize),
        _ => Place::Bus { address, secure },
    }
}

fn read_table(env: &mut impl Env, address: u64, context: Context) -> u64 {
    if let Place::Ram(at) = place(env, address, context.secure)
        && let Some(bytes) = env.ram().1.get(at..).and_then(|ram| ram.first_chunk())
    {
        return u64::from_le_bytes(*bytes);
    }
    env.read(address, Width::B8, context)
}
