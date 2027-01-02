//! Sv39 translation, physical memory protection and memory accesses.

use femu_bus::Width;

use super::csr::{extended, status};
use super::{Cpu, Env, Privilege, Stop, cause};
use crate::Trap;

/// What an access does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Kind {
    Fetch,
    Load,
    Store,
}

impl Kind {
    fn page_fault(self) -> u64 {
        match self {
            Self::Fetch => 12,
            Self::Load => 13,
            Self::Store => 15,
        }
    }

    fn access_fault(self) -> u64 {
        match self {
            Self::Fetch => 1,
            Self::Load => 5,
            Self::Store => 7,
        }
    }
}

/// Bits of a page table entry.
mod pte {
    pub const V: u64 = 1 << 0;
    pub const R: u64 = 1 << 1;
    pub const W: u64 = 1 << 2;
    pub const X: u64 = 1 << 3;
    pub const U: u64 = 1 << 4;
    pub const A: u64 = 1 << 6;
    pub const D: u64 = 1 << 7;
    /// The T-Head attribute for devices: accesses stay in order.
    pub const STRONG_ORDER: u64 = 1 << 63;
}

const PAGE: u64 = 0x1000;
const SLOTS: usize = 1024;

#[derive(Clone, Copy)]
struct Entry {
    /// The virtual page number, or a value that no address has.
    page: u64,
    physical: u64,
    /// The page table entry. Without translation, one that allows all.
    bits: u64,
}

const EMPTY: Entry = Entry {
    page: u64::MAX,
    physical: 0,
    bits: 0,
};

pub(super) struct Tlb(Box<[Entry; SLOTS]>);

impl Default for Tlb {
    fn default() -> Self {
        Self(Box::new([EMPTY; SLOTS]))
    }
}

impl Tlb {
    pub fn flush(&mut self) {
        self.0.fill(EMPTY);
    }
}

/// Where the bytes of an access are.
enum Place {
    Ram(usize),
    Bus(u64),
}

fn place(env: &mut impl Env, addr: u64, len: usize) -> Place {
    let (base, ram) = env.ram();
    match addr.checked_sub(base) {
        Some(at) if (at as usize).saturating_add(len) <= ram.len() => Place::Ram(at as usize),
        _ => Place::Bus(addr),
    }
}

impl Cpu {
    /// The privilege that loads and stores have.
    fn data_privilege(&self) -> Privilege {
        if self.csrs.mstatus & status::MPRV != 0 {
            Privilege::from_bits(self.csrs.mstatus >> status::MPP_SHIFT)
        } else {
            self.privilege
        }
    }

    fn translates(&self) -> bool {
        self.csrs.satp >> 60 != 0
    }

    /// The physical address of `va`, which stays within its page.
    fn translate(&mut self, env: &mut impl Env, va: u64, kind: Kind) -> Result<u64, Stop> {
        let privilege = match kind {
            Kind::Fetch => self.privilege,
            _ => self.data_privilege(),
        };
        if privilege == Privilege::Machine {
            let pmp = &self.csrs.pmp;
            let page = va & !(PAGE - 1);
            if pmp.binds_machine_mode() && !pmp.allows(page, kind, true) {
                return Err(Stop::new(kind.access_fault(), va));
            }
            return Ok(va);
        }
        let page = va / PAGE;
        let slot = (page ^ page >> 10) as usize % SLOTS;
        let mut entry = self.tlb.0[slot];
        if entry.page != page {
            entry = self.walk(env, va, kind)?;
        }
        if self.translates() && !self.allows(entry.bits, kind, privilege) {
            return Err(Stop::new(kind.page_fault(), va));
        }
        if !self.csrs.pmp.allows(entry.physical, kind, false) {
            return Err(Stop::new(kind.access_fault(), va));
        }
        self.tlb.0[slot] = entry;
        Ok(entry.physical | (va % PAGE))
    }

    fn allows(&self, bits: u64, kind: Kind, privilege: Privilege) -> bool {
        let user_page = bits & pte::U != 0;
        let reach = match privilege {
            Privilege::User => user_page,
            // Supervisor mode never runs user pages.
            _ => !user_page || kind != Kind::Fetch && self.csrs.mstatus & status::SUM != 0,
        };
        let readable =
            bits & pte::R != 0 || self.csrs.mstatus & status::MXR != 0 && bits & pte::X != 0;
        // Hardware does not set the accessed and dirty bits itself.
        let used = bits & pte::A != 0;
        reach
            && used
            && match kind {
                Kind::Fetch => bits & pte::X != 0,
                Kind::Load => readable,
                Kind::Store => bits & pte::W != 0 && bits & pte::D != 0,
            }
    }

    fn walk(&self, env: &mut impl Env, va: u64, kind: Kind) -> Result<Entry, Stop> {
        let fault = || Stop::new(kind.page_fault(), va);
        let page = va / PAGE;
        if !self.translates() {
            return Ok(Entry {
                page,
                physical: va & !(PAGE - 1),
                bits: u64::MAX,
            });
        }
        // Bits 63 to 39 are copies of bit 38.
        if (va as i64) << 25 >> 25 != va as i64 {
            return Err(fault());
        }
        let mut table = (self.csrs.satp & 0xfff_ffff_ffff) * PAGE;
        for level in (0..3).rev() {
            let index = va >> (12 + 9 * level) & 0x1ff;
            let at = table + 8 * index;
            // The tables are read with the same protection as the access.
            let allowed = self.csrs.pmp.allows(table, kind, false);
            let bits = match place(env, at, 8) {
                _ if !allowed => None,
                Place::Ram(at) => Some(load_ram(env.ram().1, at, 8)),
                Place::Bus(addr) => env.read_table(addr),
            };
            let bits = bits.ok_or_else(|| Stop::new(kind.access_fault(), va))?;
            let target = (bits >> 10 & 0xfff_ffff_ffff) * PAGE;
            if bits & pte::V == 0 || bits & (pte::R | pte::W) == pte::W {
                return Err(fault());
            }
            if bits & (pte::R | pte::X) == 0 {
                table = target;
                continue;
            }
            let inside = PAGE << (9 * level);
            if !target.is_multiple_of(inside) {
                return Err(fault());
            }
            return Ok(Entry {
                page,
                physical: target | ((va % inside) & !(PAGE - 1)),
                bits,
            });
        }
        Err(fault())
    }

    pub(super) fn fetch_parcel(&mut self, env: &mut impl Env, va: u64) -> Result<u16, Stop> {
        if !va.is_multiple_of(2) {
            return Err(Stop::new(0, va));
        }
        let addr = self.translate(env, va, Kind::Fetch)?;
        match place(env, addr, 2) {
            Place::Ram(at) => Ok(load_ram(env.ram().1, at, 2) as u16),
            Place::Bus(addr) => env
                .fetch(addr)
                .ok_or(Stop::Trap(Trap::FetchedUnmapped(addr))),
        }
    }

    /// Finds the two pages of an access that crosses from one into the next,
    /// both of which have to be memory and allow it.
    fn check_split(
        &mut self,
        env: &mut impl Env,
        va: u64,
        len: u64,
        kind: Kind,
    ) -> Result<(), Stop> {
        self.check_alignment(va, len, kind, false)?;
        let second = (va & !(PAGE - 1)).wrapping_add(PAGE);
        for part in [va, second] {
            let addr = self.translate(env, part, kind)?;
            if let Place::Bus(_) = place(env, addr, 1) {
                self.check_alignment(va, len, kind, true)?;
            }
        }
        Ok(())
    }

    /// Devices, and memory if misaligned accesses are off, want alignment.
    fn check_alignment(&self, va: u64, len: u64, kind: Kind, device: bool) -> Result<(), Stop> {
        let works = self.csrs.mxstatus & extended::MISALIGNED != 0 && !device;
        if va.is_multiple_of(len) || works {
            return Ok(());
        }
        let cause = match kind {
            Kind::Store => cause::STORE_MISALIGNED,
            _ => cause::LOAD_MISALIGNED,
        };
        Err(Stop::new(cause, va))
    }

    /// Notes a device behind a page that does not keep accesses in order.
    fn check_device_page(&mut self, env: &mut impl Env, va: u64) {
        let checked = self.data_privilege() != Privilege::Machine
            && self.translates()
            && self.csrs.mxstatus & extended::PAGE_ATTRIBUTES != 0;
        if checked {
            let page = va / PAGE;
            let entry = self.tlb.0[(page ^ page >> 10) as usize % SLOTS];
            if entry.page == page && entry.bits & pte::STRONG_ORDER == 0 {
                env.weak_device_access(va);
            }
        }
    }

    pub(super) fn load(&mut self, env: &mut impl Env, va: u64, width: Width) -> Result<u64, Stop> {
        let len = width.bytes();
        if va % PAGE + len > PAGE {
            self.check_split(env, va, len, Kind::Load)?;
            return (0..len).try_fold(0, |value, n| {
                let byte = self.load(env, va.wrapping_add(n), Width::B1)?;
                Ok(value | byte << (8 * n))
            });
        }
        let addr = self.translate(env, va, Kind::Load)?;
        match place(env, addr, len as usize) {
            Place::Ram(at) => {
                self.check_alignment(va, len, Kind::Load, false)?;
                Ok(load_ram(env.ram().1, at, len as usize))
            }
            Place::Bus(addr) => {
                self.check_alignment(va, len, Kind::Load, true)?;
                self.check_device_page(env, va);
                self.recheck = true;
                env.set_privilege(self.data_privilege());
                Ok(env.read(addr, width) & width.mask())
            }
        }
    }

    pub(super) fn store(
        &mut self,
        env: &mut impl Env,
        va: u64,
        width: Width,
        value: u64,
    ) -> Result<(), Stop> {
        let len = width.bytes();
        if va % PAGE + len > PAGE {
            self.check_split(env, va, len, Kind::Store)?;
            return (0..len).try_for_each(|n| {
                self.store(env, va.wrapping_add(n), Width::B1, value >> (8 * n) & 0xff)
            });
        }
        let addr = self.translate(env, va, Kind::Store)?;
        match place(env, addr, len as usize) {
            Place::Ram(at) => {
                self.check_alignment(va, len, Kind::Store, false)?;
                let bytes = &value.to_le_bytes()[..len as usize];
                env.ram().1[at..at + len as usize].copy_from_slice(bytes);
            }
            Place::Bus(addr) => {
                self.check_alignment(va, len, Kind::Store, true)?;
                self.check_device_page(env, va);
                self.recheck = true;
                env.set_privilege(self.data_privilege());
                env.write(addr, width, value & width.mask());
            }
        }
        Ok(())
    }

    /// The physical address of an atomic access, which has to be aligned.
    pub(super) fn atomic_address(
        &mut self,
        env: &mut impl Env,
        va: u64,
        width: Width,
        kind: Kind,
    ) -> Result<u64, Stop> {
        self.check_alignment(va, width.bytes(), kind, true)?;
        self.translate(env, va, kind)
    }
}

#[inline]
fn load_ram(ram: &[u8], at: usize, len: usize) -> u64 {
    let mut bytes = [0; 8];
    bytes[..len].copy_from_slice(&ram[at..at + len]);
    u64::from_le_bytes(bytes)
}
