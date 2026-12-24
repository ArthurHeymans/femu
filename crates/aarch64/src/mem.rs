//! Loads and stores.

use femu_bus::Width;

use crate::cpu::{Cpu, Stop};
use crate::decode::Word;
use crate::mmu::{Fault, Kind, Place};
use crate::op::{Access, Exclusive, Offset, SP};
use crate::{Context, Env};

/// Reads up to 16 bytes from the main memory.
#[inline]
fn load_ram(ram: &[u8], at: usize, len: usize) -> Option<u128> {
    let bytes = ram.get(at..at.checked_add(len)?)?;
    Some(match *bytes {
        [a] => a.into(),
        [a, b] => u16::from_le_bytes([a, b]).into(),
        [a, b, c, d] => u32::from_le_bytes([a, b, c, d]).into(),
        [a, b, c, d, e, f, g, h] => u64::from_le_bytes([a, b, c, d, e, f, g, h]).into(),
        _ => u128::from_le_bytes(bytes.try_into().ok()?),
    })
}

#[inline]
fn store_ram(ram: &mut [u8], at: usize, len: usize, value: u128) -> Option<()> {
    let target = ram.get_mut(at..at.checked_add(len)?)?;
    match target.len() {
        8 => target.copy_from_slice(&(value as u64).to_le_bytes()),
        4 => target.copy_from_slice(&(value as u32).to_le_bytes()),
        1 => target[0] = value as u8,
        len => target.copy_from_slice(&value.to_le_bytes()[..len]),
    }
    Some(())
}

impl Cpu {
    /// The context of an access whose translation says if it is secure.
    fn seen_as(&self, secure: bool) -> Context {
        Context {
            secure,
            ..self.context()
        }
    }

    #[inline]
    fn place(
        &mut self,
        env: &mut impl Env,
        va: u64,
        kind: Kind,
        el0: bool,
    ) -> Result<Place, Box<Stop>> {
        self.translate(env, va, kind, el0)
            .map_err(|fault| Stop::data_abort(fault, va, kind == Kind::Write))
    }

    /// Loads `len` bytes, a power of two up to 16.
    #[inline]
    fn load(
        &mut self,
        env: &mut impl Env,
        va: u64,
        len: usize,
        el0: bool,
    ) -> Result<u128, Box<Stop>> {
        if (va & 0xfff) as usize + len > 0x1000 {
            return self.load_split(env, va, len, el0);
        }
        match self.place(env, va, Kind::Read, el0)? {
            Place::Ram(at) => Ok(load_ram(env.ram().1, at, len).unwrap_or(u128::MAX)),
            Place::Bus { address, secure } => {
                // The device may want the core to stop, or to interrupt it.
                self.recheck = true;
                Ok(load_bus(env, address, len, self.seen_as(secure)))
            }
        }
    }

    #[cold]
    fn load_split(
        &mut self,
        env: &mut impl Env,
        va: u64,
        len: usize,
        el0: bool,
    ) -> Result<u128, Box<Stop>> {
        (0..len).try_fold(0, |value, i| {
            let byte = self.load(env, va.wrapping_add(i as u64), 1, el0)?;
            Ok(value | byte << (8 * i))
        })
    }

    #[inline]
    fn store(
        &mut self,
        env: &mut impl Env,
        va: u64,
        len: usize,
        value: u128,
        el0: bool,
    ) -> Result<(), Box<Stop>> {
        if (va & 0xfff) as usize + len > 0x1000 {
            return self.store_split(env, va, len, value, el0);
        }
        match self.place(env, va, Kind::Write, el0)? {
            Place::Ram(at) => {
                store_ram(env.ram().1, at, len, value);
            }
            Place::Bus { address, secure } => {
                self.recheck = true;
                store_bus(env, address, len, value, self.seen_as(secure));
            }
        }
        Ok(())
    }

    #[cold]
    fn store_split(
        &mut self,
        env: &mut impl Env,
        va: u64,
        len: usize,
        value: u128,
        el0: bool,
    ) -> Result<(), Box<Stop>> {
        // Both pages have to be writable before either changes.
        self.place(env, va.wrapping_add(len as u64 - 1), Kind::Write, el0)?;
        for i in 0..len {
            let byte = value >> (8 * i) & 0xff;
            self.store(env, va.wrapping_add(i as u64), 1, byte, el0)?;
        }
        Ok(())
    }

    /// The address of an access and what its base register becomes.
    #[inline]
    fn address(&self, rn: u8, offset: Offset) -> (u64, Option<u64>) {
        let base = self.reg(rn);
        match offset {
            Offset::Immediate(imm) | Offset::Unprivileged(imm) => {
                (base.wrapping_add_signed(imm.into()), None)
            }
            Offset::PreIndex(imm) => {
                let address = base.wrapping_add_signed(imm.into());
                (address, Some(address))
            }
            Offset::PostIndex(imm) => (base, Some(base.wrapping_add_signed(imm.into()))),
            Offset::Register { rm, extend, shift } => {
                let index = extend.apply(self.reg(rm)) << shift;
                (base.wrapping_add(index), None)
            }
        }
    }

    #[inline]
    pub(crate) fn load_store(
        &mut self,
        env: &mut impl Env,
        access: Access,
        width: Width,
        rt: u8,
        address: u64,
        unprivileged: bool,
    ) -> Result<(), Box<Stop>> {
        let len = width.bytes() as usize;
        let el0 = self.el == 0 || unprivileged && self.el == 1;
        if access == Access::Store {
            return self.store(env, address, len, self.reg(rt).into(), el0);
        }
        let value = self.load(env, address, len, el0)? as u64;
        self.set_reg(rt, loaded(access, width, value));
        Ok(())
    }

    #[inline]
    pub(crate) fn single(
        &mut self,
        env: &mut impl Env,
        access: Access,
        width: Width,
        rt: u8,
        rn: u8,
        offset: Offset,
    ) -> Result<(), Box<Stop>> {
        let (address, base) = self.address(rn, offset);
        let unprivileged = matches!(offset, Offset::Unprivileged(_));
        self.load_store(env, access, width, rt, address, unprivileged)?;
        if let Some(base) = base {
            self.set_reg(rn, base);
        }
        Ok(())
    }

    pub(crate) fn pair(
        &mut self,
        env: &mut impl Env,
        access: Access,
        width: Width,
        [rt, rt2]: [u8; 2],
        rn: u8,
        offset: Offset,
    ) -> Result<(), Box<Stop>> {
        let (address, base) = self.address(rn, offset);
        let len = width.bytes() as usize;
        let el0 = self.el == 0;
        if access == Access::Store {
            let low = self.reg(rt) & width.mask();
            let value = u128::from(low) | u128::from(self.reg(rt2)) << (8 * len);
            self.store(env, address, 2 * len, value, el0)?;
        } else {
            let value = self.load(env, address, 2 * len, el0)?;
            let first = value as u64 & width.mask();
            let second = (value >> (8 * len)) as u64 & width.mask();
            self.set_reg(rt, loaded(access, width, first));
            self.set_reg(rt2, loaded(access, width, second));
        }
        if let Some(base) = base {
            self.set_reg(rn, base);
        }
        Ok(())
    }

    pub(crate) fn exclusive(
        &mut self,
        env: &mut impl Env,
        kind: Exclusive,
        width: Width,
        rt: u8,
        rt2: Option<u8>,
        rn: u8,
    ) -> Result<(), Box<Stop>> {
        let address = self.reg(rn);
        let single = width.bytes() as usize;
        let len = if rt2.is_some() { 2 * single } else { single };
        let el0 = self.el == 0;
        if !address.is_multiple_of(len as u64) {
            let write = kind != Exclusive::Load;
            return Err(Stop::data_abort(Fault::ALIGNMENT, address, write));
        }
        match kind {
            Exclusive::Load => {
                let value = self.load(env, address, len, el0)?;
                self.exclusive = Some(address);
                self.set_reg(rt, value as u64 & width.mask());
                if let Some(rt2) = rt2 {
                    self.set_reg(rt2, (value >> (8 * single)) as u64 & width.mask());
                }
            }
            Exclusive::Store { status } => {
                let mut value = u128::from(self.reg(rt) & width.mask());
                if let Some(rt2) = rt2 {
                    value |= u128::from(self.reg(rt2) & width.mask()) << (8 * single);
                }
                // Nobody else runs before the turn ends, and that clears it.
                let kept = self.exclusive.take() == Some(address);
                if kept {
                    self.store(env, address, len, value, el0)?;
                }
                self.set_reg(status, u64::from(!kept));
            }
        }
        Ok(())
    }

    pub(crate) fn zero_block(&mut self, env: &mut impl Env, va: u64) -> Result<(), Box<Stop>> {
        let start = va & !63;
        for i in 0..4 {
            self.store(env, start + 16 * i, 16, 0, self.el == 0)?;
        }
        Ok(())
    }

    pub(crate) fn load_vector(
        &mut self,
        env: &mut impl Env,
        address: u64,
        size: u8,
    ) -> Result<u128, Box<Stop>> {
        self.load(env, address, 1 << size, self.el == 0)
    }

    pub(crate) fn vector_single(
        &mut self,
        env: &mut impl Env,
        load: bool,
        size: u8,
        rt: u8,
        rn: u8,
        offset: Offset,
    ) -> Result<(), Box<Stop>> {
        let (address, base) = self.address(rn, offset);
        let rt = usize::from(rt);
        if load {
            self.v[rt] = self.load_vector(env, address, size)?;
        } else {
            self.store(env, address, 1 << size, self.v[rt], self.el == 0)?;
        }
        if let Some(base) = base {
            self.set_reg(rn, base);
        }
        Ok(())
    }

    pub(crate) fn vector_pair(
        &mut self,
        env: &mut impl Env,
        load: bool,
        size: u8,
        registers: [u8; 2],
        rn: u8,
        offset: Offset,
    ) -> Result<(), Box<Stop>> {
        let (address, base) = self.address(rn, offset);
        let second = address.wrapping_add(1 << size);
        let [rt, rt2] = registers.map(usize::from);
        if load {
            let first = self.load_vector(env, address, size)?;
            self.v[rt2] = self.load_vector(env, second, size)?;
            self.v[rt] = first;
        } else {
            let el0 = self.el == 0;
            self.store(env, address, 1 << size, self.v[rt], el0)?;
            self.store(env, second, 1 << size, self.v[rt2], el0)?;
        }
        if let Some(base) = base {
            self.set_reg(rn, base);
        }
        Ok(())
    }

    /// `LD1` to `LD4` and `ST1` to `ST4`: whole registers, one lane, or one
    /// element for all lanes.
    pub(crate) fn vector_structure(
        &mut self,
        env: &mut impl Env,
        word: u32,
    ) -> Result<(), Box<Stop>> {
        let w = Word(word);
        let load = w.bit(22);
        let bytes = if w.bit(30) { 16 } else { 8 };
        let rn = if w.rn() == 31 { SP } else { w.rn() };
        let base = self.reg(rn);
        let rt = usize::from(w.rd());
        let el0 = self.el == 0;
        let moved = if w.bit(24) {
            self.lanes(env, w, rt, base, bytes)?
        } else {
            // Registers in a structure, and how many structures of registers.
            let (elements, repeat) = match w.field(15, 12) {
                0b0000 => (4, 1),
                0b0010 => (1, 4),
                0b0100 => (3, 1),
                0b0110 => (1, 3),
                0b0111 => (1, 1),
                0b1000 => (2, 1),
                0b1010 => (1, 2),
                _ => return Err(Stop::undefined()),
            };
            let size = 1usize << w.field(11, 10);
            let mut address = base;
            if elements == 1 {
                // Without interleaving, registers move as a whole.
                for r in 0..repeat {
                    let register = (rt + r) % 32;
                    if load {
                        self.v[register] = self.load(env, address, bytes, el0)?;
                    } else {
                        self.store(env, address, bytes, self.v[register], el0)?;
                    }
                    address = address.wrapping_add(bytes as u64);
                }
            } else {
                let mut loaded = [0u128; 4];
                for lane in 0..bytes / size {
                    for (r, value) in loaded.iter_mut().enumerate().take(elements) {
                        let at = 8 * size * lane;
                        if load {
                            *value |= self.load(env, address, size, el0)? << at;
                        } else {
                            let value = self.v[(rt + r) % 32] >> at;
                            self.store(env, address, size, value, el0)?;
                        }
                        address = address.wrapping_add(size as u64);
                    }
                }
                if load {
                    for (r, value) in loaded.into_iter().enumerate().take(elements) {
                        self.v[(rt + r) % 32] = value;
                    }
                }
            }
            elements * repeat * bytes
        };
        if w.bit(23) {
            // Register 31 stands for the size of what moved.
            let step = match w.rm() {
                31 => moved as u64,
                rm => self.reg(rm),
            };
            self.set_reg(rn, base.wrapping_add(step));
        }
        Ok(())
    }

    /// The single-lane forms. Returns how many bytes moved.
    fn lanes(
        &mut self,
        env: &mut impl Env,
        w: Word,
        rt: usize,
        base: u64,
        bytes: usize,
    ) -> Result<usize, Box<Stop>> {
        let load = w.bit(22);
        let el0 = self.el == 0;
        let elements = ((w.field(13, 13) << 1 | w.field(21, 21)) + 1) as usize;
        let (q, s, size) = (w.field(30, 30), w.field(12, 12), w.field(11, 10));
        let index = q << 3 | s << 2 | size;
        let (len, lane) = match w.field(15, 14) {
            0 => (1, index),
            1 => (2, index >> 1),
            2 if size == 0 => (4, index >> 2),
            2 => (8, index >> 3),
            // LD1R and its siblings
            _ => (1 << size, 0),
        };
        let replicate = w.field(15, 14) == 3;
        if replicate && !load {
            return Err(Stop::undefined());
        }
        for r in 0..elements {
            let register = (rt + r) % 32;
            let address = base.wrapping_add((r * len) as u64);
            let at = 8 * len * lane as usize;
            let mask = u128::MAX >> (128 - 8 * len);
            if replicate {
                let value = self.load(env, address, len, el0)?;
                self.v[register] = (0..bytes / len).fold(0, |all, i| all | value << (8 * len * i));
            } else if load {
                let value = self.load(env, address, len, el0)?;
                self.v[register] = self.v[register] & !(mask << at) | value << at;
            } else {
                self.store(env, address, len, self.v[register] >> at, el0)?;
            }
        }
        Ok(elements * len)
    }
}

/// What a load leaves in its register.
#[inline]
fn loaded(access: Access, width: Width, value: u64) -> u64 {
    match access {
        Access::LoadSigned { wide: true } => width.sign_extend(value),
        Access::LoadSigned { wide: false } => width.sign_extend(value) & 0xffff_ffff,
        Access::Load | Access::Store => value,
    }
}

/// The bus takes naturally aligned accesses of up to 8 bytes.
#[cold]
fn load_bus(env: &mut impl Env, address: u64, len: usize, context: Context) -> u128 {
    let step = chunk(address, len);
    (0..len).step_by(step.bytes() as usize).fold(0, |value, i| {
        value | u128::from(env.read(address + i as u64, step, context)) << (8 * i)
    })
}

#[cold]
fn store_bus(env: &mut impl Env, address: u64, len: usize, value: u128, context: Context) {
    let step = chunk(address, len);
    for i in (0..len).step_by(step.bytes() as usize) {
        let part = (value >> (8 * i)) as u64 & step.mask();
        env.write(address + i as u64, step, part, context);
    }
}

fn chunk(address: u64, len: usize) -> Width {
    let aligned = 1usize << address.trailing_zeros().min(3);
    Width::from_bytes(aligned.min(len)).unwrap_or(Width::B1)
}
