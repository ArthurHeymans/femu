//! Arm GICv3 with four redistributors and both security states.
//!
//! Interrupts are shared peripheral interrupts from 32 up and, for each core,
//! 16 software-generated and 16 private ones. There is no ITS.

use femu_aarch64::{Context, Interrupts, SysReg};
use femu_bus::{Line, Width};

const CORES: usize = 4;
/// Interrupt IDs of the distributor, in words of 32.
const WORDS: usize = 9;
const SHARED: usize = 32 * WORDS;

/// The running priority of a core that handles no interrupt.
const IDLE_PRIORITY: u8 = 0xff;

const NONE_PENDING: u64 = 1023;
/// What `ICC_HPPIR0_EL1` says when the interrupt is for group 1.
const PENDING_GROUP1_SECURE: u64 = 1020;
const PENDING_GROUP1_NON_SECURE: u64 = 1021;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Group {
    G0,
    G1Secure,
    G1NonSecure,
}

impl Group {
    /// Whether the registers for group 0, or those for group 1, let software
    /// in `context` handle an interrupt of this group.
    fn visible(self, group0: bool, context: Context) -> bool {
        match self {
            Self::G0 => group0 && context.secure,
            Self::G1Secure => !group0 && context.secure,
            Self::G1NonSecure => !group0 && (!context.secure || context.el == 3),
        }
    }
}

/// The registers of 32 interrupts, one bit each.
#[derive(Clone, Copy, Default)]
struct Bits {
    group: u32,
    modifier: u32,
    enable: u32,
    /// Software or an edge made it pending.
    latched: u32,
    /// The input is high.
    level: u32,
    active: u32,
    edge: u32,
}

impl Bits {
    fn group_of(&self, bit: u32) -> Group {
        match (self.group >> bit & 1, self.modifier >> bit & 1) {
            (1, _) => Group::G1NonSecure,
            (_, 1) => Group::G1Secure,
            _ => Group::G0,
        }
    }

    fn pending(&self) -> u32 {
        self.latched | self.level & !self.edge
    }

    fn set_level(&mut self, bit: u32, level: bool) {
        let mask = 1 << bit;
        if level && self.level & mask == 0 && self.edge & mask != 0 {
            self.latched |= mask;
        }
        self.level = self.level & !mask | u32::from(level) << bit;
    }

    /// Reads one of the bit-per-interrupt registers by its block number,
    /// which is the offset divided by 0x80.
    fn read(&self, block: u64) -> u32 {
        match block {
            1 => self.group,
            2 | 3 => self.enable,
            4 | 5 => self.pending(),
            6 | 7 => self.active,
            0x1a => self.modifier,
            _ => 0,
        }
    }

    fn write(&mut self, block: u64, value: u32) {
        match block {
            1 => self.group = value,
            2 => self.enable |= value,
            3 => self.enable &= !value,
            4 => self.latched |= value,
            5 => self.latched &= !value,
            6 => self.active |= value,
            7 => self.active &= !value,
            0x1a => self.modifier = value,
            _ => {}
        }
    }

    /// The interrupts that non-secure software may see.
    fn visible(&self, secure: bool) -> u32 {
        if secure { u32::MAX } else { self.group }
    }
}

/// An interrupt that a core could take.
#[derive(Clone, Copy, Debug)]
struct Candidate {
    id: usize,
    priority: u8,
    group: Group,
}

/// The affinity fields of `GICD_IROUTER`.
const AFFINITY: u64 = 0x00ff_00ff_ffff;

/// With five bits of priority, all of them can be group priority but no more.
/// Indexed by [`Group`].
const LEAST_BINARY_POINTS: [u8; 3] = [2, 2, 3];

/// Who uses the CPU interface, for what `ICC_CTLR_EL3` keeps for each.
#[derive(Clone, Copy)]
enum Seat {
    Secure,
    NonSecure,
    Monitor,
}

impl Seat {
    fn of(context: Context) -> Self {
        match (context.el, context.secure) {
            (3, _) => Self::Monitor,
            (_, true) => Self::Secure,
            (_, false) => Self::NonSecure,
        }
    }
}

/// A core's redistributor and CPU interface.
struct Core {
    bits: Bits,
    priority: [u8; 32],
    asleep: bool,
    mask: u8,
    enable_g0: bool,
    enable_g1s: bool,
    enable_g1ns: bool,
    /// `EOImode` for each [`Seat`]: whether the end of an interrupt leaves it
    /// active.
    split_eoi: [bool; 3],
    /// `CBPR` for secure and non-secure software: group 1 uses the binary
    /// point of group 0.
    common_binary_point: [bool; 2],
    /// `ICC_BPR*`, by [`Group`].
    binary_points: [u8; 3],
    /// Interrupts being handled, the most urgent last.
    running: Vec<Candidate>,
    best: Option<Candidate>,
    /// Registers that only keep their value.
    sre: [u64; 4],
}

impl Core {
    fn new() -> Self {
        Self {
            bits: Bits {
                edge: 0xffff,
                ..Bits::default()
            },
            priority: [0; 32],
            asleep: true,
            mask: 0,
            enable_g0: false,
            enable_g1s: false,
            enable_g1ns: false,
            split_eoi: [false; 3],
            common_binary_point: [false; 2],
            binary_points: LEAST_BINARY_POINTS,
            running: Vec::new(),
            best: None,
            sre: [7; 4],
        }
    }

    fn set_binary_point(&mut self, group: Group, value: u64) {
        let least = LEAST_BINARY_POINTS[group as usize];
        self.binary_points[group as usize] = (value as u8 & 7).max(least);
    }

    /// `ICC_BPR1_EL1` for `group`.
    fn binary_point1(&self, group: Group, context: Context) -> u8 {
        let common = self.binary_points[Group::G0 as usize];
        match group {
            _ if context.el == 3 => self.binary_points[group as usize],
            Group::G1Secure if self.common_binary_point[0] => common,
            Group::G1NonSecure if self.common_binary_point[1] => (common + 1).min(7),
            _ => self.binary_points[group as usize],
        }
    }

    fn enabled(&self, group: Group) -> bool {
        match group {
            Group::G0 => self.enable_g0,
            Group::G1Secure => self.enable_g1s,
            Group::G1NonSecure => self.enable_g1ns,
        }
    }

    fn running_priority(&self) -> u8 {
        self.running
            .last()
            .map_or(IDLE_PRIORITY, |running| running.priority)
    }

    /// The bits of a priority that decide whether an interrupt of `group`
    /// interrupts a handler.
    fn group_priority_bits(&self, group: Group) -> u8 {
        let common = match group {
            Group::G0 => false,
            Group::G1Secure => self.common_binary_point[0],
            Group::G1NonSecure => self.common_binary_point[1],
        };
        let group = if common { Group::G0 } else { group };
        let point = self.binary_points[group as usize];
        // The non-secure one counts from one.
        let point = point - u8::from(group == Group::G1NonSecure);
        (0xff_u16 << (point + 1)) as u8
    }

    fn interrupts(&self, next: &Candidate) -> bool {
        let running = self.running_priority();
        let bits = self.group_priority_bits(next.group);
        next.priority < self.mask
            && (running == IDLE_PRIORITY || next.priority & bits < running & bits)
    }
}

pub struct Gic {
    /// `GICD_CTLR` group enables: 0, 1 non-secure, 1 secure.
    enables: u32,
    shared: [Bits; WORDS],
    priority: [u8; SHARED],
    route: [u64; SHARED],
    cores: [Core; CORES],
    inputs: Vec<(usize, Line)>,
    /// The candidates have to be looked for again.
    stale: bool,
}

impl Default for Gic {
    fn default() -> Self {
        Self {
            enables: 0,
            shared: [Bits::default(); WORDS],
            priority: [0; SHARED],
            route: [0; SHARED],
            cores: std::array::from_fn(|_| Core::new()),
            inputs: Vec::new(),
            stale: true,
        }
    }
}

fn bit_numbers(mut mask: u32) -> impl Iterator<Item = u32> {
    std::iter::from_fn(move || {
        let bit = (mask != 0).then(|| mask.trailing_zeros())?;
        mask &= mask - 1;
        Some(bit)
    })
}

impl Gic {
    pub const DISTRIBUTOR: u64 = 0x1220_0000;
    pub const REDISTRIBUTORS: u64 = 0x1228_0000;
    /// Two 64 KiB frames for each core.
    const REDISTRIBUTOR_SIZE: u64 = 0x2_0000;

    /// Connects the input of shared interrupt `number`, counted from 0.
    pub fn connect(&mut self, number: usize, line: Line) {
        self.inputs.push((32 + number, line));
    }

    /// Looks at the inputs.
    pub fn sample(&mut self) {
        for (id, line) in &self.inputs {
            let (word, bit) = (id / 32, *id as u32 % 32);
            let level = line.level();
            if level != (self.shared[word].level >> bit & 1 != 0) {
                self.shared[word].set_level(bit, level);
                self.stale = true;
            }
        }
    }

    pub fn set_private(&mut self, core: usize, id: u32, level: bool) {
        self.cores[core].bits.set_level(id, level);
        self.stale = true;
    }

    fn bits(&self, core: usize, id: usize) -> &Bits {
        if id < 32 {
            &self.cores[core].bits
        } else {
            &self.shared[id / 32]
        }
    }

    fn bits_mut(&mut self, core: usize, id: usize) -> &mut Bits {
        if id < 32 {
            &mut self.cores[core].bits
        } else {
            &mut self.shared[id / 32]
        }
    }

    fn refresh(&mut self) {
        if !std::mem::take(&mut self.stale) {
            return;
        }
        for core in 0..CORES {
            self.cores[core].best = self.find_best(core);
        }
    }

    fn group_enabled(&self, group: Group) -> bool {
        let bit = match group {
            Group::G0 => 0,
            Group::G1NonSecure => 1,
            Group::G1Secure => 2,
        };
        self.enables >> bit & 1 != 0
    }

    fn find_best(&self, n: usize) -> Option<Candidate> {
        let core = &self.cores[n];
        let ready = |bits: &Bits| bits.pending() & bits.enable & !bits.active;
        let private = bit_numbers(ready(&core.bits)).map(|bit| Candidate {
            id: bit as usize,
            priority: core.priority[bit as usize],
            group: core.bits.group_of(bit),
        });
        let shared = (1..WORDS).flat_map(|word| {
            bit_numbers(ready(&self.shared[word])).map(move |bit| {
                let id = 32 * word + bit as usize;
                Candidate {
                    id,
                    priority: self.priority[id],
                    group: self.shared[word].group_of(bit),
                }
            })
        });
        let routed_here = |candidate: &Candidate| {
            let route = self.route[candidate.id];
            // Bit 31 lets any core take it, and this model picks the first.
            // Otherwise it is an affinity, and there is only one cluster.
            if route >> 31 & 1 != 0 {
                n == 0
            } else {
                route & AFFINITY == n as u64
            }
        };
        private
            .chain(shared.filter(routed_here))
            .filter(|candidate| {
                self.group_enabled(candidate.group) && core.enabled(candidate.group)
            })
            .min_by_key(|candidate| (candidate.priority, candidate.id))
    }

    /// The interrupt that is urgent enough to interrupt the core now.
    fn deliverable(&mut self, core: usize) -> Option<Candidate> {
        self.refresh();
        let core = &self.cores[core];
        core.best.filter(|best| core.interrupts(best))
    }

    pub fn interrupts(&mut self, core: usize, context: Context) -> Interrupts {
        let Some(candidate) = self.deliverable(core) else {
            return Interrupts::default();
        };
        // Group 1 of the current security state arrives as an IRQ. All else
        // is an FIQ, which the firmware at EL3 sorts out.
        let own = match candidate.group {
            Group::G0 => false,
            Group::G1Secure => context.el < 3 && context.secure,
            Group::G1NonSecure => context.el < 3 && !context.secure,
        };
        Interrupts {
            irq: own,
            fiq: !own,
        }
    }

    /// The group 1 that `ICC_*1_EL1` registers mean in `context`.
    fn own_group(context: Context) -> Group {
        if context.secure && !(context.el == 3 && context.ns) {
            Group::G1Secure
        } else {
            Group::G1NonSecure
        }
    }

    fn acknowledge(&mut self, core: usize, group0: bool, context: Context) -> u64 {
        let visible = |c: &Candidate| c.group.visible(group0, context);
        let Some(candidate) = self.deliverable(core).filter(visible) else {
            return NONE_PENDING;
        };
        let mask = 1 << (candidate.id % 32);
        let bits = self.bits_mut(core, candidate.id);
        bits.latched &= !mask;
        bits.active |= mask;
        self.cores[core].running.push(candidate);
        self.stale = true;
        candidate.id as u64
    }

    /// `ICC_EOIR0_EL1` and `ICC_EOIR1_EL1`: drops the running priority if it
    /// is of a group that the register is for.
    fn end(&mut self, core: usize, id: u64, group0: bool, context: Context) {
        let id = id as usize & 0xff_ffff;
        let state = &mut self.cores[core];
        let ends = |c: &mut Candidate| c.group.visible(group0, context);
        if id >= SHARED || state.running.pop_if(ends).is_none() {
            return;
        }
        if !state.split_eoi[Seat::of(context) as usize] {
            self.deactivate(core, id);
        }
        self.stale = true;
    }

    /// `ICC_DIR_EL1`, which only means something after a split end.
    fn deactivate_alone(&mut self, core: usize, id: u64, context: Context) {
        let id = id as usize & 0xff_ffff;
        if id >= SHARED || !self.cores[core].split_eoi[Seat::of(context) as usize] {
            return;
        }
        let group = self.bits(core, id).group_of(id as u32 % 32);
        if context.secure || group == Group::G1NonSecure {
            self.deactivate(core, id);
        }
    }

    fn deactivate(&mut self, core: usize, id: usize) {
        if id < SHARED {
            self.bits_mut(core, id).active &= !(1 << (id % 32));
            self.stale = true;
        }
    }

    /// `ICC_SGI1R_EL1` and its siblings. Non-secure software may only send
    /// what is its own, as `GICR_NSACR` is not modelled and reads as zero.
    fn send(&mut self, from: usize, value: u64, group: Group, context: Context) {
        if !context.secure && group != Group::G1NonSecure {
            return;
        }
        let id = (value >> 24 & 0xf) as u32;
        let all_others = value >> 40 & 1 != 0;
        for (n, core) in self.cores.iter_mut().enumerate() {
            // Affinities 1 to 3 and the range selector.
            let elsewhere = value & 0x00ff_f0ff_00ff_0000 != 0;
            let listed = value >> n & 1 != 0 && !elsewhere;
            let wanted = if all_others { n != from } else { listed };
            let bits = &mut core.bits;
            let configured = bits.group_of(id);
            let matches =
                configured == group || group == Group::G1Secure && configured == Group::G0;
            if wanted && matches {
                bits.latched |= 1 << id;
            }
        }
        self.stale = true;
    }

    pub fn read_register(&mut self, core: usize, reg: SysReg, context: Context) -> Option<u64> {
        let own = Self::own_group(context);
        // Non-secure software sees the lower half of the priorities as all.
        let view = |priority: u8| {
            u64::from(if context.secure {
                priority
            } else if priority < 0x80 {
                0
            } else if priority == IDLE_PRIORITY {
                priority
            } else {
                priority << 1
            })
        };
        Some(match reg.parts() {
            (_, 0, 4, 6, 0) => view(self.cores[core].mask),
            (_, 0, 12, 8 | 12, 0) => self.acknowledge(core, reg.parts().3 == 8, context),
            (_, 0, 12, 8, 2) => {
                self.refresh();
                match self.cores[core].best {
                    Some(best) if best.group == Group::G0 && context.secure => best.id as u64,
                    // Only EL3 learns that another group waits.
                    Some(best) if context.el == 3 => match best.group {
                        Group::G1NonSecure => PENDING_GROUP1_NON_SECURE,
                        _ => PENDING_GROUP1_SECURE,
                    },
                    _ => NONE_PENDING,
                }
            }
            (_, 0, 12, 12, 2) => {
                self.refresh();
                let best = self.cores[core].best;
                let best = best.filter(|best| best.group.visible(false, context));
                best.map_or(NONE_PENDING, |best| best.id as u64)
            }
            (_, 0, 12, 8, 3) => self.cores[core].binary_points[Group::G0 as usize].into(),
            (_, 0, 12, 12, 3) => self.cores[core].binary_point1(own, context).into(),
            // Active priorities, which are kept elsewhere.
            (_, 0, 12, 8, 4..=7) | (_, 0, 12, 9, 0..=3) => 0,
            (_, 0, 12, 11, 3) => view(self.cores[core].running_priority()),
            // CTLR: 5 priority bits, 16 bits of INTID.
            (_, 0, 12, 12, 4) => {
                let core = &self.cores[core];
                let bank = usize::from(own == Group::G1NonSecure);
                4 << 8
                    | u64::from(core.split_eoi[bank]) << 1
                    | u64::from(core.common_binary_point[bank])
            }
            (_, 6, 12, 12, 4) => {
                let core = &self.cores[core];
                let [secure, normal, monitor] = core.split_eoi.map(u64::from);
                let [common_secure, common_normal] = core.common_binary_point.map(u64::from);
                4 << 8
                    | common_secure
                    | common_normal << 1
                    | monitor << 2
                    | secure << 3
                    | normal << 4
            }
            (_, 0, 12, 12, 5) => self.cores[core].sre[1],
            (_, 4, 12, 9, 5) => self.cores[core].sre[2],
            (_, 6, 12, 12, 5) => self.cores[core].sre[3],
            (_, 0, 12, 12, 6) => self.cores[core].enable_g0.into(),
            (_, 0, 12, 12, 7) => self.cores[core].enabled(own).into(),
            (_, 6, 12, 12, 7) => {
                let core = &self.cores[core];
                u64::from(core.enable_g1ns) | u64::from(core.enable_g1s) << 1
            }
            // The virtual interface has no list registers in use.
            (_, 4, 12, 11, 1) => 3 | 4 << 23 | 4 << 26 | 4 << 29,
            (_, 4, 12, 8 | 9 | 11..=13, _) => 0,
            _ => return None,
        })
    }

    pub fn write_register(
        &mut self,
        core: usize,
        reg: SysReg,
        value: u64,
        context: Context,
    ) -> Option<()> {
        let own = Self::own_group(context);
        self.stale = true;
        let state = &mut self.cores[core];
        match reg.parts() {
            (_, 0, 4, 6, 0) => {
                if context.secure || state.mask >= 0x80 {
                    state.mask = stored_priority(value as u8, context.secure);
                }
            }
            (_, 0, 12, 8 | 12, 1) => self.end(core, value, reg.parts().3 == 8, context),
            (_, 0, 12, 11, 1) => self.deactivate_alone(core, value, context),
            (_, 0, 12, 8, 3) => state.set_binary_point(Group::G0, value),
            (_, 0, 12, 12, 3) => {
                let bank = usize::from(own == Group::G1NonSecure);
                if context.el == 3 || !state.common_binary_point[bank] {
                    state.set_binary_point(own, value);
                } else if own == Group::G1Secure {
                    state.set_binary_point(Group::G0, value);
                }
            }
            (_, 0, 12, 8, 4..=7) | (_, 0, 12, 9, 0..=3) => {}
            (_, 0, 12, 12, 4) => {
                let bank = usize::from(own == Group::G1NonSecure);
                // With two security states, only EL3 changes CBPR.
                state.split_eoi[bank] = value & 2 != 0;
            }
            (_, 6, 12, 12, 4) => {
                let bit = |n: u32| value >> n & 1 != 0;
                state.split_eoi = [bit(3), bit(4), bit(2)];
                state.common_binary_point = [bit(0), bit(1)];
            }
            (_, 0, 12, 11, 5) => self.send(core, value, own, context),
            // ASGI1R: group 1 of the other security state.
            (_, 0, 12, 11, 6) => {
                let other = match own {
                    Group::G1Secure => Group::G1NonSecure,
                    _ => Group::G1Secure,
                };
                self.send(core, value, other, context);
            }
            (_, 0, 12, 11, 7) => self.send(core, value, Group::G0, context),
            // The system registers cannot be turned off.
            (_, 0, 12, 12, 5) => state.sre[1] = value | 1,
            (_, 4, 12, 9, 5) => state.sre[2] = value | 1,
            (_, 6, 12, 12, 5) => state.sre[3] = value | 1,
            (_, 0, 12, 12, 6) => state.enable_g0 = value & 1 != 0,
            (_, 0, 12, 12, 7) => match own {
                Group::G1Secure => state.enable_g1s = value & 1 != 0,
                _ => state.enable_g1ns = value & 1 != 0,
            },
            (_, 6, 12, 12, 7) => {
                state.enable_g1ns = value & 1 != 0;
                state.enable_g1s = value & 2 != 0;
            }
            (_, 4, 12, 8 | 9 | 11..=13, _) => {}
            _ => return None,
        }
        Some(())
    }

    /// Reads the distributor (`addr` from [`Self::DISTRIBUTOR`]) or a
    /// redistributor.
    pub fn read(&mut self, addr: u64, width: Width, secure: bool) -> u64 {
        let word = |gic: &Self, addr: u64| match addr.checked_sub(Self::REDISTRIBUTORS) {
            Some(offset) => gic.read_redistributor(offset, secure),
            None => gic.read_distributor(addr - Self::DISTRIBUTOR, secure),
        };
        let low = u64::from(word(self, addr & !3)) >> (8 * (addr & 3));
        if width == Width::B8 {
            low | u64::from(word(self, addr + 4)) << 32
        } else {
            low & width.mask()
        }
    }

    pub fn write(&mut self, addr: u64, width: Width, value: u64, secure: bool) {
        self.stale = true;
        if width == Width::B8 {
            self.write(addr, Width::B4, value & 0xffff_ffff, secure);
            return self.write(addr + 4, Width::B4, value >> 32, secure);
        }
        match addr.checked_sub(Self::REDISTRIBUTORS) {
            Some(offset) => self.write_redistributor(offset, width, value as u32, secure),
            None => self.write_distributor(addr - Self::DISTRIBUTOR, width, value as u32, secure),
        }
    }

    /// Non-secure software neither sees nor changes where secure interrupts
    /// go.
    fn route_visible(&self, id: usize, secure: bool) -> bool {
        id < SHARED && self.shared[id / 32].visible(secure) >> (id % 32) & 1 != 0
    }

    fn read_distributor(&self, offset: u64, secure: bool) -> u32 {
        const ARE: u32 = 1 << 4 | 1 << 5;
        match offset {
            0x0000 if secure => self.enables | ARE,
            // Non-secure software finds its group and affinity routing here.
            0x0000 => self.enables & 2 | 1 << 4,
            // TYPER: interrupt lines, security extensions, 16 bits of ID.
            0x0004 => (WORDS as u32 - 1) | (1 << 10) | 15 << 19 | 1 << 24,
            0x0008 => 0x0200_043b,
            0x0080..0x0400 | 0x0d00..0x0d80 => {
                let bits = self.shared.get((offset % 0x80 / 4) as usize);
                bits.map_or(0, |bits| read_bits(bits, offset / 0x80, secure))
            }
            0x0400..0x0800 => {
                let first = (offset - 0x400) as usize;
                read_priorities(&self.priority, first, |id| self.bits(0, id), secure)
            }
            0x0c00..0x0d00 => {
                let first = (offset - 0xc00) as usize / 4;
                let bits = self.shared.get(first / 2);
                let edges = bits.map_or(0, |bits| bits.edge & bits.visible(secure));
                spread(edges >> (16 * (first % 2)))
            }
            0x6100..0x7fe0 => {
                let id = (offset - 0x6000) as usize / 8;
                let route = self.route.get(id).copied().unwrap_or(0);
                let shown = self.route_visible(id, secure);
                let route = if shown { route } else { 0 };
                (route >> (8 * (offset & 4))) as u32
            }
            // PIDR2: architecture revision 3
            0xffe8 => 0x3b,
            _ => 0,
        }
    }

    fn write_distributor(&mut self, offset: u64, width: Width, value: u32, secure: bool) {
        match offset {
            0x0000 if secure => self.enables = value & 7,
            0x0000 => self.enables = self.enables & !2 | u32::from(value & 3 != 0) << 1,
            0x0080..0x0400 | 0x0d00..0x0d80 => {
                // Word 0 belongs to the redistributors.
                let word = (offset % 0x80 / 4) as usize;
                if let Some(bits) = self.shared.get_mut(word).filter(|_| word > 0) {
                    write_bits(bits, offset / 0x80, value, secure);
                }
            }
            0x0400..0x0800 => {
                for i in 0..width.bytes() as usize {
                    let id = (offset - 0x400) as usize + i;
                    if (32..SHARED).contains(&id) {
                        let bits = self.shared[id / 32];
                        let new = (value >> (8 * i)) as u8;
                        write_priority(&mut self.priority[id], &bits, id, new, secure);
                    }
                }
            }
            0x0c00..0x0d00 => {
                let first = (offset - 0xc00) as usize / 4;
                if let Some(bits) = self.shared.get_mut(first / 2).filter(|_| first >= 2) {
                    let shift = 16 * (first % 2);
                    let writable = 0xffff << shift & bits.visible(secure);
                    bits.edge = bits.edge & !writable | gather(value) << shift & writable;
                }
            }
            0x6100..0x7fe0 => {
                let id = (offset - 0x6000) as usize / 8;
                if !self.route_visible(id, secure) {
                    return;
                }
                if let Some(route) = self.route.get_mut(id) {
                    let shift = 8 * (offset & 4);
                    *route = *route & !(0xffff_ffff << shift) | u64::from(value) << shift;
                }
            }
            _ => {}
        }
    }

    fn read_redistributor(&self, offset: u64, secure: bool) -> u32 {
        let n = (offset / Self::REDISTRIBUTOR_SIZE) as usize;
        let Some(core) = self.cores.get(n) else {
            return 0;
        };
        match offset % Self::REDISTRIBUTOR_SIZE {
            0x0004 => 0x0200_043b,
            // TYPER: the number of the core, and whether it is the last.
            0x0008 => (n as u32) << 8 | u32::from(n == CORES - 1) << 4,
            0x000c => n as u32,
            // WAKER: the children follow at once.
            0x0014 if secure => {
                if core.asleep {
                    6
                } else {
                    0
                }
            }
            0xffe8 => 0x3b,
            offset @ (0x1_0080..0x1_0400 | 0x1_0d00..0x1_0d80) if offset % 0x80 == 0 => {
                read_bits(&core.bits, (offset - 0x1_0000) / 0x80, secure)
            }
            offset @ 0x1_0400..0x1_0420 => {
                let first = (offset - 0x1_0400) as usize;
                read_priorities(&core.priority, first, |_| &core.bits, secure)
            }
            0x1_0c00 => spread(core.bits.edge & core.bits.visible(secure)),
            0x1_0c04 => spread((core.bits.edge & core.bits.visible(secure)) >> 16),
            _ => 0,
        }
    }

    fn write_redistributor(&mut self, offset: u64, width: Width, value: u32, secure: bool) {
        let n = (offset / Self::REDISTRIBUTOR_SIZE) as usize;
        let Some(core) = self.cores.get_mut(n) else {
            return;
        };
        match offset % Self::REDISTRIBUTOR_SIZE {
            0x0014 if secure => core.asleep = value & 2 != 0,
            offset @ (0x1_0080..0x1_0400 | 0x1_0d00..0x1_0d80) if offset % 0x80 == 0 => {
                write_bits(&mut core.bits, (offset - 0x1_0000) / 0x80, value, secure);
            }
            offset @ 0x1_0400..0x1_0420 => {
                for i in 0..width.bytes() as usize {
                    let id = (offset - 0x1_0400) as usize + i;
                    if let Some(priority) = core.priority.get_mut(id) {
                        let new = (value >> (8 * i)) as u8;
                        write_priority(priority, &core.bits, id, new, secure);
                    }
                }
            }
            0x1_0c04 => {
                let writable = 0xffff_0000 & core.bits.visible(secure);
                core.bits.edge = core.bits.edge & !writable | gather(value) << 16 & writable;
            }
            _ => {}
        }
    }

    pub fn reset(&mut self) {
        let inputs = std::mem::take(&mut self.inputs);
        *self = Self {
            inputs,
            ..Self::default()
        };
    }
}

fn read_bits(bits: &Bits, block: u64, secure: bool) -> u32 {
    // The groups are secure registers.
    if secure || !matches!(block, 1 | 0x1a) {
        bits.read(block) & bits.visible(secure)
    } else {
        0
    }
}

fn write_bits(bits: &mut Bits, block: u64, value: u32, secure: bool) {
    // Only secure software assigns groups.
    if secure || !matches!(block, 1 | 0x1a) {
        bits.write(block, value & bits.visible(secure));
    }
}

fn read_priorities<'a>(
    priorities: &[u8],
    first: usize,
    bits: impl Fn(usize) -> &'a Bits,
    secure: bool,
) -> u32 {
    (0..4).fold(0, |word, i| {
        let id = first + i;
        let Some(&priority) = priorities.get(id) else {
            return word;
        };
        let visible = bits(id).visible(secure) >> (id % 32) & 1 != 0;
        let priority = match (visible, secure) {
            (false, _) => 0,
            (true, true) => priority,
            (true, false) => priority << 1,
        };
        word | u32::from(priority) << (8 * i)
    })
}

fn write_priority(priority: &mut u8, bits: &Bits, id: usize, new: u8, secure: bool) {
    if bits.visible(secure) >> (id % 32) & 1 != 0 {
        *priority = stored_priority(new, secure);
    }
}

/// The priority that a write of `value` leaves. Those of non-secure software
/// fill the lower half. Of the result, five bits exist, so it loses one more
/// than secure software does, which is how Linux finds out where it runs.
fn stored_priority(value: u8, secure: bool) -> u8 {
    const IMPLEMENTED: u8 = 0xf8;
    let physical = if secure { value } else { 0x80 | value >> 1 };
    physical & IMPLEMENTED
}

/// Bit `i` moves to bit `2 * i + 1`, where `ICFGR` has the trigger mode.
fn spread(edges: u32) -> u32 {
    (0..16).fold(0, |word, i| word | (edges >> i & 1) << (2 * i + 1))
}

fn gather(config: u32) -> u32 {
    (0..16).fold(0, |word, i| word | (config >> (2 * i + 1) & 1) << i)
}
