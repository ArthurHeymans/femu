//! The data fabric (DF): who gets which buses, I/O ports, MMIO and DRAM.
//!
//! Each node is a PCI device from `00:18` on. The PSP's boot loader leaves its
//! maps programmed, and firmware may change them, so its registers are the only
//! place that has them. [`DataFabric`] knows how each generation encodes them.

use std::collections::BTreeMap;
use std::marker::PhantomData;
use std::ops::RangeInclusive;

use femu_bus::{Device, Width};
use femu_pci::{Identity, PcieFunction};
use tock_registers::fields::FieldValue;
use tock_registers::{LocalRegisterCopy, RegisterLongName};

use crate::dram::Dram;
use crate::fabric::{DfNode, DfRoute};

/// How a fabric lays out its registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DfGen {
    /// Zeppelin and Raven.
    Df2,
    /// The I/O dies of Zen 2 and Zen 3, and Renoir.
    Df3,
}

/// A component of the fabric, which a map leads to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct FabricId(pub u16);

/// A root bridge and the buses behind it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct RootBridge {
    pub buses: RangeInclusive<u8>,
    pub id: FabricId,
}

/// A 32-bit register in one of the fabric's functions.
pub(crate) struct DfReg<R: RegisterLongName = ()> {
    func: u8,
    offset: u16,
    fields: PhantomData<R>,
}

impl<R: RegisterLongName> DfReg<R> {
    const fn new(func: u8, offset: u16) -> Self {
        assert!(func < 8 && offset < 0x1000 && offset.is_multiple_of(4));
        Self {
            func,
            offset,
            fields: PhantomData,
        }
    }

    /// The same register of map `slot`, if they are `stride` bytes apart.
    const fn of(self, slot: usize, stride: u16) -> Self {
        Self::new(self.func, self.offset + slot as u16 * stride)
    }
}

/// The value of a register without fields.
pub(crate) fn word(value: u32) -> FieldValue<u32, ()> {
    FieldValue::<u32, ()>::new(u32::MAX, 0, value)
}

tock_registers::register_bitfields![u32,
    Ficaa [
        ONE_INSTANCE OFFSET(0) NUMBITS(1) [],
        REGISTER_DF2 OFFSET(2) NUMBITS(9) [],
        FUNCTION OFFSET(11) NUMBITS(3) [],
        INSTANCE OFFSET(16) NUMBITS(8) []
    ]
];

/// The registers of DF2 and DF3. Destinations have two bits less on DF2.
pub(crate) mod v2 {
    use super::DfReg;

    tock_registers::register_bitfields![u32,
        pub BusMap [
            ENABLE OFFSET(0) NUMBITS(2) [ReadWrite = 3],
            DESTINATION OFFSET(4) NUMBITS(10) [],
            FIRST OFFSET(16) NUMBITS(8) [],
            LAST OFFSET(24) NUMBITS(8) []
        ],
        /// In units of 4 KiB, as the limit.
        pub PortBase [
            ENABLE OFFSET(0) NUMBITS(2) [ReadWrite = 3],
            FIRST OFFSET(12) NUMBITS(13) []
        ],
        pub PortLimit [
            DESTINATION OFFSET(0) NUMBITS(10) [],
            LAST OFFSET(12) NUMBITS(13) []
        ],
        pub DramHole [
            VALID OFFSET(0) NUMBITS(1) [],
            BASE OFFSET(24) NUMBITS(8) []
        ],
        /// In units of 256 MiB, as the limit.
        pub DramBase [
            VALID OFFSET(0) NUMBITS(1) [],
            /// The DRAM goes on behind the hole.
            HOLE OFFSET(1) NUMBITS(1) [],
            FIRST OFFSET(12) NUMBITS(20) []
        ],
        pub DramLimit [
            DESTINATION OFFSET(0) NUMBITS(10) [],
            LAST OFFSET(12) NUMBITS(20) []
        ],
        pub MmioControl [
            ENABLE OFFSET(0) NUMBITS(2) [ReadWrite = 3],
            DESTINATION OFFSET(4) NUMBITS(10) []
        ],
        /// Address bits 55:48, on DF3.
        pub MmioExtension [
            FIRST OFFSET(0) NUMBITS(8) [],
            LAST OFFSET(16) NUMBITS(8) []
        ],
        pub SystemCfg2 [
            DIES_PRESENT OFFSET(0) NUMBITS(4) [],
            OTHER_SOCKET OFFSET(5) NUMBITS(1) []
        ],
        pub SystemCfg3 [
            DIES_PRESENT OFFSET(0) NUMBITS(8) [],
            OTHER_SOCKET OFFSET(27) NUMBITS(1) []
        ],
        pub Components [
            DIES OFFSET(0) NUMBITS(8) [],
            ROOT_BRIDGES OFFSET(16) NUMBITS(8) []
        ],
        pub CcdEnable [
            CCDS OFFSET(8) NUMBITS(8) []
        ]
    ];

    pub(super) const FICAA: u64 = 0x5c;
    pub(super) const FICAD: u64 = 0x98;

    /// How many instances a node has.
    pub const INSTANCES: DfReg = DfReg::new(0, 0x40);
    /// The first bus of a node, or of the root bridge that is asked.
    pub const FIRST_BUS: DfReg = DfReg::new(0, 0x84);
    pub(super) const BUS_MAP: DfReg<BusMap::Register> = DfReg::new(0, 0xa0);
    pub(super) const PORT_BASE: DfReg<PortBase::Register> = DfReg::new(0, 0xc0);
    pub(super) const PORT_LIMIT: DfReg<PortLimit::Register> = DfReg::new(0, 0xc4);
    pub(super) const DRAM_HOLE: DfReg<DramHole::Register> = DfReg::new(0, 0x104);
    pub(super) const DRAM_BASE: DfReg<DramBase::Register> = DfReg::new(0, 0x110);
    pub(super) const DRAM_LIMIT: DfReg<DramLimit::Register> = DfReg::new(0, 0x114);
    /// Address bits 47:16, as of the limit.
    pub(super) const MMIO_BASE: DfReg = DfReg::new(0, 0x200);
    pub(super) const MMIO_LIMIT: DfReg = DfReg::new(0, 0x204);
    pub(super) const MMIO_CONTROL: DfReg<MmioControl::Register> = DfReg::new(0, 0x208);
    pub(super) const MMIO_EXTENSION: DfReg<MmioExtension::Register> = DfReg::new(0, 0x20c);
    pub const SYSTEM_CFG_DF2: DfReg<SystemCfg2::Register> = DfReg::new(1, 0x200);
    pub const SYSTEM_CFG_DF3: DfReg<SystemCfg3::Register> = DfReg::new(1, 0x200);
    pub const COMPONENTS: DfReg<Components::Register> = DfReg::new(1, 0x204);
    /// The cores a part has, eight bits per CCD.
    pub const CORE_ENABLE: DfReg = DfReg::new(1, 0x300);
    /// The CCDs a part has.
    pub const CCD_ENABLE: DfReg<CcdEnable::Register> = DfReg::new(1, 0x330);
}

/// What an access through FICAD is for.
#[derive(Clone, Copy)]
struct Target {
    /// All of them without one.
    instance: Option<u8>,
    func: u8,
    register: u16,
}

/// One node of the data fabric.
pub struct DataFabric {
    generation: DfGen,
    /// What the instances have in common.
    funcs: [PcieFunction; 8],
    /// `(instance, function, register)` with a value of their own.
    own: BTreeMap<(u8, u8, u16), u32>,
    ficaa: u32,
}

impl DataFabric {
    const BUS_MAPS: usize = 8;
    const PORT_MAPS: usize = 8;
    const MMIO_MAPS: usize = 16;

    /// A node that maps nothing. Its function 0 has the PCI device ID `device`.
    pub(crate) fn new(generation: DfGen, device: u16) -> Self {
        let funcs = std::array::from_fn(|f| {
            let header = if f == 0 { 0x80 } else { 0x00 };
            let id = Identity::amd(device + f as u16, 0x00, 0x06_00_00, header);
            PcieFunction::new(id)
        });
        Self {
            generation,
            funcs,
            own: BTreeMap::new(),
            ficaa: 0,
        }
    }

    /// Writes `value` to a register of all instances, and 0 to its other fields.
    pub(crate) fn set<R: RegisterLongName>(&mut self, reg: DfReg<R>, value: FieldValue<u32, R>) {
        let func = &mut self.funcs[usize::from(reg.func)];
        func.write(reg.offset.into(), Width::B4, value.value.into());
    }

    /// Gives one instance a value of its own.
    pub(crate) fn set_instance<R: RegisterLongName>(
        &mut self,
        instance: u8,
        reg: DfReg<R>,
        value: FieldValue<u32, R>,
    ) {
        let key = (instance, reg.func, reg.offset);
        self.own.insert(key, value.value);
    }

    fn get<R: RegisterLongName>(&mut self, reg: DfReg<R>) -> LocalRegisterCopy<u32, R> {
        let func = &mut self.funcs[usize::from(reg.func)];
        LocalRegisterCopy::new(func.read(reg.offset.into(), Width::B4) as u32)
    }

    /// The destination in the field of a map.
    fn destination(&self, field: u32) -> FabricId {
        let bits = match self.generation {
            DfGen::Df2 => 8,
            DfGen::Df3 => 10,
        };
        FabricId((field & ((1 << bits) - 1)) as u16)
    }

    /// The field of a map that leads to `id`.
    fn destination_field(&self, id: FabricId) -> u32 {
        let field = id.0.into();
        assert_eq!(self.destination(field), id, "{:?}", self.generation);
        field
    }

    /// Maps the buses of all root bridges.
    pub(crate) fn map_buses(&mut self, bridges: &[RootBridge]) {
        assert!(bridges.len() <= Self::BUS_MAPS);
        for (slot, RootBridge { buses, id }) in bridges.iter().enumerate() {
            let to = self.destination_field(*id);
            self.set(
                v2::BUS_MAP.of(slot, 4),
                v2::BusMap::ENABLE::ReadWrite
                    + v2::BusMap::DESTINATION.val(to)
                    + v2::BusMap::FIRST.val((*buses.start()).into())
                    + v2::BusMap::LAST.val((*buses.end()).into()),
            );
        }
    }

    /// Maps I/O ports, in units of 4 KiB.
    pub(crate) fn map_ports(&mut self, maps: &[(RangeInclusive<u16>, FabricId)]) {
        assert!(maps.len() <= Self::PORT_MAPS);
        for (slot, (ports, to)) in maps.iter().enumerate() {
            let (first, last) = (ports.start() >> 12, ports.end() >> 12);
            let to = self.destination_field(*to);
            self.set(
                v2::PORT_BASE.of(slot, 8),
                v2::PortBase::ENABLE::ReadWrite + v2::PortBase::FIRST.val(first.into()),
            );
            self.set(
                v2::PORT_LIMIT.of(slot, 8),
                v2::PortLimit::DESTINATION.val(to) + v2::PortLimit::LAST.val(last.into()),
            );
        }
    }

    /// Maps MMIO below 4 GiB, in units of 64 KiB.
    pub(crate) fn map_mmio(&mut self, maps: &[(RangeInclusive<u32>, FabricId)]) {
        assert!(maps.len() <= Self::MMIO_MAPS);
        for (slot, (addresses, to)) in maps.iter().enumerate() {
            let to = self.destination_field(*to);
            self.set(v2::MMIO_BASE.of(slot, 16), word(addresses.start() >> 16));
            self.set(v2::MMIO_LIMIT.of(slot, 16), word(addresses.end() >> 16));
            self.set(
                v2::MMIO_CONTROL.of(slot, 16),
                v2::MmioControl::ENABLE::ReadWrite + v2::MmioControl::DESTINATION.val(to),
            );
        }
    }

    /// Maps all of `dram`.
    pub(crate) fn map_dram(&mut self, dram: Dram) {
        self.set(
            v2::DRAM_HOLE,
            v2::DramHole::VALID::SET + v2::DramHole::BASE.val((dram.tom() >> 24) as u32),
        );
        self.set(
            v2::DRAM_BASE,
            v2::DramBase::VALID::SET + v2::DramBase::HOLE::SET,
        );
        let last = (dram.top() - 1) >> 28;
        self.set(v2::DRAM_LIMIT, v2::DramLimit::LAST.val(last as u32));
    }

    /// The root bridge with `bus`: the first map that has it.
    fn root_bridge(&mut self, bus: u8) -> Option<RootBridge> {
        (0..Self::BUS_MAPS).find_map(|slot| {
            let map = self.get(v2::BUS_MAP.of(slot, 4));
            let first = map.read(v2::BusMap::FIRST) as u8;
            let buses = first..=map.read(v2::BusMap::LAST) as u8;
            let id = self.destination(map.read(v2::BusMap::DESTINATION));
            // Reads and writes have to be enabled, where MMIO needs only one.
            (map.matches_all(v2::BusMap::ENABLE::ReadWrite) && buses.contains(&bus))
                .then_some(RootBridge { buses, id })
        })
    }

    /// Where the first MMIO map with `addr` leads.
    fn mmio(&mut self, addr: u64) -> Option<FabricId> {
        (0..Self::MMIO_MAPS).find_map(|slot| {
            let control = self.get(v2::MMIO_CONTROL.of(slot, 16));
            if control.read(v2::MmioControl::ENABLE) == 0 {
                return None;
            }
            let mut first = u64::from(self.get(v2::MMIO_BASE.of(slot, 16)).get()) << 16;
            let mut last = u64::from(self.get(v2::MMIO_LIMIT.of(slot, 16)).get()) << 16 | 0xffff;
            if self.generation == DfGen::Df3 {
                let high = self.get(v2::MMIO_EXTENSION.of(slot, 16));
                first |= u64::from(high.read(v2::MmioExtension::FIRST)) << 48;
                last |= u64::from(high.read(v2::MmioExtension::LAST)) << 48;
            }
            let to = self.destination(control.read(v2::MmioControl::DESTINATION));
            (first..=last).contains(&addr).then_some(to)
        })
    }

    /// What the FICAD at `offset` of function 4 accesses, if it is one.
    fn target(&self, func: u8, offset: u64) -> Option<Target> {
        let ficaa = LocalRegisterCopy::<u32, Ficaa::Register>::new(self.ficaa);
        (func == 4 && offset & !3 == v2::FICAD).then(|| Target {
            instance: ficaa
                .is_set(Ficaa::ONE_INSTANCE)
                .then_some(ficaa.read(Ficaa::INSTANCE) as u8),
            func: ficaa.read(Ficaa::FUNCTION) as u8,
            register: (ficaa.read(Ficaa::REGISTER_DF2) << 2) as u16,
        })
    }

    /// The register as `target` has it.
    fn target_word(&mut self, target: Target) -> u32 {
        let Target { func, register, .. } = target;
        let own = target
            .instance
            .and_then(|instance| self.own.get(&(instance, func, register)).copied());
        own.unwrap_or_else(|| self.get(DfReg::<()>::new(func, register)).get())
    }

    /// Reads a register as the processors do.
    pub(crate) fn read(&mut self, func: u8, offset: u64, width: Width) -> u64 {
        let word = if let Some(target) = self.target(func, offset) {
            self.target_word(target)
        } else if func == 4 && offset & !3 == v2::FICAA {
            self.ficaa
        } else {
            return self.funcs[usize::from(func)].read(offset, width);
        };
        (u64::from(word) >> ((offset & 3) * 8)) & width.mask()
    }

    /// Writes a register as the processors do.
    pub(crate) fn write(&mut self, func: u8, offset: u64, width: Width, value: u64) {
        let shift = (offset & 3) * 8;
        let merge = |old: u32| {
            let mask = width.mask() << shift;
            (u64::from(old) & !mask | (value << shift) & mask) as u32
        };
        if let Some(target) = self.target(func, offset) {
            let new = merge(self.target_word(target));
            let Target { func, register, .. } = target;
            match target.instance {
                Some(instance) => {
                    self.own.insert((instance, func, register), new);
                }
                None => self.set(DfReg::new(func, register), word(new)),
            }
        } else if func == 4 && offset & !3 == v2::FICAA {
            self.ficaa = merge(self.ficaa);
        } else {
            self.funcs[usize::from(func)].write(offset, width, value);
        }
    }

    fn name(&self, func: u8, offset: u64) -> String {
        match self.target(func, offset) {
            Some(Target {
                instance,
                func,
                register,
            }) => match instance {
                Some(instance) => format!("df_f{func}[{register:#x}] of {instance:#x}"),
                None => format!("df_f{func}[{register:#x}] of all"),
            },
            None => format!("df_f{func}[{offset:#x}]"),
        }
    }
}

impl DfNode for DataFabric {
    fn read_func(&mut self, func: u8, offset: u64, width: Width) -> u64 {
        self.read(func, offset, width)
    }

    fn write_func(&mut self, func: u8, offset: u64, width: Width, value: u64) {
        self.write(func, offset, width, value);
    }

    fn func_name(&self, func: u8, offset: u64) -> Option<String> {
        Some(self.name(func, offset))
    }

    fn route_cfg(&mut self, seg: u16, bus: u8) -> DfRoute<(u16, u8)> {
        match self.root_bridge(bus).filter(|_| seg == 0) {
            Some(bridge) => DfRoute::Target((bridge.id.0, *bridge.buses.start())),
            None => DfRoute::MasterAbort,
        }
    }

    fn route_mmio(&mut self, addr: u64) -> DfRoute<u16> {
        self.mmio(addr)
            .map_or(DfRoute::MasterAbort, |to| DfRoute::Target(to.0))
    }
}
