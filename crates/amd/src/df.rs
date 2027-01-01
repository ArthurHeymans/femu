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

/// The registers of a function, in bytes.
const FUNCTION_LEN: u64 = 0x1000;

/// How a fabric lays out its registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DfGen {
    /// Zeppelin and Raven.
    Df2,
    /// The I/O dies of Zen 2 and Zen 3, and Renoir.
    Df3,
    /// Phoenix, Genoa and Siena.
    Df4,
    /// DF4.5, of Turin and Venice: DF4 with twice the maps.
    Df45,
}

/// A component of the fabric, which a map leads to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct FabricId(pub u16);

/// A root bridge and the buses behind it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct RootBridge {
    /// The PCI segment. 0 before DF4.
    pub segment: u16,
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
    pub const fn new(func: u8, offset: u16) -> Self {
        assert!(func < 8 && (offset as u64) < FUNCTION_LEN && offset.is_multiple_of(4));
        Self {
            func,
            offset,
            fields: PhantomData,
        }
    }

    /// The same register of map `slot`, if they are `stride` bytes apart.
    pub const fn of(self, slot: usize, stride: u16) -> Self {
        Self::new(self.func, self.offset + slot as u16 * stride)
    }
}

/// The value of a register without fields.
pub(crate) fn word(value: u32) -> FieldValue<u32, ()> {
    FieldValue::<u32, ()>::new(u32::MAX, 0, value)
}

tock_registers::register_bitfields![u32,
    /// Only the place of the register differs between generations.
    Ficaa [
        ONE_INSTANCE OFFSET(0) NUMBITS(1) [],
        REGISTER_DF2 OFFSET(2) NUMBITS(9) [],
        REGISTER_DF4 OFFSET(1) NUMBITS(10) [],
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
    pub const DRAM_HOLE: DfReg<DramHole::Register> = DfReg::new(0, 0x104);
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

/// The registers of DF4.
pub(crate) mod v4 {
    use super::DfReg;

    tock_registers::register_bitfields![u32,
        pub BusBase [
            ENABLE OFFSET(0) NUMBITS(2) [ReadWrite = 3],
            /// The vendor firmware of Turin sets bit 15, which is not of it.
            SEGMENT OFFSET(8) NUMBITS(7) [],
            FIRST OFFSET(16) NUMBITS(8) []
        ],
        pub BusLimit [
            DESTINATION OFFSET(0) NUMBITS(12) [],
            LAST OFFSET(16) NUMBITS(8) []
        ],
        /// In units of 4 KiB, as the limit.
        pub PortBase [
            ENABLE OFFSET(0) NUMBITS(2) [ReadWrite = 3],
            /// Set where the legacy ports are.
            ISA OFFSET(5) NUMBITS(1) [],
            FIRST OFFSET(16) NUMBITS(13) []
        ],
        pub PortLimit [
            DESTINATION OFFSET(0) NUMBITS(12) [],
            LAST OFFSET(16) NUMBITS(13) []
        ],
        pub MmioControl [
            ENABLE OFFSET(0) NUMBITS(2) [ReadWrite = 3],
            DESTINATION OFFSET(16) NUMBITS(12) []
        ],
        pub DramControl [
            VALID OFFSET(0) NUMBITS(1) [],
            /// The DRAM goes on behind the hole.
            HOLE OFFSET(1) NUMBITS(1) [],
            DESTINATION OFFSET(16) NUMBITS(12) []
        ],
        pub InstanceId [
            INSTANCE OFFSET(0) NUMBITS(8) [],
            FABRIC_ID OFFSET(8) NUMBITS(12) []
        ],
        pub SystemCfg [
            OTHER_SOCKET OFFSET(8) NUMBITS(1) []
        ],
        pub Components [
            SOCKETS OFFSET(0) NUMBITS(8) [],
            ROOT_BRIDGES OFFSET(8) NUMBITS(8) []
        ]
    ];

    /// Four pairs, of which firmware uses any.
    pub(super) const FICAA: u64 = 0x80;
    pub(super) const FICAD: u64 = 0xa0;

    /// How many instances a node has.
    pub const INSTANCES: DfReg = DfReg::new(0, 0x40);
    /// Whether an instance is there, among others.
    pub const INSTANCE_INFO: DfReg = DfReg::new(0, 0x44);
    pub const INSTANCE_ID: DfReg<InstanceId::Register> = DfReg::new(0, 0x50);
    /// The fabric's watchdogs, among others. A processor's has to be shorter.
    pub const GLOBAL_CTRL: DfReg = DfReg::new(3, 0x44);
    pub(super) const BUS_BASE: DfReg<BusBase::Register> = DfReg::new(0, 0xc80);
    pub(super) const BUS_LIMIT: DfReg<BusLimit::Register> = DfReg::new(0, 0xc84);
    pub(super) const PORT_BASE: DfReg<PortBase::Register> = DfReg::new(0, 0xd00);
    pub(super) const PORT_LIMIT: DfReg<PortLimit::Register> = DfReg::new(0, 0xd04);
    /// Address bits 47:16, as of the limit.
    pub(super) const MMIO_BASE: DfReg = DfReg::new(0, 0xd80);
    pub(super) const MMIO_LIMIT: DfReg = DfReg::new(0, 0xd84);
    pub(super) const MMIO_CONTROL: DfReg<MmioControl::Register> = DfReg::new(0, 0xd88);
    pub(super) const MMIO_EXTENSION: DfReg<super::v2::MmioExtension::Register> =
        DfReg::new(0, 0xd8c);
    pub const CCD_ENABLE: DfReg = DfReg::new(1, 0x104);
    pub const CORE_ENABLE: DfReg = DfReg::new(1, 0x140);
    pub const SYSTEM_CFG: DfReg<SystemCfg::Register> = DfReg::new(4, 0x180);
    pub const COMPONENTS: DfReg<Components::Register> = DfReg::new(4, 0x184);
    pub const SOCKET_ID: DfReg = DfReg::new(4, 0x1a8);
    pub const DRAM_HOLE: DfReg<super::v2::DramHole::Register> = DfReg::new(7, 0x104);
    /// DRAM rules of single instances on Turin, 16 bytes apart. The base and
    /// the limit count in 256 MiB.
    pub const LOCAL_DRAM_BASE: DfReg = DfReg::new(7, 0x200);
    pub const LOCAL_DRAM_LIMIT: DfReg = DfReg::new(7, 0x204);
    pub const LOCAL_DRAM_CONTROL: DfReg<DramControl::Register> = DfReg::new(7, 0x208);
    pub(super) const DRAM_BASE: DfReg = DfReg::new(7, 0xe00);
    pub(super) const DRAM_LIMIT: DfReg = DfReg::new(7, 0xe04);
    pub(super) const DRAM_CONTROL: DfReg<DramControl::Register> = DfReg::new(7, 0xe08);
}

/// A way to the registers of single instances.
enum Window {
    /// The FICAA of a pair.
    Address(usize),
    /// Its FICAD.
    Data(Target),
}

/// What FICAA names.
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
    /// One on DF2 and DF3.
    ficaa: [u32; 4],
}

impl DataFabric {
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
            ficaa: [0; 4],
        }
    }

    /// Writes `value` to a register of all instances, and 0 to its other fields.
    pub(crate) fn set<R: RegisterLongName>(&mut self, reg: DfReg<R>, value: FieldValue<u32, R>) {
        self.own
            .retain(|&(_, func, offset), _| (func, offset) != (reg.func, reg.offset));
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

    fn bus_maps(&self) -> usize {
        match self.generation {
            DfGen::Df2 | DfGen::Df3 | DfGen::Df4 => 8,
            DfGen::Df45 => 16,
        }
    }

    fn mmio_maps(&self) -> usize {
        match self.generation {
            DfGen::Df2 | DfGen::Df3 | DfGen::Df4 => 16,
            DfGen::Df45 => 32,
        }
    }

    /// The destination in the field of a map.
    fn destination(&self, field: u32) -> FabricId {
        let bits = match self.generation {
            DfGen::Df2 => 8,
            DfGen::Df3 => 10,
            DfGen::Df4 | DfGen::Df45 => 12,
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
        assert!(bridges.len() <= self.bus_maps());
        for (slot, bridge) in bridges.iter().enumerate() {
            let (first, last) = (*bridge.buses.start(), *bridge.buses.end());
            let to = self.destination_field(bridge.id);
            // Seven bits on DF4, and none before.
            let segments = match self.generation {
                DfGen::Df2 | DfGen::Df3 => 1,
                _ => 128,
            };
            assert!(bridge.segment < segments);
            match self.generation {
                DfGen::Df2 | DfGen::Df3 => self.set(
                    v2::BUS_MAP.of(slot, 4),
                    v2::BusMap::ENABLE::ReadWrite
                        + v2::BusMap::DESTINATION.val(to)
                        + v2::BusMap::FIRST.val(first.into())
                        + v2::BusMap::LAST.val(last.into()),
                ),
                DfGen::Df4 | DfGen::Df45 => {
                    self.set(
                        v4::BUS_BASE.of(slot, 8),
                        v4::BusBase::ENABLE::ReadWrite
                            + v4::BusBase::SEGMENT.val(bridge.segment.into())
                            + v4::BusBase::FIRST.val(first.into()),
                    );
                    self.set(
                        v4::BUS_LIMIT.of(slot, 8),
                        v4::BusLimit::DESTINATION.val(to) + v4::BusLimit::LAST.val(last.into()),
                    );
                }
            }
        }
    }

    /// Maps I/O ports, in units of 4 KiB.
    pub(crate) fn map_ports(&mut self, maps: &[(RangeInclusive<u16>, FabricId)]) {
        assert!(maps.len() <= 8);
        for (slot, (ports, to)) in maps.iter().enumerate() {
            let (first, last) = (ports.start() >> 12, ports.end() >> 12);
            let (first, last, to) = (first.into(), last.into(), self.destination_field(*to));
            match self.generation {
                DfGen::Df2 | DfGen::Df3 => {
                    self.set(
                        v2::PORT_BASE.of(slot, 8),
                        v2::PortBase::ENABLE::ReadWrite + v2::PortBase::FIRST.val(first),
                    );
                    self.set(
                        v2::PORT_LIMIT.of(slot, 8),
                        v2::PortLimit::DESTINATION.val(to) + v2::PortLimit::LAST.val(last),
                    );
                }
                DfGen::Df4 | DfGen::Df45 => {
                    self.set(
                        v4::PORT_BASE.of(slot, 8),
                        v4::PortBase::ENABLE::ReadWrite
                            + v4::PortBase::ISA.val((first == 0).into())
                            + v4::PortBase::FIRST.val(first),
                    );
                    self.set(
                        v4::PORT_LIMIT.of(slot, 8),
                        v4::PortLimit::DESTINATION.val(to) + v4::PortLimit::LAST.val(last),
                    );
                }
            }
        }
    }

    /// The base and the limit of MMIO map `slot`.
    fn mmio_range(&self, slot: usize) -> (DfReg, DfReg) {
        match self.generation {
            DfGen::Df2 | DfGen::Df3 => (v2::MMIO_BASE.of(slot, 16), v2::MMIO_LIMIT.of(slot, 16)),
            DfGen::Df4 | DfGen::Df45 => (v4::MMIO_BASE.of(slot, 16), v4::MMIO_LIMIT.of(slot, 16)),
        }
    }

    /// Maps MMIO below 4 GiB, in units of 64 KiB.
    pub(crate) fn map_mmio(&mut self, maps: &[(RangeInclusive<u32>, FabricId)]) {
        assert!(maps.len() <= self.mmio_maps());
        for (slot, (addresses, to)) in maps.iter().enumerate() {
            let (base, limit) = self.mmio_range(slot);
            self.set(base, word(addresses.start() >> 16));
            self.set(limit, word(addresses.end() >> 16));
            let to = self.destination_field(*to);
            match self.generation {
                DfGen::Df2 | DfGen::Df3 => self.set(
                    v2::MMIO_CONTROL.of(slot, 16),
                    v2::MmioControl::ENABLE::ReadWrite + v2::MmioControl::DESTINATION.val(to),
                ),
                DfGen::Df4 | DfGen::Df45 => self.set(
                    v4::MMIO_CONTROL.of(slot, 16),
                    v4::MmioControl::ENABLE::ReadWrite + v4::MmioControl::DESTINATION.val(to),
                ),
            }
        }
    }

    /// Maps all of `dram`.
    pub(crate) fn map_dram(&mut self, dram: Dram) {
        let hole = v2::DramHole::VALID::SET + v2::DramHole::BASE.val((dram.tom() >> 24) as u32);
        match self.generation {
            DfGen::Df2 | DfGen::Df3 => {
                self.set(v2::DRAM_HOLE, hole);
                self.set(
                    v2::DRAM_BASE,
                    v2::DramBase::VALID::SET + v2::DramBase::HOLE::SET,
                );
                self.set(v2::DRAM_LIMIT, v2::DramLimit::LAST.val(dram.df_limit()));
            }
            DfGen::Df4 | DfGen::Df45 => {
                self.set(v4::DRAM_HOLE, hole);
                self.set(v4::DRAM_BASE, word(0));
                self.set(v4::DRAM_LIMIT, word(dram.df_limit()));
                self.set(
                    v4::DRAM_CONTROL,
                    v4::DramControl::VALID::SET + v4::DramControl::HOLE::SET,
                );
            }
        }
    }

    /// The root bridge of bus map `slot`. Reads and writes have to be enabled,
    /// where MMIO needs only one.
    fn bus_map(&mut self, slot: usize) -> Option<RootBridge> {
        let (enabled, segment, first, last, to) = match self.generation {
            DfGen::Df2 | DfGen::Df3 => {
                let map = self.get(v2::BUS_MAP.of(slot, 4));
                (
                    map.matches_all(v2::BusMap::ENABLE::ReadWrite),
                    0,
                    map.read(v2::BusMap::FIRST),
                    map.read(v2::BusMap::LAST),
                    map.read(v2::BusMap::DESTINATION),
                )
            }
            DfGen::Df4 | DfGen::Df45 => {
                let base = self.get(v4::BUS_BASE.of(slot, 8));
                let limit = self.get(v4::BUS_LIMIT.of(slot, 8));
                (
                    base.matches_all(v4::BusBase::ENABLE::ReadWrite),
                    base.read(v4::BusBase::SEGMENT),
                    base.read(v4::BusBase::FIRST),
                    limit.read(v4::BusLimit::LAST),
                    limit.read(v4::BusLimit::DESTINATION),
                )
            }
        };
        enabled.then(|| RootBridge {
            segment: segment as u16,
            buses: first as u8..=last as u8,
            id: self.destination(to),
        })
    }

    /// The addresses of MMIO map `slot`, and where it leads.
    fn mmio_map(&mut self, slot: usize) -> Option<(RangeInclusive<u64>, FabricId)> {
        let (enable, to) = match self.generation {
            DfGen::Df2 | DfGen::Df3 => {
                let control = self.get(v2::MMIO_CONTROL.of(slot, 16));
                (
                    control.read(v2::MmioControl::ENABLE),
                    control.read(v2::MmioControl::DESTINATION),
                )
            }
            DfGen::Df4 | DfGen::Df45 => {
                let control = self.get(v4::MMIO_CONTROL.of(slot, 16));
                (
                    control.read(v4::MmioControl::ENABLE),
                    control.read(v4::MmioControl::DESTINATION),
                )
            }
        };
        if enable == 0 {
            return None;
        }
        // Address bits 55:48.
        let extension = match self.generation {
            DfGen::Df2 => LocalRegisterCopy::new(0),
            DfGen::Df3 => self.get(v2::MMIO_EXTENSION.of(slot, 16)),
            DfGen::Df4 | DfGen::Df45 => self.get(v4::MMIO_EXTENSION.of(slot, 16)),
        };
        let (base, limit) = self.mmio_range(slot);
        let first = u64::from(self.get(base).get()) << 16
            | u64::from(extension.read(v2::MmioExtension::FIRST)) << 48;
        let last = u64::from(self.get(limit).get()) << 16
            | 0xffff
            | u64::from(extension.read(v2::MmioExtension::LAST)) << 48;
        Some((first..=last, self.destination(to)))
    }

    /// The root bridge with `bus`, by the first map that has it.
    pub(crate) fn root_bridge(&mut self, segment: u16, bus: u8) -> Option<RootBridge> {
        (0..self.bus_maps())
            .filter_map(|slot| self.bus_map(slot))
            .find(|bridge| bridge.segment == segment && bridge.buses.contains(&bus))
    }

    /// Where the first MMIO map with `addr` leads.
    pub(crate) fn mmio(&mut self, addr: u64) -> Option<FabricId> {
        (0..self.mmio_maps())
            .filter_map(|slot| self.mmio_map(slot))
            .find(|(addresses, _)| addresses.contains(&addr))
            .map(|(_, to)| to)
    }

    /// The register at `offset` of `func`, if it is not a plain one.
    fn window(&self, func: u8, offset: u64) -> Option<Window> {
        let (address, data, pairs) = match self.generation {
            DfGen::Df2 | DfGen::Df3 => (v2::FICAA, v2::FICAD, 1),
            DfGen::Df4 | DfGen::Df45 => (v4::FICAA, v4::FICAD, 4),
        };
        let offset = offset & !3;
        (0..pairs).filter(|_| func == 4).find_map(|pair| {
            if offset == address + pair as u64 * 4 {
                Some(Window::Address(pair))
            } else if offset == data + pair as u64 * 8 {
                Some(Window::Data(self.target(self.ficaa[pair])))
            } else {
                None
            }
        })
    }

    /// What `ficaa` names.
    fn target(&self, ficaa: u32) -> Target {
        let ficaa = LocalRegisterCopy::<u32, Ficaa::Register>::new(ficaa);
        let register = ficaa.read(match self.generation {
            DfGen::Df2 | DfGen::Df3 => Ficaa::REGISTER_DF2,
            DfGen::Df4 | DfGen::Df45 => Ficaa::REGISTER_DF4,
        });
        Target {
            instance: ficaa
                .is_set(Ficaa::ONE_INSTANCE)
                .then_some(ficaa.read(Ficaa::INSTANCE) as u8),
            func: ficaa.read(Ficaa::FUNCTION) as u8,
            register: (register << 2) as u16,
        }
    }

    /// The register as `target` has it.
    fn target_word(&mut self, target: Target) -> u32 {
        let Target { func, register, .. } = target;
        let own = target
            .instance
            .and_then(|instance| self.own.get(&(instance, func, register)).copied());
        own.unwrap_or_else(|| self.get(DfReg::<()>::new(func, register)).get())
    }

    /// Reads registers as the processors do.
    pub(crate) fn read(&mut self, func: u8, offset: u64, width: Width) -> u64 {
        let lane = offset & 3;
        if lane + width as u64 > 4 {
            return (offset..FUNCTION_LEN.min(offset + width as u64))
                .rev()
                .fold(0, |value, at| value << 8 | self.read(func, at, Width::B1));
        }
        let word = match self.window(func, offset) {
            Some(Window::Address(pair)) => self.ficaa[pair],
            Some(Window::Data(target)) => self.target_word(target),
            None => return self.funcs[usize::from(func)].read(offset, width),
        };
        (u64::from(word) >> (lane * 8)) & width.mask()
    }

    /// Writes registers as the processors do.
    pub(crate) fn write(&mut self, func: u8, offset: u64, width: Width, value: u64) {
        let lane = offset & 3;
        if lane + width as u64 > 4 {
            for at in offset..FUNCTION_LEN.min(offset + width as u64) {
                self.write(func, at, Width::B1, value >> ((at - offset) * 8));
            }
            return;
        }
        let mask = (width.mask() << (lane * 8)) as u32;
        let merge = |old: u32, new: u32| old & !mask | new & mask;
        let new = (value << (lane * 8)) as u32;
        let (func, register) = match self.window(func, offset) {
            Some(Window::Address(pair)) => {
                self.ficaa[pair] = merge(self.ficaa[pair], new);
                return;
            }
            Some(Window::Data(target)) => {
                if let Some(instance) = target.instance {
                    let word = merge(self.target_word(target), new);
                    self.own
                        .insert((instance, target.func, target.register), word);
                    return;
                }
                (target.func, target.register)
            }
            None => (func, (offset - lane) as u16),
        };
        self.funcs[usize::from(func)].write(
            u64::from(register) + lane,
            width,
            value & width.mask(),
        );
        // What the register made of it, as it need not take all bits.
        let new = self.get(DfReg::<()>::new(func, register)).get();
        for (&(_, own_func, own_register), own) in &mut self.own {
            if (own_func, own_register) == (func, register) {
                *own = merge(*own, new);
            }
        }
    }

    /// Name of a register for the trace.
    pub(crate) fn name(&self, func: u8, offset: u64) -> String {
        let Some(Window::Data(target)) = self.window(func, offset) else {
            return format!("df_f{func}[{offset:#x}]");
        };
        let of = target
            .instance
            .map_or("all".into(), |instance| format!("{instance:#x}"));
        format!("df_f{}[{:#x}] of {of}", target.func, target.register)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ONE: u64 = 1;

    /// Has the DF2 or DF3 `df` read F0x84 of instance 1Bh, or of all.
    fn first_bus(df: &mut DataFabric, one: u64) -> u64 {
        df.write(4, 0x5c, Width::B4, 0x1b << 16 | 0x84 | one);
        df.read(4, 0x98, Width::B4)
    }

    #[test]
    fn an_instance_has_its_own_value_until_all_are_written() {
        let mut df = DataFabric::new(DfGen::Df3, 0x1490);
        df.set(v2::FIRST_BUS, word(0x11));
        assert_eq!(first_bus(&mut df, ONE), 0x11);
        df.write(4, 0x98, Width::B1, 0x40);
        assert_eq!(
            (first_bus(&mut df, ONE), first_bus(&mut df, 0)),
            (0x40, 0x11)
        );
        df.write(0, 0x84, Width::B1, 0x20);
        assert_eq!(
            (first_bus(&mut df, ONE), first_bus(&mut df, 0)),
            (0x20, 0x20)
        );
    }

    #[test]
    fn wide_accesses_reach_the_next_register_but_not_the_next_function() {
        let mut df = DataFabric::new(DfGen::Df4, 0x14f0);
        df.write(4, 0x80, Width::B8, 0x2222_2222_1111_1111);
        assert_eq!(df.read(4, 0x84, Width::B4), 0x2222_2222);
        assert_eq!(df.read(4, 0x7e, Width::B8), 0x2222_1111_1111_0000);
        df.write(0, 0xffe, Width::B4, 0x4444_3333);
        assert_eq!(df.read(0, 0xffe, Width::B4), 0x3333);
    }

    /// Bit 12 is of the destination on DF3 only, and it takes both enables to
    /// map buses, but one for MMIO.
    #[test]
    fn maps_lead_where_their_registers_say() {
        for (generation, to) in [(DfGen::Df2, 0x04), (DfGen::Df3, 0x104)] {
            let mut df = DataFabric::new(generation, 0x1460);
            df.write(0, 0xa0, Width::B4, 0x3f20_1041);
            assert_eq!(df.root_bridge(0, 0x20), None);
            df.write(0, 0xa0, Width::B4, 0x3f20_1043);
            assert_eq!(df.root_bridge(0, 0x3f).map(|b| b.id), Some(FabricId(to)));
            assert_eq!(df.root_bridge(1, 0x3f), None);
            df.write(0, 0x200, Width::B4, 0xc000);
            df.write(0, 0x204, Width::B4, 0xc00f);
            df.write(0, 0x208, Width::B4, 0x1041);
            assert_eq!(df.mmio(0xc00f_ffff), Some(FabricId(to)));
            assert_eq!(df.mmio(0xc010_0000), None);
        }
    }
}
