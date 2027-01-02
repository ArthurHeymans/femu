//! Composable multi-socket AMD server fabric primitives (`ServerFabric<S>`).
//!
//! Every AMD server generation (Naples, Rome, Milan, Genoa, Turin, Venice)
//! shares the same outer fabric structure:
//! - One Data Fabric PCI node per `(socket, die)` at `00:(0x18 + node).0..7`
//! - One SMN engine per node (`S: SmnNode`)
//! - One or more root bridges per node, keyed by `(segment, bus)` so multi-segment
//!   2P topologies never collide on 8-bit bus numbers
//! - Per-RB Host Bridge (`bus:00.0`, SMN index/data at `0x60`/`0xB8`/`0xC4`),
//!   IOMMU (`bus:00.2`, SMN-aliased capability block + MMIO), and NBIO IOAPIC
//! - Per-node PSP BAR MMIO and optional secondary FCH ACPI MMIO window.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

use femu_bus::{Device, DmaViolation, FaultSpace, Faults, Hit, Latch, Ram, Width};
use femu_pc::CpuTopology;
use femu_pc::ioapic::IoApic;
use femu_pci::{Header, Identity, PcieFunction};

use crate::df::{DataFabric, FabricId};
use crate::iommu::AmdIommu;

/// AMD PCI vendor ID.
pub const AMD_VENDOR: u16 = 0x1022;

/// Capability header of an AMD IOMMU: type 3, revision 1, EFRSup, and MSI next.
pub const IOMMU_CAP_HEADER_DEFAULT: u32 = 0x080b_000f | (IOMMU_MSI_CAP as u32) << 8;
const IOMMU_MSI_CAP: u8 = 0x64;
/// Default AMD IOMMU capability misc info (MSI num = 0).
pub const IOMMU_CAP_MISC_DEFAULT: u32 = 0x0000_0000;

/// Valid socket count for an AMD server machine (1P or 2P).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum SocketCount {
    One = 1,
    Two = 2,
}

impl SocketCount {
    /// Parses `1` or `2`; rejects any other socket count.
    pub const fn new(n: u8) -> Option<Self> {
        match n {
            1 => Some(Self::One),
            2 => Some(Self::Two),
            _ => None,
        }
    }

    pub const fn get(self) -> u8 {
        self as u8
    }
}

/// Unique PCI `(segment, bus)` key preventing 8-bit bus wraparound on 2P/multi-segment topologies.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PciSegBus {
    pub segment: u16,
    pub bus: u8,
}

impl PciSegBus {
    pub const fn new(segment: u16, bus: u8) -> Self {
        Self { segment, bus }
    }

    /// Constructs from a flat linear bus number (`segment = linear >> 8`, `bus = linear & 0xff`).
    pub const fn from_linear(linear_bus: u16) -> Self {
        Self {
            segment: linear_bus >> 8,
            bus: (linear_bus & 0xff) as u8,
        }
    }
}

/// Decoded PCIe ECAM address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EcamAddr {
    pub segment: u16,
    pub bus: u8,
    pub dev: u8,
    pub func: u8,
    pub reg: u16,
}

/// Decodes a physical address inside an AMD `MMIO_CONF_BASE` ECAM aperture.
///
/// Supports `bus_bits` up to 12 (up to 4096 buses / 16 PCI segments).
pub fn decode_ecam(addr: u64, mmconf_base: u64, bus_bits: u8) -> Option<EcamAddr> {
    if bus_bits == 0 || bus_bits > 12 {
        return None;
    }
    let size = 1u64 << (u32::from(bus_bits) + 20);
    if addr < mmconf_base || addr >= mmconf_base.checked_add(size)? {
        return None;
    }
    let off = addr - mmconf_base;
    let linear_bus = (off >> 20) as u16;
    Some(EcamAddr {
        segment: linear_bus >> 8,
        bus: (linear_bus & 0xff) as u8,
        dev: ((off >> 15) & 0x1f) as u8,
        func: ((off >> 12) & 0x07) as u8,
        reg: (off & 0xfff) as u16,
    })
}

/// Validated per-socket/per-die core count (`1..=8`, 1 thread per core).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CoreCount(usize);

impl CoreCount {
    pub const ONE: Self = Self(1);

    pub const fn new(count: usize) -> Option<Self> {
        if count >= 1 && count <= 8 {
            Some(Self(count))
        } else {
            None
        }
    }

    pub const fn get(self) -> usize {
        self.0
    }
}

impl Default for CoreCount {
    fn default() -> Self {
        Self::ONE
    }
}

/// Deterministic multi-socket AMD server topology description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SocketTopology {
    pub sockets: SocketCount,
    pub dies_per_socket: u8,
    pub rbs_per_die: u8,
    pub buses_per_rb: u8,
    pub cores_per_die: usize,
    /// Bit shift for socket ID in the extended APIC ID (e.g. 6 -> Socket 1 starts at 0x40).
    pub apic_socket_shift: u8,
    /// Bit shift for die ID in the extended APIC ID (0 when single-die per socket).
    pub apic_die_shift: u8,
}

impl SocketTopology {
    pub const fn total_nodes(&self) -> usize {
        self.sockets.get() as usize * self.dies_per_socket as usize
    }

    pub const fn total_rbs(&self) -> usize {
        self.total_nodes() * self.rbs_per_die as usize
    }

    pub const fn total_cores(&self) -> usize {
        self.total_nodes() * self.cores_per_die
    }

    pub const fn node_index(&self, socket: u8, die: u8) -> usize {
        socket as usize * self.dies_per_socket as usize + die as usize
    }

    /// DF PCI device number on bus 0 (`0x18..=0x1f`).
    pub const fn df_pci_dev(&self, socket: u8, die: u8) -> u8 {
        0x18 + self.node_index(socket, die) as u8
    }

    /// Linear `(segment, bus)` base for `(socket, die, rb)`.
    pub const fn rb_seg_bus(&self, socket: u8, die: u8, rb: u8) -> PciSegBus {
        let global_rb = self.node_index(socket, die) as u16 * self.rbs_per_die as u16 + rb as u16;
        PciSegBus::from_linear(global_rb * self.buses_per_rb as u16)
    }

    /// Builds the per-CPU [`CpuTopology`] table for [`femu_pc::CpuModel::topology`].
    pub fn cpu_topologies(&self) -> Vec<CpuTopology> {
        let total = self.total_cores();
        let mut out = Vec::with_capacity(total);
        for socket in 0..self.sockets.get() {
            for die in 0..self.dies_per_socket {
                let base_apic = (u32::from(socket) << self.apic_socket_shift)
                    | (u32::from(die) << self.apic_die_shift);
                for local in 0..self.cores_per_die {
                    out.push(CpuTopology {
                        apic_id: base_apic | (local as u32),
                        cores: total,
                        threads_per_core: 1,
                        socket,
                        die,
                        sockets: self.sockets.get(),
                        dies_per_socket: self.dies_per_socket,
                        apic_socket_shift: self.apic_socket_shift,
                    });
                }
            }
        }
        out
    }
}

/// Generation-specific SMN fabric engine for one `(socket, die)` node.
pub trait SmnNode {
    fn read(&mut self, addr: u32) -> u32;
    fn write(&mut self, addr: u32, value: u32);

    /// Sets the active root bridge on generations whose SMN registers depend on
    /// the host bridge that initiated the SMN access (e.g. Genoa/Turin).
    fn set_active_rb(&mut self, _rb: u8) {}

    /// Enabled PSP BAR MMIO window `(base, size)` for this node, if decoded.
    fn psp_bar(&self) -> Option<(u64, u64)> {
        None
    }

    /// SMN base address corresponding to offset 0 of this node's PSP BAR.
    fn psp_smn_base(&self) -> u32 {
        0x0380_0000
    }

    /// Enabled NBIO IOAPIC MMIO base for root bridge `rb` on this node, if decoded.
    fn nbio_ioapic_bar(&self, _rb: u8) -> Option<u64> {
        None
    }

    /// Pending/configured NBIO IOAPIC ID register value for root bridge `rb`, if non-zero.
    fn nbio_ioapic_id(&self, _rb: u8) -> Option<u32> {
        None
    }

    /// Enabled secondary FCH ACPI MMIO base (`0x2000` bytes) for this node, if decoded.
    fn secondary_fch_mmio(&self) -> Option<u64> {
        None
    }

    /// Appends logical CPU indices released by this node's SMU/CCX since the last call.
    fn drain_released_cores(&mut self, _base_cpu: usize, _out: &mut Vec<usize>) {}
}

/// Generic AMD Host Bridge (`<rb_bus>:00.0`) forwarding SMN index/data pairs
/// (`0x60/0x64`, `0xB8/0xBC`, `0xC4/0xC8`) to its node's [`SmnNode`].
pub struct HostBridge<S: SmnNode> {
    header: Header,
    pub smn: Rc<RefCell<S>>,
    rb_on_node: u8,
    smn_idx_60: u32,
    smn_idx_b8: u32,
    smn_idx_c4: u32,
    extra: Latch<0xfc0>,
    /// SMN registers that are broken for the guest.
    pub faults: Faults,
}

impl<S: SmnNode> HostBridge<S> {
    pub fn new(device_id: u16, smn: Rc<RefCell<S>>, rb_on_node: u8) -> Self {
        let header = Header::new(Identity {
            vendor: AMD_VENDOR,
            device: device_id,
            revision: 0x00,
            class: 0x06_00_00,
            header_type: 0x80,
        });
        Self {
            header,
            smn,
            rb_on_node,
            smn_idx_60: 0,
            smn_idx_b8: 0,
            smn_idx_c4: 0,
            extra: Latch::default(),
            faults: Faults::default(),
        }
    }

    /// The root bridge it is seen as from now on, on models with one bridge
    /// for several.
    pub fn set_rb(&mut self, rb_on_node: u8) {
        self.rb_on_node = rb_on_node;
    }

    pub fn smn_read(&self, addr: u32) -> u32 {
        let mut smn = self.smn.borrow_mut();
        smn.set_active_rb(self.rb_on_node);
        let value = smn.read(addr).into();
        self.faults.read(FaultSpace::Smn, addr.into(), value) as u32
    }

    pub fn smn_write(&self, addr: u32, value: u32) {
        self.smn_update(addr, u32::MAX, value);
    }

    /// Writes the bits of `mask`.
    fn smn_update(&self, addr: u32, mask: u32, value: u32) {
        if self.faults.loses(FaultSpace::Smn, addr.into()) {
            return;
        }
        let mut smn = self.smn.borrow_mut();
        smn.set_active_rb(self.rb_on_node);
        let kept = if mask == u32::MAX {
            0
        } else {
            smn.read(addr) & !mask
        };
        smn.write(addr, kept | value);
    }
}

impl<S: SmnNode> Device for HostBridge<S> {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if offset < 0x40 {
            return self.header.read(offset, width);
        }
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        let val = match aligned {
            0x60 => self.smn_idx_60,
            0x64 => self.smn_read(self.smn_idx_60),
            0x70 => u32::from(self.rb_on_node),
            0xb8 => self.smn_idx_b8,
            0xbc => self.smn_read(self.smn_idx_b8),
            0xc4 => self.smn_idx_c4,
            0xc8 => self.smn_read(self.smn_idx_c4),
            _ => return self.extra.read(offset - 0x40, width),
        };
        (u64::from(val) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if offset < 0x40 {
            self.header.write(offset, width, value);
            return;
        }
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        let mask = (width.mask() as u32) << shift;
        let shifted = ((value as u32) << shift) & mask;
        match aligned {
            0x60 => self.smn_idx_60 = (self.smn_idx_60 & !mask) | shifted,
            0x64 => self.smn_update(self.smn_idx_60, mask, shifted),
            0xb8 => self.smn_idx_b8 = (self.smn_idx_b8 & !mask) | shifted,
            0xbc => self.smn_update(self.smn_idx_b8, mask, shifted),
            0xc4 => self.smn_idx_c4 = (self.smn_idx_c4 & !mask) | shifted,
            0xc8 => self.smn_update(self.smn_idx_c4, mask, shifted),
            _ => self.extra.write(offset - 0x40, width, value),
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset & !3 {
            0x60 => Some("smn_index_60".into()),
            0x64 => Some(format!("smn[{:#010x}]", self.smn_idx_60)),
            0xb8 => Some("smn_index".into()),
            0xbc => Some(format!("smn[{:#010x}]", self.smn_idx_b8)),
            0xc4 => Some("smn_index_c4".into()),
            0xc8 => Some(format!("smn[{:#010x}]", self.smn_idx_c4)),
            _ if offset < 0x40 => self.header.name(offset),
            _ => None,
        }
    }
}

/// Generic PSP BAR MMIO window forwarding accesses to `S::psp_smn_base() + offset`.
pub struct PspBarMmio<S: SmnNode> {
    smn: Rc<RefCell<S>>,
}

impl<S: SmnNode> PspBarMmio<S> {
    pub fn new(smn: Rc<RefCell<S>>) -> Self {
        Self { smn }
    }
}

impl<S: SmnNode> Device for PspBarMmio<S> {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let aligned = (offset & !3) as u32;
        let shift = (offset & 3) * 8;
        let mut smn = self.smn.borrow_mut();
        let base = smn.psp_smn_base();
        let val = smn.read(base.wrapping_add(aligned));
        (u64::from(val) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let aligned = (offset & !3) as u32;
        let shift = (offset & 3) * 8;
        let mask = (width.mask() as u32) << shift;
        let mut smn = self.smn.borrow_mut();
        let base = smn.psp_smn_base();
        let addr = base.wrapping_add(aligned);
        let cur = if width == Width::B4 {
            0
        } else {
            smn.read(addr)
        };
        let next = (cur & !mask) | (((value as u32) << shift) & mask);
        smn.write(addr, next);
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("psp_bar[{offset:#07x}]"))
    }
}

/// The PCI function of an AMD IOMMU. Its own capability is at 40h, with
/// [`IOMMU_CAP_HEADER_DEFAULT`] for the chipset to fill in. MSI with four
/// vectors is at 64h, as `lspci` shows it on the MJ11 and the S8040. Linux
/// gives the IOMMU up without it unless it runs in x2APIC mode.
pub(crate) fn iommu_function(device_id: u16) -> PcieFunction {
    let mut func = PcieFunction::new(Identity::amd(device_id, 0x00, 0x08_06_00, 0x00));
    for bar in 0..6 {
        func.header.set_unused_bar(bar);
    }
    func.configure_msi(IOMMU_MSI_CAP, 2);
    func.header.capabilities_ptr.set(0x40);
    func
}

/// Generic AMD IOMMU PCI function (`<rb_bus>:00.2`) aliasing its capability block
/// (`0x40..0x54`) to its node's SMN.
pub struct IommuPci<S: SmnNode> {
    func: PcieFunction,
    smn: Rc<RefCell<S>>,
    smn_base: u32,
    mmio_size: u64,
}

impl<S: SmnNode> IommuPci<S> {
    pub fn new(device_id: u16, smn: Rc<RefCell<S>>, smn_base: u32, mmio_size: u64) -> Self {
        {
            let mut s = smn.borrow_mut();
            s.write(smn_base + 0x40, IOMMU_CAP_HEADER_DEFAULT);
            s.write(smn_base + 0x44, 0);
            s.write(smn_base + 0x48, 0);
            s.write(smn_base + 0x50, IOMMU_CAP_MISC_DEFAULT);
        }
        let func = iommu_function(device_id);
        Self {
            func,
            smn,
            smn_base,
            mmio_size,
        }
    }

    pub fn mmio_base(&self) -> Option<u64> {
        let mut s = self.smn.borrow_mut();
        let lo = s.read(self.smn_base + 0x44);
        if lo & 1 == 0 {
            return None;
        }
        let hi = s.read(self.smn_base + 0x48);
        let mask = !(self.mmio_size - 1) as u32;
        let base = (u64::from(hi) << 32) | u64::from(lo & mask);
        (base != 0).then_some(base)
    }

    pub fn mmio_size(&self) -> u64 {
        self.mmio_size
    }
}

impl<S: SmnNode> Device for IommuPci<S> {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if (0x40..0x54).contains(&offset) {
            let aligned = (offset as u32) & !3;
            let shift = (offset & 3) * 8;
            let val = self.smn.borrow_mut().read(self.smn_base + aligned);
            return (u64::from(val) >> shift) & width.mask();
        }
        self.func.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if (0x40..0x54).contains(&offset) {
            let aligned = (offset as u32) & !3;
            let shift = (offset & 3) * 8;
            let mask = (width.mask() as u32).wrapping_shl(shift as u32);
            let shifted = (value as u32).wrapping_shl(shift as u32) & mask;
            let mut smn = self.smn.borrow_mut();
            let cur = if width == Width::B4 {
                0
            } else {
                smn.read(self.smn_base + aligned)
            };
            smn.write(self.smn_base + aligned, (cur & !mask) | shifted);
            return;
        }
        self.func.write(offset, width, value);
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("iommu_pci[{offset:#x}]"))
    }
}

/// Combined IOMMU PCI function and MMIO controller for one root bridge.
pub struct IommuSlot<S: SmnNode> {
    pub pci: IommuPci<S>,
    pub iommu: AmdIommu,
}

/// One `(socket, die)` node in [`ServerFabric`].
pub struct FabricNode<S: SmnNode> {
    pub socket: u8,
    pub die: u8,
    pub base_cpu: usize,
    pub smn: Rc<RefCell<S>>,
    pub df: Rc<RefCell<DataFabric>>,
    df_funcs: [DfFunc; 8],
    pub psp_mmio: PspBarMmio<S>,
    pub secondary_fch: Latch<0x2000>,
}

/// Owned PCI function adapter (`0..8`) for a shared [`DataFabric`].
pub(crate) struct DfFunc {
    df: Rc<RefCell<DataFabric>>,
    func: u8,
}

impl DfFunc {
    /// The eight functions of `df`.
    pub(crate) fn all(df: &Rc<RefCell<DataFabric>>) -> [Self; 8] {
        std::array::from_fn(|f| Self {
            df: Rc::clone(df),
            func: f as u8,
        })
    }
}

impl Device for DfFunc {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.df.borrow_mut().read(self.func, offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.df.borrow_mut().write(self.func, offset, width, value);
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(self.df.borrow().name(self.func, offset))
    }
}

/// One root bridge owned by a [`FabricNode`], keyed by [`PciSegBus`].
pub struct RootBridgeSlot<S: SmnNode> {
    pub node: usize,
    pub rb_on_node: u8,
    pub host_bridge: HostBridge<S>,
    pub iommu: Option<IommuSlot<S>>,
    pub ioapic: IoApic,
    pub ioapic_dev_id: u16,
}

/// Resolves a redirection entry of the IOAPIC with requester ID `dev_id`
/// through the root bridge's IOMMU, or passes the raw vector when it has none.
fn resolve_ioapic_vector<S: SmnNode>(
    iommu: Option<&IommuSlot<S>>,
    ram: &mut Ram,
    dev_id: u16,
    rte: u64,
) -> Option<u8> {
    match iommu {
        Some(slot) => slot.iommu.resolve_ioapic_vector(ram, dev_id, rte),
        None => Some((rte & 0xff) as u8),
    }
}

pub(crate) fn resolve_iommu_vector_for(
    iommu: Option<&AmdIommu>,
    ram: &mut Ram,
    dev_id: u16,
    rte: u64,
    apic_id: u32,
) -> Option<u8> {
    match iommu {
        Some(iommu) => iommu.resolve_ioapic_vector_for(ram, dev_id, rte, apic_id),
        None => IoApic::rte_matches_apic(rte, apic_id).then_some((rte & 0xff) as u8),
    }
}

fn resolve_ioapic_vector_for<S: SmnNode>(
    iommu: Option<&IommuSlot<S>>,
    ram: &mut Ram,
    dev_id: u16,
    rte: u64,
    apic_id: u32,
) -> Option<u8> {
    resolve_iommu_vector_for(iommu.map(|slot| &slot.iommu), ram, dev_id, rte, apic_id)
}

/// Source requester ID of the FCH IOAPIC (`00:14.0`). The IOMMU indexes its
/// device table with it to find the interrupt remapping table.
pub const FCH_IOAPIC_DEV_ID: u16 = 0x00a0;

/// Source requester ID of the NBIO IOAPIC (`00:00.1`).
pub(crate) const NBIO_IOAPIC_DEV_ID: u16 = 0x0001;

/// Acknowledges the higher of the vectors pending on the FCH and NBIO IOAPICs.
/// The FCH wins a tie. `resolve` maps a requester ID and redirection entry to
/// the vector to deliver.
///
/// SP3 and Venice have all their NBIO IOAPICs in a [`ServerFabric`] and use
/// [`ServerFabric::acknowledge_with_fch`].
pub(crate) fn acknowledge_fch_or_nbio(
    fch: &mut IoApic,
    nbio: &mut IoApic,
    mut resolve: impl FnMut(u16, u64) -> Option<u8>,
) -> Option<u8> {
    let fch_vector = fch.highest_pending_vector_with(|rte| resolve(FCH_IOAPIC_DEV_ID, rte));
    let nbio_vector = nbio.highest_pending_vector_with(|rte| resolve(NBIO_IOAPIC_DEV_ID, rte));
    if nbio_vector > fch_vector {
        nbio.acknowledge_with(|rte| resolve(NBIO_IOAPIC_DEV_ID, rte))
    } else {
        fch.acknowledge_with(|rte| resolve(FCH_IOAPIC_DEV_ID, rte))
    }
}

enum MmioHit {
    Psp(usize, u64),
    SecondaryFch(usize, u64),
    Iommu(PciSegBus, u64),
    IoApic(PciSegBus, u64),
}

/// Reusable multi-socket AMD server fabric routing DF nodes, per-RB host
/// bridges, IOMMUs, NBIO IOAPICs, per-node PSP BARs, and secondary FCH MMIOs.
pub struct ServerFabric<S: SmnNode> {
    pub nodes: Vec<FabricNode<S>>,
    pub rbs: BTreeMap<PciSegBus, RootBridgeSlot<S>>,
    fabric_ids: BTreeMap<FabricId, PciSegBus>,
    /// The primary node, whose maps say where an access goes,
    /// when this fabric only owns peer sockets/dies (e.g. Phoenix / Zeppelin).
    routing_df: Option<Rc<RefCell<DataFabric>>>,
}

impl<S: SmnNode> Default for ServerFabric<S> {
    fn default() -> Self {
        Self {
            nodes: Vec::new(),
            rbs: BTreeMap::new(),
            fabric_ids: BTreeMap::new(),
            routing_df: None,
        }
    }
}

impl<S: SmnNode> ServerFabric<S> {
    pub fn new() -> Self {
        Self::default()
    }

    /// Breaks SMN registers behind all of its root bridges.
    pub fn set_smn_faults(&mut self, faults: &Faults) {
        for slot in self.rbs.values_mut() {
            slot.host_bridge.faults = faults.clone();
        }
    }

    /// Sets the primary DF node queried for live `CfgAddressMap` and MMIO rules.
    pub fn set_routing_df(&mut self, df: Rc<RefCell<DataFabric>>) {
        self.routing_df = Some(df);
    }

    fn routing_df(&self) -> Option<&Rc<RefCell<DataFabric>>> {
        self.routing_df
            .as_ref()
            .or_else(|| self.nodes.first().map(|n| &n.df))
    }

    pub fn add_node(
        &mut self,
        socket: u8,
        die: u8,
        base_cpu: usize,
        smn: Rc<RefCell<S>>,
        df: Rc<RefCell<DataFabric>>,
    ) -> usize {
        let index = self.nodes.len();
        let psp_mmio = PspBarMmio::new(Rc::clone(&smn));
        let df_funcs = DfFunc::all(&df);
        self.nodes.push(FabricNode {
            socket,
            die,
            base_cpu,
            smn,
            df,
            df_funcs,
            psp_mmio,
            secondary_fch: Latch::default(),
        });
        index
    }

    /// Registers a root bridge bound to its DF destination `fabric_id` so live
    /// `CfgAddressMap` and MMIO rules resolve directly to it.
    pub fn add_root_bridge_routed(
        &mut self,
        seg_bus: PciSegBus,
        fabric_id: FabricId,
        slot: RootBridgeSlot<S>,
    ) {
        self.fabric_ids.insert(fabric_id, seg_bus);
        self.rbs.insert(seg_bus, slot);
    }

    fn resolve_rb_key(&self, seg: u16, bus: u8) -> Option<PciSegBus> {
        if !self.fabric_ids.is_empty()
            && let Some(df) = self.routing_df()
        {
            let bridge = df.borrow_mut().root_bridge(seg, bus)?;
            return (bus == *bridge.buses.start())
                .then(|| self.fabric_ids.get(&bridge.id).copied())
                .flatten();
        }
        let key = PciSegBus::new(seg, bus);
        self.rbs.contains_key(&key).then_some(key)
    }

    /// Returns true if `addr` targets a DF node, Host Bridge, or IOMMU owned by this fabric.
    pub fn has_pci(&self, addr: EcamAddr) -> bool {
        if addr.segment == 0
            && addr.bus == 0
            && addr.dev >= 0x18
            && usize::from(addr.dev - 0x18) < self.nodes.len()
            && usize::from(addr.func) < 8
        {
            return true;
        }
        let Some(key) = self.resolve_rb_key(addr.segment, addr.bus) else {
            return false;
        };
        let Some(slot) = self.rbs.get(&key) else {
            return false;
        };
        matches!((addr.dev, addr.func), (0, 0))
            || (matches!((addr.dev, addr.func), (0, 2)) && slot.iommu.is_some())
    }

    /// Returns a [`Hit`] for a PCI config access targeting a DF node
    /// (`00:18..1F.0..7`), a root-bridge Host Bridge (`<seg,bus>:00.0`), or
    /// an IOMMU PCI function (`<seg,bus>:00.2`).
    pub fn pci_hit(&mut self, addr: EcamAddr) -> Option<Hit<'_>> {
        let reg = u64::from(addr.reg);
        if addr.segment == 0
            && addr.bus == 0
            && addr.dev >= 0x18
            && usize::from(addr.dev - 0x18) < self.nodes.len()
        {
            let node = &mut self.nodes[usize::from(addr.dev - 0x18)];
            return node
                .df_funcs
                .get_mut(usize::from(addr.func))
                .map(|df| Hit::new(df, reg, "pci df"));
        }

        let key = self.resolve_rb_key(addr.segment, addr.bus)?;
        let slot = self.rbs.get_mut(&key)?;
        match (addr.dev, addr.func) {
            (0, 0) => Some(Hit::new(&mut slot.host_bridge, reg, "pci host_bridge")),
            (0, 2) => slot
                .iommu
                .as_mut()
                .map(|iommu| Hit::new(&mut iommu.pci, reg, "iommu_pci")),
            _ => None,
        }
    }

    /// Returns true if `addr` falls within any node's PSP BAR, secondary FCH
    /// ACPI MMIO, or any root bridge's IOMMU MMIO or NBIO IOAPIC.
    pub fn has_mmio(&self, addr: u64) -> bool {
        self.find_mmio(addr).is_some()
    }

    /// Returns a [`Hit`] for an MMIO access targeting any node's PSP BAR,
    /// secondary FCH ACPI MMIO, or any root bridge's IOMMU MMIO or NBIO IOAPIC.
    pub fn mmio_hit(&mut self, addr: u64) -> Option<Hit<'_>> {
        let (label, offset, dev) = self.mmio_device(addr)?;
        Some(Hit::new(dev, offset, label))
    }

    fn find_mmio(&self, addr: u64) -> Option<MmioHit> {
        let routed_key = if !self.fabric_ids.is_empty()
            && let Some(df) = self.routing_df()
        {
            let to = df.borrow_mut().mmio(addr)?;
            Some(*self.fabric_ids.get(&to)?)
        } else {
            None
        };
        for (idx, node) in self.nodes.iter().enumerate() {
            let smn = node.smn.borrow();
            if let Some((base, size)) = smn.psp_bar()
                && addr >= base
                && addr < base.saturating_add(size)
            {
                let allowed =
                    routed_key.is_none_or(|k| self.rbs.get(&k).is_some_and(|s| s.node == idx));
                if allowed {
                    return Some(MmioHit::Psp(idx, addr - base));
                }
            }
            if let Some(base) = smn.secondary_fch_mmio()
                && addr >= base
                && addr < base.saturating_add(0x2000)
            {
                let allowed =
                    routed_key.is_none_or(|k| self.rbs.get(&k).is_some_and(|s| s.node == idx));
                if allowed {
                    return Some(MmioHit::SecondaryFch(idx, addr - base));
                }
            }
        }
        for (&key, slot) in &self.rbs {
            if let Some(expected) = routed_key
                && expected != key
            {
                continue;
            }
            if let Some(iommu_slot) = slot.iommu.as_ref()
                && let Some(base) = iommu_slot.pci.mmio_base()
                && addr >= base
                && addr < base.saturating_add(iommu_slot.pci.mmio_size())
            {
                return Some(MmioHit::Iommu(key, addr - base));
            }
            let ioapic_base = self.nodes[slot.node]
                .smn
                .borrow()
                .nbio_ioapic_bar(slot.rb_on_node);
            if let Some(base) = ioapic_base
                && addr >= base
                && addr < base.saturating_add(0x1000)
            {
                return Some(MmioHit::IoApic(key, addr - base));
            }
        }
        None
    }

    /// Resolves an MMIO access against every node's PSP BAR, secondary FCH
    /// ACPI MMIO, and every root bridge's IOMMU MMIO and NBIO IOAPIC.
    pub fn mmio_device(&mut self, addr: u64) -> Option<(&'static str, u64, &mut dyn Device)> {
        match self.find_mmio(addr)? {
            MmioHit::Psp(idx, off) => Some(("psp_bar", off, &mut self.nodes[idx].psp_mmio)),
            MmioHit::SecondaryFch(idx, off) => {
                Some(("fch_secondary", off, &mut self.nodes[idx].secondary_fch))
            }
            MmioHit::Iommu(key, off) => {
                let iommu = self.rbs.get_mut(&key)?.iommu.as_mut()?;
                Some(("iommu", off, &mut iommu.iommu))
            }
            MmioHit::IoApic(key, off) => {
                let slot = self.rbs.get_mut(&key)?;
                if let Some(id) = self.nodes[slot.node]
                    .smn
                    .borrow()
                    .nbio_ioapic_id(slot.rb_on_node)
                    && id != 0
                {
                    slot.ioapic.set_id(id);
                }
                Some(("nbio_ioapic", off, &mut slot.ioapic))
            }
        }
    }

    /// Processes queued IOMMU command-buffer entries on every root bridge in this fabric.
    pub fn tick_iommus(&mut self, ram: &mut Ram) {
        for slot in self.rbs.values_mut() {
            if let Some(iommu) = slot.iommu.as_mut() {
                iommu.iommu.process_commands(ram);
            }
        }
    }

    /// What the IOMMUs of this fabric tried to reach in vain.
    pub fn take_iommu_violations(&mut self) -> Vec<DmaViolation> {
        let slots = self.rbs.values_mut().filter_map(|rb| rb.iommu.as_mut());
        slots
            .flat_map(|slot| slot.iommu.take_violations())
            .collect()
    }

    /// Resolves a redirection entry of the FCH IOAPIC through the IOMMU of
    /// the IOHC the FCH hangs off, registered at bus 0. Under interrupt
    /// remapping the entry's vector field holds an IRTE index, not a vector.
    pub fn resolve_fch_ioapic_vector(&self, ram: &mut Ram, rte: u64) -> Option<u8> {
        let iommu = self
            .rbs
            .get(&PciSegBus::new(0, 0))
            .and_then(|slot| slot.iommu.as_ref());
        resolve_ioapic_vector(iommu, ram, FCH_IOAPIC_DEV_ID, rte)
    }

    /// Returns the IOMMU attached to the root bridge at `seg_bus`, if present.
    pub fn iommu(&self, seg_bus: PciSegBus) -> Option<&AmdIommu> {
        self.rbs.get(&seg_bus)?.iommu.as_ref().map(|s| &s.iommu)
    }

    /// Drives an input pin on the NBIO IOAPIC belonging to `seg_bus`.
    pub fn set_rb_ioapic_level(&mut self, seg_bus: PciSegBus, pin: u8, asserted: bool) {
        if let Some(slot) = self.rbs.get_mut(&seg_bus) {
            slot.ioapic.set_level(pin, asserted);
        }
    }

    /// Resolves an MSI redirection entry through the IOMMU of a peer root bridge.
    pub fn resolve_rb_msi_vector(
        &self,
        seg_bus: PciSegBus,
        ram: &mut Ram,
        dev_id: u16,
        rte: u64,
        apic_id: u32,
    ) -> Option<u8> {
        let iommu = self.rbs.get(&seg_bus)?.iommu.as_ref()?;
        iommu
            .iommu
            .resolve_ioapic_vector_for(ram, dev_id, rte, apic_id)
    }

    /// Returns true if any NBIO IOAPIC across any socket/die has a pending interrupt.
    pub fn interrupt_pending(&self, ram: &mut Ram) -> bool {
        self.rbs.values().any(|slot| {
            slot.ioapic
                .highest_pending_vector_with(|rte| {
                    resolve_ioapic_vector(slot.iommu.as_ref(), ram, slot.ioapic_dev_id, rte)
                })
                .is_some()
        })
    }

    /// Returns true if any NBIO IOAPIC requests an interrupt, whatever its
    /// IOMMU makes of it.
    pub fn interrupt_requested(&self) -> bool {
        self.rbs.values().any(|slot| slot.ioapic.requesting())
    }

    /// Returns true if any NBIO IOAPIC has an interrupt pending for `apic_id`.
    pub fn interrupt_pending_for(&self, ram: &mut Ram, apic_id: u32) -> bool {
        self.rbs.values().any(|slot| {
            slot.ioapic
                .highest_pending_vector_with(|rte| {
                    resolve_ioapic_vector_for(
                        slot.iommu.as_ref(),
                        ram,
                        slot.ioapic_dev_id,
                        rte,
                        apic_id,
                    )
                })
                .is_some()
        })
    }

    /// The highest vector pending on the NBIO IOAPICs, translated by the IOMMU
    /// of its root bridge, and that root bridge. The first one wins a tie.
    fn highest_pending(&self, ram: &mut Ram) -> Option<(u8, PciSegBus)> {
        let pending = self.rbs.iter().filter_map(|(&bus, slot)| {
            let (iommu, dev_id) = (slot.iommu.as_ref(), slot.ioapic_dev_id);
            let vector = slot
                .ioapic
                .highest_pending_vector_with(|rte| resolve_ioapic_vector(iommu, ram, dev_id, rte));
            Some((vector?, bus))
        });
        pending.min_by_key(|&(vector, _)| std::cmp::Reverse(vector))
    }

    /// Acknowledges the highest vector pending on the NBIO IOAPIC at `bus`.
    fn acknowledge_at(&mut self, bus: PciSegBus, ram: &mut Ram) -> Option<u8> {
        let slot = self.rbs.get_mut(&bus)?;
        let (iommu, dev_id) = (slot.iommu.as_ref(), slot.ioapic_dev_id);
        slot.ioapic
            .acknowledge_with(|rte| resolve_ioapic_vector(iommu, ram, dev_id, rte))
    }

    /// Acknowledges the highest vector pending on the NBIO IOAPICs of all nodes.
    pub fn acknowledge_interrupt(&mut self, ram: &mut Ram) -> Option<u8> {
        let (_, bus) = self.highest_pending(ram)?;
        self.acknowledge_at(bus, ram)
    }

    /// Acknowledges the highest vector pending on the FCH IOAPIC and the NBIO
    /// IOAPICs of all nodes. The FCH wins a tie.
    pub(crate) fn acknowledge_with_fch(&mut self, fch: &mut IoApic, ram: &mut Ram) -> Option<u8> {
        let fch_vector =
            fch.highest_pending_vector_with(|rte| self.resolve_fch_ioapic_vector(ram, rte));
        match self.highest_pending(ram) {
            Some((vector, bus)) if Some(vector) > fch_vector => self.acknowledge_at(bus, ram),
            _ => fch.acknowledge_with(|rte| self.resolve_fch_ioapic_vector(ram, rte)),
        }
    }

    /// Acknowledges the first pending NBIO IOAPIC interrupt targeting `apic_id`.
    pub fn acknowledge_interrupt_for(&mut self, ram: &mut Ram, apic_id: u32) -> Option<u8> {
        for slot in self.rbs.values_mut() {
            let dev_id = slot.ioapic_dev_id;
            let iommu = slot.iommu.as_ref();
            if let Some(v) = slot
                .ioapic
                .acknowledge_with(|rte| resolve_ioapic_vector_for(iommu, ram, dev_id, rte, apic_id))
            {
                return Some(v);
            }
        }
        None
    }

    /// Broadcasts EOI to every NBIO IOAPIC across all sockets/dies, resolving
    /// remapped RTE vectors through each root bridge's IOMMU if enabled.
    pub fn eoi(&mut self, vector: u8, ram: &mut Ram) {
        for slot in self.rbs.values_mut() {
            let dev_id = slot.ioapic_dev_id;
            let iommu = slot.iommu.as_ref();
            slot.ioapic
                .eoi_with(vector, |rte| resolve_ioapic_vector(iommu, ram, dev_id, rte));
        }
    }

    /// Drains released AP logical CPU indices from every node's SMN engine.
    pub fn drain_released_cores(&mut self, out: &mut Vec<usize>) {
        for node in &self.nodes {
            node.smn
                .borrow_mut()
                .drain_released_cores(node.base_cpu, out);
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use femu_pc::Chipset;

    /// For the chipsets whose root bridges are all in a [`ServerFabric`].
    /// `parts` gives the FCH IOAPIC and that fabric.
    pub(crate) fn check_highest_vector_wins<C: Chipset, S: SmnNode>(
        new: impl Fn() -> C,
        parts: impl Fn(&mut C) -> (&mut IoApic, &mut ServerFabric<S>),
    ) {
        // Vectors on the FCH and on the first two root bridges, and who delivers.
        for (vectors, from) in [
            ([0x41, 0x00, 0x00], 0),
            ([0x41, 0x51, 0x00], 1),
            ([0x51, 0x41, 0x00], 0),
            ([0x41, 0x41, 0x00], 0),
            ([0x41, 0x31, 0x51], 2),
            ([0x00, 0x41, 0x51], 2),
            ([0x00, 0x41, 0x41], 1),
        ] {
            let mut chipset = new();
            let (fch, fabric) = parts(&mut chipset);
            let nbio = fabric.rbs.values_mut().map(|slot| &mut slot.ioapic);
            for (apic, vector) in std::iter::once(fch).chain(nbio).zip(vectors) {
                // Pin 4: level-triggered, so Remote IRR shows which IOAPIC delivered.
                apic.write(0x00, Width::B1, 0x10 + 4 * 2);
                if vector != 0 {
                    apic.write(0x10, Width::B4, (1 << 15) | vector);
                    apic.set_level(4, true);
                }
            }
            let vector = u64::from(chipset.acknowledge_interrupt());
            let (fch, fabric) = parts(&mut chipset);
            let nbio = fabric.rbs.values_mut().map(|slot| &mut slot.ioapic);
            let in_service: Vec<usize> = std::iter::once(fch)
                .chain(nbio)
                .enumerate()
                .filter_map(|(i, apic)| (apic.read(0x10, Width::B4) & 1 << 14 != 0).then_some(i))
                .collect();
            assert_eq!(
                (vector, in_service),
                (vectors[from], vec![from]),
                "{vectors:x?}"
            );
        }
    }

    #[test]
    fn decode_ecam_handles_multi_segment_addresses() {
        let base = 0x3ffb_0000_0000u64;
        // 10 bus bits => 1024 buses (4 segments).
        let e = decode_ecam(
            base + (0x123 << 20) + (0x18 << 15) + (4 << 12) + 0x8c,
            base,
            10,
        )
        .unwrap();
        assert_eq!(e.segment, 1);
        assert_eq!(e.bus, 0x23);
        assert_eq!(e.dev, 0x18);
        assert_eq!(e.func, 4);
        assert_eq!(e.reg, 0x8c);
        assert!(decode_ecam(base + (1 << 30), base, 10).is_none());
    }

    #[test]
    fn socket_topology_builds_non_overlapping_segments_and_apics() {
        // 2P Venice B0: 2 sockets * 2 IODs * 3 RBs * 32 buses = 384 buses (segments 0 and 1).
        let topo = SocketTopology {
            sockets: SocketCount::Two,
            dies_per_socket: 2,
            rbs_per_die: 3,
            buses_per_rb: 0x20,
            cores_per_die: 2,
            apic_socket_shift: 7,
            apic_die_shift: 6,
        };
        assert_eq!(topo.total_nodes(), 4);
        assert_eq!(topo.total_rbs(), 12);
        assert_eq!(topo.df_pci_dev(1, 1), 0x1b);
        assert_eq!(topo.rb_seg_bus(0, 0, 0), PciSegBus::new(0, 0x00));
        assert_eq!(topo.rb_seg_bus(0, 1, 0), PciSegBus::new(0, 0x60));
        assert_eq!(topo.rb_seg_bus(1, 0, 2), PciSegBus::new(1, 0x00));
        assert_eq!(topo.rb_seg_bus(1, 1, 2), PciSegBus::new(1, 0x60));

        let cpus = topo.cpu_topologies();
        assert_eq!(cpus.len(), 8);
        assert_eq!(cpus[0].apic_id, 0x00);
        assert_eq!(cpus[2].apic_id, 0x40);
        assert_eq!(cpus[4].apic_id, 0x80);
        assert_eq!(cpus[6].apic_id, 0xc0);
        assert_eq!(cpus[4].socket, 1);
        assert_eq!(cpus[6].die, 1);
    }
}
