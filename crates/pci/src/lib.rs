//! PCI configuration space: addresses, the configuration header and the
//! port-based access mechanism.

#![forbid(unsafe_code)]

pub mod cxl;
pub mod fabric;

pub use fabric::{
    CMD_BUS_MASTER, CMD_INTX_DISABLE, CMD_IO_ENABLE, CMD_MEM_ENABLE, Crs, DeviceViolation,
    EcamWindow, EndpointViolation, PCI_CRS_ID, PciDma, PciEndpoint, PciFabric, PciFabricStats,
    PciViolation, QuiesceIssue, QuiescePolicy, STATUS_W1C_MASK, StrictFunctionConfig,
    StrictPcieFunction,
};

use std::fmt;

use femu_bus::block::{Write as BlockWrite, overlap};
use femu_bus::{Device, Latch, Line, Reg, Width};

/// Drives an endpoint's INTx [`Line`] from its internal pending state and PCI
/// `COMMAND.INTX_DISABLE` bit.
pub fn update_intx_line(line: Option<&Line>, pending: bool, command: u16) {
    if let Some(line) = line {
        line.set(pending && command & CMD_INTX_DISABLE == 0);
    }
}

const HEADER_LEN: u64 = 0x40;
pub(crate) const BAR_COUNT: usize = 6;
pub(crate) const BAR_BYTES: u64 = 4;
pub const PCI_STATUS_CAP_LIST: u16 = 0x0010;
const PCIE_CAP_ID: u8 = 0x10;
const PCIE_CAP_FLAGS_ROOT_PORT: [u8; 2] = [0x42, 0x00];
const PCIE_CAP_LINK_CAP_OFF: u64 = 0x0c;
const PCIE_CAP_LINK_STS_OFF: u64 = 0x12;
const PCIE_CAP_SLOT_STS_OFF: u64 = 0x1a;
const PCIE_CAP_ROOT_CTL_OFF: u64 = 0x1c;
const PCIE_CAP_ROOT_CAP_OFF: u64 = 0x1e;
const PCIE_CAP_LEN: u64 = 0x20;
const MSI_CAP_LEN: u64 = 16;
const PM_CAP_LEN: u64 = 8;

/// Bus, device and function.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Bdf {
    pub bus: u8,
    pub device: u8,
    pub function: u8,
}

impl Bdf {
    pub const fn new(bus: u8, device: u8, function: u8) -> Self {
        Self {
            bus,
            device,
            function,
        }
    }
}

impl fmt::Display for Bdf {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:02x}:{:02x}.{}", self.bus, self.device, self.function)
    }
}

/// Where the interrupt pin of one function ends up: its chipset PIRQ line,
/// APIC global system interrupt, and legacy 8259 PIC IRQ (if enabled).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Route {
    pub function: Bdf,
    /// 0 is INTA#.
    pub pin: u8,
    /// 0 is PIRQA, 7 is PIRQH.
    pub pirq: u8,
    pub gsi: u8,
    pub pic_irq: Option<u8>,
}

impl Route {
    /// Standard PCI-to-PCI bridge interrupt pin swizzling.
    pub const fn swizzle(child_pin: u8, child_device: u8) -> u8 {
        (child_pin + child_device) & 3
    }
}

impl fmt::Display for Route {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let pin = char::from(b'A' + self.pin);
        let pirq = char::from(b'A' + self.pirq);
        write!(
            f,
            "{} INT{pin}# -> PIRQ{pirq} -> GSI {}",
            self.function, self.gsi
        )?;
        if let Some(irq) = self.pic_irq {
            write!(f, " (PIC IRQ {irq})")?;
        }
        Ok(())
    }
}

/// What a function reports about itself and never changes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Identity {
    pub vendor: u16,
    pub device: u16,
    pub revision: u8,
    /// Base class, subclass and programming interface, as `0xBBSSPP`.
    pub class: u32,
    pub header_type: u8,
}

impl Identity {
    /// PCI vendor ID for Intel (`0x8086`).
    pub const VENDOR_INTEL: u16 = 0x8086;
    /// PCI vendor ID for AMD (`0x1022`).
    pub const VENDOR_AMD: u16 = 0x1022;

    /// Constructs an Intel (`0x8086`) PCI function identity.
    pub const fn intel(device: u16, revision: u8, class: u32, header_type: u8) -> Self {
        Self {
            vendor: Self::VENDOR_INTEL,
            device,
            revision,
            class,
            header_type,
        }
    }

    /// Constructs an AMD (`0x1022`) PCI function identity.
    pub const fn amd(device: u16, revision: u8, class: u32, header_type: u8) -> Self {
        Self {
            vendor: Self::VENDOR_AMD,
            device,
            revision,
            class,
            header_type,
        }
    }
}

/// Six 32-bit PCI base address registers with optional power-of-two sizing.
pub struct Bars {
    regs: [Reg<u32>; 6],
    mask: [u32; 6],
    flags: [u32; 6],
    w1c: [u32; 6],
    reset: [u32; 6],
}

impl Default for Bars {
    fn default() -> Self {
        Self {
            regs: Default::default(),
            mask: [0xffff_ffff; 6],
            flags: [0; 6],
            w1c: [0; 6],
            reset: [0; 6],
        }
    }
}

impl std::ops::Deref for Bars {
    type Target = [Reg<u32>; 6];

    fn deref(&self) -> &Self::Target {
        &self.regs
    }
}

impl Device for Bars {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut out = [0u8; 8];
        for (slot, i) in out[..width as usize].iter_mut().zip(0u64..) {
            let Some(byte_off) = offset.checked_add(i) else {
                break;
            };
            let Some(index) = usize::try_from(byte_off / BAR_BYTES).ok() else {
                continue;
            };
            let lane = usize::try_from(byte_off % BAR_BYTES).unwrap_or(0);
            *slot = self
                .regs
                .get(index)
                .map_or(0, |r| r.get().to_le_bytes()[lane]);
        }
        u64::from_le_bytes(out)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let access = BlockWrite::new(offset, width, value);
        for (index, reg) in self.regs.iter_mut().enumerate() {
            let reg_base = u64::try_from(index).unwrap_or(0) * BAR_BYTES;
            if let Some(part) = access.part(reg_base, BAR_BYTES) {
                let next = part.apply(
                    u64::from(reg.get()),
                    u64::from(self.mask[index]),
                    u64::from(self.w1c[index]),
                );
                let next_u32 = u32::try_from(next).unwrap_or(0);
                reg.set(next_u32 | self.flags[index]);
            }
        }
    }

    fn reset(&mut self) {
        for i in 0..6 {
            self.regs[i].set(self.reset[i] | self.flags[i]);
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("bar[{}]", offset / 4))
    }
}

/// The first 64 bytes of a type 0 configuration space.
///
/// For type 0 headers (`header_type & 0x7f == 0`), unconfigured BARs are
/// hardwired to read-only zero until configured with [`Header::set_io_bar`],
/// [`Header::set_mmio_bar`], or [`Header::set_mmio64_bar`]. Type 1 bridge
/// headers keep plain storage in offsets `0x10..0x28` (bus numbers/windows).
/// Type 2 CardBus bridge headers have their registers up to `0x2b` and Bridge
/// Control; their I/O windows (`0x2c..0x3c`) are not modelled and read zero.
#[derive(Device, Default)]
pub struct Header {
    #[reg(0x00, ro, reset = self.identity.vendor)]
    pub vendor: Reg<u16>,
    #[reg(0x02, ro, reset = self.identity.device)]
    pub device: Reg<u16>,
    #[reg(0x04, mask = 0x0547)]
    pub command: Reg<u16>,
    #[reg(0x06, w1c = 0xf900)]
    pub status: Reg<u16>,
    #[reg(0x08, ro, reset = u32::from(self.identity.revision) | self.identity.class << 8)]
    pub revision_class: Reg<u32>,
    #[reg(0x0c)]
    pub cache_line_size: Reg<u8>,
    #[reg(0x0d)]
    pub latency_timer: Reg<u8>,
    #[reg(0x0e, ro, reset = self.identity.header_type)]
    pub header_type: Reg<u8>,
    #[block(0x10, len = 0x18)]
    pub bar: Bars,
    // Memory Limit 1 in a type 2 header: a 4 KiB aligned window like the rest.
    #[reg(0x28, mask = if self.identity.header_type & 0x7f == 2 { 0xffff_f000 } else { 0xffff_ffff })]
    pub cardbus_cis: Reg<u32>,
    #[reg(0x2c, lock = self.identity.header_type & 0x7f == 2)]
    pub subsystem: Reg<u32>,
    #[reg(0x30, ro)]
    pub expansion_rom: Reg<u32>,
    #[reg(0x34, ro)]
    pub capabilities_ptr: Reg<u8>,
    #[reg(0x3c)]
    pub interrupt_line: Reg<u8>,
    #[reg(0x3d)]
    pub interrupt_pin: Reg<u8>,
    #[reg(0x3e, lock = self.identity.header_type & 0x7f == 0)]
    pub bridge_control: Reg<u16>,

    identity: Identity,
}

impl Header {
    pub fn new(identity: Identity) -> Self {
        let mut header = Self {
            identity,
            ..Self::default()
        };
        match identity.header_type & 0x7f {
            0 => header.bar.mask = [0; 6],
            2 => header.configure_cardbus_bridge(),
            _ => {}
        }
        header.reset();
        header
    }

    /// Returns the immutable PCI identity (`vendor`, `device`, `revision`, `class`, `header_type`).
    pub fn identity(&self) -> Identity {
        self.identity
    }

    /// Where the 64-bit MMIO BAR at `index` decodes, if firmware enabled
    /// memory decoding and assigned it an address.
    pub fn mmio64_base(&self, index: usize) -> Option<u64> {
        let low = u64::from(self.bar[index].get() & !0xf);
        let base = u64::from(self.bar[index + 1].get()) << 32 | low;
        (self.command.get() & CMD_MEM_ENABLE != 0 && base != 0).then_some(base)
    }

    /// Configures `bar[index]` as a standard PCI I/O BAR of power-of-two `size`.
    pub fn set_io_bar(&mut self, index: usize, size: u32) {
        assert!(size.is_power_of_two() && size >= 4);
        self.bar.mask[index] = !(size - 1);
        self.bar.flags[index] = 1;
        self.bar.regs[index].set(1);
    }

    /// Marks `index` as an unimplemented BAR (reads as zero, ignores writes).
    pub fn set_unused_bar(&mut self, index: usize) {
        self.bar.mask[index] = 0;
        self.bar.flags[index] = 0;
        self.bar.regs[index].set(0);
    }

    /// Configures `bar[index]` as a 32-bit PCI MMIO BAR of power-of-two `size`.
    pub fn set_mmio_bar(&mut self, index: usize, size: u32) {
        self.set_mmio_bar_flags(index, size, 0);
    }

    /// Configures `bar[index]` as a PCI MMIO BAR with explicit type/prefetchable
    /// low bits (bits 3:1, e.g. `0x08` for prefetchable).
    pub fn set_mmio_bar_flags(&mut self, index: usize, size: u32, flags: u32) {
        assert!(size.is_power_of_two() && size >= 16);
        assert!(flags & !0x0e == 0);
        self.bar.mask[index] = !(size - 1);
        self.bar.flags[index] = flags;
        self.bar.regs[index].set(flags);
    }

    /// Configures `bar[index]` and `bar[index + 1]` as a 64-bit PCI MMIO BAR.
    pub fn set_mmio64_bar(&mut self, index: usize, size: u32, prefetchable: bool) {
        assert!(index + 1 < 6);
        let flags = 0x04 | if prefetchable { 0x08 } else { 0 };
        self.set_mmio_bar_flags(index, size, flags);
        self.bar.mask[index + 1] = 0xffff_ffff;
        self.bar.flags[index + 1] = 0;
        self.bar.regs[index + 1].set(0);
    }

    /// Lays out `0x10..0x28` of a Type 2 CardBus bridge header: the 4 KiB
    /// socket register BAR, a read-only zero Capabilities Pointer (`0x14`)
    /// with W1C Secondary Status (`0x16`), bus numbers (`0x18`), and the
    /// 4 KiB aligned memory windows (`0x1c`).
    fn configure_cardbus_bridge(&mut self) {
        self.set_mmio_bar(0, 0x1000);
        self.bar.mask[1] = 0;
        self.bar.w1c[1] = u32::from(STATUS_W1C_MASK) << 16;
        self.bar.mask[3..].fill(0xffff_f000);
    }

    /// Configures Type 1 PCI-to-PCI bridge header fields (`0x10..0x27`):
    /// disables `BAR0`/`BAR1`, makes Secondary Status (`0x1e`) W1C, and enforces
    /// standard alignment/64-bit bits on Memory Base/Limit (`0x20`) and
    /// Prefetchable Memory Base/Limit (`0x24`, initialized disabled with base > limit).
    pub fn configure_type1_bridge(&mut self) {
        self.set_unused_bar(0);
        self.set_unused_bar(1);
        // 0x1c: I/O Base/Limit (lower 16 bits writable); 0x1e: Secondary Status (W1C)
        self.bar.mask[3] = 0x0000_ffff;
        self.bar.w1c[3] = u32::from(STATUS_W1C_MASK) << 16;
        // 0x20: Memory Base/Limit (bits 3:0 read-only 0)
        self.bar.mask[4] = 0xfff0_fff0;
        self.bar.flags[4] = 0;
        // 0x24: Prefetchable Memory Base/Limit (bits 3:0 read-only 1 => 64-bit capable)
        // Initialize disabled with base > limit (0x0010 / 0x0000) so it doesn't decode 0..0xfffff.
        self.bar.mask[5] = 0xfff0_fff0;
        self.bar.flags[5] = 0x0001_0001;
        self.bar.reset[5] = 0x0001_0011;
        self.bar.regs[5].set(0x0001_0011);
    }
}

/// A function with nothing behind its device-specific registers: they hold
/// what firmware writes.
#[derive(Device)]
pub struct Function {
    #[block(0x00, len = 0x40)]
    pub header: Header,
    #[block(0x40, len = 0xc0)]
    pub specific: Latch<0xc0>,
}

impl Function {
    pub fn new(identity: Identity) -> Self {
        Self {
            header: Header::new(identity),
            specific: Latch::default(),
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct PcieRootPortState {
    cap_offset: u64,
    cap_header: u32,
    link_cap: u32,
    link_status: u16,
    slot_status: u16,
    root_cap: u16,
    root_ctl: u16,
}

/// PCI MSI, 64-bit address, no per-vector masking. The device decides
/// when to issue a message. The interrupt remapper sees the original data.
#[derive(Default, Device)]
pub struct Msi64 {
    #[reg(0, ro)]
    header: Reg<u16>,
    #[reg(2, mask = 0x71)]
    control: Reg<u16>,
    #[reg(4, mask = 0xffff_fffc)]
    addr_lo: Reg<u32>,
    #[reg(8)]
    addr_hi: Reg<u32>,
    #[reg(12)]
    data: Reg<u16>,
}

impl Msi64 {
    pub fn new(next: u8, log2_messages: u8) -> Self {
        let mut msi = Self::default();
        msi.header.set(5 | u16::from(next) << 8);
        msi.control.set(0x80 | u16::from(log2_messages) << 1);
        msi
    }

    pub fn message(&self) -> Option<(u64, u16)> {
        let address = u64::from(self.addr_lo.get()) | u64::from(self.addr_hi.get()) << 32;
        (self.control.get() & 1 != 0).then_some((address, self.data.get()))
    }
}

/// PCI PM 1.2. The Lotus root port and SSD both advertise PME from D0,
/// D3hot and D3cold (PMC 0xc803). The platform removes power, not PMCSR.
#[derive(Default, Device)]
struct PowerManagement {
    #[reg(0, ro)]
    header: Reg<u16>,
    #[reg(2, ro)]
    capabilities: Reg<u16>,
    #[reg(4, mask = 0x0103, w1c = 0x8000)]
    control: Reg<u16>,
}

/// A PCIe function with 4 KiB extended configuration space (`0x000..0xfff`).
pub struct PcieFunction {
    pub header: Header,
    pub specific: Latch<0xfc0>,
    /// Optional PCIe Root Port capability state (`cap_id = 0x10`, `cap_offset >= 0x40`).
    pcie_root_port: Option<PcieRootPortState>,
    pm: Option<(u64, PowerManagement)>,
    msi: Option<(u64, Msi64)>,
}

impl PcieFunction {
    pub fn new(identity: Identity) -> Self {
        Self {
            header: Header::new(identity),
            specific: Latch::default(),
            pcie_root_port: None,
            pm: None,
            msi: None,
        }
    }

    /// Prepend an MSI capability for `1 << log2_messages` vectors to the
    /// existing list.
    pub fn configure_msi(&mut self, offset: u8, log2_messages: u8) {
        let msi = Msi64::new(self.header.capabilities_ptr.get(), log2_messages);
        self.header.capabilities_ptr.set(offset);
        let status = self.header.status.get() | 0x10;
        self.header.status.set(status);
        self.msi = Some((offset.into(), msi));
    }

    pub fn msi_message(&self) -> Option<(u64, u16)> {
        self.msi.as_ref()?.1.message()
    }

    /// Prepend a PM capability to the existing capability list.
    pub fn configure_pm(&mut self, offset: u8, capabilities: u16) {
        let mut pm = PowerManagement::default();
        pm.header
            .set(1 | u16::from(self.header.capabilities_ptr.get()) << 8);
        pm.capabilities.set(capabilities);
        self.header.capabilities_ptr.set(offset);
        let status = self.header.status.get() | 0x10;
        self.header.status.set(status);
        self.pm = Some((offset.into(), pm));
    }

    pub fn in_d0(&self) -> bool {
        self.pm
            .as_ref()
            .is_none_or(|(_, pm)| pm.control.get() & 3 == 0)
    }

    pub fn in_d3hot(&self) -> bool {
        self.pm
            .as_ref()
            .is_some_and(|(_, pm)| pm.control.get() & 3 == 3)
    }

    /// Check the exact PMCSR address registered by platform firmware.
    pub fn d3hot_at(&self, offset: u8) -> bool {
        self.pm
            .as_ref()
            .is_some_and(|(base, _)| *base + 4 == u64::from(offset))
            && self.in_d3hot()
    }

    /// Configures a PCIe Root Port capability (`cap_id = 0x10`) at `cap_offset`
    /// (`>= 0x40`) with read-only Link Status (`cap_offset + 0x12`), static
    /// Slot Status (`cap_offset + 0x1a`, no hotplug events) and Root Capabilities
    /// (`cap_offset + 0x1e`, bit 0 = CRS Software Visibility).
    pub fn configure_pcie_root_port(
        &mut self,
        cap_offset: u64,
        link_cap: u32,
        link_status: u16,
        slot_status: u16,
    ) {
        let status = self.header.status.get() | PCI_STATUS_CAP_LIST;
        self.header.status.set(status);
        let next = self.header.capabilities_ptr.get();
        let cap_header = u32::from_le_bytes([
            PCIE_CAP_ID,
            next,
            PCIE_CAP_FLAGS_ROOT_PORT[0],
            PCIE_CAP_FLAGS_ROOT_PORT[1],
        ]);
        let ptr = u8::try_from(cap_offset).expect("capability offset fits in u8");
        self.header.capabilities_ptr.set(ptr);
        let base = cap_offset - HEADER_LEN;
        self.specific.write(base, Width::B4, u64::from(cap_header));
        self.specific
            .write(base + PCIE_CAP_LINK_CAP_OFF, Width::B4, u64::from(link_cap));
        self.specific.write(
            base + PCIE_CAP_LINK_STS_OFF,
            Width::B2,
            u64::from(link_status),
        );
        self.specific.write(
            base + PCIE_CAP_SLOT_STS_OFF,
            Width::B2,
            u64::from(slot_status),
        );
        let root_cap = 0x0001u16; // Bit 0: CRS Software Visibility
        self.specific
            .write(base + PCIE_CAP_ROOT_CAP_OFF, Width::B2, u64::from(root_cap));
        self.pcie_root_port = Some(PcieRootPortState {
            cap_offset,
            cap_header,
            link_cap,
            link_status,
            slot_status,
            root_cap,
            root_ctl: 0,
        });
    }

    /// Data Link Layer Link Active, as reported in the PCIe capability.
    pub fn link_active(&self) -> bool {
        self.pcie_root_port
            .is_some_and(|rp| rp.link_status & 0x2000 != 0)
    }

    /// Change the device-side PCIe status without reinitializing any of the
    /// root port controls, bus numbers or apertures programmed by firmware.
    pub fn set_link_status(&mut self, link_status: u16, slot_status: u16) {
        let rp = self.pcie_root_port.as_mut().expect("PCIe root port");
        rp.link_status = link_status;
        rp.slot_status = slot_status;
        self.specific
            .write(rp.cap_offset + 0x12 - 0x40, Width::B2, link_status.into());
        self.specific
            .write(rp.cap_offset + 0x1a - 0x40, Width::B2, slot_status.into());
    }

    /// Overrides the read-only Link Capabilities register (`cap + 0x0c`).
    pub fn set_link_capabilities(&mut self, link_cap: u32) {
        let rp = self.pcie_root_port.as_mut().expect("PCIe root port");
        rp.link_cap = link_cap;
        self.specific.write(
            rp.cap_offset - HEADER_LEN + PCIE_CAP_LINK_CAP_OFF,
            Width::B4,
            link_cap.into(),
        );
    }

    /// Overrides the read-only PCIe Root Capabilities register (`cap + 0x1e`).
    pub fn set_root_capabilities(&mut self, root_cap: u16) {
        if let Some(rp) = &mut self.pcie_root_port {
            rp.root_cap = root_cap;
            self.specific
                .write(rp.cap_offset + 0x1e - 0x40, Width::B2, u64::from(root_cap));
        }
    }

    /// Returns whether this Root Port advertises CRS Software Visibility
    /// (`Root Capabilities` bit 0) and has it enabled (`Root Control` bit 4).
    pub fn crs_sv_enabled(&self) -> bool {
        self.pcie_root_port
            .is_some_and(|rp| (rp.root_cap & 0x0001) != 0 && (rp.root_ctl & 0x0010) != 0)
    }
}

impl PcieFunction {
    fn read_single(&mut self, offset: u64, width: Width) -> Option<u64> {
        let end = offset.checked_add(width.bytes())?;
        if let Some((base, msi)) = &mut self.msi
            && overlap(offset, width, *base, MSI_CAP_LEN).is_some()
        {
            return (offset >= *base && end <= *base + MSI_CAP_LEN)
                .then(|| msi.read(offset - *base, width));
        }
        if let Some((base, pm)) = &mut self.pm
            && overlap(offset, width, *base, PM_CAP_LEN).is_some()
        {
            return (offset >= *base && end <= *base + PM_CAP_LEN)
                .then(|| pm.read(offset - *base, width));
        }
        if end <= HEADER_LEN {
            return Some(self.header.read(offset, width));
        }
        if offset >= HEADER_LEN {
            return Some(self.specific.read(offset - HEADER_LEN, width));
        }
        None
    }

    fn write_single(&mut self, offset: u64, width: Width, value: u64) -> bool {
        let Some(end) = offset.checked_add(width.bytes()) else {
            return true;
        };
        if let Some((base, msi)) = &mut self.msi
            && overlap(offset, width, *base, MSI_CAP_LEN).is_some()
        {
            if offset >= *base && end <= *base + MSI_CAP_LEN {
                msi.write(offset - *base, width, value);
                return true;
            }
            return false;
        }
        if let Some((base, pm)) = &mut self.pm
            && overlap(offset, width, *base, PM_CAP_LEN).is_some()
        {
            if offset >= *base && end <= *base + PM_CAP_LEN {
                pm.write(offset - *base, width, value);
                return true;
            }
            return false;
        }
        if end <= HEADER_LEN {
            self.header.write(offset, width, value);
            return true;
        }
        if offset >= HEADER_LEN {
            self.specific.write(offset - HEADER_LEN, width, value);
            if let Some(rp) = &mut self.pcie_root_port
                && offset < rp.cap_offset + PCIE_CAP_LEN
                && end > rp.cap_offset
            {
                let base = rp.cap_offset - HEADER_LEN;
                self.specific
                    .write(base, Width::B4, u64::from(rp.cap_header));
                self.specific.write(
                    base + PCIE_CAP_LINK_CAP_OFF,
                    Width::B4,
                    u64::from(rp.link_cap),
                );
                self.specific.write(
                    base + PCIE_CAP_LINK_STS_OFF,
                    Width::B2,
                    u64::from(rp.link_status),
                );
                self.specific.write(
                    base + PCIE_CAP_SLOT_STS_OFF,
                    Width::B2,
                    u64::from(rp.slot_status),
                );
                self.specific.write(
                    base + PCIE_CAP_ROOT_CAP_OFF,
                    Width::B2,
                    u64::from(rp.root_cap),
                );
                let ctl = self
                    .specific
                    .read(base + PCIE_CAP_ROOT_CTL_OFF, Width::B2)
                    .to_le_bytes();
                rp.root_ctl = u16::from_le_bytes([ctl[0], ctl[1]]);
            }
            return true;
        }
        false
    }
}

impl Device for PcieFunction {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        if let Some(value) = self.read_single(offset, width) {
            return value;
        }
        let mut out = [0u8; 8];
        for (slot, addr) in out[..width as usize].iter_mut().zip(offset..) {
            *slot = self
                .read_single(addr, Width::B1)
                .map_or(0, |b| b.to_le_bytes()[0]);
        }
        u64::from_le_bytes(out)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if self.write_single(offset, width, value) {
            return;
        }
        for (&byte, addr) in value.to_le_bytes()[..width as usize].iter().zip(offset..) {
            self.write_single(addr, Width::B1, u64::from(byte));
        }
    }

    fn reset(&mut self) {
        let pin = self.header.interrupt_pin.get();
        let cap_ptr = self.header.capabilities_ptr.get();
        let cap_status = self.header.status.get() & PCI_STATUS_CAP_LIST;
        self.header.reset();
        self.header.interrupt_pin.set(pin);
        self.header.capabilities_ptr.set(cap_ptr);
        self.header.status.set(cap_status);
        self.specific.reset();
        if let Some((_, msi)) = &mut self.msi {
            // Preserve RO capability bits (bit 7 = 64-bit, bits 3:1 = MMC);
            // clear only the writable bits matching #[reg(2, mask = 0x71)].
            let ctrl = msi.control.get() & !0x71;
            msi.control.set(ctrl);
            msi.addr_lo.set(0);
            msi.addr_hi.set(0);
            msi.data.set(0);
        }
        if let Some((_, pm)) = &mut self.pm {
            pm.control.set(0);
        }
        if let Some(rp) = &mut self.pcie_root_port {
            rp.root_ctl = 0;
            let base = rp.cap_offset - HEADER_LEN;
            self.specific
                .write(base, Width::B4, u64::from(rp.cap_header));
            self.specific.write(
                base + PCIE_CAP_LINK_CAP_OFF,
                Width::B4,
                u64::from(rp.link_cap),
            );
            self.specific.write(
                base + PCIE_CAP_LINK_STS_OFF,
                Width::B2,
                u64::from(rp.link_status),
            );
            self.specific.write(
                base + PCIE_CAP_SLOT_STS_OFF,
                Width::B2,
                u64::from(rp.slot_status),
            );
            self.specific.write(
                base + PCIE_CAP_ROOT_CAP_OFF,
                Width::B2,
                u64::from(rp.root_cap),
            );
        }
    }
}

/// Configuration mechanism #1: the address register at port CF8h. Data
/// accesses at CFCh to CFFh go to the register it selects.
///
/// As a [`Device`] it is the address register itself. Only a 32-bit access
/// reaches it; narrower ones belong to whatever else is decoded there.
#[derive(Debug, Default)]
pub struct ConfigAddress(u32);

impl ConfigAddress {
    pub const PORT: u16 = 0xcf8;
    pub const DATA: u16 = 0xcfc;

    /// The function and register a data access at `port` reaches, if the
    /// address register enables configuration cycles.
    pub fn target(&self, port: u16) -> Option<(Bdf, u64)> {
        let enabled = self.0 & 1 << 31 != 0;
        let bdf = Bdf::new(
            (self.0 >> 16) as u8,
            (self.0 >> 11 & 0x1f) as u8,
            (self.0 >> 8 & 7) as u8,
        );
        let register = u64::from(self.0 & 0xfc) + u64::from(port - Self::DATA);
        enabled.then_some((bdf, register))
    }
}

impl Device for ConfigAddress {
    fn read(&mut self, _offset: u64, _width: Width) -> u64 {
        self.0.into()
    }

    fn write(&mut self, _offset: u64, _width: Width, value: u64) {
        self.0 = value as u32 & 0x80ff_fffc;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mechanism_one_addresses_a_register() {
        let mut address = ConfigAddress::default();
        assert_eq!(address.target(0xcfc), None);
        address.write(0, Width::B4, 0x8000_f8f3);
        assert_eq!(address.target(0xcfe), Some((Bdf::new(0, 0x1f, 0), 0xf2)));
        assert_eq!(Bdf::new(0, 0x1f, 0).to_string(), "00:1f.0");
    }

    #[test]
    fn the_header_reports_its_identity_and_keeps_it() {
        let mut function = Function::new(Identity {
            vendor: 0x8086,
            device: 0x27b9,
            revision: 2,
            class: 0x06_01_00,
            header_type: 0x80,
        });
        function.write(0, Width::B4, 0);
        assert_eq!(function.read(0, Width::B4), 0x27b9_8086);
        assert_eq!(function.read(8, Width::B4), 0x0601_0002);
        assert_eq!(function.read(0xe, Width::B1), 0x80);
        function.write(0xf0, Width::B4, 0xfed1_c001);
        assert_eq!(function.read(0xf0, Width::B4), 0xfed1_c001);
        assert_eq!(function.name(0x04).as_deref(), Some("header.command"));
    }

    #[test]
    fn bar_sizing_masks_low_bits_and_preserves_type_flags() {
        let mut function = Function::new(Identity::default());
        function.header.set_io_bar(4, 32);
        function.header.set_mmio_bar(5, 0x400);

        // Sizing probes (write all-ones) report alignment mask + type flag.
        function.write(0x20, Width::B4, 0xffff_ffff);
        assert_eq!(function.read(0x20, Width::B4), 0xffff_ffe1);
        function.write(0x24, Width::B4, 0xffff_ffff);
        assert_eq!(function.read(0x24, Width::B4), 0xffff_fc00);

        // Programming bases preserves alignment and I/O space bit.
        function.write(0x20, Width::B4, 0x1100);
        assert_eq!(function.read(0x20, Width::B4), 0x1101);
        function.write(0x24, Width::B4, 0xfe00_0400);
        assert_eq!(function.read(0x24, Width::B4), 0xfe00_0400);
    }

    #[test]
    fn type0_bars_default_unused_and_mmio64_sizes_both_dwords() {
        let mut function = Function::new(Identity::default());
        // Unconfigured type 0 BARs are hardwired read-only zero.
        function.write(0x10, Width::B4, 0xffff_ffff);
        assert_eq!(function.read(0x10, Width::B4), 0);

        // 64-bit prefetchable BAR at index 2 (256 MiB) and non-prefetchable at 0 (1 MiB).
        function.header.set_mmio64_bar(0, 1024 * 1024, false);
        function.header.set_mmio64_bar(2, 256 * 1024 * 1024, true);
        function.write(0x10, Width::B4, 0xffff_ffff);
        function.write(0x14, Width::B4, 0xffff_ffff);
        assert_eq!(function.read(0x10, Width::B4), 0xfff0_0004);
        assert_eq!(function.read(0x14, Width::B4), 0xffff_ffff);

        function.write(0x18, Width::B4, 0xffff_ffff);
        function.write(0x1c, Width::B4, 0xffff_ffff);
        assert_eq!(function.read(0x18, Width::B4), 0xf000_000c);
        assert_eq!(function.read(0x1c, Width::B4), 0xffff_ffff);

        // Explicitly clearing a BAR returns it to read-only zero.
        function.header.set_unused_bar(0);
        function.write(0x10, Width::B4, 0xffff_ffff);
        assert_eq!(function.read(0x10, Width::B4), 0);

        // Expansion ROM (0x30), Capabilities Ptr (0x34), and Type 0 0x3e are read-only.
        function.write(0x30, Width::B4, 0xffff_ffff);
        function.write(0x34, Width::B1, 0x58);
        function.write(0x3e, Width::B2, 0xffff);
        assert_eq!(function.read(0x30, Width::B4), 0);
        assert_eq!(function.read(0x34, Width::B1), 0);
        assert_eq!(function.read(0x3e, Width::B2), 0);
    }

    #[test]
    fn pcie_root_port_preserves_readonly_link_status() {
        let mut rp = PcieFunction::new(Identity {
            vendor: 0x1022,
            device: 0x14ed,
            class: 0x06_04_00,
            header_type: 0x01,
            ..Identity::default()
        });
        rp.header.configure_type1_bridge();
        rp.configure_pcie_root_port(0x58, 0x0010_0044, 0x2044, 0x0040);
        // 32-bit write to Link Control (0x68) + Link Status (0x6a) must not clobber Link Status.
        rp.write(0x68, Width::B4, 0xffff_ffff);
        assert_eq!(rp.read(0x68, Width::B2), 0xffff);
        assert_eq!(rp.read(0x6a, Width::B2), 0x2044);
        assert_eq!(rp.read(0x6b, Width::B1) & 0x28, 0x20); // DLLLA=1, LT=0
    }

    #[test]
    fn cardbus_bridge_has_type_2_registers() {
        let mut header = Header::new(Identity {
            vendor: 0x1180,
            device: 0x0476,
            revision: 0,
            class: 0x06_07_00,
            header_type: 0x82,
        });
        header.write(0x10, Width::B4, 0xffff_ffff);
        assert_eq!(header.read(0x10, Width::B4), 0xffff_f000);
        header.write(0x14, Width::B4, 0xffff_ffff);
        assert_eq!(header.read(0x14, Width::B4), 0);
        for window in (0x1c..0x2c).step_by(4) {
            header.write(window, Width::B4, 0xffff_ffff);
            assert_eq!(header.read(window, Width::B4), 0xffff_f000);
        }
        for io_window in (0x2c..0x3c).step_by(4) {
            header.write(io_window, Width::B4, 0xffff_ffff);
            assert_eq!(header.read(io_window, Width::B4), 0);
        }
        header.write(0x3e, Width::B2, 0x0040);
        assert_eq!(header.read(0x3e, Width::B2), 0x0040);
    }
}
