//! Direct-boot PCI/PCIe test chipset for running firmware (e.g. CrabEFI) against
//! strict [`femu_usb`](crate) host controllers without a coreboot ROM.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::io::{self, Write};
use std::rc::Rc;

use femu_bus::{Clock, Device, Hit, Ram, Width};
use femu_pc::uart::Uart;
use femu_pc::{Access, Chipset, CpuModel, Machine, Trace};
use femu_pci::{Bdf, ConfigAddress, Identity, PcieFunction};
use femu_x86::{Segment, Table, seg};

use crate::ehci::{EHCI_MMIO_LEN, EhciController};
use crate::ohci::{OHCI_MMIO_LEN, OhciController};
use crate::uhci::{UHCI_IO_LEN, UhciController};
use crate::xhci::{XHCI_MMIO_LEN, XhciController};

/// Shared in-memory UART sink so tests can inspect serial output live.
#[derive(Clone, Default)]
pub struct SerialCapture(Rc<RefCell<Vec<u8>>>);

impl SerialCapture {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn text(&self) -> String {
        String::from_utf8_lossy(&self.0.borrow()).into_owned()
    }

    pub fn len(&self) -> usize {
        self.0.borrow().len()
    }

    pub fn is_empty(&self) -> bool {
        self.0.borrow().is_empty()
    }
}

impl Write for SerialCapture {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.0.borrow_mut().extend_from_slice(buf);
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// Any supported strict USB host controller plugged into [`UsbTestChipset`].
pub enum UsbHost {
    Xhci(Box<XhciController>),
    Ehci(EhciController),
    Ohci(OhciController),
    Uhci(UhciController),
}

impl UsbHost {
    fn pci_device(&mut self) -> &mut dyn Device {
        match self {
            Self::Xhci(c) => &mut c.pci,
            Self::Ehci(c) => &mut c.pci,
            Self::Ohci(c) => &mut c.pci,
            Self::Uhci(c) => &mut c.pci,
        }
    }

    fn mmio_window(&self) -> Option<(u64, u64)> {
        match self {
            Self::Xhci(c) => {
                let lo = u64::from(c.pci.header.bar[0].get() & !0xf);
                let hi = u64::from(c.pci.header.bar[1].get());
                let base = lo | (hi << 32);
                (base != 0).then_some((base, XHCI_MMIO_LEN))
            }
            Self::Ehci(c) => {
                let base = u64::from(c.pci.header.bar[0].get() & !0xf);
                (base != 0).then_some((base, EHCI_MMIO_LEN))
            }
            Self::Ohci(c) => {
                let base = u64::from(c.pci.header.bar[0].get() & !0xf);
                (base != 0).then_some((base, OHCI_MMIO_LEN))
            }
            Self::Uhci(_) => None,
        }
    }

    fn io_window(&self) -> Option<(u16, u16)> {
        match self {
            Self::Uhci(c) => {
                let base = (c.pci.header.bar[4].get() & !0x3) as u16;
                (base != 0).then_some((base, UHCI_IO_LEN as u16))
            }
            _ => None,
        }
    }

    fn io_or_mmio_device(&mut self) -> &mut dyn Device {
        match self {
            Self::Xhci(c) => c.as_mut(),
            Self::Ehci(c) => c,
            Self::Ohci(c) => c,
            Self::Uhci(c) => c,
        }
    }

    fn label(&self) -> &'static str {
        match self {
            Self::Xhci(_) => "xhci",
            Self::Ehci(_) => "ehci",
            Self::Ohci(_) => "ohci",
            Self::Uhci(_) => "uhci",
        }
    }

    fn process(&mut self, ram: &mut Ram) {
        match self {
            Self::Xhci(c) => c.process(ram),
            Self::Ehci(c) => c.process(ram),
            Self::Ohci(c) => c.process(ram),
            Self::Uhci(c) => c.process(ram),
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        match self {
            Self::Xhci(c) => c.next_event_ns(),
            Self::Ehci(c) => c.next_event_ns(),
            Self::Ohci(c) => c.next_event_ns(),
            Self::Uhci(c) => c.next_event_ns(),
        }
    }

    pub fn take_violations(&mut self) -> Vec<String> {
        match self {
            Self::Xhci(c) => c.take_violations().into_iter().map(|v| v.to_string()).collect(),
            Self::Ehci(c) => c.take_violations().into_iter().map(|v| v.to_string()).collect(),
            Self::Ohci(c) => c.take_violations().into_iter().map(|v| format!("OHCI {v}")).collect(),
            Self::Uhci(c) => c.take_violations().into_iter().map(|v| format!("UHCI {v}")).collect(),
        }
    }

    pub fn set_handoff_quiesced(&mut self, quiesced: bool) {
        match self {
            Self::Xhci(c) => c.set_handoff_quiesced(quiesced),
            Self::Ehci(c) => c.set_handoff_quiesced(quiesced),
            Self::Ohci(c) => c.set_handoff_quiesced(quiesced),
            Self::Uhci(c) => c.set_handoff_quiesced(quiesced),
        }
    }

    pub fn check_quiesced(&mut self) -> Result<(), Vec<String>> {
        match self {
            Self::Xhci(c) => c.check_quiesced(),
            Self::Ehci(c) => c.check_quiesced(),
            Self::Ohci(c) => c.check_quiesced(),
            Self::Uhci(c) => c.check_quiesced(),
        }
    }
}

/// Minimal x86 PCI/PCIe chipset for running CrabEFI against pluggable USB controllers.
pub struct UsbTestChipset {
    pub ram: Ram,
    pub uart: Uart,
    pub serial: SerialCapture,
    pci_addr: ConfigAddress,
    host_bridge: PcieFunction,
    bridges: BTreeMap<Bdf, PcieFunction>,
    pub hosts: BTreeMap<Bdf, UsbHost>,
    next_mmio32: u64,
    next_io: u16,
}

impl UsbTestChipset {
    pub fn new(ram_bytes: usize) -> Self {
        let serial = SerialCapture::new();
        let uart = Uart::new(Box::new(serial.clone()));
        let host_bridge = PcieFunction::new(Identity {
            vendor: 0x8086,
            device: 0x29c0, // Q35 host bridge
            revision: 0x00,
            class: 0x06_00_00,
            header_type: 0,
        });
        Self {
            ram: Ram::new(ram_bytes),
            uart,
            serial,
            pci_addr: ConfigAddress::default(),
            host_bridge,
            bridges: BTreeMap::new(),
            hosts: BTreeMap::new(),
            next_mmio32: 0xe000_0000,
            next_io: 0xc000,
        }
    }

    /// Adds a Type 1 PCI-to-PCI bridge at `bdf` forwarding `secondary_bus..=subordinate_bus`.
    pub fn add_pcie_bridge(&mut self, bdf: Bdf, secondary_bus: u8, subordinate_bus: u8) {
        let mut bridge = PcieFunction::new(Identity {
            vendor: 0x8086,
            device: 0x2940,
            revision: 0x00,
            class: 0x06_04_00,
            header_type: 0x01,
        });
        bridge.header.configure_type1_bridge();
        // Bus numbers at 0x18: primary=0, secondary, subordinate
        let bus_reg = u32::from(bdf.bus)
            | (u32::from(secondary_bus) << 8)
            | (u32::from(subordinate_bus) << 16);
        bridge.write(0x18, Width::B4, u64::from(bus_reg));
        // Memory base/limit covering 0xe000_0000..0xf000_0000
        bridge.write(0x20, Width::B4, 0xeff0_e000);
        bridge.write(0x04, Width::B2, 0x0007); // IO | MEM | BME
        self.bridges.insert(bdf, bridge);
    }

    /// Plugs a USB host controller at `bdf` and pre-assigns its BAR and PCI Command bits.
    pub fn add_usb_host(&mut self, bdf: Bdf, mut host: UsbHost) {
        match &mut host {
            UsbHost::Xhci(c) => {
                let base = (self.next_mmio32 + (XHCI_MMIO_LEN - 1)) & !(XHCI_MMIO_LEN - 1);
                self.next_mmio32 = base + XHCI_MMIO_LEN;
                c.pci.write(0x10, Width::B4, base & 0xffff_ffff);
                c.pci.write(0x14, Width::B4, base >> 32);
                c.pci.write(0x04, Width::B2, 0x0006); // MEM | BME
            }
            UsbHost::Ehci(c) => {
                let base = (self.next_mmio32 + (EHCI_MMIO_LEN - 1)) & !(EHCI_MMIO_LEN - 1);
                self.next_mmio32 = base + EHCI_MMIO_LEN;
                c.pci.write(0x10, Width::B4, base);
                c.pci.write(0x04, Width::B2, 0x0006); // MEM | BME
            }
            UsbHost::Ohci(c) => {
                let base = (self.next_mmio32 + (OHCI_MMIO_LEN - 1)) & !(OHCI_MMIO_LEN - 1);
                self.next_mmio32 = base + OHCI_MMIO_LEN;
                c.pci.write(0x10, Width::B4, base);
                c.pci.write(0x04, Width::B2, 0x0006); // MEM | BME
            }
            UsbHost::Uhci(c) => {
                let base = (self.next_io + 31) & !31;
                self.next_io = base + 32;
                c.pci.write(0x20, Width::B4, u64::from(base));
                c.pci.write(0x04, Width::B2, 0x0005); // IO | BME
            }
        }
        self.hosts.insert(bdf, host);
    }

    pub fn take_all_violations(&mut self) -> Vec<String> {
        let mut out = Vec::new();
        for (bdf, host) in &mut self.hosts {
            for v in host.take_violations() {
                out.push(format!("{bdf}: {v}"));
            }
        }
        out
    }

    pub fn set_all_handoff_quiesced(&mut self, quiesced: bool) {
        for host in self.hosts.values_mut() {
            host.set_handoff_quiesced(quiesced);
        }
    }

    pub fn check_all_quiesced(&mut self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        for (bdf, host) in &mut self.hosts {
            if let Err(list) = host.check_quiesced() {
                for e in list {
                    errs.push(format!("{bdf}: {e}"));
                }
            }
        }
        if errs.is_empty() { Ok(()) } else { Err(errs) }
    }
}

impl Chipset for UsbTestChipset {
    fn memory(&mut self, addr: u64, _access: Access) -> Option<Hit<'_>> {
        if addr < self.ram.len() as u64 {
            return Some(Hit::new(&mut self.ram, addr, "ram").quiet());
        }
        for host in self.hosts.values_mut() {
            if let Some((base, len)) = host.mmio_window()
                && let Some(off) = addr.checked_sub(base).filter(|o| *o < len)
            {
                let label = host.label();
                return Some(Hit::new(host.io_or_mmio_device(), off, label));
            }
        }
        None
    }

    fn port(&mut self, port: u16, width: Width) -> Option<Hit<'_>> {
        if (0x3f8..0x400).contains(&port) {
            return Some(Hit::new(&mut self.uart, u64::from(port - 0x3f8), "uart").quiet());
        }
        if port == ConfigAddress::PORT && width == Width::B4 {
            return Some(Hit::new(&mut self.pci_addr, 0, "pci_addr").quiet());
        }
        if (ConfigAddress::DATA..ConfigAddress::DATA + 4).contains(&port)
            && let Some((bdf, reg)) = self.pci_addr.target(port)
        {
            if bdf == Bdf::new(0, 0, 0) {
                return Some(Hit::new(&mut self.host_bridge, reg, "host_bridge").quiet());
            }
            if let Some(bridge) = self.bridges.get_mut(&bdf) {
                return Some(Hit::new(bridge, reg, "pcie_bridge").quiet());
            }
            if self.hosts.contains_key(&bdf) {
                let host = self.hosts.get_mut(&bdf).unwrap();
                return Some(Hit::new(host.pci_device(), reg, "usb_pci").quiet());
            }
        }
        for host in self.hosts.values_mut() {
            if let Some((base, len)) = host.io_window()
                && let Some(off) = port.checked_sub(base).filter(|o| *o < len)
            {
                let label = host.label();
                return Some(Hit::new(host.io_or_mmio_device(), u64::from(off), label));
            }
        }
        None
    }

    fn peek(&mut self, addr: u64, _access: Access, buf: &mut [u8]) -> usize {
        let Some(bytes) = self.ram.bytes() else {
            return 0;
        };
        let Ok(start) = usize::try_from(addr) else {
            return 0;
        };
        if start >= bytes.len() {
            return 0;
        }
        let len = (bytes.len() - start).min(buf.len());
        buf[..len].copy_from_slice(&bytes[start..start + len]);
        len
    }

    fn tick(&mut self) {
        let ram = &mut self.ram;
        for host in self.hosts.values_mut() {
            host.process(ram);
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        self.hosts
            .values()
            .filter_map(UsbHost::next_event_ns)
            .min()
    }
}

/// One loadable ELF `PT_LOAD` segment for [`load_coreboot_payload`].
pub struct LoadSegment<'a> {
    pub paddr: u64,
    pub data: &'a [u8],
    pub memsz: usize,
}

/// Default x86-64 CPU model for CrabEFI direct-boot tests (1 GHz constant TSC).
pub fn test_cpu_model() -> CpuModel {
    fn cpuid(leaf: u32, _subleaf: u32) -> [u32; 4] {
        match leaf {
            0 => [1, 0x756e_6547, 0x6c65_746e, 0x4965_6e69], // GenuineIntel
            1 => [0x0002_06a7, 0, 0x0000_0001, 0x0780_fbff], // SSE2 + TSC + APIC + PAE
            0x8000_0000 => [0x8000_0008, 0, 0, 0],
            0x8000_0001 => [0, 0, 0, 0x2010_0800], // LM + NX + SYSCALL
            0x8000_0007 => [0, 0, 0, 1 << 8],      // Invariant TSC
            0x8000_0008 => [0x0000_3028, 0, 0, 0], // 40-bit phys, 48-bit virt
            _ => [0; 4],
        }
    }

    CpuModel {
        signature: 0x0002_06a7,
        cpuid,
        msrs: Vec::new(),
        cores: 1,
        tsc_mhz: 1000,
    }
}

/// RFC 1071 one's-complement checksum matching coreboot's `ipchksum`.
fn ip_checksum(data: &[u8]) -> u16 {
    let mut sum: u64 = 0;
    let (chunks, remainder) = data.as_chunks::<2>();
    for pair in chunks {
        sum += u64::from(u16::from_le_bytes(*pair));
    }
    if let [last] = remainder {
        sum += u64::from(*last);
    }
    while sum >> 16 != 0 {
        sum = (sum & 0xffff) + (sum >> 16);
    }
    !(sum as u16)
}

/// Builds a valid coreboot table (`LBIO` + Memory + COM1 Serial + TSC Info).
pub fn build_coreboot_table(table_addr: u64, ram_bytes: u64, tsc_khz: u32) -> Vec<u8> {
    let mut records = Vec::new();

    // 1) CB_TAG_MEMORY (0x0001): low RAM, reserved table region, usable high RAM
    let mut mem = Vec::new();
    mem.extend_from_slice(&1u32.to_le_bytes()); // tag
    mem.extend_from_slice(&(8u32 + 3 * 20).to_le_bytes()); // size
    // Range 0: 0..0x9fc00 RAM (1)
    mem.extend_from_slice(&0u64.to_le_bytes());
    mem.extend_from_slice(&0x9_fc00u64.to_le_bytes());
    mem.extend_from_slice(&1u32.to_le_bytes());
    // Range 1: table_addr..+0x4000 TABLE (16)
    mem.extend_from_slice(&table_addr.to_le_bytes());
    mem.extend_from_slice(&0x4000u64.to_le_bytes());
    mem.extend_from_slice(&16u32.to_le_bytes());
    // Range 2: 1 MiB..ram_bytes RAM (1)
    mem.extend_from_slice(&0x0010_0000u64.to_le_bytes());
    mem.extend_from_slice(&(ram_bytes.saturating_sub(0x0010_0000)).to_le_bytes());
    mem.extend_from_slice(&1u32.to_le_bytes());
    records.extend_from_slice(&mem);

    // 2) CB_TAG_SERIAL (0x000f): COM1 I/O 0x3f8
    records.extend_from_slice(&0x000fu32.to_le_bytes()); // tag
    records.extend_from_slice(&28u32.to_le_bytes()); // size
    records.extend_from_slice(&1u32.to_le_bytes()); // IO type
    records.extend_from_slice(&0x3f8u32.to_le_bytes()); // baseaddr
    records.extend_from_slice(&115_200u32.to_le_bytes()); // baud
    records.extend_from_slice(&1u32.to_le_bytes()); // regwidth
    records.extend_from_slice(&1_843_200u32.to_le_bytes()); // input_hertz

    // 3) CB_TAG_TSC_INFO (0x0032): constant TSC frequency in kHz
    records.extend_from_slice(&0x0032u32.to_le_bytes()); // tag
    records.extend_from_slice(&12u32.to_le_bytes()); // size
    records.extend_from_slice(&tsc_khz.to_le_bytes());

    let table_checksum = u32::from(ip_checksum(&records));
    let mut header = [0u8; 24];
    header[0..4].copy_from_slice(b"LBIO");
    header[4..8].copy_from_slice(&24u32.to_le_bytes());
    header[12..16].copy_from_slice(&(records.len() as u32).to_le_bytes());
    header[16..20].copy_from_slice(&table_checksum.to_le_bytes());
    header[20..24].copy_from_slice(&3u32.to_le_bytes()); // 3 entries
    let header_checksum = u32::from(ip_checksum(&header));
    header[8..12].copy_from_slice(&header_checksum.to_le_bytes());

    let mut out = Vec::with_capacity(24 + records.len());
    out.extend_from_slice(&header);
    out.extend_from_slice(&records);
    out
}

/// Loads a coreboot-entry x86 payload into `chipset` and returns a ready [`Machine`]
/// with fast-forwarding enabled.
pub fn build_coreboot_machine(
    mut chipset: UsbTestChipset,
    clock: Clock,
    segments: &[LoadSegment<'_>],
    entry: u64,
) -> Machine<UsbTestChipset> {
    let ram_bytes = chipset.ram.len() as u64;
    let cbtable_addr = 0x0001_0000u64;
    let gdt_addr = 0x0000_0500u64;
    let stack_top = 0x0008_0000u64;

    // Load ELF segments and zero BSS tails.
    for seg_info in segments {
        for (i, &b) in seg_info.data.iter().enumerate() {
            chipset
                .ram
                .write(seg_info.paddr + i as u64, Width::B1, u64::from(b));
        }
        for i in seg_info.data.len()..seg_info.memsz {
            chipset.ram.write(seg_info.paddr + i as u64, Width::B1, 0);
        }
    }

    // Write coreboot table at 0x10000 (and a forwarding header isn't needed since [esp+4] points here).
    let cbtable = build_coreboot_table(cbtable_addr, ram_bytes, 1_000_000);
    for (i, &b) in cbtable.iter().enumerate() {
        chipset
            .ram
            .write(cbtable_addr + i as u64, Width::B1, u64::from(b));
    }

    // Minimal flat 32-bit GDT (0x08 code, 0x10 data).
    let gdt: [u64; 3] = [0, 0x00cf_9a00_0000_ffff, 0x00cf_9200_0000_ffff];
    for (i, &desc) in gdt.iter().enumerate() {
        chipset
            .ram
            .write(gdt_addr + (i as u64) * 8, Width::B8, desc);
    }

    // Coreboot calling convention: [esp+0] = return addr (0), [esp+4] = cbtable ptr.
    chipset.ram.write(stack_top, Width::B4, 0);
    chipset.ram.write(stack_top + 4, Width::B4, cbtable_addr);

    let mut machine = Machine::new(chipset, test_cpu_model(), clock, Trace::discard());
    machine.set_fast_forward(true);

    let flat = |selector: u16| Segment {
        selector,
        base: 0,
        limit: 0xffff_ffff,
        big: true,
        long: false,
    };
    let bsp = &mut machine.cpus[0];
    bsp.cr0 = 0x0000_0011; // PE | ET
    bsp.gdtr = Table {
        base: gdt_addr,
        limit: 23,
    };
    bsp.seg[seg::CS] = flat(0x08);
    bsp.seg[seg::DS] = flat(0x10);
    bsp.seg[seg::ES] = flat(0x10);
    bsp.seg[seg::FS] = flat(0x10);
    bsp.seg[seg::GS] = flat(0x10);
    bsp.seg[seg::SS] = flat(0x10);
    bsp.gpr[4] = stack_top; // ESP
    bsp.ip = entry;

    machine
}
