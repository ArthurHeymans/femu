//! Direct-boot PCI/PCIe test chipset for running firmware against strict
//! [`femu_usb`](crate) host controllers with enforced PCI decode and bus mastering.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::io::{self, Write};
use std::rc::Rc;

use femu_bus::{Device, Hit, Ram, Width};
use femu_pc::uart::Uart;
use femu_pc::{Access, Chipset};
use femu_pci::{Bdf, ConfigAddress, Identity, PcieFunction};

use crate::ehci::{EHCI_MMIO_LEN, EhciController};
use crate::ohci::{OHCI_MMIO_LEN, OhciController};
use crate::uhci::{UHCI_IO_LEN, UhciController};
use crate::violation::Violation;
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

/// Common host-controller interface implemented by xHCI, EHCI, OHCI, and UHCI.
pub trait HostController {
    fn pci_device(&mut self) -> &mut dyn Device;
    fn pci_command(&self) -> u16;
    fn mmio_window(&self) -> Option<(u64, u64)> {
        None
    }
    fn io_window(&self) -> Option<(u16, u16)> {
        None
    }
    fn reg_device(&mut self) -> &mut dyn Device;
    fn label(&self) -> &'static str;
    fn assign_bar(&mut self, next_mmio32: &mut u64, next_io: &mut u16);
    fn process(&mut self, ram: &mut Ram);
    fn next_event_ns(&self) -> Option<u64>;
    fn take_violations(&mut self) -> Vec<Violation>;
    fn set_handoff_quiesced(&mut self, quiesced: bool);
    fn check_quiesced(&mut self) -> Result<(), Vec<String>>;
}

impl HostController for XhciController {
    fn pci_device(&mut self) -> &mut dyn Device {
        &mut self.pci
    }
    fn pci_command(&self) -> u16 {
        self.pci.header.command.get()
    }
    fn mmio_window(&self) -> Option<(u64, u64)> {
        if self.pci_command() & 0x02 == 0 {
            return None;
        }
        let lo = u64::from(self.pci.header.bar[0].get() & !0xf);
        let hi = u64::from(self.pci.header.bar[1].get());
        let base = lo | (hi << 32);
        (base != 0).then_some((base, XHCI_MMIO_LEN))
    }
    fn reg_device(&mut self) -> &mut dyn Device {
        self
    }
    fn label(&self) -> &'static str {
        "xhci"
    }
    fn assign_bar(&mut self, next_mmio32: &mut u64, _next_io: &mut u16) {
        let base = (*next_mmio32 + (XHCI_MMIO_LEN - 1)) & !(XHCI_MMIO_LEN - 1);
        *next_mmio32 = base + XHCI_MMIO_LEN;
        self.pci.write(0x10, Width::B4, base & 0xffff_ffff);
        self.pci.write(0x14, Width::B4, base >> 32);
        self.pci.write(0x04, Width::B2, 0x0002); // MEM only; payload must enable BME
    }
    fn process(&mut self, ram: &mut Ram) {
        if self.pci_command() & 0x04 != 0 {
            XhciController::process(self, ram);
        }
    }
    fn next_event_ns(&self) -> Option<u64> {
        XhciController::next_event_ns(self)
    }
    fn take_violations(&mut self) -> Vec<Violation> {
        XhciController::take_violations(self)
    }
    fn set_handoff_quiesced(&mut self, quiesced: bool) {
        XhciController::set_handoff_quiesced(self, quiesced);
    }
    fn check_quiesced(&mut self) -> Result<(), Vec<String>> {
        XhciController::check_quiesced(self)
    }
}

impl HostController for EhciController {
    fn pci_device(&mut self) -> &mut dyn Device {
        &mut self.pci
    }
    fn pci_command(&self) -> u16 {
        self.pci.header.command.get()
    }
    fn mmio_window(&self) -> Option<(u64, u64)> {
        if self.pci_command() & 0x02 == 0 {
            return None;
        }
        let base = u64::from(self.pci.header.bar[0].get() & !0xf);
        (base != 0).then_some((base, EHCI_MMIO_LEN))
    }
    fn reg_device(&mut self) -> &mut dyn Device {
        self
    }
    fn label(&self) -> &'static str {
        "ehci"
    }
    fn assign_bar(&mut self, next_mmio32: &mut u64, _next_io: &mut u16) {
        let base = (*next_mmio32 + (EHCI_MMIO_LEN - 1)) & !(EHCI_MMIO_LEN - 1);
        *next_mmio32 = base + EHCI_MMIO_LEN;
        self.pci.write(0x10, Width::B4, base);
        self.pci.write(0x04, Width::B2, 0x0002); // MEM only; payload must enable BME
    }
    fn process(&mut self, ram: &mut Ram) {
        if self.pci_command() & 0x04 != 0 {
            EhciController::process(self, ram);
        }
    }
    fn next_event_ns(&self) -> Option<u64> {
        EhciController::next_event_ns(self)
    }
    fn take_violations(&mut self) -> Vec<Violation> {
        EhciController::take_violations(self)
    }
    fn set_handoff_quiesced(&mut self, quiesced: bool) {
        EhciController::set_handoff_quiesced(self, quiesced);
    }
    fn check_quiesced(&mut self) -> Result<(), Vec<String>> {
        EhciController::check_quiesced(self)
    }
}

impl HostController for OhciController {
    fn pci_device(&mut self) -> &mut dyn Device {
        &mut self.pci
    }
    fn pci_command(&self) -> u16 {
        self.pci.header.command.get()
    }
    fn mmio_window(&self) -> Option<(u64, u64)> {
        if self.pci_command() & 0x02 == 0 {
            return None;
        }
        let base = u64::from(self.pci.header.bar[0].get() & !0xf);
        (base != 0).then_some((base, OHCI_MMIO_LEN))
    }
    fn reg_device(&mut self) -> &mut dyn Device {
        self
    }
    fn label(&self) -> &'static str {
        "ohci"
    }
    fn assign_bar(&mut self, next_mmio32: &mut u64, _next_io: &mut u16) {
        let base = (*next_mmio32 + (OHCI_MMIO_LEN - 1)) & !(OHCI_MMIO_LEN - 1);
        *next_mmio32 = base + OHCI_MMIO_LEN;
        self.pci.write(0x10, Width::B4, base);
        self.pci.write(0x04, Width::B2, 0x0002); // MEM only; payload must enable BME
    }
    fn process(&mut self, ram: &mut Ram) {
        if self.pci_command() & 0x04 != 0 {
            OhciController::process(self, ram);
        }
    }
    fn next_event_ns(&self) -> Option<u64> {
        OhciController::next_event_ns(self)
    }
    fn take_violations(&mut self) -> Vec<Violation> {
        OhciController::take_violations(self)
    }
    fn set_handoff_quiesced(&mut self, quiesced: bool) {
        OhciController::set_handoff_quiesced(self, quiesced);
    }
    fn check_quiesced(&mut self) -> Result<(), Vec<String>> {
        OhciController::check_quiesced(self)
    }
}

impl HostController for UhciController {
    fn pci_device(&mut self) -> &mut dyn Device {
        &mut self.pci
    }
    fn pci_command(&self) -> u16 {
        self.pci.header.command.get()
    }
    fn io_window(&self) -> Option<(u16, u16)> {
        if self.pci_command() & 0x01 == 0 {
            return None;
        }
        let base = (self.pci.header.bar[4].get() & !0x3) as u16;
        (base != 0).then_some((base, UHCI_IO_LEN as u16))
    }
    fn reg_device(&mut self) -> &mut dyn Device {
        self
    }
    fn label(&self) -> &'static str {
        "uhci"
    }
    fn assign_bar(&mut self, _next_mmio32: &mut u64, next_io: &mut u16) {
        let base = (*next_io + 31) & !31;
        *next_io = base + 32;
        self.pci.write(0x20, Width::B4, u64::from(base));
        self.pci.write(0x04, Width::B2, 0x0001); // IO only; payload must enable BME
    }
    fn process(&mut self, ram: &mut Ram) {
        if self.pci_command() & 0x04 != 0 {
            UhciController::process(self, ram);
        }
    }
    fn next_event_ns(&self) -> Option<u64> {
        UhciController::next_event_ns(self)
    }
    fn take_violations(&mut self) -> Vec<Violation> {
        UhciController::take_violations(self)
    }
    fn set_handoff_quiesced(&mut self, quiesced: bool) {
        UhciController::set_handoff_quiesced(self, quiesced);
    }
    fn check_quiesced(&mut self) -> Result<(), Vec<String>> {
        UhciController::check_quiesced(self)
    }
}

#[derive(Default)]
struct DebugExit {
    code: Option<u32>,
}

impl Device for DebugExit {
    fn read(&mut self, _offset: u64, _width: Width) -> u64 {
        0
    }

    fn write(&mut self, _offset: u64, _width: Width, value: u64) {
        self.code = Some(value as u32);
    }
}

/// Minimal x86 PCI/PCIe chipset for running CrabEFI against pluggable USB controllers.
pub struct UsbTestChipset {
    pub ram: Ram,
    pub uart: Uart,
    pub serial: SerialCapture,
    debug_exit: DebugExit,
    pci_addr: ConfigAddress,
    host_bridge: PcieFunction,
    bridges: BTreeMap<Bdf, PcieFunction>,
    pub hosts: BTreeMap<Bdf, Box<dyn HostController>>,
    next_mmio32: u64,
    next_io: u16,
}

impl UsbTestChipset {
    pub fn new(ram_bytes: usize) -> Self {
        let serial = SerialCapture::new();
        let uart = Uart::new(Box::new(serial.clone()));
        let host_bridge = PcieFunction::new(Identity {
            vendor: 0x8086,
            device: 0x29c0,
            revision: 0x00,
            class: 0x06_00_00,
            header_type: 0,
        });
        Self {
            ram: Ram::new(ram_bytes),
            uart,
            serial,
            debug_exit: DebugExit::default(),
            pci_addr: ConfigAddress::default(),
            host_bridge,
            bridges: BTreeMap::new(),
            hosts: BTreeMap::new(),
            next_mmio32: 0xe000_0000,
            next_io: 0xc000,
        }
    }

    /// Returns the exit code written to QEMU-compatible `isa-debug-exit` port `0xf4`, if any.
    pub fn debug_exit_code(&self) -> Option<u32> {
        self.debug_exit.code
    }

    pub fn add_pcie_bridge(&mut self, bdf: Bdf, secondary_bus: u8, subordinate_bus: u8) {
        let mut bridge = PcieFunction::new(Identity {
            vendor: 0x8086,
            device: 0x2940,
            revision: 0x00,
            class: 0x06_04_00,
            header_type: 0x01,
        });
        bridge.header.configure_type1_bridge();
        let bus_reg = u32::from(bdf.bus)
            | (u32::from(secondary_bus) << 8)
            | (u32::from(subordinate_bus) << 16);
        bridge.write(0x18, Width::B4, u64::from(bus_reg));
        bridge.write(0x20, Width::B4, 0xeff0_e000);
        bridge.write(0x04, Width::B2, 0x0007);
        self.bridges.insert(bdf, bridge);
    }

    pub fn add_usb_host(&mut self, bdf: Bdf, mut host: Box<dyn HostController>) {
        host.assign_bar(&mut self.next_mmio32, &mut self.next_io);
        self.hosts.insert(bdf, host);
    }

    /// Checks whether `bus` is either bus 0 or decoded by an enabled Type-1 PCIe bridge.
    fn bus_reachable(&self, bus: u8) -> bool {
        if bus == 0 {
            return true;
        }
        self.bridges.values().any(|b| {
            let bus_reg = b.header.bar[2].get();
            let sec = ((bus_reg >> 8) & 0xff) as u8;
            let sub = ((bus_reg >> 16) & 0xff) as u8;
            sec != 0 && (sec..=sub).contains(&bus)
        })
    }

    /// Checks whether every bridge forwarding `bus` has BME enabled.
    fn bme_forwarded(&self, bus: u8) -> bool {
        if bus == 0 {
            return true;
        }
        let mut matched = false;
        for b in self.bridges.values() {
            let bus_reg = b.header.bar[2].get();
            let sec = ((bus_reg >> 8) & 0xff) as u8;
            let sub = ((bus_reg >> 16) & 0xff) as u8;
            if sec != 0 && (sec..=sub).contains(&bus) {
                matched = true;
                if b.header.command.get() & 0x04 == 0 {
                    return false;
                }
            }
        }
        matched
    }

    /// Checks whether MMIO address `addr` on `bus` is forwarded by every enclosing bridge window.
    fn mmio_forwarded(&self, bus: u8, addr: u64) -> bool {
        if bus == 0 {
            return true;
        }
        let mut matched = false;
        for b in self.bridges.values() {
            let bus_reg = b.header.bar[2].get();
            let sec = ((bus_reg >> 8) & 0xff) as u8;
            let sub = ((bus_reg >> 16) & 0xff) as u8;
            if sec != 0 && (sec..=sub).contains(&bus) {
                matched = true;
                if b.header.command.get() & 0x02 == 0 {
                    return false;
                }
                let mem_reg = b.header.bar[4].get();
                let base = u64::from((mem_reg & 0xfff0) << 16);
                let limit = u64::from(mem_reg & 0xfff0_0000) | 0x000f_ffff;
                if base > limit || !(base..=limit).contains(&addr) {
                    return false;
                }
            }
        }
        matched
    }

    pub fn take_all_violations(&mut self) -> Vec<(Bdf, Violation)> {
        let mut out = Vec::new();
        for (&bdf, host) in &mut self.hosts {
            for v in host.take_violations() {
                out.push((bdf, v));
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
        for (&bdf, host) in &mut self.hosts {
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
        let target_bdf = self.hosts.iter().find_map(|(&bdf, host)| {
            let (base, len) = host.mmio_window()?;
            let off = addr.checked_sub(base).filter(|o| *o < len)?;
            self.mmio_forwarded(bdf.bus, addr).then_some((bdf, off))
        });
        if let Some((bdf, off)) = target_bdf {
            let host = self.hosts.get_mut(&bdf).unwrap();
            let label = host.label();
            return Some(Hit::new(host.reg_device(), off, label));
        }
        None
    }

    fn port(&mut self, port: u16, width: Width) -> Option<Hit<'_>> {
        if port == 0xf4 {
            return Some(Hit::new(&mut self.debug_exit, 0, "debug_exit").quiet());
        }
        if (0x3f8..0x400).contains(&port) {
            return Some(Hit::new(&mut self.uart, u64::from(port - 0x3f8), "uart").quiet());
        }
        if port == ConfigAddress::PORT && width == Width::B4 {
            return Some(Hit::new(&mut self.pci_addr, 0, "pci_addr").quiet());
        }
        if (ConfigAddress::DATA..ConfigAddress::DATA + 4).contains(&port)
            && let Some((bdf, reg)) = self.pci_addr.target(port)
            && self.bus_reachable(bdf.bus)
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
                return Some(Hit::new(host.reg_device(), u64::from(off), label));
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
        let allowed: Vec<Bdf> = self
            .hosts
            .keys()
            .copied()
            .filter(|bdf| self.bme_forwarded(bdf.bus))
            .collect();
        for bdf in allowed {
            if let Some(host) = self.hosts.get_mut(&bdf) {
                host.process(&mut self.ram);
            }
        }
    }

    fn next_event_ns(&self) -> Option<u64> {
        self.hosts.values().filter_map(|h| h.next_event_ns()).min()
    }
}
