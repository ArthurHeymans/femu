//! FCH blocks shared by AMD's SoCs: the DesignWare UARTs with their legacy
//! COM decode, and the PCI_INTR table that routes FCH interrupts to the PIC
//! and the IOAPIC.

use std::cell::RefCell;
use std::io::Write;
use std::rc::Rc;

use femu_bus::{Clock, Device, Line, Width};
use femu_pc::ioapic::IoApic;
use femu_pc::uart::{DesignWare, Uart};
use femu_spi::NorFlash;

/// The UARTs' MMIO blocks, UART0 to UART3.
pub const UART_BASES: [u64; 4] = [0xfedc_9000, 0xfedc_a000, 0xfedc_e000, 0xfedc_f000];
/// Their PCI_INTR sources.
const UART_SOURCES: [u8; 4] = [0x74, 0x75, 0x78, 0x79];
/// The UART legacy I/O decode register (16 bits): bit `k` enables COM
/// range `k`, bits `8 + 2k` pick the UART behind it.
pub const LEGACY_DECODE: u64 = 0xfedc_0020;
const LEGACY_PORTS: [u16; 4] = [0x2e8, 0x2f8, 0x3e8, 0x3f8];

/// The FCH's four UARTs. UART0 writes to the console.
pub struct FchUarts {
    uarts: [Uart; 4],
    interrupts: [Line; 4],
    legacy_decode: u16,
}

impl FchUarts {
    pub fn new(console: Box<dyn Write>) -> Self {
        let interrupts: [Line; 4] = std::array::from_fn(|_| Line::new());
        let mut console = Some(console);
        let uarts = std::array::from_fn(|n| {
            let output = match n {
                0 => console.take().expect("one console"),
                _ => Box::new(std::io::sink()),
            };
            Uart::new(output)
                .with_register_shift(2)
                // CPR and UCV aren't recovered: zero is "not implemented", and
                // software probes the 16550A instead.
                .designware(DesignWare { cpr: 0, ucv: 0 })
                .with_interrupt(interrupts[n].clone())
        });
        Self {
            uarts,
            interrupts,
            legacy_decode: 0,
        }
    }

    /// Whether [`Self::memory`] decodes `addr`.
    pub fn decodes(addr: u64) -> bool {
        (LEGACY_DECODE..LEGACY_DECODE + 2).contains(&addr)
            || UART_BASES
                .iter()
                .any(|&base| (base..base + 0x100).contains(&addr))
    }

    /// Whether [`Self::port`] decodes `port`.
    pub fn decodes_port(&self, port: u16) -> bool {
        LEGACY_PORTS
            .iter()
            .enumerate()
            .any(|(k, &base)| self.legacy_decode & 1 << k != 0 && (base..base + 8).contains(&port))
    }

    /// The UART whose MMIO block holds `addr`, and the offset in it.
    pub fn memory(&mut self, addr: u64) -> Option<(&mut dyn Device, u64)> {
        if (LEGACY_DECODE..LEGACY_DECODE + 2).contains(&addr) {
            return Some((self, addr - LEGACY_DECODE));
        }
        let n = UART_BASES
            .iter()
            .position(|&base| (base..base + 0x1000).contains(&addr))?;
        let uart = &mut self.uarts[n];
        let offset = addr - UART_BASES[n];
        (offset < uart.block_len()).then_some((uart as &mut dyn Device, offset))
    }

    /// The UART the legacy decode maps the COM range holding `port` to, and
    /// the offset of its register.
    pub fn port(&mut self, port: u16) -> Option<(&mut dyn Device, u64)> {
        let k = (0..4).find(|&k| {
            self.legacy_decode & 1 << k != 0
                && (LEGACY_PORTS[k]..LEGACY_PORTS[k] + 8).contains(&port)
        })?;
        let n = usize::from(self.legacy_decode >> (8 + 2 * k) & 3);
        let register = u64::from(port - LEGACY_PORTS[k]);
        Some((&mut self.uarts[n], register << 2))
    }

    /// Bytes for UART `n` to receive.
    pub fn receive(&mut self, n: usize, bytes: &[u8]) {
        self.uarts[n].receive(bytes);
    }
}

/// The legacy decode register.
impl Device for FchUarts {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        u64::from(self.legacy_decode) >> (offset * 8) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let shift = offset * 8;
        let mask = (width.mask() << shift) as u16;
        self.legacy_decode = self.legacy_decode & !mask | (value << shift) as u16 & mask;
    }

    fn name(&self, _offset: u64) -> Option<String> {
        Some("uart_legacy_decode".into())
    }
}

/// PCI_INTR: an index at C00h and the route of that index at C01h.
/// Indices below 80h give a source's PIC IRQ, the same index | 80h its
/// IOAPIC input; 1Fh (or anything past the controller) is unrouted.
///
/// The public PPR 55570 (Family 17h Model 18h, FCH::IO::PciIntrIndex and
/// PciIntrData, the same index list as Phoenix's) has a route in bits 4:0,
/// reset 1Fh, and four control registers at indices 08h-0Bh: IntrMiscMap
/// (00h), IntrMisc0Map (E7h) and the HPET map (00h, 00h).
pub struct PciIntr {
    index: u8,
    routes: [u8; 256],
}

/// The control registers among the indices.
const MISC: std::ops::RangeInclusive<usize> = 0x08..=0x0b;

impl Default for PciIntr {
    fn default() -> Self {
        let mut routes = [0x1f; 256];
        routes[MISC].copy_from_slice(&[0x00, 0xe7, 0x00, 0x00]);
        Self { index: 0, routes }
    }
}

impl PciIntr {
    pub const LEN: u64 = 2;

    fn pic(&self, source: u8) -> Option<u8> {
        Some(self.routes[usize::from(source & 0x7f)]).filter(|&irq| irq < 16)
    }

    fn ioapic(&self, source: u8) -> Option<u8> {
        Some(self.routes[usize::from(source | 0x80)])
            .filter(|&pin| usize::from(pin) < femu_pc::ioapic::PINS)
    }

    /// Carries the UARTs' interrupt lines to where the table routes them:
    /// an edge to the IOAPIC, the level to the PIC input.
    pub fn deliver_uarts(&self, uarts: &FchUarts, ioapic: &mut IoApic, pic: &[Line; 16]) {
        for (line, &source) in uarts.interrupts.iter().zip(&UART_SOURCES) {
            self.deliver_edge(source, line, ioapic, pic);
        }
    }

    pub(crate) fn deliver_edge(
        &self,
        source: u8,
        line: &Line,
        ioapic: &mut IoApic,
        pic: &[Line; 16],
    ) {
        if line.take_edge()
            && let Some(pin) = self.ioapic(source)
        {
            ioapic.raise(pin);
        }
        if let Some(irq) = self.pic(source) {
            pic[usize::from(irq)].set(line.level());
        }
    }
}

impl Device for PciIntr {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        match offset {
            0 => self.index.into(),
            _ => self.routes[usize::from(self.index)].into(),
        }
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        match offset {
            0 => self.index = value as u8,
            _ => {
                let index = usize::from(self.index);
                let writable = if MISC.contains(&index) { 0xff } else { 0x1f };
                self.routes[index] = value as u8 & writable;
            }
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset {
            0 => Some("pci_intr_index".into()),
            _ => Some(format!("pci_intr[{:#04x}]", self.index)),
        }
    }
}

/// Port `0x80` POST code logger.
#[derive(Default)]
pub(crate) struct PostPort {
    last: u32,
    events: Vec<String>,
}

impl PostPort {
    pub(crate) fn take_trace_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.events)
    }
}

impl Device for PostPort {
    fn read(&mut self, _offset: u64, _width: Width) -> u64 {
        u64::from(self.last)
    }

    fn write(&mut self, _offset: u64, _width: Width, value: u64) {
        let code = value as u32;
        if code != self.last {
            self.last = code;
            eprintln!("[post] {code:#010x}");
            self.events.push(format!("POST {code:#010x}"));
        }
    }

    fn name(&self, _offset: u64) -> Option<String> {
        Some("post80".into())
    }
}

/// ACPI PM Timer (3.579545 MHz, 24 or 32 bits).
pub(crate) struct AcpiPmTimer {
    clock: Clock,
    mask: u64,
}

impl AcpiPmTimer {
    pub(crate) fn new(clock: Clock) -> Self {
        Self {
            clock,
            mask: 0xffff_ffff,
        }
    }
    pub(crate) fn legacy(clock: Clock) -> Self {
        Self {
            clock,
            mask: 0x00ff_ffff,
        }
    }
}

impl Device for AcpiPmTimer {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let ticks = ((u128::from(self.clock.now()) * 3_579_545) / 1_000_000_000) as u64;
        ((ticks & self.mask) >> (offset * 8)) & width.mask()
    }

    fn write(&mut self, _offset: u64, _width: Width, _value: u64) {}

    fn name(&self, _offset: u64) -> Option<String> {
        Some("pm_tmr".into())
    }
}

/// Shared SW SMI state between ports `0xb2`/`0xb3` and FCH SMI MMIO (`0xfed8_0280..0x298`).
#[derive(Default)]
pub(crate) struct SwSmiState {
    pub(crate) apm_cnt: u8,
    pub(crate) apm_sts: u8,
    pub(crate) smi_status: [u32; 5],
    pub(crate) pending: bool,
}

impl SwSmiState {
    pub(crate) fn pointer(&self) -> u16 {
        let mut ptr = 0u16;
        for (i, &st) in self.smi_status.iter().enumerate() {
            if st != 0 {
                ptr |= 1 << (1 + i);
            }
        }
        ptr
    }
}

/// Ports `0xb2`/`0xb3` (APM_CNT / APM_STS) triggering FCH SMI source 75.
pub(crate) struct ApmPort(pub(crate) Rc<RefCell<SwSmiState>>);

impl Device for ApmPort {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let st = self.0.borrow();
        match offset {
            0 => u64::from(st.apm_cnt),
            1 => u64::from(st.apm_sts),
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let mut st = self.0.borrow_mut();
        match offset {
            0 => {
                st.apm_cnt = value as u8;
                if width == Width::B2 {
                    st.apm_sts = (value >> 8) as u8;
                }
                st.smi_status[2] |= 1 << 11;
                st.pending = true;
            }
            1 => st.apm_sts = value as u8,
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        match offset {
            0 => Some("apm_cnt".into()),
            1 => Some("apm_sts".into()),
            _ => None,
        }
    }
}

/// FCH SMI status/pointer MMIO (`0xfed8_0280..0x298`).
pub(crate) struct FchSmiStatusMmio(pub(crate) Rc<RefCell<SwSmiState>>);

impl Device for FchSmiStatusMmio {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let st = self.0.borrow();
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        let val = match aligned {
            0x00..=0x10 => st.smi_status[(aligned / 4) as usize],
            0x14 => u32::from(st.pointer()),
            _ => 0,
        };
        (u64::from(val) >> shift) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let mut st = self.0.borrow_mut();
        let aligned = offset & !3;
        let shift = (offset & 3) * 8;
        let mask = (width.mask() as u32) << shift;
        let shifted = ((value as u32) << shift) & mask;
        if let 0x00..=0x10 = aligned {
            st.smi_status[(aligned / 4) as usize] &= !shifted;
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("fch_smi_sts[{offset:#x}]"))
    }
}

/// Port `0xcf9` Reset Control Register.
#[derive(Default)]
pub(crate) struct Cf9Reset {
    pub(crate) val: u8,
    pub(crate) triggered: bool,
}

impl Device for Cf9Reset {
    fn read(&mut self, _offset: u64, _width: Width) -> u64 {
        u64::from(self.val)
    }

    fn write(&mut self, _offset: u64, width: Width, value: u64) {
        if width != Width::B1 {
            return;
        }
        let v = value as u8;
        self.val = v;
        if (v & 0x06) == 0x06 {
            self.triggered = true;
        }
    }

    fn name(&self, _offset: u64) -> Option<String> {
        Some("cf9_reset".into())
    }
}

/// Read-only ROM2/ROM3 MMIO view backed directly by a shared [`NorFlash`].
pub(crate) struct FlashMmapView(pub(crate) NorFlash);

impl Device for FlashMmapView {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut bytes = [0xffu8; 8];
        let n = width.bytes() as usize;
        self.0.read_raw(offset as u32, &mut bytes[..n]);
        u64::from_le_bytes(bytes) & width.mask()
    }

    fn write(&mut self, _offset: u64, _width: Width, _value: u64) {}

    fn name(&self, _offset: u64) -> Option<String> {
        Some("flash_rom".into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_routed_uart_interrupt_reaches_its_ioapic_input_and_legacy_decode_maps_com1() {
        let mut uarts = FchUarts::new(Box::new(std::io::sink()));
        let mut intr = PciIntr::default();
        let mut ioapic = IoApic::default();
        let pic: [Line; 16] = std::array::from_fn(|_| Line::new());
        // UART0 on IOAPIC input 3, unmasked with vector 0x33.
        intr.write(0, Width::B1, 0xf4);
        intr.write(1, Width::B1, 3);
        ioapic.write(0x00, Width::B1, 0x10 + 3 * 2);
        ioapic.write(0x10, Width::B4, 0x33);

        let (uart, offset) = uarts.memory(UART_BASES[0] + 4).unwrap();
        uart.write(offset, Width::B4, 0x02); // IER: THRE
        intr.deliver_uarts(&uarts, &mut ioapic, &pic);
        assert_eq!(ioapic.acknowledge(), Some(0x33));

        assert!(uarts.port(0x3f8).is_none(), "no legacy decode after reset");
        let (decode, offset) = uarts.memory(LEGACY_DECODE).unwrap();
        decode.write(offset, Width::B2, 1 << 3); // 3F8h, UART0
        let (uart, offset) = uarts.port(0x3fc).unwrap();
        assert_eq!(offset, 0x10, "MCR on the MMIO stride");
        uart.write(offset, Width::B1, 0x10);
        let (uart, offset) = uarts.memory(UART_BASES[0] + 0x10).unwrap();
        assert_eq!(uart.read(offset, Width::B4), 0x10, "the same UART");
    }

    #[test]
    fn pci_intr_resets_as_the_ppr_has_it() {
        let mut intr = PciIntr::default();
        let mut read = |index: u8| {
            intr.write(0, Width::B1, u64::from(index));
            intr.read(1, Width::B1)
        };
        assert_eq!(read(0x00), 0x1f, "INTA# unrouted");
        assert_eq!(read(0x09), 0xe7, "IntrMisc0Map");
        assert_eq!(read(0xf4), 0x1f, "UART0 IOAPIC unrouted");
        intr.write(0, Width::B1, 0xf4);
        intr.write(1, Width::B1, 0xff);
        assert_eq!(intr.read(1, Width::B1), 0x1f, "bits 7:5 reserved");
    }
}
