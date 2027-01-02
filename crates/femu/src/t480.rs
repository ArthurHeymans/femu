//! Lenovo ThinkPad T480: Kaby Lake-R (Core i5-8250U) with a Sunrise Point-LP
//! PCH, Intel I219-LM GbE, PMH7 hub, real `femu-usb` xHCI, `femu-intel::hda`
//! HDA, and optional live Microchip MEC1653 EC co-simulation (`--ec-flash`).

use std::cell::RefCell;
use std::error::Error;
use std::rc::Rc;

use femu_ahci::{AhciConfig, AhciController, AhciDevice, SataDisk};
use femu_bus::{Clock, Device, Hit, Line, Width};
use femu_intel::gen9::Uhd620;
use femu_intel::model_806ea;
use femu_intel::skylake::Skylake;
use femu_intel::sunrise_point::{
    DynamicPortRouter, GBE, HDA, HdaEndpoint, RootPort, SATA, THERMAL, ThermalEndpoint, XHCI,
};
use femu_net::{IntelGbE, IntelGbEConfig, LinkMode, MacFamily, MeMode, UlpBoot};
use femu_pc::ec::AcpiEc;
use femu_pc::i8042::I8042;
use femu_pc::uart::Uart;
use femu_pc::{Machine, Trace};
use femu_pci::{Bdf, Identity};
use femu_smbus::{Ee1004, Eeprom};
use femu_usb::{XhciConfig, XhciController};

use crate::cli::Options;
use crate::runner;
use crate::setup::{self, PxePayload, SpdEntry};
use crate::thinkpad::{self, Pmh7};

/// ThinkPad T480 EC SCI GPE bit (`coreboot/.../sklkbl_thinkpad/acpi/ec.asl`).
pub const THINKPAD_EC_GPE: u8 = 22;

const T480_DIRECT_RAM_MIB: usize = 256;

/// Stub bus-0 functions that do not have a full endpoint model.
const FUNCTIONS: &[(Bdf, Identity)] = &[
    // Processor thermal subsystem (SA `00:04.0`).
    (
        Bdf::new(0, 0x04, 0),
        Identity::intel(0x1903, 0x08, 0x11_80_00, 0x00),
    ),
];

pub struct T480Options {
    pub ec_flash: Option<Vec<u8>>,
    pub disk: Option<Vec<u8>>,
    pub pxe: Option<PxePayload>,
    pub nic_link: LinkMode,
    pub spds: Vec<SpdEntry>,
}

/// Shared live ARC600 MEC1653 EC coupled to the x86 host clock and IRQ lines.
/// SCI pulses are buffered for the caller to route into `PmIo::set_gpe0_sts`
/// so `PmIo` remains the sole owner of the SCI line.
pub struct LiveEc {
    machine: femu_mec1653::Machine,
    clock: Clock,
    irq1: Line,
    irq12: Line,
    last_sci_pulses: u64,
    pending_sci: bool,
    last_error: Option<String>,
}

impl LiveEc {
    fn drive_lines(&mut self) {
        let (kirq, mirq) = self.machine.keyboard_irqs();
        self.irq1.set(kirq);
        self.irq12.set(mirq);
        let pulses = self.machine.sci_pulses();
        if pulses != self.last_sci_pulses {
            self.last_sci_pulses = pulses;
            self.pending_sci = true;
        }
    }

    pub fn sync(&mut self) {
        if self.last_error.is_some() {
            return;
        }
        let target = self.clock.now();
        if let Err(err) = self.machine.advance_to(target) {
            self.last_error = Some(err);
            return;
        }
        self.drive_lines();
    }

    pub fn take_sci_pending(&mut self) -> bool {
        std::mem::take(&mut self.pending_sci)
    }

    pub fn last_error(&self) -> Option<&str> {
        self.last_error.as_deref()
    }
}

/// Routes any x86 I/O port dynamically claimed by the MEC1653's open LPC BARs.
/// Passes the port number as `Hit.offset` so there is no mutable routing state.
struct LiveEcRouter {
    ec: SharedLiveEc,
}

impl Device for LiveEcRouter {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let port = offset as u16;
        let mut ec = self.ec.borrow_mut();
        if width != Width::B1 {
            ec.last_error = Some(format!("unsupported EC read width {width:?} at {port:#x}"));
            return width.mask();
        }
        ec.sync();
        if ec.last_error.is_some() {
            return 0xff;
        }
        let result = ec.machine.inb(port);
        // Refresh KIRQ/MIRQ immediately so draining OBF yields a falling edge
        // before the next refill (matches ec0_host_exercise.rs:616-618).
        ec.drive_lines();
        match result {
            Ok(b) => u64::from(b),
            Err(err) => {
                ec.last_error = Some(err);
                0xff
            }
        }
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let port = offset as u16;
        let mut ec = self.ec.borrow_mut();
        if width != Width::B1 {
            ec.last_error = Some(format!("unsupported EC write width {width:?} at {port:#x}"));
            return;
        }
        ec.sync();
        if ec.last_error.is_some() {
            return;
        }
        if let Err(err) = ec.machine.outb(port, value as u8) {
            ec.last_error = Some(err);
            return;
        }
        ec.sync();
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("mec1653_{offset:#x}"))
    }
}

impl DynamicPortRouter for LiveEcRouter {
    fn route(&mut self, port: u16) -> Option<Hit<'_>> {
        let label = {
            let mut ec = self.ec.borrow_mut();
            ec.sync();
            ec.machine.claims_port(port)?
        };
        Some(Hit::new(self, u64::from(port), label))
    }

    fn tick(&mut self) {
        self.ec.borrow_mut().sync();
    }

    fn take_sci_gpe(&mut self) -> Option<u8> {
        self.ec
            .borrow_mut()
            .take_sci_pending()
            .then_some(THINKPAD_EC_GPE)
    }

    fn take_error(&mut self) -> Option<String> {
        self.ec.borrow().last_error().map(str::to_owned)
    }

    fn next_event_ns(&self) -> Option<u64> {
        let ec = self.ec.borrow();
        ec.last_error
            .is_none()
            .then(|| ec.machine.next_event_ns())?
    }

    fn reset(&mut self) {
        let mut ec = self.ec.borrow_mut();
        ec.pending_sci = false;
        ec.machine.pltrst();
        ec.drive_lines();
    }
}

/// Pending command for ThinkPad EC2 emulated-EEPROM mailbox (`0x1630`/`0x1634`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum EepromCmd {
    #[default]
    None,
    /// `0x01`: write 10-bit address (`0..1024`), read byte in low bits.
    ReadByte,
    /// `0x02`: write `addr | (byte << 16)`, read `0` on success.
    WriteByte,
    /// `0x09`: write 3-bit block index (`0..8`), read raw attribute byte.
    ReadAttr,
    /// `0x0a`: write `block | (raw_attr << 8)`, no response byte.
    WriteAttr,
}

/// ThinkPad T480 MEC1653 EC2 32-bit mailbox backing Lenovo's `EmulatedEepromDxe`
/// and `EmulatedEepromSmm` (4 x 256-byte banks, 8 x 128-byte attribute blocks).
struct ThinkPadEepromEc {
    cmd: EepromCmd,
    output: Option<u32>,
    data: Box<[u8; 1024]>,
    attrs: [u8; 8],
}

impl Default for ThinkPadEepromEc {
    fn default() -> Self {
        Self {
            cmd: EepromCmd::None,
            output: None,
            data: Box::new([0xff; 1024]),
            attrs: [0x00; 8],
        }
    }
}

impl Device for ThinkPadEepromEc {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let val = match offset {
            0..4 => {
                let raw = self.output.unwrap_or(0);
                // Consume only when reading byte 0 (or a width covering byte 0).
                if offset == 0 {
                    self.output = None;
                }
                u64::from(raw >> ((offset & 3) * 8))
            }
            4 => u64::from(self.output.is_some()), // bit 0 = OBF, bit 1 = IBF (0)
            _ => 0,
        };
        val & width.mask()
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        match offset {
            4 => {
                self.cmd = match value as u8 {
                    0x01 => EepromCmd::ReadByte,
                    0x02 => EepromCmd::WriteByte,
                    0x09 => EepromCmd::ReadAttr,
                    0x0a => EepromCmd::WriteAttr,
                    _ => EepromCmd::None,
                };
            }
            0..4 => {
                let cmd = std::mem::take(&mut self.cmd);
                let dword = value as u32;
                match cmd {
                    EepromCmd::ReadByte => {
                        let addr = (dword as usize) & 0x3ff;
                        self.output = Some(u32::from(self.data[addr]));
                    }
                    EepromCmd::WriteByte => {
                        let addr = (dword as usize) & 0x3ff;
                        self.data[addr] = ((dword >> 16) & 0xff) as u8;
                        self.output = Some(0);
                    }
                    EepromCmd::ReadAttr => {
                        let block = (dword as usize) & 0x7;
                        self.output = Some(u32::from(self.attrs[block]));
                    }
                    EepromCmd::WriteAttr => {
                        let block = (dword as usize) & 0x7;
                        self.attrs[block] = ((dword >> 8) & 0xff) as u8;
                    }
                    EepromCmd::None => {}
                }
            }
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.cmd = EepromCmd::None;
        self.output = None;
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset {
            4 => "ec2_eeprom_cmd".to_string(),
            _ => format!("ec2_eeprom+{offset:#x}"),
        })
    }
}

/// Forwards a single I/O port to a shared device at a fixed register offset,
/// resetting the shared device only once (when `offset == 0`).
struct SharedPort<D> {
    dev: Rc<RefCell<D>>,
    offset: u64,
}

impl<D: Device> Device for SharedPort<D> {
    fn read(&mut self, _offset: u64, width: Width) -> u64 {
        self.dev.borrow_mut().read(self.offset, width)
    }

    fn write(&mut self, _offset: u64, width: Width, value: u64) {
        self.dev.borrow_mut().write(self.offset, width, value);
    }

    fn reset(&mut self) {
        if self.offset == 0 {
            self.dev.borrow_mut().reset();
        }
    }
}

/// Shared handle to a live co-simulated MEC1653 EC.
pub type SharedLiveEc = Rc<RefCell<LiveEc>>;

/// Sideband handles returned alongside the T480 chipset for CLI/runner integration.
pub struct T480Handles {
    pub live_ec: Option<SharedLiveEc>,
    pub kbc: Option<Rc<RefCell<I8042>>>,
    pub usb_bus: femu_usb::SharedBus,
}

pub fn chipset(
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn std::io::Write>,
    opts: T480Options,
) -> Result<(Skylake, T480Handles), String> {
    let mut chipset = Skylake::new(
        flash,
        Identity::intel(0x5914, 0x08, 0x06_00_00, 0x00), // Kaby Lake-R U host bridge
        Identity::intel(0x9d4e, 0x21, 0x06_01_00, 0x80), // Sunrise Point-LP LPC
        Identity::intel(0x9d21, 0x21, 0x05_80_00, 0x00), // PMC
        Identity::intel(0x9d23, 0x21, 0x0c_05_00, 0x00), // SMBus
        Identity::intel(0x9d24, 0x21, 0x0c_80_00, 0x00), // SPI
        Identity::intel(0x9d3a, 0x21, 0x07_80_00, 0x80), // MEI #1
        FUNCTIONS.iter().copied(),
        clock.clone(),
    );

    // T480 board FIA strap: GbE enabled on PORT=2 (PCIe lane 5), LOS2_PG lane 8 owner = GbE (3).
    chipset.pch.add_pcr_strap(0x00cf_0200, 0xa000_0000);
    chipset.pch.add_pcr_strap(0x00cf_0254, 0x0000_0003);

    // Attach DDR4 SO-DIMM SPDs on the PCH SMBus (0x50/0x51), sharing EE1004 page select.
    let mut ddr4 = Vec::new();
    for (addr, data) in opts.spds {
        if data.len() == 512 {
            ddr4.push((addr, data));
        } else {
            chipset.pch.smbus.bus.attach(addr, Eeprom::new(data));
        }
    }
    if !ddr4.is_empty() {
        Ee1004::attach_all(&mut chipset.pch.smbus.bus, ddr4);
    }

    // COM1 serial console for fstart diagnostics.
    let uart_irq = chipset.pch.isa_irq_line(4);
    chipset
        .pch
        .ports
        .map(
            0x3f8,
            Uart::LEN,
            "uart",
            Uart::new(console).with_interrupt(uart_irq),
        )
        .expect("uart 3f8");

    // ThinkPad PMH7 at 0x15e0..0x15f0.
    chipset
        .pch
        .ports
        .map(0x15e0, 0x10, "pmh7", Pmh7::default())
        .expect("pmh7 15e0");

    // Wire either the real ARC600 MEC1653 firmware (dynamic LPC BARs) or a static H8 fallback.
    let (live_ec, kbc_handle) = if let Some(ec_flash) = opts.ec_flash {
        let mut ec_machine = femu_mec1653::Machine::new(ec_flash)?;
        // Strict mode would reject the EC's first read of an unmodeled pad.
        ec_machine.explore_undetermined(femu_mec1653::Fill::Zeros);
        ec_machine.power().wake(0, 4);
        let live = Rc::new(RefCell::new(LiveEc {
            machine: ec_machine,
            clock: clock.clone(),
            irq1: chipset.pch.isa_irq_line(1),
            irq12: chipset.pch.isa_irq_line(12),
            last_sci_pulses: 0,
            pending_sci: false,
            last_error: None,
        }));
        chipset.pch.set_dynamic_ports(Box::new(LiveEcRouter {
            ec: Rc::clone(&live),
        }));
        (Some(live), None)
    } else {
        let mut ec = AcpiEc::default();
        thinkpad::init_h8(&mut ec, b"N24HT37W");
        ec.set_output(0x55);
        let ec = Rc::new(RefCell::new(ec));
        chipset
            .pch
            .ports
            .map(
                0x62,
                1,
                "ec_data",
                SharedPort {
                    dev: Rc::clone(&ec),
                    offset: 0,
                },
            )
            .expect("ec 62");
        chipset
            .pch
            .ports
            .map(0x66, 1, "ec_cmd", SharedPort { dev: ec, offset: 4 })
            .expect("ec 66");

        let mut h8_ec2 = AcpiEc::default();
        thinkpad::init_h8(&mut h8_ec2, b"N24HT37W");
        h8_ec2.set_output(0x55);
        chipset
            .pch
            .ports
            .map(0x1600, 5, "h8_ec2", h8_ec2)
            .expect("h8_ec2");

        // EC2 emulated EEPROM mailbox (0x1630 32-bit DATA / 0x1634 CMD+STAT)
        // used by Lenovo EmulatedEepromDxe / EmulatedEepromSmm on ThinkPad T480.
        chipset
            .pch
            .ports
            .map(0x1630, 5, "ec2_dbg", ThinkPadEepromEc::default())
            .expect("ec2_dbg 1630");

        let kbc = Rc::new(RefCell::new(I8042::new(chipset.pch.isa_irq_line(1))));
        chipset.pch.set_kbc_reset(Rc::clone(&kbc));
        chipset
            .pch
            .ports
            .map(
                0x60,
                1,
                "kbc_data",
                SharedPort {
                    dev: Rc::clone(&kbc),
                    offset: 0,
                },
            )
            .expect("kbc 60");
        chipset
            .pch
            .ports
            .map(
                0x64,
                1,
                "kbc_cmd",
                SharedPort {
                    dev: Rc::clone(&kbc),
                    offset: 4,
                },
            )
            .expect("kbc 64");
        (None, Some(kbc))
    };

    // Instantiate all 12 Sunrise Point-LP PCIe root ports (RP1..RP8 at 00:1c.0..7,
    // RP9..RP12 at 00:1d.0..3), deriving blocked LTSSM state from FIA LOS registers.
    for (bdf, device_id, rp, width) in [
        (Bdf::new(0, 0x1c, 0), 0x9d10u16, 1u32, 4u32),
        (Bdf::new(0, 0x1c, 1), 0x9d11, 2, 1),
        (Bdf::new(0, 0x1c, 2), 0x9d12, 3, 1),
        (Bdf::new(0, 0x1c, 3), 0x9d13, 4, 1),
        (Bdf::new(0, 0x1c, 4), 0x9d14, 5, 2),
        (Bdf::new(0, 0x1c, 5), 0x9d15, 6, 1),
        (Bdf::new(0, 0x1c, 6), 0x9d16, 7, 1),
        (Bdf::new(0, 0x1c, 7), 0x9d17, 8, 1),
        (Bdf::new(0, 0x1d, 0), 0x9d18, 9, 2),
        (Bdf::new(0, 0x1d, 1), 0x9d19, 10, 1),
        (Bdf::new(0, 0x1d, 2), 0x9d1a, 11, 2),
        (Bdf::new(0, 0x1d, 3), 0x9d1b, 12, 1),
    ] {
        chipset.pch.attach_endpoint(
            bdf,
            Box::new(RootPort::new_from_fia(
                device_id,
                rp,
                width,
                &chipset.pch.pcr,
            )),
        );
    }

    // UHD Graphics 620 at 00:02.0, xHCI at 00:14.0, thermal at 00:14.2, HDA at 00:1f.3.
    chipset
        .pch
        .attach_endpoint(Bdf::new(0, 0x02, 0), Box::new(Uhd620::new()));
    let xhci_irq = chipset.pch.endpoint_irq_line(XHCI);
    let mut xhci = XhciController::new(XhciConfig::sunrise_point_lp(12, 6), clock.clone())
        .with_irq_line(xhci_irq);
    xhci.pci.header.interrupt_pin.set(1); // INTA#
    let usb_bus = xhci.bus.clone();
    chipset.pch.attach_endpoint(XHCI, Box::new(xhci));
    chipset
        .pch
        .attach_endpoint(THERMAL, Box::new(ThermalEndpoint::new()));
    chipset
        .pch
        .attach_endpoint(HDA, Box::new(HdaEndpoint::new()));

    // Sunrise Point-LP SATA AHCI controller at 00:17.0 (zero virtual delays for fast POST).
    let sata_irq = chipset.pch.endpoint_irq_line(SATA);
    let mut ahci_cfg = AhciConfig::sunrise_point_lp().set_up_by_firmware();
    ahci_cfg.hba_reset_delay_ns = 0;
    ahci_cfg.stop_delay_ns = 0;
    ahci_cfg.clo_delay_ns = 0;
    let mut ahci = AhciController::new(ahci_cfg, clock.clone()).with_irq_line(sata_irq);
    ahci.pci.func.header.interrupt_pin.set(1); // INTA#
    if let Some(image) = opts.disk {
        ahci.attach(0, AhciDevice::Sata(SataDisk::new("FEMU SSD", image)));
    }
    chipset.pch.attach_endpoint(SATA, Box::new(ahci));

    // Sunrise Point-LP integrated I219-LM GbE at 00:1f.6.
    let wire = setup::wire(opts.pxe.as_ref());
    let gbe_irq = chipset.pch.endpoint_irq_line(GBE);
    let gbe = IntelGbE::new(
        IntelGbEConfig::new(MacFamily::Spt {
            ulp: UlpBoot::Disabled,
            me: MeMode::Present,
        })
        .with_mac([0x00, 0x16, 0x3e, 0x48, 0x00, 0x01])
        .with_link(opts.nic_link)
        .with_bar0_base(0)
        .with_bar1_base(0),
        wire,
    )
    .with_irq_line(gbe_irq);
    chipset.pch.attach_endpoint(GBE, Box::new(gbe));

    Ok((
        chipset,
        T480Handles {
            live_ec,
            kbc: kbc_handle,
            usb_bus,
        },
    ))
}

pub fn run(
    options: &Options,
    flash: Vec<u8>,
    trace: Trace,
    spds: &[SpdEntry],
) -> Result<(), Box<dyn Error>> {
    if options.ec_flash.is_some() && !options.keys.is_empty() {
        return Err("option --key is not supported with live --ec-flash on t480".into());
    }
    let clock = Clock::new();
    let ec_flash = options
        .ec_flash
        .as_ref()
        .map(|p| std::fs::read(p).map_err(|e| format!("{}: {e}", p.display())))
        .transpose()?;
    let disk = options
        .disk
        .as_ref()
        .map(|p| std::fs::read(p).map_err(|e| format!("{}: {e}", p.display())))
        .transpose()?;
    let pxe = setup::read_pxe(options, "boot.efi")?;
    let (mut chipset, handles) = chipset(
        flash,
        clock.clone(),
        options.console.writer(),
        T480Options {
            ec_flash,
            disk,
            pxe,
            nic_link: options.nic_link,
            spds: spds.to_vec(),
        },
    )?;
    let usb_disk = setup::read_usb_disk(options)?;
    let usb_bus = handles.usb_bus.clone();
    setup::attach_usb_devices(&usb_bus, usb_disk.as_deref(), !options.keys.is_empty())?;
    if let Some(path) = &options.cmos {
        let image = runner::read_cmos_file(path)?;
        chipset.pch.cmos.load(&image);
    }
    if options.kernel.is_some() {
        chipset.enable_direct_ram(T480_DIRECT_RAM_MIB);
        // ThinkPad board LPC generic I/O decode windows
        // (coreboot/src/mainboard/lenovo/sklkbl_thinkpad/devicetree.cb:36-37).
        chipset.pch.lpc.gen_dec[0].set(0x007c_1601); // 0x1600..0x1680
        chipset.pch.lpc.gen_dec[1].set(0x000c_15e1); // 0x15e0..0x15f0
    }
    let mut machine = Machine::new(chipset, model_806ea::i5_8250u(), clock, trace);
    crate::load_optional_kernel(&mut machine, options, (T480_DIRECT_RAM_MIB as u64) << 20)?;
    let nor = machine.system.chipset.pch.spi_flash.nor().clone();
    if let Some((n, fraction)) = options.flash_cut {
        nor.plan_power_cut(n, fraction);
    }
    let mut keys = options.keys.clone();
    keys.sort_by_key(|&(when, _)| when);
    let mut next_key = 0;
    let live_ec = handles.live_ec;
    let kbc = handles.kbc;
    let mut fatal_ec_error = None;
    let outcome = runner::execute(&mut machine, options, options.max_instructions, |m| {
        while next_key < keys.len() && m.system.instructions >= keys[next_key].0 {
            let scancode = keys[next_key].1;
            if let Some(ref kbc) = kbc {
                kbc.borrow_mut().push_scancode(scancode);
            }
            if let Some(usage) = femu_usb::ps2_set1_to_hid_usage(scancode) {
                usb_bus
                    .borrow_mut()
                    .inject_key(&femu_usb::PortPath(vec![2]), 0, usage);
            }
            next_key += 1;
        }
        if let Some(err) = m.system.chipset.pch.take_ec_error() {
            fatal_ec_error = Some(err);
            return Some(runner::Outcome::Reset);
        }
        runner::ends(false, &nor)
    })?;
    if let Some(err) = fatal_ec_error.or_else(|| {
        live_ec
            .as_ref()
            .and_then(|ec| ec.borrow().last_error().map(str::to_owned))
    }) {
        return Err(format!("live MEC1653 EC stopped: {err}").into());
    }
    nor.power_off();
    let flash_snap = if options.save_flash.is_some() {
        machine.system.chipset.pch.spi_flash.snapshot()
    } else {
        Vec::new()
    };
    let disk_bytes = options.save_disk.as_ref().and_then(|_| {
        machine
            .system
            .chipset
            .pch
            .fabric
            .endpoint(SATA)
            .and_then(|ep| ep.as_any().downcast_ref::<AhciController>())
            .and_then(|ahci| ahci.port_disk_bytes(0))
    });
    crate::save_run_outputs(
        options,
        &flash_snap,
        machine.system.chipset.pch.cmos.dump(),
        disk_bytes,
    )?;
    for v in machine.system.chipset.pch.take_endpoint_violations() {
        eprintln!("endpoint violation: {v}");
    }
    let spi = machine.system.chipset.pch.spi.take_violations();
    crate::summary::print_violations("spi violation", spi);
    if options.routes {
        let routes = machine.system.chipset.pch.interrupt_routes();
        crate::print_and_verify_routes(
            &routes,
            femu_bus::Device::bytes(&machine.system.chipset.pch.ram),
        );
    }
    outcome.check(options, femu_core::Runnable::trace(&machine))?;
    Ok(runner::check_cut(&nor)?)
}
