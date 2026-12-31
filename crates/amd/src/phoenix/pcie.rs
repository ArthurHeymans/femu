//! Physical M.2 sockets on the MPIO fabric. A populated socket is not a
//! trained link. PCI configuration, BAR access and DMA all use the same port.

use femu_bus::{Device, Ram, Width};
use femu_nvme::{BAR0_SIZE, Nvme};
use femu_pci::{Bdf, CMD_BUS_MASTER, Identity, PcieFunction, fabric::bridge_forwards_mmio};
use tock_registers::{LocalRegisterCopy, register_bitfields};

use super::{AmdGpio, AmdSoc, FchAcpiMmio, Retrain, Smn};
use crate::iommu::{Route, forwarding_bus};
use crate::smn::{MpioTransferAsk, MpioWork};

register_bitfields![u32,
    Link [START OFFSET(0) NUMBITS(16) [], WIDTH OFFSET(16) NUMBITS(6) [],
          REVERSED OFFSET(22) NUMBITS(1) [], KIND OFFSET(28) NUMBITS(4) []],
    Clocks [CLK0 OFFSET(0) NUMBITS(2) [], CLK1 OFFSET(2) NUMBITS(2) [],
            CLK4 OFFSET(4) NUMBITS(2) [], CLK2 OFFSET(6) NUMBITS(2) []]
];

/// The verified CLKREQ pins on Lotus. CLK4 precedes CLK2 in MISCx00.
#[derive(Clone, Copy, Debug)]
pub enum ClockPin {
    Clk0,
    Clk1,
    Clk2,
    Clk4,
}

/// `first` and `last` are ordered PHY lanes, not package lanes. The root
/// port is the board's routing for the corresponding logical bridge.
#[derive(Clone, Copy, Debug)]
pub struct M2Slot {
    pub name: &'static str,
    pub root: Bdf,
    first: u16,
    last: u16,
    clock: Option<ClockPin>,
    reset: Option<(u16, u8)>,
}

impl M2Slot {
    pub const fn new(name: &'static str, root: Bdf, first: u16, last: u16) -> Self {
        assert!(matches!(first.abs_diff(last), 1 | 3));
        Self {
            name,
            root,
            first,
            last,
            clock: None,
            reset: None,
        }
    }

    /// An independent PERST# pad, when present, must also select its GPIO mux.
    pub const fn signals(mut self, clock: ClockPin, reset: Option<(u16, u8)>) -> Self {
        self.clock = Some(clock);
        self.reset = reset;
        self
    }

    fn width(self) -> u16 {
        self.first.abs_diff(self.last) + 1
    }

    fn matches(self, request: &Request) -> bool {
        request.start == self.first.min(self.last)
            && request.width == self.width()
            && request.reversed == (self.first > self.last)
            && request.kind == 0
            && request.enabled
            && request
                .port
                .is_none_or(|(dev, fun)| (dev, fun) == (self.root.device, self.root.function))
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LinkFault {
    #[default]
    None,
    NoPower,
    HeldReset,
    Training,
    X1,
    X2,
}

/// SWRST_CONTROL_6 is per wrapper. The bit follows the physical ASK order,
/// not the PCI function. The BIOS can transfer a new ASK after training.
#[derive(Clone, Copy)]
struct TrainingHold {
    wrapper: u32,
    local: u32,
}

impl TrainingHold {
    fn for_request(row: &Request) -> Option<Self> {
        (row.local < 32).then_some(Self {
            wrapper: u32::from(row.start >= 20),
            local: row.local,
        })
    }

    fn held(self, smn: &mut Smn) -> bool {
        smn.read(0x1118_0428 + self.wrapper * 0x10_0000) & (1 << self.local) != 0
    }
}

pub(super) struct Port {
    pub slot: M2Slot,
    pub root: PcieFunction,
    pub drive: Option<Nvme>,
    fault: LinkFault,
    training_hold: Option<TrainingHold>,
}

impl Port {
    pub fn new(slot: M2Slot) -> Self {
        let mut root = PcieFunction::new(Identity::amd(0x14ed, 0, 0x06_04_00, 0x01));
        root.header.configure_type1_bridge();
        root.configure_pcie_root_port(0x58, 0x0010_0004 | u32::from(slot.width()) << 4, 0, 0);
        if slot.reset.is_some() {
            root.configure_pm(0x50, 0xc803);
        }
        Self {
            slot,
            root,
            drive: None,
            fault: LinkFault::None,
            training_hold: None,
        }
    }

    pub fn populate(&mut self, disk: Vec<u8>, fault: LinkFault, index: usize) {
        let mut drive =
            Nvme::new_with_intx(disk).with_serial(format!("FEMU-NVME-{:04}", index + 1));
        drive.pci.configure_msi(0x50, 0);
        drive.pci.configure_pm(0x40, 0xc803);
        self.drive = Some(drive);
        self.fault = fault;
        self.down();
    }

    pub fn down(&mut self) {
        self.training_hold = None;
        self.root
            .set_link_status(0, if self.drive.is_some() { 0x40 } else { 0 });
    }

    fn train(&mut self, gpio: &mut AmdGpio, fch: &mut FchAcpiMmio) -> Result<u16, &'static str> {
        if self.drive.is_none() {
            return Err("empty");
        }
        if self.fault == LinkFault::NoPower {
            return Err("power");
        }
        if self.fault == LinkFault::HeldReset
            || self.slot.reset.is_some_and(|(pin, mux)| {
                !gpio.drives_high(pin)
                    || fch.read(0xd00 + u64::from(pin), Width::B1) != u64::from(mux)
            })
        {
            return Err("reset");
        }
        if let Some(clock) = self.slot.clock {
            let clocks =
                LocalRegisterCopy::<u32, Clocks::Register>::new(fch.read(0xe00, Width::B4) as u32);
            let field = match clock {
                ClockPin::Clk0 => Clocks::CLK0,
                ClockPin::Clk1 => Clocks::CLK1,
                ClockPin::Clk2 => Clocks::CLK2,
                ClockPin::Clk4 => Clocks::CLK4,
            };
            if !matches!(clocks.read(field), 1 | 3) {
                return Err("clock");
            }
        }
        if self.fault == LinkFault::Training {
            return Err("training");
        }
        let width = match self.fault {
            LinkFault::X1 => 1,
            LinkFault::X2 => 2,
            _ => self.slot.width(),
        };
        self.root.set_link_status(0x2004 | (width << 4), 0x40);
        Ok(width)
    }

    pub(super) fn enter_s0i3(&mut self, smn: &mut Smn, gpio: &mut AmdGpio, fch: &mut FchAcpiMmio) {
        let (Some((pin, mux)), Some(port), Some(drive)) =
            (self.slot.reset, self.training_hold, &self.drive)
        else {
            return;
        };
        if !self.root.link_active() {
            return;
        } // _OFF may already have asserted PERST#.
        let key = (port.wrapper, port.local, 0); // single-function NVMe endpoint
        // Lotus 4.05 PWDI only saves the link. PWEN expects PRST low
        // on wake. Infer PMFW ownership only for the observed reset-pad
        // policy and a registered endpoint that actually entered D3hot.
        const RESET_ON_S0I3: u32 = 0x0002_0200;
        if smn.power.gpio.get(&pin) == Some(&RESET_ON_S0I3)
            && let Some(&offset) = smn.power.endpoints.get(&key)
            && drive.pci.d3hot_at(offset)
            && self.root.in_d3hot()
            && gpio.drives_high(pin)
            && fch.read(0xd00 + u64::from(pin), Width::B1) == u64::from(mux)
        {
            smn.push_trace(format!(
                "S0i3 PMFW {} port={key:?} PMCSR={offset:#x} GPIO{pin} reset",
                self.slot.name
            ));
            gpio.assert_reset(pin);
            self.sample_reset(smn, gpio, fch);
        }
    }

    pub(super) fn sample_reset(
        &mut self,
        smn: &mut Smn,
        gpio: &mut AmdGpio,
        fch: &mut FchAcpiMmio,
    ) {
        let Some((pin, _)) = self.slot.reset else {
            return;
        };
        let Some(hold) = self.training_hold else {
            return;
        };
        let released = gpio.drives_high(pin);
        if !released && self.root.link_active() {
            self.root.set_link_status(0, 0x40);
            let drive = self.drive.as_mut().expect("only a populated socket trains");
            drive.reset();
            drive.pci.configure_msi(0x50, 0);
            drive.pci.configure_pm(0x40, 0xc803);
            smn.push_trace(format!(
                "NVMe {} PERST# asserted, link down",
                self.slot.name
            ));
        } else if released
            && !self.root.link_active()
            && !hold.held(smn)
            && let Ok(width) = self.train(gpio, fch)
        {
            smn.push_trace(format!(
                "NVMe {} PERST# released, link up x{width}",
                self.slot.name
            ));
        }
    }

    pub(super) fn resume_wait_us(&self, smn: &mut Smn) -> u64 {
        if self.training_hold.is_none() || self.root.link_active() {
            return 0;
        }
        let lane = self.slot.first.min(self.slot.last);
        let Some(&(root, policy)) = smn.mpio_links.get(&lane) else {
            return 0;
        };
        if root != self.slot.root {
            return 0;
        }
        // Unit 00516 took 1.388 s to resume with training enabled versus
        // 0.111 s with MPIO 0x24 action 3. PERST# stays asserted until _ON.
        let wait = match policy {
            Retrain::Firmware => 1_280_000,
            Retrain::Os => 0,
        };
        smn.push_trace(format!(
            "S0i3 NVMe {root} lane={lane} held in reset, MPIO wait={wait} us"
        ));
        wait
    }

    pub fn bus(&mut self) -> Option<u8> {
        if self.drive.is_none() || !self.root.link_active() {
            return None;
        }
        let sec = self.root.read(0x19, Width::B1) as u8;
        let sub = self.root.read(0x1a, Width::B1) as u8;
        (sec != 0 && sec <= sub).then_some(sec)
    }

    pub fn mmio_offset(&mut self, addr: u64) -> Option<u64> {
        let drive = self.drive.as_ref()?;
        let base = drive.bar0()?;
        if !self.root.in_d0() || !drive.pci.in_d0() {
            return None;
        }
        let offset = addr.checked_sub(base)?;
        if offset >= u64::from(BAR0_SIZE)
            || self.bus().is_none()
            || !bridge_forwards_mmio(&self.root.header, addr)
        {
            return None;
        }
        Some(offset)
    }

    pub(super) fn take_msi(
        &mut self,
        ram: &mut Ram,
        iommu: &crate::iommu::AmdIommu,
        apic_id: u32,
    ) -> Option<u8> {
        if !self.drive.as_ref()?.msi_pending
            || !self.root.in_d0()
            || self.root.header.command.get() & CMD_BUS_MASTER == 0
        {
            return None;
        }
        let bus = self.bus()?;
        let drive = self.drive.as_mut()?;
        if !drive.pci.in_d0() || !drive.interrupt_pending() {
            return None;
        }
        // AMD uses the same interrupt table index in MSI data and an
        // IOAPIC redirection entry. Keep the destination for pass-through.
        let vector = crate::iommu::resolve_pci_msi(
            &drive.pci,
            ram,
            u16::from(bus) << 8,
            apic_id,
            |ram, dev_id, rte, apic_id| iommu.resolve_ioapic_vector_for(ram, dev_id, rte, apic_id),
        )?;
        drive.msi_pending = false;
        Some(vector)
    }

    pub fn tick(
        &mut self,
        ram: &mut Ram,
        iommus: &std::collections::BTreeMap<u8, crate::iommu::AmdIommu>,
    ) {
        let bus = self.bus().and(forwarding_bus(&self.root.header));
        if let Some(drive) = &mut self.drive
            && drive.pci.in_d0()
            && self.root.in_d0()
        {
            let route = Route {
                iommu: iommus.get(&self.slot.root.bus),
                bus,
                function: 0,
            };
            route.tick(drive, ram);
        }
    }
}

/// The FW3 link descriptor is 13 dwords. Capture its inputs at TRANSFER_ASK;
/// GET_ASK's output address need not contain the original descriptors.
#[derive(Clone, Copy, Debug)]
struct Request {
    start: u16,
    width: u16,
    reversed: bool,
    kind: u32,
    enabled: bool,
    port: Option<(u8, u8)>,
    local: u32,
    trained: bool,
}

/// The link to a soldered device. `lane` is the lowest one of the PHY.
#[derive(Clone, Copy, Debug)]
pub struct OnboardLink {
    pub lane: u16,
    pub width: u16,
    /// The PHY's lanes count down.
    pub reversed: bool,
    /// PCIe generation it trains to.
    pub speed: u16,
    pub root: Bdf,
}

impl OnboardLink {
    fn matches(&self, request: &Request) -> bool {
        self.lane == request.start
            && self.width == request.width
            && self.reversed == request.reversed
            && request
                .port
                .is_none_or(|port| port == (self.root.device, self.root.function))
    }

    /// Link Capabilities of its root port: 32 GT/s at the link's width, as all
    /// those of an S8047 have.
    pub(super) fn port_capabilities(&self) -> u32 {
        0x0010_0005 | u32::from(self.width) << 4
    }

    /// Link Status with the link active.
    pub(super) fn status(&self) -> u16 {
        0x2000 | self.width << 4 | self.speed
    }
}

#[derive(Default, PartialEq, Eq)]
enum Phase {
    #[default]
    Idle,
    Mapped,
    Configured,
    Reset,
    Trained,
}

#[derive(Default)]
pub(crate) struct Plan {
    phase: Phase,
    rows: Vec<Request>,
    // Board-attached x1 ports, not a property of the CPU generation.
    pub(super) onboard: Vec<OnboardLink>,
}

const ASK: u64 = 0x34;

impl Plan {
    pub fn transfer(&mut self, ram: &mut Ram, xfer: MpioTransferAsk, soc: AmdSoc) -> Vec<String> {
        self.phase = Phase::Idle;
        self.rows.clear();
        let mut lines = Vec::new();
        let mut local = [0; 16];
        if xfer.count > 128
            || xfer.buffer.saturating_add(u64::from(xfer.count) * ASK) > ram.len() as u64
        {
            lines.push(format!(
                "MPIO invalid ASK table at {:#x} count={}",
                xfer.buffer, xfer.count
            ));
            return lines;
        }
        for i in 0..u64::from(xfer.count) {
            let addr = xfer.buffer + i * ASK;
            let word =
                LocalRegisterCopy::<u32, Link::Register>::new(ram.read(addr, Width::B4) as u32);
            let start = word.read(Link::START) as u16;
            let width = word.read(Link::WIDTH) as u16;
            let reversed = word.is_set(Link::REVERSED);
            let kind = word.read(Link::KIND);
            let devfn = ram.read(addr + 8, Width::B1) as u8;
            let (dev, fun) = (devfn >> 3, devfn & 7);
            let attr = ram.read(addr + 12, Width::B4);
            let wrapper = match (soc, start) {
                (AmdSoc::Phoenix, _) => usize::from(start >= 20),
                (_, 0..128) => usize::from(start / 16),
                (_, 128..132) => 8,
                (_, 132..136) => 9,
                _ => 10 + usize::from((start - 136) / 16).min(5),
            };
            self.rows.push(Request {
                start,
                width,
                reversed,
                kind,
                enabled: attr & 1 != 0,
                port: (devfn != 0).then_some((dev, fun)),
                local: local[wrapper],
                trained: false,
            });
            local[wrapper] += 1;
            lines.push(format!("MPIO ASK[{i}] start={start} width={width} reversed={reversed} type={kind:#x} requested={dev:02x}.{fun} attr={attr:#x}"));
        }
        lines
    }

    fn reply(&self, ram: &mut Ram, buffer: u64) -> bool {
        let available = (ram.len() as u64).saturating_sub(buffer) / ASK;
        if self.rows.is_empty() || self.rows.len() as u64 > available {
            return false;
        }
        for (i, request) in self.rows.iter().enumerate() {
            let state = match self.phase {
                Phase::Mapped => 1,
                Phase::Configured => 2,
                Phase::Reset => 4,
                Phase::Trained if request.trained => 6,
                Phase::Trained => 8,
                Phase::Idle => return false,
            };
            ram.write(
                buffer + i as u64 * ASK + 0x20,
                Width::B4,
                u64::from(state | request.local << 16),
            );
        }
        true
    }
}

pub(super) fn service(
    smn: &mut Smn,
    ram: &mut Ram,
    ports: &mut [Port],
    nic: Option<Bdf>,
    gpio: &mut AmdGpio,
    fch: &mut FchAcpiMmio,
) {
    let Some(work) = smn.mpio_work.take() else {
        return;
    };
    let accepted = match work {
        MpioWork::Transfer(xfer) => {
            let soc = smn.soc();
            for message in smn.plan.transfer(ram, xfer, soc) {
                smn.push_trace(message);
            }
            !smn.plan.rows.is_empty()
        }
        MpioWork::Get(buffer) => smn.plan.reply(ram, buffer),
        MpioWork::Setup(phase) => {
            let plan = &mut smn.plan;
            plan.phase = match (&plan.phase, phase) {
                (_, 1) if !plan.rows.is_empty() => Phase::Mapped,
                (Phase::Mapped, 6) => Phase::Configured,
                (Phase::Configured, 8) => Phase::Reset,
                (Phase::Reset, 0x30) => Phase::Trained,
                _ => Phase::Idle,
            };
            if plan.phase == Phase::Trained {
                train(smn, ports, nic, gpio, fch);
            } else {
                for port in ports {
                    port.down();
                }
                for row in &mut plan.rows {
                    row.trained = false;
                }
                smn.mpio_links.clear();
            }
            smn.plan.phase != Phase::Idle
        }
    };
    if !accepted {
        smn.push_trace(format!("MPIO rejected {work:?}"));
    }
    smn.complete_mpio(work, accepted);
}

fn train(
    smn: &mut Smn,
    ports: &mut [Port],
    nic: Option<Bdf>,
    gpio: &mut AmdGpio,
    fch: &mut FchAcpiMmio,
) {
    smn.mpio_links.clear();
    smn.power.endpoints.clear();
    for port in ports.iter_mut() {
        port.down();
    }
    let mut messages = Vec::new();
    for request in &mut smn.plan.rows {
        let lane = request.start;
        let root = if let Some(port) = ports.iter_mut().find(|p| p.slot.matches(request)) {
            let result = port.train(gpio, fch);
            let state = match result {
                Ok(width) => {
                    if port.slot.reset.is_some() {
                        port.training_hold = TrainingHold::for_request(request);
                    }
                    format!("up x{width} Gen4")
                }
                Err(reason) => format!("down {reason}"),
            };
            messages.push(format!(
                "MPIO NVMe {} {} lane={lane} {state}",
                port.slot.name, port.slot.root
            ));
            result.ok().map(|_| port.slot.root)
        } else if request.enabled && request.kind == 0 {
            smn.plan
                .onboard
                .iter()
                .find(|link| link.matches(request))
                .map(|link| link.root)
                .or_else(|| {
                    nic.filter(|n| {
                        request.port == Some((n.device, n.function))
                            && !smn.plan.onboard.iter().any(|link| link.root == *n)
                    })
                })
        } else {
            None
        };
        request.trained = root.is_some();
        if let Some(bdf) = root {
            smn.mpio_links.insert(lane, (bdf, Retrain::Firmware));
        }
    }
    for message in messages {
        smn.push_trace(message);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pmfw_only_resets_the_registered_d3_endpoint() {
        let mut smn = Smn::default();
        let mut gpio = AmdGpio::new(256);
        let mut fch = FchAcpiMmio::default();
        let slot =
            M2Slot::new("2280", Bdf::new(0, 2, 4), 24, 27).signals(ClockPin::Clk4, Some((78, 1)));
        let mut port = Port::new(slot);
        port.populate(Vec::new(), LinkFault::None, 0);
        gpio.write(78 * 4, Width::B4, 0x00d1_1000);
        fch.write(0xd00 + 78, Width::B1, 1);
        fch.write(0xe00, Width::B4, 0x1055);
        port.train(&mut gpio, &mut fch).unwrap();
        port.training_hold = Some(TrainingHold {
            wrapper: 1,
            local: 0,
        });
        port.root.write(0x54, Width::B2, 3);
        port.drive.as_mut().unwrap().pci.write(0x44, Width::B2, 3);
        smn.power.gpio.insert(78, 0x0002_0200);

        // The two ROMs use different local port numbers for the same socket.
        smn.write(0x0c91_09cc, 1);
        smn.write(0x0c91_09d0, 0x4100_4401);
        smn.write(0x0c91_09c8, 0x25 << 8);
        port.enter_s0i3(&mut smn, &mut gpio, &mut fch);
        assert!(port.root.link_active());
        smn.write(0x0c91_09d0, 0x4000_4401);
        smn.write(0x0c91_09c8, 0x25 << 8);
        port.enter_s0i3(&mut smn, &mut gpio, &mut fch);
        assert!(!gpio.drives_high(78));
        assert!(!port.root.link_active());
    }

    #[test]
    fn live_bridge_and_board_signals_gate_the_drive() {
        let slot =
            M2Slot::new("bay2", Bdf::new(0, 1, 4), 3, 0).signals(ClockPin::Clk2, Some((156, 0)));
        let mut port = Port::new(slot);
        port.populate(Vec::new(), LinkFault::None, 0);
        let mut fch = FchAcpiMmio::default();
        let mut gpio = AmdGpio::new(256);
        let bar = 0x9000_0000;
        let drive = port.drive.as_mut().unwrap();
        drive.pci.write(0x10, Width::B4, bar);
        drive.pci.write(4, Width::B2, 2);
        port.root.write(4, Width::B2, 6);
        port.root.write(0x18, Width::B4, 0x0001_0100);
        assert_eq!(port.train(&mut gpio, &mut fch), Err("reset"));
        gpio.write(156 * 4, Width::B4, 0x00c0_0000);
        assert_eq!(port.train(&mut gpio, &mut fch), Err("clock"));
        fch.write(0xe00, Width::B4, 0x40);
        assert_eq!(port.bus(), None);
        assert_eq!(port.train(&mut gpio, &mut fch), Ok(4));
        assert_eq!(port.bus(), Some(1));
        assert_eq!(port.mmio_offset(bar), None, "no bridge window");
        port.root.write(0x20, Width::B4, 0x9000_9000);
        assert_eq!(port.mmio_offset(bar + 4), Some(4));
        port.down();
        assert_eq!(port.bus(), None);
        assert_eq!(port.mmio_offset(bar + 4), None, "stale BAR after link loss");
    }
}
