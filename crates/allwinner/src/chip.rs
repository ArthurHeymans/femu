//! What all chips have: an address map over the devices that they share.

use std::collections::BTreeMap;
use std::io::Write;

use femu_bus::{Clock, Device, Hit, Latch, Line, Ram, Width};
use femu_core::uart::Uart;
use femu_core::{AccessEvent, Audit, Coverage, Fabric};
use femu_sdhci::Card;

use crate::brom::{self, Slot};
use crate::clock::Off;
use crate::dram::{Dram, Geometry};
use crate::mmc::{Mmc, Wiring};
use crate::pio::{Generation, Pin, Pio};
use crate::syscon::Syscon;
use crate::timer::{Timers, WatchdogKind};
use crate::uart::{self, Console};

/// Registers that belong together, in a chip whose interrupt controller has the
/// parts `P`.
#[derive(Clone, Copy, Debug)]
pub enum Block<P> {
    Ccu,
    DramController,
    Mmc0,
    Pio,
    Timers,
    /// The first one is the console.
    Uart(usize),
    Interrupts(P),
    /// Controls the processor.
    Processor,
    /// Names the chip, among others.
    Syscon,
    /// Only keeps what is written.
    Stored,
}

/// Where a block is, how many bytes it has, and what the log calls it.
pub type Mapping<P> = (Block<P>, u64, u64, &'static str);

/// The clock control unit of a chip.
pub trait Clocks: Device {
    fn new(clock: &Clock) -> Self;
    /// Whether the registers of `block` have a clock and are out of reset.
    fn reaches<P>(&self, block: Block<P>) -> bool;
    /// Whether the processor has a clock.
    fn cpu_runs(&self) -> bool;
    /// Whether the DRAM and its controller keep running.
    fn dram_runs(&self) -> bool;
    /// The module clock of the SD host, if it is on.
    fn mmc0_hz(&self) -> Option<u32>;
    /// What the UARTs divide for their bit rate.
    fn uart_hz(&self) -> Option<u32>;
    /// Turns on what the boot ROM leaves on.
    fn leave_boot_rom(&mut self);
}

/// The DRAM controller and PHY of a chip.
pub trait DramController: Device {
    fn new(chips: Geometry) -> Self;
    /// The clocks of the DRAM came or went.
    fn set_clocked(&mut self, clocked: bool);
    /// The geometry that accesses go through, if they get anywhere.
    fn geometry(&self) -> Option<Geometry>;
    /// How often firmware trained the PHY, which cannot fail here on lanes that
    /// are there.
    fn trainings(&self) -> u64;
}

/// The interrupt controller of a chip.
pub trait Interrupts {
    /// What the address map has of it.
    type Part: Copy + 'static;
    /// What it looks at in who makes an access.
    type Origin: Copy;
    fn new(clock: &Clock) -> Self;
    /// The input of a shared interrupt, by its number in the manual.
    fn line(&self, number: u32) -> Line;
    /// The registers of `part` as `origin` gets to them.
    fn part(&mut self, part: Self::Part, origin: Self::Origin) -> &mut dyn Device;
    /// When a timer in it goes off.
    fn next_event_ns(&self) -> Option<u64> {
        None
    }
    fn reset(&mut self);
}

/// The pins of a device and the function that connects them.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub pins: &'static [Pin],
    pub function: u32,
}

/// What a board connects to its chip, besides the SD card and a terminal.
#[derive(Clone, Copy, Debug)]
pub struct Board {
    pub dram: Geometry,
    /// The pin that the card slot pulls low while a card is in it.
    pub card_detect: Option<Pin>,
}

/// Numbers that differ between the chips.
pub struct Spec<P: 'static> {
    pub map: &'static [Mapping<P>],
    /// More of it, for a chip that is otherwise like another.
    pub more: &'static [Mapping<P>],
    /// The SRAMs: where they are and how large. The image goes to the first.
    pub srams: &'static [(u64, usize)],
    /// The number that the chip calls itself.
    pub chip: u16,
    /// The largest image that the boot ROM loads, and where it looks.
    pub spl_len: usize,
    pub slots: &'static [Slot],
    /// The end of the DRAM window, which starts at [`DRAM_BASE`].
    pub dram_end: u64,
    pub pio: Generation,
    pub pio_banks: usize,
    pub uart0: Pins,
    /// The interrupts of all UARTs, the console first.
    pub uart_irqs: &'static [u32],
    pub card: Pins,
    pub mmc0_irq: u32,
    pub mmc_fifo: u64,
    pub timer_irqs: &'static [u32],
    pub watchdog: WatchdogKind,
}

pub trait Variant {
    type Clocks: Clocks;
    type DramController: DramController;
    type Interrupts: Interrupts;
    /// The registers that control the processor, if the map has any.
    type Processor: Device + Default;
    const SPEC: Spec<<Self::Interrupts as Interrupts>::Part>;
}

/// Where DRAM starts on every chip here.
pub const DRAM_BASE: u64 = 0x4000_0000;
/// Bytes of a block that is only stored.
const STORED_LEN: usize = 0x1000;

pub struct Chip<V: Variant> {
    srams: Vec<Ram>,
    /// What the boot ROM put in SRAM.
    spl: Vec<u8>,
    dram: Dram,
    dram_controller: V::DramController,
    ccu: V::Clocks,
    pio: Pio,
    timers: Timers,
    console: Console,
    /// The other UARTs, with nothing connected.
    uarts: Vec<Uart>,
    mmc0: Mmc,
    pub(crate) interrupts: V::Interrupts,
    pub(crate) processor: V::Processor,
    syscon: Syscon,
    /// The blocks that are only stored, by address.
    stored: BTreeMap<u64, Latch<STORED_LEN>>,
    off: Off,
    /// A register was written since the devices last learned of each other.
    stale: bool,
    /// The last access was to the SD host, where software polls.
    polled_mmc0: bool,
}

impl<V: Variant> Chip<V> {
    /// The chip of `board` as the boot ROM leaves it, with the image from the
    /// card in SRAM.
    pub fn new(
        board: Board,
        card: Card,
        clock: &Clock,
        terminal: Box<dyn Write>,
    ) -> Result<Self, String> {
        let spec = &V::SPEC;
        let spl = brom::load(card.data(), spec.slots, spec.spl_len)?;
        let interrupts = V::Interrupts::new(clock);
        let timer_lines = spec.timer_irqs.iter().map(|&irq| interrupts.line(irq));
        let stored = spec
            .map
            .iter()
            .chain(spec.more)
            .filter(|(block, ..)| matches!(block, Block::Stored))
            .map(|&(_, base, ..)| (base, Latch::default()));
        let mut uart_lines = spec.uart_irqs.iter().map(|&irq| interrupts.line(irq));
        let console = Console::new(terminal, uart_lines.next().unwrap_or_default());
        let mut chip = Self {
            srams: spec.srams.iter().map(|&(_, len)| Ram::new(len)).collect(),
            spl,
            dram: Dram::new(board.dram),
            dram_controller: V::DramController::new(board.dram),
            ccu: V::Clocks::new(clock),
            pio: Pio::new(spec.pio, spec.pio_banks),
            timers: Timers::new(clock.clone(), timer_lines.collect(), spec.watchdog),
            console,
            uarts: uart_lines
                .map(|line| uart::new(Box::new(std::io::sink()), line))
                .collect(),
            mmc0: Mmc::new(
                spec.mmc_fifo,
                Some(card),
                interrupts.line(spec.mmc0_irq),
                clock.clone(),
            ),
            interrupts,
            processor: V::Processor::default(),
            syscon: Syscon::new(spec.chip),
            stored: stored.collect(),
            off: Off,
            stale: true,
            polled_mmc0: false,
        };
        if let Some(pin) = board.card_detect {
            chip.pio.drive(pin, false);
        }
        chip.leave_boot_rom();
        Ok(chip)
    }

    pub fn console(&mut self) -> &mut Uart {
        &mut self.console.uart
    }

    /// What the boot ROM leaves behind: the image, and the pins of the card.
    /// Its card work is not visible here, so that the image has to do its own.
    fn leave_boot_rom(&mut self) {
        self.srams[0].store(0, &self.spl);
        self.ccu.leave_boot_rom();
        for &pin in V::SPEC.card.pins {
            self.pio.set_function(pin, V::SPEC.card.function);
        }
    }

    fn connected(&self, wanted: Pins) -> bool {
        let mut pins = wanted.pins.iter();
        pins.all(|&pin| self.pio.function(pin) == wanted.function)
    }

    /// Passes clocks and pins on to the devices that depend on them.
    fn rewire(&mut self) {
        if !std::mem::take(&mut self.stale) {
            return;
        }
        self.dram_controller.set_clocked(self.ccu.dram_runs());
        self.dram.program(self.dram_controller.geometry());
        self.mmc0.wire(Wiring {
            module_hz: self.ccu.mmc0_hz(),
            muxed: self.connected(V::SPEC.card),
        });
        let muxed = self.connected(V::SPEC.uart0);
        self.console.connect(muxed, self.ccu.uart_hz());
    }

    fn registers(
        &mut self,
        addr: u64,
        origin: <V::Interrupts as Interrupts>::Origin,
    ) -> Option<Hit<'_>> {
        let &(block, base, _, label) = V::SPEC
            .map
            .iter()
            .chain(V::SPEC.more)
            .find(|(_, base, len, _)| (*base..base + len).contains(&addr))?;
        self.polled_mmc0 = matches!(block, Block::Mmc0);
        let device: &mut dyn Device = if self.ccu.reaches(block) {
            self.stale = true;
            match block {
                Block::Ccu => &mut self.ccu,
                Block::DramController => &mut self.dram_controller,
                Block::Mmc0 => &mut self.mmc0,
                Block::Pio => &mut self.pio,
                Block::Timers => &mut self.timers,
                Block::Uart(0) => &mut self.console,
                Block::Uart(n) => &mut self.uarts[n - 1],
                Block::Interrupts(part) => self.interrupts.part(part, origin),
                Block::Processor => &mut self.processor,
                Block::Syscon => &mut self.syscon,
                Block::Stored => self.stored.get_mut(&base)?,
            }
        } else {
            &mut self.off
        };
        Some(Hit::new(device, addr - base, label))
    }

    /// Which SRAM is at `addr`, and where in it.
    fn sram_at(addr: u64) -> Option<(usize, u64)> {
        V::SPEC
            .srams
            .iter()
            .enumerate()
            .find_map(|(n, &(base, len))| {
                let at = addr.checked_sub(base)?;
                (at < len as u64).then_some((n, at))
            })
    }

    /// Where in the DRAM window `addr` is.
    fn dram_at(addr: u64) -> Option<u64> {
        let window = DRAM_BASE..V::SPEC.dram_end;
        window.contains(&addr).then(|| addr - DRAM_BASE)
    }
}

impl<V: Variant> Fabric for Chip<V> {
    type Origin = <V::Interrupts as Interrupts>::Origin;

    fn memory(&mut self, addr: u64, origin: Self::Origin) -> Option<Hit<'_>> {
        if let Some((n, at)) = Self::sram_at(addr) {
            return Some(Hit::new(&mut self.srams[n], at, "sram").quiet());
        }
        self.rewire();
        if let Some(at) = Self::dram_at(addr) {
            let dram = self.dram.answers().then_some(&mut self.dram)?;
            return Some(Hit::new(dram, at, "dram").quiet());
        }
        self.registers(addr, origin)
    }

    fn peek(&mut self, addr: u64, buf: &mut [u8]) -> usize {
        if let Some(at) = Self::dram_at(addr) {
            self.rewire();
            if !self.dram.answers() {
                return 0;
            }
            for (byte, at) in buf.iter_mut().zip(at..) {
                *byte = self.dram.read(at, Width::B1) as u8;
            }
            return buf.len();
        }
        Self::sram_at(addr).map_or(0, |(n, at)| self.srams[n].load(at as usize, buf))
    }

    fn ram(&mut self) -> (u64, &mut [u8]) {
        self.rewire();
        (DRAM_BASE, self.dram.window().unwrap_or_default())
    }

    fn tick(&mut self) {
        self.timers.tick();
        self.mmc0.tick();
    }

    fn next_event_ns(&self) -> Option<u64> {
        let events = [
            self.timers.next_event_ns(),
            self.mmc0.next_event_ns(),
            self.interrupts.next_event_ns(),
        ];
        events.into_iter().flatten().min()
    }

    /// Only the SD host has something to wait for.
    fn take_poll(&mut self) -> Option<u64> {
        let polled = std::mem::take(&mut self.polled_mmc0);
        polled.then(|| self.mmc0.next_poll_ns()).flatten()
    }

    fn take_reset(&mut self) -> bool {
        self.timers.bites()
    }

    fn reset(&mut self) {
        self.ccu.reset();
        self.dram_controller.reset();
        self.pio.reset();
        self.timers.reset();
        self.console.reset();
        self.uarts.iter_mut().for_each(Device::reset);
        self.mmc0.reset();
        self.interrupts.reset();
        self.processor.reset();
        self.syscon.reset();
        self.stored.values_mut().for_each(Device::reset);
        self.leave_boot_rom();
        self.stale = true;
    }

    fn report_gaps(&self, audit: &mut Audit) {
        let trainings = self.dram_controller.trainings();
        if trainings != 0 {
            audit.record(AccessEvent {
                target: "dram_training",
                offset: 0,
                width: Width::B4,
                write: true,
                value: trainings,
                coverage: Coverage::AssumedSuccess,
            });
        }
    }

    fn take_trace_events(&mut self) -> Vec<String> {
        let stuck = (!self.ccu.cpu_runs()).then(|| "ccu: the processor lost its clock".into());
        let complaint = self.console.take_complaint();
        complaint.into_iter().chain(stuck).collect()
    }
}
