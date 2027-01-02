//! The SD/MMC host (SMHC) with its card, driven by the processor.
//!
//! Commands and data take the time they need on the bus. The DMA engine is not
//! modelled.

use femu_bus::{Clock, Device, Line, Width};
use femu_core::fabric::{ticks, time_of};
use femu_sdhci::Card;
use femu_sdhci::card::{CardResponse, CardState};
use tock_registers::{LocalRegisterCopy, register_bitfields};

register_bitfields![u32,
    GLOBAL [
        SOFT_RESET OFFSET(0) NUMBITS(1) [],
        FIFO_RESET OFFSET(1) NUMBITS(1) [],
        DMA_RESET OFFSET(2) NUMBITS(1) [],
        INTERRUPTS OFFSET(4) NUMBITS(1) [],
        /// The processor reaches the FIFO, not the DMA engine.
        FIFO_BY_CPU OFFSET(31) NUMBITS(1) []
    ],
    CARD_CLOCK [
        DIVIDER OFFSET(0) NUMBITS(8) [],
        ENABLE OFFSET(16) NUMBITS(1) []
    ],
    COMMAND [
        INDEX OFFSET(0) NUMBITS(6) [],
        RESPONSE OFFSET(6) NUMBITS(1) [],
        LONG OFFSET(7) NUMBITS(1) [],
        CHECK_CRC OFFSET(8) NUMBITS(1) [],
        DATA OFFSET(9) NUMBITS(1) [],
        WRITE OFFSET(10) NUMBITS(1) [],
        AUTO_STOP OFFSET(12) NUMBITS(1) [],
        /// Only takes over the card clock.
        CLOCK_ONLY OFFSET(21) NUMBITS(1) [],
        START OFFSET(31) NUMBITS(1) []
    ],
    EVENTS [
        COMMAND_DONE OFFSET(2) NUMBITS(1) [],
        DATA_OVER OFFSET(3) NUMBITS(1) [],
        RESPONSE_CRC OFFSET(6) NUMBITS(1) [],
        DATA_CRC OFFSET(7) NUMBITS(1) [],
        RESPONSE_TIMEOUT OFFSET(8) NUMBITS(1) [],
        DATA_TIMEOUT OFFSET(9) NUMBITS(1) [],
        /// The processor read an empty FIFO or wrote a full one.
        FIFO_ERROR OFFSET(11) NUMBITS(1) [],
        STOP_DONE OFFSET(14) NUMBITS(1) []
    ],
    STATUS [
        FIFO_EMPTY OFFSET(2) NUMBITS(1) [],
        FIFO_FULL OFFSET(3) NUMBITS(1) [],
        CARD_PRESENT OFFSET(8) NUMBITS(1) [],
        LEVEL OFFSET(17) NUMBITS(14) []
    ]
];

/// Words in the FIFO, and bytes.
const FIFO_WORDS: usize = 32;
const FIFO_LEN: usize = 4 * FIFO_WORDS;
/// The most a card takes before it has an address, and in default speed mode.
const IDENTIFICATION_HZ: u32 = 400_000;
const DEFAULT_SPEED_HZ: u32 = 25_000_000;
const HIGH_SPEED_HZ: u32 = 50_000_000;
/// The blocks of a card, which a high-capacity one cannot change.
const BLOCK: u32 = 512;
/// Clocks of a command and its response, and the least there are between them.
const COMMAND_CLOCKS: u32 = 48;
const LONG_RESPONSE_CLOCKS: u32 = 136;
const GAP_CLOCKS: u32 = 8;

/// What the rest of the chip gives the host.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Wiring {
    /// The module clock, if it runs.
    pub module_hz: Option<u32>,
    /// The pins of the card slot belong to the host.
    pub muxed: bool,
}

#[derive(Clone, Copy)]
enum Direction {
    /// From the card
    Read,
    /// To this place on the card
    Write { to: u64 },
}

/// Data on its way through the FIFO, which the processor fills or drains and
/// the card clock moves over the bus.
struct Transfer {
    direction: Direction,
    /// All of it, as far as it is known.
    bytes: Vec<u8>,
    len: usize,
    /// How much the processor moved, and how much crossed the bus.
    by_cpu: usize,
    on_bus: usize,
    /// When the last of it crossed.
    since: u64,
    /// The host stops the card by itself at the end.
    stop: bool,
}

impl Transfer {
    /// Words in the FIFO. One that is partly on the bus still has its place when
    /// it goes to the card, and does not have it yet when it comes from there.
    fn words(&self) -> usize {
        match self.direction {
            Direction::Read => (self.on_bus - self.by_cpu) / 4,
            Direction::Write { .. } => (self.by_cpu - self.on_bus).div_ceil(4),
        }
    }

    /// The processor takes a word, if there is one from the card.
    fn pop(&mut self) -> Option<u32> {
        if !matches!(self.direction, Direction::Read) || self.words() == 0 {
            return None;
        }
        let word = self.bytes.get(self.by_cpu..)?.first_chunk()?;
        self.by_cpu += 4;
        Some(u32::from_le_bytes(*word))
    }

    /// The processor adds a word for the card, if that has a place.
    fn push(&mut self, word: u32) -> Option<()> {
        let goes_to_card = matches!(self.direction, Direction::Write { .. });
        if !goes_to_card || self.by_cpu == self.len || self.words() == FIFO_WORDS {
            return None;
        }
        self.bytes.extend_from_slice(&word.to_le_bytes());
        self.by_cpu += 4;
        Some(())
    }

    /// How far the bus gets without the processor.
    fn reach(&self) -> usize {
        match self.direction {
            Direction::Read => self.len.min(self.by_cpu + FIFO_LEN),
            Direction::Write { .. } => self.by_cpu,
        }
    }

    /// Time goes on to `now`, where the bus moves `rate` bytes per second.
    /// Without a clock, the card waits. Returns whether this was the end.
    fn advance(&mut self, now: u64, rate: Option<u64>) -> bool {
        let room = self.reach() - self.on_bus;
        let passed = now.saturating_sub(self.since);
        let moved = rate.map(|rate| (rate, ticks(passed, rate)));
        match moved.filter(|&(_, moved)| moved < room as u64) {
            Some((rate, moved)) => {
                self.on_bus += moved as usize;
                self.since += moved * 1_000_000_000 / rate;
            }
            None => {
                self.on_bus += if rate.is_some() { room } else { 0 };
                self.since = now;
            }
        }
        self.on_bus == self.len
    }

    /// How many bytes are left to the end, if the bus gets there without the
    /// processor.
    fn left_to_end(&self) -> usize {
        match self.reach() == self.len {
            true => self.len - self.on_bus,
            false => 0,
        }
    }

    /// How many bytes have to cross the bus before the processor can go on.
    fn awaited(&self) -> usize {
        match self.direction {
            Direction::Read if self.words() == 0 => (self.len - self.on_bus).min(FIFO_LEN / 2),
            Direction::Write { .. } if self.by_cpu == self.len => self.len - self.on_bus,
            Direction::Write { .. } if self.words() == FIFO_WORDS => FIFO_LEN / 2,
            _ => 0,
        }
    }
}

/// A command with what the card said to it.
struct Outcome {
    command: LocalRegisterCopy<u32, COMMAND::Register>,
    response: CardResponse,
}

pub struct Mmc {
    clock: Clock,
    card: Option<Card>,
    interrupt: Line,
    fifo_at: u64,
    wiring: Wiring,
    global: LocalRegisterCopy<u32, GLOBAL::Register>,
    clock_control: LocalRegisterCopy<u32, CARD_CLOCK::Register>,
    /// The card clock since the last command that took it over.
    card_clock: LocalRegisterCopy<u32, CARD_CLOCK::Register>,
    width: u32,
    block_size: u32,
    byte_count: u32,
    argument: u32,
    command: LocalRegisterCopy<u32, COMMAND::Register>,
    response: [u32; 4],
    mask: u32,
    events: LocalRegisterCopy<u32, EVENTS::Register>,
    transfer: Option<Transfer>,
    /// What a command that is on the bus brings, and when.
    outcome: Option<(u64, Outcome)>,
    /// The last read was of a register that shows progress.
    polled: bool,
    rest: [u32; 0x400],
}

impl Mmc {
    pub fn new(fifo_at: u64, card: Option<Card>, interrupt: Line, clock: Clock) -> Self {
        Self {
            clock,
            card,
            interrupt,
            fifo_at,
            wiring: Wiring::default(),
            global: LocalRegisterCopy::new(0),
            clock_control: LocalRegisterCopy::new(0),
            card_clock: LocalRegisterCopy::new(0),
            width: 0,
            block_size: 512,
            byte_count: 512,
            argument: 0,
            command: LocalRegisterCopy::new(0),
            response: [0; 4],
            mask: 0,
            events: LocalRegisterCopy::new(0),
            transfer: None,
            outcome: None,
            polled: false,
            rest: [0; 0x400],
        }
    }

    pub fn wire(&mut self, wiring: Wiring) {
        self.wiring = wiring;
    }

    /// The clock on the pin of the card.
    fn card_hz(&self) -> Option<u32> {
        let module = self.wiring.module_hz?;
        let divider = match self.card_clock.read(CARD_CLOCK::DIVIDER) {
            0 => 1,
            n => 2 * n,
        };
        self.card_clock
            .is_set(CARD_CLOCK::ENABLE)
            .then_some(module / divider)
    }

    fn bus_width(&self) -> u8 {
        match self.width & 3 {
            0 => 1,
            1 => 4,
            _ => 8,
        }
    }

    fn start(&mut self) {
        let command = self.command;
        if !command.is_set(COMMAND::START) {
            return;
        }
        if command.is_set(COMMAND::CLOCK_ONLY) {
            // It waits for an edge of the module clock.
            if self.wiring.module_hz.is_some() {
                self.card_clock = self.clock_control;
                self.command.modify(COMMAND::START::CLEAR);
            }
            return;
        }
        self.command.modify(COMMAND::START::CLEAR);
        let response = self.ask(command.read(COMMAND::INDEX) as u8);
        let answer = match response {
            CardResponse::None => 0,
            CardResponse::Long(_) => LONG_RESPONSE_CLOCKS,
            // A host waits for 64 clocks before it gives up.
            _ => COMMAND_CLOCKS + GAP_CLOCKS,
        };
        let clocks = u64::from(COMMAND_CLOCKS + answer + GAP_CLOCKS);
        let hz = u64::from(self.card_hz().unwrap_or(IDENTIFICATION_HZ).max(1));
        let done = self.clock.now() + clocks * 1_000_000_000 / hz;
        self.outcome = Some((done, Outcome { command, response }));
    }

    /// Bytes per second on the data lines, while the card has a clock.
    fn data_rate(&self) -> Option<u64> {
        let hz = self.card_hz().filter(|&hz| hz >= 8)?;
        Some(u64::from(hz) * u64::from(self.bus_width()) / 8)
    }

    /// Takes in what the card sent until now.
    pub fn tick(&mut self) {
        let now = self.clock.now();
        if let Some((_, outcome)) = self.outcome.take_if(|(done, _)| *done <= now) {
            self.events.modify(EVENTS::COMMAND_DONE::SET);
            self.answer(outcome.command, outcome.response);
        }
        let rate = self.data_rate();
        let transfer = self.transfer.as_mut();
        if let Some(transfer) = transfer.filter(|transfer| transfer.on_bus < transfer.len)
            && transfer.advance(now, rate)
        {
            self.end_data();
        }
        self.update_interrupt();
    }

    /// When `bytes` of the transfer have crossed the bus from now on.
    fn crossed_ns(&self, bytes: impl Fn(&Transfer) -> usize) -> Option<u64> {
        let transfer = self.transfer.as_ref()?;
        let bytes = Some(bytes(transfer)).filter(|&bytes| bytes != 0)?;
        Some(transfer.since + time_of(bytes as u64, self.data_rate()?) + 1)
    }

    /// When the host next raises an event by itself.
    pub fn next_event_ns(&self) -> Option<u64> {
        let command = self.outcome.as_ref().map(|&(done, _)| done);
        let end = self.crossed_ns(Transfer::left_to_end);
        command.into_iter().chain(end).min()
    }

    /// If software just looked at the progress: when it finds something new,
    /// which may also be data or room in the FIFO.
    pub fn take_poll(&mut self) -> Option<u64> {
        if !std::mem::take(&mut self.polled) {
            return None;
        }
        let command = self.outcome.as_ref().map(|&(done, _)| done);
        let data = self.crossed_ns(Transfer::awaited);
        command.into_iter().chain(data).min()
    }

    /// Sends a command to the card, if it gets there.
    fn ask(&mut self, index: u8) -> CardResponse {
        let hz = self.card_hz();
        let blocks = self.byte_count / self.block_size.max(1);
        let (Some(card), Some(hz), true) = (&mut self.card, hz, self.wiring.muxed) else {
            return CardResponse::Timeout;
        };
        let identifying = matches!(
            card.state(),
            CardState::Idle | CardState::Ready | CardState::Ident
        );
        if identifying && hz > IDENTIFICATION_HZ {
            return CardResponse::Timeout;
        }
        card.handle_command(
            index,
            self.argument,
            blocks,
            self.block_size,
            self.clock.now(),
        )
    }

    fn answer(
        &mut self,
        command: LocalRegisterCopy<u32, COMMAND::Register>,
        response: CardResponse,
    ) {
        let index = command.read(COMMAND::INDEX);
        let expects = command.is_set(COMMAND::RESPONSE);
        let long = matches!(response, CardResponse::Long(_));
        // The operating conditions come without a checksum.
        let no_crc = matches!(index, 1 | 41);
        match response {
            CardResponse::None | CardResponse::Timeout | CardResponse::StateViolation { .. } => {
                if expects {
                    self.events.modify(EVENTS::RESPONSE_TIMEOUT::SET);
                }
                return;
            }
            CardResponse::Short { resp0, .. }
            | CardResponse::DataRead { resp0, .. }
            | CardResponse::DataWrite { resp0, .. } => self.response[0] = resp0,
            CardResponse::Long(mut words) => {
                words.reverse();
                self.response = words;
            }
        }
        let checked = command.is_set(COMMAND::CHECK_CRC);
        if expects && (long != command.is_set(COMMAND::LONG) || checked && no_crc) {
            self.events.modify(EVENTS::RESPONSE_CRC::SET);
            return;
        }
        if command.is_set(COMMAND::DATA) {
            self.begin_data(response, command);
        }
    }

    fn begin_data(
        &mut self,
        response: CardResponse,
        command: LocalRegisterCopy<u32, COMMAND::Register>,
    ) {
        self.transfer = None;
        let write = command.is_set(COMMAND::WRITE);
        let Some(card) = &self.card else {
            return;
        };
        let most = if card.is_high_speed() {
            HIGH_SPEED_HZ
        } else {
            DEFAULT_SPEED_HZ
        };
        let blocks = matches!(command.read(COMMAND::INDEX), 17 | 18 | 24 | 25);
        let garbled = blocks && self.block_size != BLOCK
            || self.card_hz().is_none_or(|hz| hz > most)
            || card.bus_width() != self.bus_width();
        // The card takes one block, or as many as come before the stop.
        let whole_blocks = match command.read(COMMAND::INDEX) {
            24 => self.byte_count == BLOCK,
            _ => self.byte_count != 0 && self.byte_count.is_multiple_of(BLOCK),
        };
        let len = self.byte_count as usize;
        let (direction, bytes) = match response {
            CardResponse::DataRead { .. } | CardResponse::DataWrite { .. } if garbled => {
                self.events.modify(EVENTS::DATA_CRC::SET);
                return;
            }
            CardResponse::DataRead { data, .. } if !write && data.len() == len => {
                (Direction::Read, data)
            }
            CardResponse::DataWrite { byte_offset, .. } if write && whole_blocks => (
                Direction::Write { to: byte_offset },
                Vec::with_capacity(len),
            ),
            // The card sends less than the host waits for, or nothing.
            _ => {
                self.events.modify(EVENTS::DATA_TIMEOUT::SET);
                return;
            }
        };
        self.transfer = Some(Transfer {
            direction,
            bytes,
            len,
            by_cpu: 0,
            on_bus: 0,
            since: self.clock.now(),
            stop: command.is_set(COMMAND::AUTO_STOP),
        });
    }

    /// All of the data crossed the bus.
    fn end_data(&mut self) {
        let (Some(transfer), Some(card)) = (&self.transfer, &mut self.card) else {
            return;
        };
        if let Direction::Write { to } = transfer.direction {
            card.commit_write(to, &transfer.bytes);
        }
        self.events.modify(EVENTS::DATA_OVER::SET);
        if transfer.stop {
            self.response[3] = card.finish_auto_cmd12();
            self.events.modify(EVENTS::STOP_DONE::SET);
        }
    }

    /// The transfer whose data the processor moves through the FIFO.
    fn fifo(&mut self) -> Option<&mut Transfer> {
        let by_cpu = self.global.is_set(GLOBAL::FIFO_BY_CPU);
        self.transfer.as_mut().filter(|_| by_cpu)
    }

    fn pop(&mut self) -> u32 {
        let word = self.fifo().and_then(Transfer::pop);
        word.unwrap_or_else(|| {
            self.events.modify(EVENTS::FIFO_ERROR::SET);
            self.update_interrupt();
            0
        })
    }

    fn push(&mut self, word: u32) {
        if self.fifo().and_then(|data| data.push(word)).is_none() {
            self.events.modify(EVENTS::FIFO_ERROR::SET);
        }
    }

    fn status(&self) -> u32 {
        let words = self.transfer.as_ref().map_or(0, Transfer::words);
        let full = words == FIFO_WORDS;
        let mut status = LocalRegisterCopy::<u32, STATUS::Register>::new(0);
        // The level of a full FIFO reads as zero.
        status.write(
            STATUS::FIFO_EMPTY.val((words == 0).into())
                + STATUS::FIFO_FULL.val(full.into())
                + STATUS::CARD_PRESENT.val(self.card.is_some().into())
                + STATUS::LEVEL.val(if full { 0 } else { words as u32 }),
        );
        status.get()
    }

    fn set_global(&mut self, value: u32) {
        self.global.set(value);
        if self.global.is_set(GLOBAL::SOFT_RESET) {
            self.events.set(0);
            self.command.set(0);
            self.outcome = None;
        }
        if self
            .global
            .any_matching_bits_set(GLOBAL::SOFT_RESET::SET + GLOBAL::FIFO_RESET::SET)
        {
            self.transfer = None;
        }
        self.global.modify(
            GLOBAL::SOFT_RESET::CLEAR + GLOBAL::FIFO_RESET::CLEAR + GLOBAL::DMA_RESET::CLEAR,
        );
    }

    fn update_interrupt(&self) {
        let enabled = self.global.is_set(GLOBAL::INTERRUPTS);
        self.interrupt
            .set(enabled && self.events.get() & self.mask != 0);
    }

    fn known(&self, offset: u64) -> Option<&'static str> {
        Some(match offset {
            0x00 => "global_control",
            0x04 => "clock_control",
            0x0c => "bus_width",
            0x10 => "block_size",
            0x14 => "byte_count",
            0x18 => "command",
            0x1c => "argument",
            0x20 => "response0",
            0x24 => "response1",
            0x28 => "response2",
            0x2c => "response3",
            0x30 => "interrupt_mask",
            0x34 => "masked_interrupts",
            0x38 => "raw_interrupts",
            0x3c => "status",
            at if at >= self.fifo_at => "fifo",
            _ => return None,
        })
    }
}

impl Device for Mmc {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        self.tick();
        // The events and the state of the FIFO change by themselves.
        self.polled = matches!(offset, 0x34 | 0x38 | 0x3c);
        match offset {
            0x00 => self.global.get(),
            0x04 => self.clock_control.get(),
            0x0c => self.width,
            0x10 => self.block_size,
            0x14 => self.byte_count,
            0x18 => self.command.get(),
            0x1c => self.argument,
            0x20..0x30 => self.response[(offset as usize - 0x20) / 4],
            0x30 => self.mask,
            0x34 => self.events.get() & self.mask,
            0x38 => self.events.get(),
            0x3c => self.status(),
            at if at >= self.fifo_at => self.pop(),
            _ => self.rest.get(offset as usize / 4).copied().unwrap_or(0),
        }
        .into()
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        self.tick();
        let value = value as u32;
        match offset {
            0x00 => self.set_global(value),
            0x04 => self.clock_control.set(value),
            0x0c => self.width = value,
            0x10 => self.block_size = value,
            0x14 => self.byte_count = value,
            0x18 => {
                self.command.set(value);
                self.start();
            }
            0x1c => self.argument = value,
            0x30 => self.mask = value,
            0x38 => self.events.set(self.events.get() & !value),
            0x20..0x30 | 0x34 | 0x3c => {}
            at if at >= self.fifo_at => self.push(value),
            _ => {
                if let Some(word) = self.rest.get_mut(offset as usize / 4) {
                    *word = value;
                }
            }
        }
        self.update_interrupt();
    }

    fn storage_only(&self, offset: u64) -> bool {
        self.known(offset).is_none()
    }

    fn name(&self, offset: u64) -> Option<String> {
        self.known(offset).map(Into::into)
    }

    fn reset(&mut self) {
        let fresh = Self::new(
            self.fifo_at,
            self.card.take(),
            self.interrupt.clone(),
            self.clock.clone(),
        );
        *self = fresh;
        self.update_interrupt();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use femu_sdhci::SdCard;

    const MODULE_HZ: u32 = 24_000_000;
    const START: u32 = 1 << 31;
    const SHORT: u32 = 1 << 6;
    const LONG: u32 = SHORT | 1 << 7;

    struct Bench {
        mmc: Mmc,
        clock: Clock,
    }

    impl Bench {
        fn write(&mut self, offset: u64, value: u32) {
            self.mmc.write(offset, Width::B4, value.into());
        }

        fn read(&mut self, offset: u64) -> u32 {
            self.mmc.read(offset, Width::B4) as u32
        }

        fn set_clock(&mut self, control: u32) {
            self.write(0x04, control);
            self.write(0x18, START | 1 << 21);
        }

        fn read_when_ready(&mut self) -> u32 {
            // FIFO_EMPTY
            if self.read(0x3c) & 1 << 2 != 0 {
                let ready = self.mmc.take_poll().unwrap();
                self.clock.advance(ready - self.clock.now());
            }
            self.read(0x200)
        }

        /// Sends a command, lets a millisecond pass and returns the events.
        fn command(&mut self, command: u32, argument: u32) -> u32 {
            self.write(0x38, u32::MAX);
            self.write(0x1c, argument);
            self.write(0x18, START | command);
            self.clock.advance(1_000_000);
            self.read(0x38)
        }
    }

    /// None of the images in the firmware check writes to its card, or sleeps
    /// while it reads.
    #[test]
    fn data_ends_once_the_card_clock_moved_it() {
        let clock = Clock::new();
        let card = Card::Sd(SdCard::sdhc(vec![0; 1 << 20]));
        let mmc = Mmc::new(0x200, Some(card), Line::new(), clock.clone());
        let mut bench = Bench { mmc, clock };
        bench.mmc.wire(Wiring {
            module_hz: Some(MODULE_HZ),
            muxed: true,
        });
        // 24 MHz / 60 to identify the card, then 24 MHz and four lines.
        bench.set_clock(1 << 16 | 30);
        bench.command(0, 0);
        let ready = (0..100).any(|_| {
            bench.command(55 | SHORT, 0);
            bench.command(41 | SHORT, 0x40ff_8000);
            bench.mmc.response[0] & 1 << 31 != 0
        });
        assert!(ready);
        bench.command(2 | LONG, 0);
        bench.command(3 | SHORT, 0);
        let address = bench.mmc.response[0] & 0xffff_0000;
        bench.set_clock(1 << 16);
        bench.command(7 | SHORT, address);
        bench.command(55 | SHORT, address);
        bench.command(6 | SHORT, 2);
        bench.write(0x0c, 1);
        bench.write(0x00, START);

        let over = EVENTS::DATA_OVER::SET.value;
        assert_eq!(bench.command(24 | SHORT | 1 << 9 | 1 << 10, 5), 1 << 2);
        bench.set_clock(0);
        let (fifo, rest) = (0..32, 32..128);
        fifo.for_each(|n| bench.write(0x200, n));
        bench.clock.advance(1_000_000_000);
        // It is full, and stays so without a clock.
        assert_eq!(bench.read(0x3c) & 1 << 3, 1 << 3);
        assert_eq!(bench.read(0x38) & over, 0);

        bench.set_clock(1 << 16);
        // One byte is out, but its word still has its place.
        bench.clock.advance(100);
        bench.write(0x200, u32::MAX);
        let refused = EVENTS::FIFO_ERROR::SET.value;
        assert_eq!(bench.read(0x38) & refused, refused);
        for n in rest {
            bench.clock.advance(1_000);
            bench.write(0x200, n);
        }
        bench.clock.advance(100_000);
        assert_eq!(bench.read(0x38) & over, over);
        bench.write(0x38, over);
        assert_eq!(bench.read(0x38) & over, 0);
        let data = bench.mmc.card.as_ref().map(Card::data).unwrap_or_default();
        let words = data[5 * 512..6 * 512].as_chunks().0;
        assert!((0..128).eq(words.iter().map(|&word| u32::from_le_bytes(word))));

        // Less than a block is not a write.
        bench.write(0x14, 4);
        let timeout = EVENTS::DATA_TIMEOUT::SET.value;
        assert_eq!(
            bench.command(24 | SHORT | 1 << 9 | 1 << 10, 5),
            1 << 2 | timeout
        );

        // Software took all but what fits the FIFO, and sleeps until the end
        // with some of that in there.
        bench.write(0x14, 512);
        bench.command(17 | SHORT | 1 << 9, 5);
        let first: Vec<u32> = (0..96).map(|_| bench.read_when_ready()).collect();
        assert!((0..96).eq(first));
        bench.clock.advance(4_000);
        assert_ne!(bench.read(0x3c) & 1 << 2, 1 << 2);
        assert_eq!(bench.read(0x38) & over, 0);
        let end = bench.mmc.next_event_ns().unwrap();
        bench.clock.advance(end - bench.clock.now());
        assert_eq!(bench.read(0x38) & over, over);
    }
}
