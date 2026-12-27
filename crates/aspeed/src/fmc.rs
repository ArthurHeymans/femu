//! ASPEED AST2500 FMC / SPI Flash Controller (`0x1e62_0000` / `0x1e63_0000`)
//! and SPI NOR flash chip (supporting both memory-mapped direct reads and SPI User Mode).

use std::cell::RefCell;
use std::collections::BTreeSet;
use std::rc::Rc;

use femu_bus::{Clock, Device, Line, Width};
use femu_spi::{NorFlash, NorFlashConfig, SpiViolation};

/// FMC00 bit 16: writes to CE0 are enabled. The loader clears it, and the
/// controller only executes user-mode commands (and turns window writes into
/// programs) while it is set.
const CE0_WRITE_ENABLE: u32 = 1 << 16;

/// Time the chip is busy, from the MT25QL512ABB datasheet (typical values).
const PAGE_PROGRAM_NS: u64 = 120_000;
const ERASE_4K_NS: u64 = 50_000_000;
const ERASE_32K_NS: u64 = 100_000_000;
const ERASE_64K_NS: u64 = 150_000_000;
/// From the W25Q01JV datasheet.
const WRITE_STATUS_NS: u64 = 10_000_000;
const CHIP_ERASE_NS: u64 = 153_000_000_000;
/// Software that found the chip busy this often in a row waits for it. Fewer
/// may only be a look at what the chip does.
const BUSY_POLLS: u32 = 8;

/// Program page of the chip: a program wraps inside it.
const PAGE: usize = 256;
/// Deterministic OR mask applied to unfinished erase bytes on power loss.
/// Because it only sets bits, a torn byte can still equal the old byte or `0xff`.
const TEAR_ERASE_MASK: u8 = 0xa5;

/// Flag status register (opcode 0x70) bits of Micron chips.
const FLAG_READY: u8 = 1 << 7;

/// Bits of `FMC80` (`dma_ctrl`): enable, direction (1 = DRAM -> flash), checksum mode.
const DMA_CTRL_ENABLE: u32 = 0b001;
const DMA_CTRL_DIR_TO_FLASH: u32 = 0b010;
const DMA_CTRL_CALC_CSUM: u32 = 0b100;
const DMA_FLASH_ADDR_MASK: u32 = 0x07ff_ffff;
/// The AST2700 decodes 256 MiB per controller.
const DMA_FLASH_ADDR_MASK_AST2700: u32 = 0x0fff_ffff;
const DMA_LEN_MASK: u32 = 0x01ff_ffff;

#[derive(Clone, Copy)]
struct FmcDmaOp {
    flash_addr: u32,
    dram_addr: u64,
    len: usize,
    to_flash: bool,
}

/// Controller variant: generic SPI NOR controller, AST2500 FMC with
/// `FMC00` bit 16 write gate and `FMCA8` register lock enforcement, or
/// AST2700 with 64-bit DMA addresses that software has to request the engine
/// for.
#[derive(Clone, Copy, PartialEq, Eq)]
enum FmcKind {
    Generic,
    Ast2500,
    Ast2700,
}

/// AST2700 `SPI7C`: bits 39:32 of the DMA address in memory.
const DMA_HIGH: usize = 0x7c / 4;
/// AST2700 `SPI80`: magic numbers in the upper half that request and return
/// the DMA engine, and the request and grant bits.
const DMA_REQUEST_MAGIC: u32 = 0xaeed_0000;
const DMA_DISCARD_MAGIC: u32 = 0xdeea_0000;
const DMA_REQUEST_GRANTED: u32 = 1 << 31 | 1 << 30;
/// `SPI08`: enables the interrupt of [`INTR_DMA_DONE`].
const INTR_DMA_ENABLE: u32 = 1 << 3;
/// AST2700 `SPI08`: the DMA interrupt itself, cleared by a one.
const INTR_DMA_IRQ: u32 = 1 << 19;

/// Power cut state for the Nth program or erase, `fraction` of which is done.
#[derive(Clone, Copy)]
enum CutState {
    None,
    Armed { remaining: u32, fraction: f64 },
    Fired,
}

/// A program or erase the chip is busy with. Its effect on the array is
/// applied at once; the old bytes are kept to undo what a power cut stops.
enum InFlight {
    Program {
        /// Page start offset (aligned to [`PAGE`]).
        page: usize,
        /// Start offset within the page.
        first_off: usize,
        /// Number of bytes written in this program (capped at [`PAGE`]).
        len: usize,
        /// Snapshot of the full page before the program.
        old: Vec<u8>,
        start: u64,
        end: u64,
    },
    Erase {
        addr: usize,
        old: Vec<u8>,
        start: u64,
        end: u64,
    },
}

/// SPI NOR User Mode transaction phase (prevents impossible flag combinations).
enum SpiPhase {
    Idle,
    /// Collecting big-endian address bytes for an erase, read, or program opcode.
    Addr {
        opcode: u8,
        addr: usize,
        remaining: u8,
    },
    /// Streaming JEDEC ID bytes (`0x9f`).
    ReadId {
        pos: usize,
    },
    /// Streaming status/config register (`0x05`, `0x15`, `0x35`).
    ReadStatus {
        opcode: u8,
    },
    /// Collecting values for the status registers of a Winbond chip, from
    /// `register` to `last`. The protection bits of the first have no effect.
    WriteStatus {
        register: usize,
        last: usize,
    },
    /// Streaming SFDP bytes after the address and a dummy byte.
    ReadSfdp {
        addr: usize,
        dummy: u8,
    },
    /// Streaming the flag status register (`0x70`).
    ReadFlag,
    /// Streaming flash bytes after optional dummy cycles.
    Read {
        addr: usize,
        dummy: u8,
    },
    /// Collecting the bytes of a page program, which the chip starts when
    /// CS# rises.
    Program {
        addr: usize,
    },
    /// Completed or unknown opcode; ignore remaining bytes until CS# deasserts.
    Done,
}

/// Shared backing state between FMC control registers (`0x1e62_0000`) and
/// the CE0 memory-mapped flash window (`0x2000_0000` / `0x0000_0000`).
struct FmcInner {
    flash: NorFlash,
    dirty_pages: BTreeSet<usize>,
    /// JEDEC ID (default MX25L51245G 64 MiB: 0xc2, 0x20, 0x1a).
    jedec_id: [u8; 3],
    /// `0x00`: CE Type setting (bit 0..1 = CE0 type, 0b10 = SPI).
    ce_type: u32,
    /// `0x04`: CE Control (bit 0 = CE0 4-byte addressing mode).
    ce_ctrl: u32,
    /// `0x10`: CE0 Control (bits 1:0 = 0b11 for User Mode, bit 2 = CS# inactive/stop).
    ce0_ctrl: u32,
    /// `0x30`: CE0 Segment Address (default 0x2000_0000..0x2400_0000).
    ce0_seg: u32,
    /// `0x08`: Interrupt Control & Status (bit 11 = DMA done).
    intr_status: u32,
    /// `0x80..0x90`: FMC DMA control, flash addr, DRAM addr, length, checksum.
    dma_ctrl: u32,
    dma_flash_addr: u32,
    dma_dram_addr: u32,
    dma_len: u32,
    dma_checksum: u32,
    pending_dma: Option<FmcDmaOp>,
    /// SPI NOR state machine for User Mode transactions.
    four_byte: bool,
    wel: bool,
    phase: SpiPhase,
    /// Page program data collected while CS# is low.
    program: Vec<u8>,
    clock: Option<Clock>,
    /// Controller variant (`Ast2500` enforces `FMC00` bit 16 and `FMCA8` locks).
    kind: FmcKind,
    busy_until: u64,
    /// Status reads in a row that found the chip busy.
    busy_polls: u32,
    inflight: Option<InFlight>,
    flag: u8,
    /// Power cut plan/status; once `Fired`, the chip ignores further programs and erases.
    cut: CutState,
    /// `0x34`, `0x38`: CE1 and CE2 address decoding ranges.
    seg12: [u32; 2],
    /// What `0x30`, `0x34` and `0x38` hold after a reset, of an AST2500 or AST2400.
    reset_segments: [u32; 3],
    /// `0xa0`: write command filter control; `0xa4`: write address filter
    /// control. Either one turns user mode off.
    cmd_filter: u32,
    addr_filter: u32,
    /// `0xa8`: register lock, write 1 only.
    locks: u32,
    /// Status registers 2 and 3 of a Winbond chip. The protection bits of the
    /// first are not modelled and stay clear, which software reads back.
    status: [u8; 2],
    /// AST2700 registers without a field of their own, by word.
    extra: [u32; 0x80],
    irq: Line,
}

impl FmcInner {
    fn user_mode(&self) -> bool {
        (self.ce0_ctrl & 0x3) == 0x3
    }

    fn is_winbond(&self) -> bool {
        self.jedec_id[0] == 0xef
    }

    fn cs_inactive(&self) -> bool {
        (self.ce0_ctrl & (1 << 2)) != 0
    }

    fn now(&self) -> u64 {
        self.clock.as_ref().map_or(0, Clock::now)
    }

    /// Whether a program or erase is still running.
    fn busy(&self) -> bool {
        self.now() < self.busy_until
    }

    /// Whether a user-mode command reaches the chip: the AST2500 FMC only
    /// executes them with the CE write enable set (the loader's flash log
    /// sets it before each command).
    fn commands_enabled(&self) -> bool {
        self.kind == FmcKind::Generic || self.ce_type & CE0_WRITE_ENABLE != 0
    }

    /// CS# rose: a page program starts now, and write enable is spent.
    fn reset_tx(&mut self) {
        if let SpiPhase::Program { addr } = self.phase {
            let data = std::mem::take(&mut self.program);
            self.start_program(addr, &data);
        }
        if let SpiPhase::WriteStatus { .. } = self.phase {
            self.wel = false;
            if self.clock.is_some() {
                self.busy_until = self.now() + WRITE_STATUS_NS;
            }
        }
        self.program.clear();
        self.phase = SpiPhase::Idle;
    }

    fn begin_erase(&mut self, addr: usize, len: usize, duration: u64) {
        let flash_len = self.flash.len();
        let start = addr % flash_len;
        let end = (start + len).min(flash_len);
        // Without a clock the chip is as fast as the bus.
        let duration = if self.clock.is_some() { duration } else { 0 };
        let now = self.now();
        self.inflight = Some(InFlight::Erase {
            addr: start,
            old: self.flash.snapshot(start, end - start),
            start: now,
            end: now + duration,
        });
        self.busy_until = now + duration;
        self.busy_polls = 0;
        for page in (start / 4096)..end.div_ceil(4096) {
            self.dirty_pages.insert(page);
        }
    }

    fn begin_program(&mut self, first: usize, len: usize, duration: u64) {
        let flash_len = self.flash.len();
        let page = first & !(PAGE - 1);
        let page_len = PAGE.min(flash_len - page);
        let duration = if self.clock.is_some() { duration } else { 0 };
        let now = self.now();
        self.inflight = Some(InFlight::Program {
            page,
            first_off: first - page,
            len: len.min(page_len),
            old: self.flash.snapshot(page, page_len),
            start: now,
            end: now + duration,
        });
        self.busy_until = now + duration;
        self.busy_polls = 0;
        self.dirty_pages.insert(page / 4096);
    }

    /// Cut the power if this was the planned program or erase, after its
    /// effect on the array is in place.
    fn maybe_cut(&mut self) {
        if let CutState::Armed {
            ref mut remaining,
            fraction,
        } = self.cut
        {
            *remaining -= 1;
            if *remaining == 0 {
                self.cut = CutState::Fired;
                self.tear(fraction);
            }
        }
    }

    /// Undo what the running command has not done at `fraction` of its time.
    /// Cells of an erase that did not finish read as neither the old nor
    /// the new value.
    fn tear(&mut self, fraction: f64) {
        let Some(cur) = self.inflight.take() else {
            return;
        };
        let fraction = fraction.clamp(0.0, 1.0);
        match cur {
            InFlight::Program {
                page,
                first_off,
                len,
                old,
                ..
            } => {
                let done = (len as f64 * fraction) as usize;
                let page_len = old.len();
                for i in done..len {
                    let off = (first_off + i) % page_len;
                    self.flash.load_slice(page + off, &[old[off]]);
                }
            }
            InFlight::Erase { addr, old, .. } => {
                let done = (old.len() as f64 * fraction) as usize;
                let rest: Vec<u8> = old[done..].iter().map(|&b| b | TEAR_ERASE_MASK).collect();
                self.flash.load_slice(addr + done, &rest);
            }
        }
        self.busy_until = 0;
    }

    /// Power goes away now: whatever the chip is busy with is cut short.
    fn power_off(&mut self) {
        let now = self.now();
        let Some(cur) = &self.inflight else {
            return;
        };
        let (start, end) = match *cur {
            InFlight::Program { start, end, .. } | InFlight::Erase { start, end, .. } => {
                (start, end)
            }
        };
        if now >= end {
            self.inflight = None;
            return;
        }
        let fraction = (now - start) as f64 / (end - start) as f64;
        self.tear(fraction);
    }

    fn settle(&mut self) {
        if self.inflight.is_some() && !self.busy() {
            self.inflight = None;
        }
    }

    fn start_program(&mut self, addr: usize, data: &[u8]) {
        if data.is_empty()
            || !self.wel
            || matches!(self.cut, CutState::Fired)
            || self.busy()
            || self.flash.is_empty()
        {
            self.wel = false;
            return;
        }
        self.wel = false;
        let len = self.flash.len();
        let first = addr % len;
        let page = first & !(PAGE - 1);
        let page_len = PAGE.min(len - page);
        // The address wraps inside the page.
        self.begin_program(first, data.len(), PAGE_PROGRAM_NS);
        for (i, &b) in data.iter().enumerate() {
            let at = page + (first - page + i) % page_len;
            self.flash.program_raw(at as u32, &[b]);
        }
        self.maybe_cut();
    }

    fn start_erase(&mut self, opcode: u8, addr: usize) {
        self.settle();
        if !self.wel || matches!(self.cut, CutState::Fired) || self.busy() || self.flash.is_empty()
        {
            return;
        }
        self.wel = false;
        let (size, ns) = match opcode {
            0x20 | 0x21 => (4096, ERASE_4K_NS),
            0x52 | 0x5c => (32768, ERASE_32K_NS),
            _ => (65536, ERASE_64K_NS),
        };
        let base = (addr & !(size - 1)) % self.flash.len();
        self.begin_erase(base, size, ns);
        self.flash.erase_raw(base as u32, size);
        self.maybe_cut();
    }

    fn spi_write_byte(&mut self, byte: u8) {
        if self.cs_inactive() {
            return;
        }
        self.settle();
        match self.phase {
            SpiPhase::Idle => {
                // A busy chip ignores everything except status / flag status reads.
                if self.busy() && !matches!(byte, 0x05 | 0x15 | 0x35 | 0x70) {
                    self.phase = SpiPhase::Done;
                    return;
                }
                let addr_len =
                    |explicit_4b: bool| if self.four_byte || explicit_4b { 4 } else { 3 };
                self.phase = match byte {
                    0x06 => {
                        self.wel = true;
                        SpiPhase::Done
                    }
                    0x04 => {
                        self.wel = false;
                        SpiPhase::Done
                    }
                    0xb7 => {
                        self.four_byte = true;
                        SpiPhase::Done
                    }
                    0xe9 => {
                        self.four_byte = false;
                        SpiPhase::Done
                    }
                    0x50 => {
                        self.flag = 0;
                        SpiPhase::Done
                    }
                    0x60 | 0xc7 => {
                        if self.wel
                            && !matches!(self.cut, CutState::Fired)
                            && !self.flash.is_empty()
                        {
                            self.begin_erase(0, self.flash.len(), CHIP_ERASE_NS);
                            self.flash.erase_chip();
                            self.wel = false;
                            self.maybe_cut();
                        }
                        SpiPhase::Done
                    }
                    0x01 | 0x31 | 0x11 if self.is_winbond() => {
                        if self.wel && !self.busy() {
                            // `0x01` may go on into the second register. The
                            // others write only their own.
                            let (register, last) = match byte {
                                0x01 => (0, 1),
                                0x31 => (1, 1),
                                _ => (2, 2),
                            };
                            SpiPhase::WriteStatus { register, last }
                        } else {
                            SpiPhase::Done
                        }
                    }
                    0x9f => SpiPhase::ReadId { pos: 0 },
                    0x05 | 0x15 | 0x35 => SpiPhase::ReadStatus { opcode: byte },
                    0x70 => SpiPhase::ReadFlag,
                    0x5a => SpiPhase::Addr {
                        opcode: byte,
                        addr: 0,
                        remaining: 3,
                    },
                    0x20 | 0x21 | 0x52 | 0x5c | 0xd8 | 0xdc => SpiPhase::Addr {
                        opcode: byte,
                        addr: 0,
                        remaining: addr_len(matches!(byte, 0x21 | 0x5c | 0xdc)),
                    },
                    0x02 | 0x12 => SpiPhase::Addr {
                        opcode: byte,
                        addr: 0,
                        remaining: addr_len(byte == 0x12),
                    },
                    0x03 | 0x0b | 0x13 | 0x0c | 0x3b | 0x3c | 0xbb | 0xbc | 0x6b | 0x6c | 0xeb
                    | 0xec => SpiPhase::Addr {
                        opcode: byte,
                        addr: 0,
                        remaining: addr_len(matches!(
                            byte,
                            0x13 | 0x0c | 0x3c | 0xbc | 0x6c | 0xec
                        )),
                    },
                    _ => SpiPhase::Done,
                };
            }
            SpiPhase::Addr {
                opcode,
                addr,
                remaining,
            } => {
                let next_addr = (addr << 8) | (byte as usize);
                let next_rem = remaining - 1;
                if next_rem > 0 {
                    self.phase = SpiPhase::Addr {
                        opcode,
                        addr: next_addr,
                        remaining: next_rem,
                    };
                    return;
                }
                self.phase = match opcode {
                    0x20 | 0x21 | 0x52 | 0x5c | 0xd8 | 0xdc => {
                        self.start_erase(opcode, next_addr);
                        SpiPhase::Done
                    }
                    0x02 | 0x12 => {
                        if self.wel && !self.busy() {
                            SpiPhase::Program { addr: next_addr }
                        } else {
                            SpiPhase::Done
                        }
                    }
                    0x5a => SpiPhase::ReadSfdp {
                        addr: next_addr,
                        dummy: 1,
                    },
                    _ => {
                        let dummy = if matches!(opcode, 0x03 | 0x13) { 0 } else { 1 };
                        SpiPhase::Read {
                            addr: next_addr,
                            dummy,
                        }
                    }
                };
            }
            SpiPhase::Read { ref mut dummy, .. } | SpiPhase::ReadSfdp { ref mut dummy, .. } => {
                if *dummy > 0 {
                    *dummy -= 1;
                }
            }
            SpiPhase::Program { .. } => self.program.push(byte),
            SpiPhase::WriteStatus { register, last } => {
                let status = register.checked_sub(1).filter(|_| register <= last);
                if let Some(status) = status.and_then(|n| self.status.get_mut(n)) {
                    *status = byte;
                }
                self.phase = SpiPhase::WriteStatus {
                    register: register + 1,
                    last,
                };
            }
            SpiPhase::ReadId { .. }
            | SpiPhase::ReadStatus { .. }
            | SpiPhase::ReadFlag
            | SpiPhase::Done => {}
        }
    }

    /// Notes whether a read of the window asks the chip if it is busy.
    fn count_poll(&mut self) {
        self.settle();
        let status = matches!(
            self.phase,
            SpiPhase::ReadStatus { opcode: 0x05 } | SpiPhase::ReadFlag
        );
        if status && !self.cs_inactive() {
            self.busy_polls = if self.busy() { self.busy_polls + 1 } else { 0 };
        }
    }

    fn spi_read_byte(&mut self) -> u8 {
        if self.cs_inactive() {
            return 0xff;
        }
        self.settle();
        let busy = self.busy();
        match self.phase {
            SpiPhase::ReadId { ref mut pos } => {
                let idx = *pos;
                *pos += 1;
                *self.jedec_id.get(idx).unwrap_or(&0x00)
            }
            SpiPhase::ReadStatus { opcode } => match opcode {
                0x05 => u8::from(busy) | u8::from(self.wel) << 1,
                0x35 => self.status[0],
                0x15 => self.status[1],
                _ => 0x00,
            },
            SpiPhase::ReadFlag => self.flag | if busy { 0 } else { FLAG_READY },
            SpiPhase::ReadSfdp {
                ref mut addr,
                ref mut dummy,
            } => {
                if *dummy > 0 {
                    *dummy -= 1;
                    return 0xff;
                }
                let mut val = [0xffu8];
                self.flash.read_sfdp(*addr as u32, &mut val);
                *addr += 1;
                val[0]
            }
            SpiPhase::Read {
                ref mut addr,
                ref mut dummy,
            } => {
                if *dummy > 0 {
                    *dummy -= 1;
                    return 0xff;
                }
                let mut val = [0xffu8];
                if !self.flash.is_empty() {
                    // The array cannot be read while a program or erase runs.
                    if !busy {
                        let off = *addr % self.flash.len();
                        self.flash.read_raw(off as u32, &mut val);
                    }
                }
                *addr = addr.wrapping_add(1);
                val[0]
            }
            _ => 0xff,
        }
    }
}

/// Pair of FMC control-register device and CE0 memory-mapped flash window.
#[derive(Clone)]
pub struct Fmc {
    inner: Rc<RefCell<FmcInner>>,
}

impl Fmc {
    pub fn new(flash: Vec<u8>, jedec_id: [u8; 3]) -> Self {
        let mut cfg = NorFlashConfig::w25q128jv();
        cfg.jedec_id = jedec_id;
        Self::from_nor_flash(NorFlash::from_bytes(flash, cfg))
    }

    pub fn from_nor_flash(flash: NorFlash) -> Self {
        let jedec_id = flash.jedec_id();
        Self {
            inner: Rc::new(RefCell::new(FmcInner {
                flash,
                dirty_pages: BTreeSet::new(),
                jedec_id,
                ce_type: 0x0000_0002, // CE0 = SPI flash
                ce_ctrl: 0,
                ce0_ctrl: 0x0000_0004,
                ce0_seg: 0x0048_0040, // 0x2000_0000 .. 0x2400_0000 (64 MiB)
                intr_status: 0,
                dma_ctrl: 0,
                dma_flash_addr: 0,
                dma_dram_addr: 0,
                dma_len: 0,
                dma_checksum: 0,
                pending_dma: None,
                four_byte: false,
                wel: false,
                phase: SpiPhase::Idle,
                program: Vec::new(),
                clock: None,
                kind: FmcKind::Generic,
                busy_until: 0,
                busy_polls: 0,
                inflight: None,
                flag: 0,
                cut: CutState::None,
                seg12: [0; 2],
                reset_segments: SEGMENTS_AST2500,
                cmd_filter: 0,
                addr_filter: 0,
                locks: 0,
                status: [0; 2],
                extra: [0; 0x80],
                irq: Line::new(),
            })),
        }
    }

    /// The AST2500 firmware SPI controller (FMC) with the chip on CE0, busy
    /// for as long as its datasheet says a program or erase takes. Its
    /// registers start as the datasheet gives them, which has the CE write
    /// enable off: user-mode commands only reach the chip while FMC00 bit 16
    /// is set.
    pub fn ast2500_fmc(flash: Vec<u8>, jedec_id: [u8; 3], clock: Clock) -> Self {
        let fmc = Self::new(flash, jedec_id);
        {
            let mut s = fmc.inner.borrow_mut();
            s.clock = Some(clock);
            s.kind = FmcKind::Ast2500;
            s.ce_type = 0x8000_002a;
            s.ce0_seg = SEGMENTS_AST2500[0];
            s.seg12 = [SEGMENTS_AST2500[1], SEGMENTS_AST2500[2]];
        }
        fmc
    }

    /// The same for the AST2400, whose chip select 0 decodes 64 MiB and the
    /// others 32 MiB.
    pub fn ast2400_fmc(flash: Vec<u8>, jedec_id: [u8; 3], clock: Clock) -> Self {
        let fmc = Self::ast2500_fmc(flash, jedec_id, clock);
        {
            let mut s = fmc.inner.borrow_mut();
            s.reset_segments = SEGMENTS_AST2400;
            s.ce0_seg = SEGMENTS_AST2400[0];
            s.seg12 = [SEGMENTS_AST2400[1], SEGMENTS_AST2400[2]];
        }
        fmc
    }

    /// The AST2700 controller of the firmware SPI bus, with `irq` as its
    /// interrupt output. Only chip select 0 has a chip.
    pub fn ast2700(flash: NorFlash, clock: Clock, irq: Line) -> Self {
        let fmc = Self::from_nor_flash(flash);
        {
            let mut s = fmc.inner.borrow_mut();
            s.clock = Some(clock);
            s.kind = FmcKind::Ast2700;
            s.irq = irq;
        }
        fmc.ctrl_device().reset();
        fmc
    }

    /// The part of the flash window that chip select `cs` answers to.
    pub(crate) fn segment(&self, cs: usize) -> std::ops::Range<u64> {
        let s = self.inner.borrow();
        let range = [s.ce0_seg, s.seg12[0], s.seg12[1]][cs];
        u64::from(range << 16)..u64::from(range & 0xffff_0000)
    }

    /// Lose power after the `n`th program or erase from now, `fraction` of
    /// which is done; the chip then ignores further programs and erases, and
    /// the caller stops the machine when [`Fmc::cut_happened`] says so.
    pub fn plan_power_cut(&self, n: u32, fraction: f64) {
        self.inner.borrow_mut().cut = if n > 0 {
            CutState::Armed {
                remaining: n,
                fraction,
            }
        } else {
            CutState::None
        };
    }

    /// When the chip will be done, if software does nothing but wait for that.
    pub(crate) fn take_poll(&mut self) -> Option<u64> {
        let mut s = self.inner.borrow_mut();
        (s.busy_polls >= BUSY_POLLS).then(|| {
            s.busy_polls = 0;
            s.busy_until
        })
    }

    /// Whether the planned power cut happened.
    pub fn cut_happened(&self) -> bool {
        matches!(self.inner.borrow().cut, CutState::Fired)
    }

    /// Power off: a program or erase in progress stops where it is. Call it
    /// before reading the flash image of a machine that is not running any
    /// more.
    pub fn power_off(&self) {
        self.inner.borrow_mut().power_off();
    }

    /// What the flash chip recorded as violations of its contract, such as
    /// a window write that the controller turns into a page program.
    pub fn take_violations(&self) -> Vec<SpiViolation> {
        self.inner.borrow().flash.take_violations()
    }

    /// The whole flash array as it is now.
    pub fn image(&self) -> Vec<u8> {
        let s = self.inner.borrow();
        s.flash.snapshot(0, s.flash.len())
    }

    /// Services any queued FMC SDRAM DMA copy transfer.
    pub fn service_dma(&mut self, sdram_base: u32, sdram: &mut [u8]) {
        self.service_dma_with(|addr, len| {
            let start = usize::try_from(addr.checked_sub(u64::from(sdram_base))?).ok()?;
            sdram.get_mut(start..start.checked_add(len)?)
        });
    }

    /// Services any queued DMA. `memory` finds the bytes at a bus address.
    pub(crate) fn service_dma_with<'m>(
        &mut self,
        memory: impl FnOnce(u64, usize) -> Option<&'m mut [u8]>,
    ) {
        let mut s = self.inner.borrow_mut();
        let Some(op) = s.pending_dma.take() else {
            return;
        };
        let Some(dram_slice) = memory(op.dram_addr, op.len) else {
            // Out-of-range DRAM address: signal abort instead of silently dropping.
            s.intr_status |= INTR_ABORT;
            return;
        };
        let flash_start = usize::try_from(op.flash_addr).unwrap_or(usize::MAX);
        if flash_start
            .checked_add(op.len)
            .is_none_or(|end| s.flash.is_empty() || end > s.flash.len())
        {
            s.intr_status |= INTR_ABORT;
            return;
        }
        if op.to_flash {
            if !s.commands_enabled() {
                s.intr_status |= INTR_PROTECTED;
                return;
            }
            s.start_program(flash_start, dram_slice);
        } else {
            s.flash.read_raw(op.flash_addr, dram_slice);
        }
        s.dma_done();
    }

    pub fn ctrl_device(&self) -> FmcCtrl {
        FmcCtrl {
            inner: Rc::clone(&self.inner),
        }
    }

    pub fn flash_window(&self) -> FmcFlashWindow {
        FmcFlashWindow {
            inner: Rc::clone(&self.inner),
        }
    }

    pub fn peek(&self, offset: u32, buf: &mut [u8]) -> usize {
        let s = self.inner.borrow();
        let off = offset as usize;
        s.flash.peek_range(off, s.flash.len(), buf)
    }

    pub fn len(&self) -> usize {
        self.inner.borrow().flash.len()
    }

    pub fn is_empty(&self) -> bool {
        self.inner.borrow().flash.is_empty()
    }

    pub(crate) fn save_regs(&self, out: &mut Vec<u8>) {
        let s = self.inner.borrow();
        for v in [s.ce_type, s.ce_ctrl, s.ce0_ctrl, s.ce0_seg] {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out.push(u8::from(s.four_byte));
    }

    pub(crate) fn load_regs(&self, data: &mut &[u8]) -> Result<(), String> {
        let mut s = self.inner.borrow_mut();
        s.ce_type = crate::snapshot::r32(data)?;
        s.ce_ctrl = crate::snapshot::r32(data)?;
        s.ce0_ctrl = crate::snapshot::r32(data)?;
        s.ce0_seg = crate::snapshot::r32(data)?;
        if data.is_empty() {
            return Err("truncated fmc four_byte".into());
        }
        s.four_byte = data[0] != 0;
        *data = &data[1..];
        s.reset_tx();
        Ok(())
    }

    pub(crate) fn save_ext_regs(&self, out: &mut Vec<u8>) {
        let s = self.inner.borrow();
        for v in [s.seg12[0], s.seg12[1], s.cmd_filter, s.addr_filter, s.locks] {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out.push(s.flag);
    }

    pub(crate) fn load_ext_regs(&self, data: &mut &[u8]) -> Result<(), String> {
        let mut s = self.inner.borrow_mut();
        s.seg12[0] = crate::snapshot::r32(data)?;
        s.seg12[1] = crate::snapshot::r32(data)?;
        s.cmd_filter = crate::snapshot::r32(data)?;
        s.addr_filter = crate::snapshot::r32(data)?;
        s.locks = crate::snapshot::r32(data)?;
        if data.is_empty() {
            return Err("truncated fmc flag register".into());
        }
        s.flag = data[0];
        *data = &data[1..];
        Ok(())
    }

    pub(crate) fn save_dirty_flash(&self, out: &mut Vec<u8>) {
        let s = self.inner.borrow();
        let pages: Vec<usize> = s
            .dirty_pages
            .iter()
            .copied()
            .filter(|&p| (p + 1) * 4096 <= s.flash.len())
            .collect();
        out.extend_from_slice(&(pages.len() as u32).to_le_bytes());
        let mut buf = [0u8; 4096];
        for p in pages {
            out.extend_from_slice(&(p as u32).to_le_bytes());
            s.flash.peek_range(p * 4096, (p + 1) * 4096, &mut buf);
            out.extend_from_slice(&buf);
        }
    }

    pub(crate) fn load_dirty_flash(&self, data: &mut &[u8]) -> Result<(), String> {
        if data.len() < 4 {
            return Err("truncated dirty flash count".into());
        }
        let count = u32::from_le_bytes(data[..4].try_into().unwrap()) as usize;
        *data = &data[4..];
        let mut s = self.inner.borrow_mut();
        s.dirty_pages.clear();
        for _ in 0..count {
            if data.len() < 4 + 4096 {
                return Err("truncated dirty flash page".into());
            }
            let page = u32::from_le_bytes(data[..4].try_into().unwrap()) as usize;
            *data = &data[4..];
            let off = page * 4096;
            if off + 4096 <= s.flash.len() {
                s.flash.load_slice(off, &data[..4096]);
                s.dirty_pages.insert(page);
            }
            *data = &data[4096..];
        }
        Ok(())
    }
}

pub struct FmcCtrl {
    inner: Rc<RefCell<FmcInner>>,
}

/// FMC30, FMC34 and FMC38 after a reset: the end and start of each chip select, in 8 MiB.
const SEGMENTS_AST2500: [u32; 3] = [0x5040_0000, 0x5450_0000, 0x5854_0000];
const SEGMENTS_AST2400: [u32; 3] = [0x4840_0000, 0x4c48_0000, 0x504c_0000];

/// Bits of FMC08: write address protected, command abort, DMA done.
const INTR_PROTECTED: u32 = 1 << 9;
const INTR_ABORT: u32 = 1 << 10;
const INTR_DMA_DONE: u32 = 1 << 11;

/// FMCA8 lock bit of the registers this model has, by offset.
fn lock_bit(offset: u64) -> Option<u32> {
    Some(match offset {
        0x00 => 0,
        0x04 => 1,
        0x10 => 2,
        0x30 => 5,
        0x34 => 6,
        0x38 => 7,
        0xa0 => 9,
        0xa4 => 10,
        _ => return None,
    })
}

impl FmcInner {
    fn dma_done(&mut self) {
        self.intr_status |= INTR_DMA_DONE;
        if self.kind == FmcKind::Ast2700 && self.intr_status & INTR_DMA_ENABLE != 0 {
            self.intr_status |= INTR_DMA_IRQ;
            self.irq.set(true);
        }
    }

    /// AST2700 registers that differ from the older controllers. Returns
    /// whether the write is done with.
    fn write_ast2700(&mut self, offset: u64, v: u32) -> bool {
        match (offset, v) {
            (0x08, _) => {
                self.intr_status &= !(v & (INTR_DMA_IRQ | INTR_ABORT | INTR_PROTECTED));
                self.intr_status = self.intr_status & !INTR_DMA_ENABLE | v & INTR_DMA_ENABLE;
                self.irq.set(self.intr_status & INTR_DMA_IRQ != 0);
            }
            (0x80, DMA_REQUEST_MAGIC) => self.dma_ctrl = DMA_REQUEST_GRANTED,
            (0x80, DMA_DISCARD_MAGIC) => self.dma_ctrl = 0,
            (0x00..=0x10 | 0x30..=0x38 | 0x80..=0x90, _) => return false,
            _ => {
                if let Some(register) = self.extra.get_mut((offset / 4) as usize) {
                    *register = v;
                }
            }
        }
        true
    }

    /// A write filter is on, and the controller does not execute user mode.
    fn filtered(&self) -> bool {
        self.cmd_filter & 1 != 0 || (0..5).any(|i| self.addr_filter >> (2 * i + 1) & 1 != 0)
    }
}

impl Device for FmcCtrl {
    fn read(&mut self, offset: u64, _width: Width) -> u64 {
        let s = self.inner.borrow();
        let v = match offset {
            0x00 => s.ce_type,
            0x04 => s.ce_ctrl,
            0x08 => s.intr_status,
            0x10 => s.ce0_ctrl,
            0x30 => s.ce0_seg,
            0x34 => s.seg12[0],
            0x38 => s.seg12[1],
            0x80 => s.dma_ctrl,
            0x84 => s.dma_flash_addr,
            0x88 => s.dma_dram_addr,
            0x8c => s.dma_len,
            0x90 => s.dma_checksum,
            _ if s.kind == FmcKind::Ast2700 => {
                s.extra.get((offset / 4) as usize).copied().unwrap_or(0)
            }
            0xa0 => s.cmd_filter,
            0xa4 => s.addr_filter,
            0xa8 => s.locks,
            _ => 0,
        };
        u64::from(v)
    }

    fn write(&mut self, offset: u64, _width: Width, value: u64) {
        let mut s = self.inner.borrow_mut();
        let v = value as u32;
        if s.kind == FmcKind::Ast2500 && lock_bit(offset).is_some_and(|bit| s.locks >> bit & 1 != 0)
        {
            return;
        }
        if s.kind == FmcKind::Ast2700 && s.write_ast2700(offset, v) {
            return;
        }
        match offset {
            0x00 => s.ce_type = v,
            0x04 => {
                s.ce_ctrl = v;
                s.four_byte = (v & 1) != 0;
            }
            0x08 => s.intr_status &= !(v & (INTR_DMA_DONE | INTR_ABORT | INTR_PROTECTED)),
            0x10 => {
                let was_inactive = s.cs_inactive();
                s.ce0_ctrl = v;
                if s.cs_inactive() || (!was_inactive && !s.user_mode()) {
                    s.reset_tx();
                }
            }
            0x30 => s.ce0_seg = v,
            0x34 => s.seg12[0] = v,
            0x38 => s.seg12[1] = v,
            0x80 => {
                s.dma_ctrl = v;
                if v & DMA_CTRL_ENABLE != 0 {
                    let window = match s.kind {
                        FmcKind::Ast2700 => DMA_FLASH_ADDR_MASK_AST2700,
                        FmcKind::Generic | FmcKind::Ast2500 => DMA_FLASH_ADDR_MASK,
                    };
                    let start = s.dma_flash_addr & window;
                    let len = usize::try_from(s.dma_len & DMA_LEN_MASK)
                        .unwrap_or(usize::MAX)
                        .saturating_add(1);
                    if v & DMA_CTRL_CALC_CSUM != 0 {
                        let start_usize = usize::try_from(start).unwrap_or(usize::MAX);
                        if !s.flash.is_empty()
                            && start_usize
                                .checked_add(len)
                                .is_some_and(|end| end <= s.flash.len())
                        {
                            let mut data = vec![0u8; len];
                            s.flash.read_raw(start, &mut data);
                            let sum = data.chunks(4).fold(0u32, |acc, chunk| {
                                let mut word = [0u8; 4];
                                word[..chunk.len()].copy_from_slice(chunk);
                                acc.wrapping_add(u32::from_le_bytes(word))
                            });
                            s.dma_checksum = sum;
                            s.dma_done();
                        } else {
                            s.intr_status |= INTR_ABORT;
                        }
                        s.pending_dma = None;
                    } else {
                        s.pending_dma = Some(FmcDmaOp {
                            flash_addr: start,
                            dram_addr: u64::from(s.extra[DMA_HIGH]) << 32
                                | u64::from(s.dma_dram_addr),
                            len,
                            to_flash: v & DMA_CTRL_DIR_TO_FLASH != 0,
                        });
                    }
                } else {
                    s.pending_dma = None;
                    s.intr_status &= !INTR_DMA_DONE;
                }
            }
            0x84 => s.dma_flash_addr = v,
            0x88 => s.dma_dram_addr = v,
            0x8c => s.dma_len = v,
            0x90 => s.dma_checksum = v,
            0xa0 => s.cmd_filter = v,
            0xa4 => s.addr_filter = v,
            0xa8 => s.locks |= v,
            _ => {}
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        let name = match offset {
            0x00 => "ce_type",
            0x04 => "ce_ctrl",
            0x10 => "ce0_ctrl",
            0x30 => "ce0_seg",
            0x34 => "ce1_seg",
            0x38 => "ce2_seg",
            0xa0 => "cmd_filter",
            0xa4 => "addr_filter",
            0xa8 => "lock",
            _ => return None,
        };
        Some(name.into())
    }

    /// A watchdog or system reset: the registers go back to their reset
    /// values. The chip keeps what it is doing, and so does the lock of the
    /// registers until SRST#, which a reset of the ARM does not pull.
    fn reset(&mut self) {
        let mut s = self.inner.borrow_mut();
        match s.kind {
            FmcKind::Ast2500 => {
                s.ce_type = 0x8000_002a;
                let [ce0, ce1, ce2] = s.reset_segments;
                s.ce0_seg = ce0;
                s.seg12 = [ce1, ce2];
            }
            FmcKind::Ast2700 => {
                s.ce_type = 0x0000_0002;
                // 128 MiB for the first chip select, in 64 KiB units.
                s.ce0_seg = 0x0800_0000;
                s.seg12 = [0; 2];
                s.extra = [0; 0x80];
                s.irq.set(false);
                s.intr_status = 0;
                s.dma_ctrl = 0;
                s.dma_flash_addr = 0;
                s.dma_dram_addr = 0;
                s.dma_len = 0;
                s.dma_checksum = 0;
                s.pending_dma = None;
            }
            FmcKind::Generic => {
                s.ce_type = 0x0000_0002;
                s.seg12 = [0; 2];
            }
        }
        s.ce_ctrl = 0;
        s.ce0_ctrl = 0x0000_0004;
        s.intr_status = 0;
        s.cmd_filter = 0;
        s.addr_filter = 0;
        s.four_byte = false;
        s.pending_dma = None;
        s.reset_tx();
    }
}

pub struct FmcFlashWindow {
    inner: Rc<RefCell<FmcInner>>,
}

impl Device for FmcFlashWindow {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut s = self.inner.borrow_mut();
        if s.user_mode() {
            if s.filtered() {
                s.intr_status |= INTR_ABORT;
                return width.mask();
            }
            s.count_poll();
            let mut val = 0u64;
            for i in 0..width.bytes() {
                let byte = if s.commands_enabled() {
                    s.spi_read_byte()
                } else {
                    0
                };
                val |= u64::from(byte) << (i * 8);
            }
            return val;
        }
        let off = offset as usize;
        if s.flash.is_empty() || off >= s.flash.len() {
            return width.mask();
        }
        let mut buf = [0xffu8; 8];
        let n = width.bytes() as usize;
        s.flash.peek_range(off, s.flash.len(), &mut buf[..n]);
        let mut val = 0u64;
        for (i, &b) in buf[..n].iter().enumerate() {
            val |= u64::from(b) << (i * 8);
        }
        val
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let mut s = self.inner.borrow_mut();
        if s.user_mode() {
            if s.filtered() {
                s.intr_status |= INTR_ABORT;
                return;
            }
            if s.commands_enabled() {
                for i in 0..width.bytes() {
                    s.spi_write_byte((value >> (i * 8)) as u8);
                }
            }
        } else if s.kind == FmcKind::Ast2500 && s.ce_type & CE0_WRITE_ENABLE != 0 {
            // The controller turns a write to the window into a page
            // program while the write enable is set, and the chip cannot
            // tell it from a real one.
            s.flash
                .record_violation(SpiViolation::AliasedMmapWrite { addr: offset });
        }
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(format!("flash+{offset:#x}"))
    }

    fn reset(&mut self) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An AST2500 FMC with an erased 64 MiB chip and a clock to run.
    fn ast2500() -> (Fmc, FmcCtrl, FmcFlashWindow, Clock) {
        let clock = Clock::new();
        let fmc = Fmc::ast2500_fmc(vec![0xff; 64 << 20], [0x20, 0xba, 0x20], clock.clone());
        let (ctrl, win) = (fmc.ctrl_device(), fmc.flash_window());
        (fmc, ctrl, win, clock)
    }

    /// One user-mode command: `tx`, then `rx` bytes read back.
    fn command(ctrl: &mut FmcCtrl, win: &mut FmcFlashWindow, tx: &[u8], rx: &mut [u8]) {
        ctrl.write(0x10, Width::B4, 0x07);
        ctrl.write(0x10, Width::B4, 0x03);
        for &b in tx {
            win.write(0, Width::B1, u64::from(b));
        }
        for r in rx.iter_mut() {
            *r = win.read(0, Width::B1) as u8;
        }
        ctrl.write(0x10, Width::B4, 0x07);
    }

    fn status(ctrl: &mut FmcCtrl, win: &mut FmcFlashWindow) -> u8 {
        let mut st = [0];
        command(ctrl, win, &[0x05], &mut st);
        st[0]
    }

    const WRITE_ENABLE: u64 = 1 << 16;

    #[test]
    fn the_ast2500_fmc_starts_as_the_datasheet_says() {
        let (_, mut ctrl, _, _) = ast2500();
        assert_eq!(ctrl.read(0x00, Width::B4), 0x8000_002a);
        assert_eq!(ctrl.read(0x30, Width::B4), 0x5040_0000);
        assert_eq!(ctrl.read(0x34, Width::B4), 0x5450_0000);
        assert_eq!(ctrl.read(0x38, Width::B4), 0x5854_0000);
    }

    #[test]
    fn the_ast2400_fmc_decodes_64_mib_for_its_first_chip_select() {
        let fmc = Fmc::ast2400_fmc(vec![0xff; 64 << 20], [0xc2, 0x20, 0x19], Clock::new());
        let mut ctrl = fmc.ctrl_device();
        for _ in 0..2 {
            for (offset, value) in [
                (0x30, 0x4840_0000),
                (0x34, 0x4c48_0000),
                (0x38, 0x504c_0000),
            ] {
                assert_eq!(ctrl.read(offset, Width::B4), value);
            }
            ctrl.write(0x30, Width::B4, 0);
            ctrl.reset();
        }
    }

    #[test]
    fn user_mode_needs_the_ce_write_enable() {
        let (_, mut ctrl, mut win, _) = ast2500();
        let mut id = [0xee; 3];
        command(&mut ctrl, &mut win, &[0x9f], &mut id);
        assert_eq!(
            id,
            [0, 0, 0],
            "a CE that is not write enabled executes nothing"
        );
        ctrl.write(0x00, Width::B4, 0x8000_002a | WRITE_ENABLE);
        command(&mut ctrl, &mut win, &[0x9f], &mut id);
        assert_eq!(id, [0x20, 0xba, 0x20]);
    }

    #[test]
    fn a_window_write_outside_user_mode_is_a_violation_only_with_the_enable_set() {
        let (fmc, mut ctrl, mut win, _) = ast2500();
        win.write(0x100, Width::B1, 0);
        assert!(fmc.take_violations().is_empty());
        ctrl.write(0x00, Width::B4, 0x8000_002a | WRITE_ENABLE);
        win.write(0x100, Width::B1, 0);
        assert_eq!(
            fmc.take_violations(),
            vec![SpiViolation::AliasedMmapWrite { addr: 0x100 }]
        );
    }

    #[test]
    fn a_program_starts_when_cs_rises_and_keeps_the_chip_busy() {
        let (fmc, mut ctrl, mut win, clock) = ast2500();
        ctrl.write(0x00, Width::B4, 0x8000_002a | WRITE_ENABLE);
        command(&mut ctrl, &mut win, &[0x06], &mut []);
        assert_eq!(status(&mut ctrl, &mut win), 0x02);
        command(
            &mut ctrl,
            &mut win,
            &[0x12, 0x03, 0xe0, 0x00, 0x00, 0xa5, 0x5a],
            &mut [],
        );
        assert_eq!(fmc.image()[0x3e0_0000..0x3e0_0003], [0xa5, 0x5a, 0xff]);
        assert_eq!(
            status(&mut ctrl, &mut win),
            0x01,
            "busy, write enable spent"
        );
        clock.advance(PAGE_PROGRAM_NS);
        assert_eq!(status(&mut ctrl, &mut win), 0x00);
    }

    #[test]
    fn only_repeated_polls_of_a_busy_chip_are_a_wait() {
        let (mut fmc, mut ctrl, mut win, clock) = ast2500();
        ctrl.write(0x00, Width::B4, 0x8000_002a | WRITE_ENABLE);
        command(&mut ctrl, &mut win, &[0x06], &mut []);
        command(&mut ctrl, &mut win, &[0xd8, 0, 0, 0], &mut []);
        let done = clock.now() + ERASE_64K_NS;
        for _ in 1..BUSY_POLLS {
            assert_eq!(status(&mut ctrl, &mut win) & 1, 1);
            assert_eq!(fmc.take_poll(), None);
        }
        assert_eq!(status(&mut ctrl, &mut win) & 1, 1);
        assert_eq!(fmc.take_poll(), Some(done));
    }

    #[test]
    fn a_busy_chip_ignores_commands() {
        let (_, mut ctrl, mut win, clock) = ast2500();
        ctrl.write(0x00, Width::B4, 0x8000_002a | WRITE_ENABLE);
        command(&mut ctrl, &mut win, &[0x06], &mut []);
        command(
            &mut ctrl,
            &mut win,
            &[0xdc, 0x03, 0xe0, 0x00, 0x00],
            &mut [],
        );
        command(&mut ctrl, &mut win, &[0x06], &mut []);
        assert_eq!(
            status(&mut ctrl, &mut win),
            0x01,
            "WREN while busy is ignored"
        );
        clock.advance(ERASE_64K_NS);
        assert_eq!(status(&mut ctrl, &mut win), 0x00);
    }

    #[test]
    fn a_power_cut_in_an_erase_leaves_half_erased_cells() {
        let (fmc, mut ctrl, mut win, clock) = ast2500();
        {
            let s = fmc.inner.borrow();
            s.flash.load_slice(0x3e0_0000, &vec![0x00; 65536]);
        }
        ctrl.write(0x00, Width::B4, 0x8000_002a | WRITE_ENABLE);
        command(&mut ctrl, &mut win, &[0x06], &mut []);
        command(
            &mut ctrl,
            &mut win,
            &[0xdc, 0x03, 0xe0, 0x00, 0x00],
            &mut [],
        );
        clock.advance(ERASE_64K_NS / 2);
        fmc.power_off();
        let image = fmc.image();
        assert!(image[0x3e0_0000..0x3e0_8000].iter().all(|&b| b == 0xff));
        assert!(
            image[0x3e0_8000..0x3e1_0000]
                .iter()
                .all(|&b| b == TEAR_ERASE_MASK)
        );
    }

    #[test]
    fn a_planned_cut_stops_the_chip_in_the_nth_command() {
        let (fmc, mut ctrl, mut win, clock) = ast2500();
        fmc.plan_power_cut(2, 0.5);
        ctrl.write(0x00, Width::B4, 0x8000_002a | WRITE_ENABLE);
        for i in 0..3u8 {
            command(&mut ctrl, &mut win, &[0x06], &mut []);
            command(
                &mut ctrl,
                &mut win,
                &[0x12, 0x03, 0xe0, i, 0, 0, 0, 0, 0],
                &mut [],
            );
            clock.advance(PAGE_PROGRAM_NS);
        }
        let image = fmc.image();
        assert!(fmc.cut_happened());
        assert_eq!(
            image[0x3e0_0000..0x3e0_0004],
            [0, 0, 0, 0],
            "first program done"
        );
        assert_eq!(
            image[0x3e0_0100..0x3e0_0104],
            [0, 0, 0xff, 0xff],
            "second one half done"
        );
        assert_eq!(image[0x3e0_0200], 0xff, "nothing after the cut");
    }

    #[test]
    fn the_flag_status_register_and_sfdp_answer() {
        let (_, mut ctrl, mut win, _) = ast2500();
        ctrl.write(0x00, Width::B4, 0x8000_002a | WRITE_ENABLE);
        let mut flag = [0];
        command(&mut ctrl, &mut win, &[0x70], &mut flag);
        assert_eq!(flag[0], FLAG_READY);
        let mut sfdp = [0; 4];
        command(&mut ctrl, &mut win, &[0x5a, 0, 0, 0, 0], &mut sfdp);
        assert_eq!(&sfdp, b"SFDP");
    }

    #[test]
    fn a_write_filter_turns_user_mode_off() {
        let (_, mut ctrl, mut win, _) = ast2500();
        ctrl.write(0x00, Width::B4, 0x8000_002a | WRITE_ENABLE);
        ctrl.write(0xa4, Width::B4, 0b10);
        let mut id = [0; 3];
        command(&mut ctrl, &mut win, &[0x9f], &mut id);
        assert_eq!(id, [0xff; 3]);
        assert_ne!(ctrl.read(0x08, Width::B4) & u64::from(INTR_ABORT), 0);
        ctrl.write(0x08, Width::B4, u64::from(INTR_ABORT));
        assert_eq!(ctrl.read(0x08, Width::B4), 0);
    }

    #[test]
    fn a_power_cut_undoes_wrapped_page_program_bytes() {
        let (fmc, mut ctrl, mut win, _) = ast2500();
        fmc.plan_power_cut(1, 0.0);
        ctrl.write(0x00, Width::B4, 0x8000_002a | WRITE_ENABLE);
        command(&mut ctrl, &mut win, &[0x06], &mut []);
        // Write 8 bytes starting at page offset 0xfc (wraps 4 bytes to 0x00..0x04).
        command(
            &mut ctrl,
            &mut win,
            &[
                0x12, 0x03, 0xe0, 0x00, 0xfc, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            ],
            &mut [],
        );
        let image = fmc.image();
        assert!(fmc.cut_happened());
        assert_eq!(image[0x3e0_00fc..0x3e0_0100], [0xff; 4]);
        assert_eq!(image[0x3e0_0000..0x3e0_0004], [0xff; 4]);
    }

    #[test]
    fn locked_registers_ignore_writes() {
        let (_, mut ctrl, _, _) = ast2500();
        ctrl.write(0xa8, Width::B4, 1);
        ctrl.write(0x00, Width::B4, 0x8000_002a | WRITE_ENABLE);
        assert_eq!(ctrl.read(0x00, Width::B4), 0x8000_002a);
    }
}
