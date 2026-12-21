//! Strict SD (SDSC/SDHC/SDXC) and eMMC card state machines.

use std::cell::Cell;
use std::rc::Rc;

use zerocopy::{FromBytes, FromZeros, Immutable, IntoBytes, big_endian::U16, little_endian::U32};

/// SD CMD6 status, in card (big-endian) order.
#[derive(FromBytes, IntoBytes, zerocopy::KnownLayout)]
#[repr(C)]
struct SwitchStatus {
    max_current: U16,
    groups_6_to_2: [U16; 5],
    group1_support: U16,
    selected_groups_6_to_3: U16,
    selected_groups_2_and_1: u8,
    _unused: [u8; 47],
}

/// eMMC SEND_EXT_CSD returns the same register file that SWITCH addresses by byte.
#[derive(FromBytes, IntoBytes, Immutable)]
#[repr(C)]
struct ExtCsd {
    _unused0: [u8; 183],
    bus_width: u8,
    strobe: u8,
    hs_timing: u8,
    _unused186: [u8; 6],
    revision: u8,
    _unused193: [u8; 3],
    device_type: u8,
    _unused197: [u8; 15],
    sector_count: U32,
    _unused216: [u8; 512 - 216],
}

const EXT_CSD_WRITABLE_END: usize = 192;
const EXT_CSD_ACCESS_SET_BITS: u32 = 1;
const EXT_CSD_ACCESS_CLEAR_BITS: u32 = 2;
const EXT_CSD_ACCESS_WRITE_BYTE: u32 = 3;

/// SD/MMC command indices.
pub mod cmd {
    pub const GO_IDLE_STATE: u8 = 0;
    pub const SEND_OP_COND: u8 = 1;
    pub const ALL_SEND_CID: u8 = 2;
    pub const SEND_RELATIVE_ADDR: u8 = 3; // SD: SEND_RELATIVE_ADDR, eMMC: SET_RELATIVE_ADDR
    pub const SWITCH_FUNC: u8 = 6; // SD: SWITCH_FUNC, eMMC: SWITCH, ACMD6: SET_BUS_WIDTH
    pub const SELECT_CARD: u8 = 7;
    pub const SEND_IF_COND_OR_EXT_CSD: u8 = 8; // SD: SEND_IF_COND, eMMC: SEND_EXT_CSD
    pub const SEND_CSD: u8 = 9;
    pub const STOP_TRANSMISSION: u8 = 12;
    pub const SEND_STATUS: u8 = 13;
    pub const SET_BLOCKLEN: u8 = 16;
    pub const READ_SINGLE_BLOCK: u8 = 17;
    pub const READ_MULTIPLE_BLOCK: u8 = 18;
    pub const WRITE_SINGLE_BLOCK: u8 = 24;
    pub const WRITE_MULTIPLE_BLOCK: u8 = 25;
    pub const SD_APP_SEND_OP_COND: u8 = 41;
    pub const APP_CMD: u8 = 55;
}

/// OCR register bits.
pub const OCR_BUSY: u32 = 1 << 31;
pub const OCR_HCS: u32 = 1 << 30;
pub const OCR_VDD_1V8: u32 = 1 << 7;
pub const OCR_VDD_2V7_3V6: u32 = 0x00ff_8000;

/// R1 card status bits.
pub const R1_READY_FOR_DATA: u32 = 1 << 8;
pub const R1_APP_CMD: u32 = 1 << 5;
pub const R1_ILLEGAL_COMMAND: u32 = 1 << 22;
pub const R1_OUT_OF_RANGE: u32 = 1 << 31;

/// Physical card FSM states per SD Physical Layer / JEDEC eMMC specifications.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CardState {
    Idle,
    Ready,
    Ident,
    Standby,
    Transfer,
    SendingData,
    ReceivingData,
}

impl CardState {
    pub fn r1_code(self) -> u32 {
        match self {
            Self::Idle => 0,
            Self::Ready => 1,
            Self::Ident => 2,
            Self::Standby => 3,
            Self::Transfer => 4,
            Self::SendingData => 5,
            Self::ReceivingData => 6,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Idle => "Idle",
            Self::Ready => "Ready",
            Self::Ident => "Ident",
            Self::Standby => "Standby",
            Self::Transfer => "Transfer",
            Self::SendingData => "SendingData",
            Self::ReceivingData => "ReceivingData",
        }
    }
}

/// What a card produces in response to a command.
#[derive(Debug, Clone)]
pub enum CardResponse {
    /// No response (e.g. CMD0).
    None,
    /// 48-bit response (R1, R1b, R3, R6, R7) stored in `RESP0`.
    Short { resp0: u32, busy: bool },
    /// 136-bit response (R2) already shifted into SDHCI `RESP0..3` layout.
    Long([u32; 4]),
    /// Command accompanied by a card->host data transfer.
    DataRead { resp0: u32, data: Vec<u8> },
    /// Command accompanied by a host->card data transfer.
    DataWrite { resp0: u32, byte_offset: u64 },
    /// Card did not respond (command timeout).
    Timeout,
    /// Card command rejected due to illegal state.
    StateViolation { state: &'static str },
}

/// Fault-injection knobs for SD/eMMC cards.
#[derive(Debug, Clone, Default)]
pub struct CardFaults {
    /// Minimum number of ACMD41 / CMD1 polls returning `OCR_BUSY=0` before ready.
    pub ocr_busy_polls: u32,
    /// Virtual-time delay (ns) after first ACMD41 / CMD1 before `OCR_BUSY=1`.
    pub ocr_ready_delay_ns: u64,
    /// Number of initial read commands that fail with a command timeout.
    pub cmd_timeout_on_read: u32,
    /// Whether SD CMD8 (`SEND_IF_COND`) times out (simulating an SD v1.x card).
    pub sd_v1_no_cmd8: bool,
    /// Whether SD CMD6 advertises high-speed support.
    pub supports_high_speed: bool,
    /// Whether SD CMD6 switch mode refuses to switch to HS (returns function 0).
    pub refuse_high_speed_switch: bool,
}

/// Encode a canonical 128-bit CID/CSD (`[MSW, ..., LSW]`, bits 127:0) into the
/// shifted SDHCI `RESP0..3` register layout (bits `[127:8]` with CRC7+end stripped).
pub fn encode_sdhci_r2(canonical: [u32; 4]) -> [u32; 4] {
    [
        (canonical[3] >> 8) | (canonical[2] << 24),
        (canonical[2] >> 8) | (canonical[1] << 24),
        (canonical[1] >> 8) | (canonical[0] << 24),
        canonical[0] >> 8,
    ]
}

fn set_csd_bits(csd: &mut [u32; 4], start: u32, size: u32, value: u32) {
    for bit in 0..size {
        if value & (1 << bit) != 0 {
            let pos = start + bit;
            let word = 3 - (pos / 32) as usize;
            csd[word] |= 1 << (pos & 31);
        }
    }
}

/// Build a canonical SD CSD v2.0 (SDHC/SDXC) for `num_blocks` 512-byte sectors.
///
/// Capacity in CSD v2.0 is `(C_SIZE + 1) * 1024` 512-byte blocks (512 KiB units).
pub fn build_sd_csd_v2(num_blocks: u64) -> ([u32; 4], u64) {
    let units = num_blocks.div_ceil(1024).max(1);
    let c_size = (units - 1).min((1u64 << 22) - 1) as u32;
    let mut csd = [0u32; 4];
    set_csd_bits(&mut csd, 126, 2, 1); // CSD_STRUCTURE = 1 (v2.0)
    set_csd_bits(&mut csd, 80, 4, 9); // READ_BL_LEN = 512
    set_csd_bits(&mut csd, 48, 22, c_size);
    set_csd_bits(&mut csd, 0, 1, 1); // end bit
    (csd, (u64::from(c_size) + 1) * 1024)
}

/// Build a canonical legacy CSD (SD v1.0 SDSC or MMC CSD) for `num_blocks` 512-byte sectors.
pub fn build_legacy_csd(num_blocks: u64, csd_structure: u32) -> ([u32; 4], u64) {
    let mut c_size_mult = 0u32;
    let mut blocks = num_blocks.max(4);
    while c_size_mult < 7 && (blocks >> (c_size_mult + 2)) > 4096 {
        c_size_mult += 1;
    }
    let mult = 1u64 << (c_size_mult + 2);
    let c_size = blocks.div_ceil(mult).saturating_sub(1).min(4095) as u32;
    blocks = (u64::from(c_size) + 1) * mult;

    let mut csd = [0u32; 4];
    set_csd_bits(&mut csd, 126, 2, csd_structure);
    set_csd_bits(&mut csd, 80, 4, 9); // READ_BL_LEN = 512
    set_csd_bits(&mut csd, 62, 12, c_size);
    set_csd_bits(&mut csd, 47, 3, c_size_mult);
    set_csd_bits(&mut csd, 0, 1, 1);
    (csd, blocks)
}

/// SD card model (SDSC v1.x/v2.0 or SDHC/SDXC).
pub struct SdCard {
    data: Vec<u8>,
    reported_blocks: u64,
    high_capacity: bool,
    state: CardState,
    app_cmd: bool,
    rca: u16,
    block_len: u32,
    bus_width: u8,
    high_speed: bool,
    cid: [u32; 4],
    csd: [u32; 4],
    ocr_poll_count: u32,
    ocr_first_poll_ns: Option<u64>,
    pub faults: CardFaults,
    reads: Rc<Cell<u64>>,
    writes: Rc<Cell<u64>>,
}

impl SdCard {
    /// Create an SDHC/SDXC card (CSD v2.0, block-addressed).
    pub fn sdhc(mut data: Vec<u8>) -> Self {
        let min_blocks = data.len().div_ceil(512).max(1024) as u64;
        let (csd, reported_blocks) = build_sd_csd_v2(min_blocks);
        let needed_bytes = (reported_blocks as usize).saturating_mul(512);
        if data.len() < needed_bytes && needed_bytes <= 64 * 1024 * 1024 {
            data.resize(needed_bytes, 0);
        }
        Self {
            data,
            reported_blocks,
            high_capacity: true,
            state: CardState::Idle,
            app_cmd: false,
            rca: 0x1234,
            block_len: 512,
            bus_width: 1,
            high_speed: false,
            cid: [0x0353_4453, 0x4433_3247, 0x8012_3456, 0x7801_8a01],
            csd,
            ocr_poll_count: 0,
            ocr_first_poll_ns: None,
            faults: CardFaults {
                ocr_busy_polls: 3,
                ocr_ready_delay_ns: 3_000_000, // 3 ms
                supports_high_speed: true,
                ..CardFaults::default()
            },
            reads: Rc::new(Cell::new(0)),
            writes: Rc::new(Cell::new(0)),
        }
    }

    /// Create an SDSC card (CSD v1.0, byte-addressed).
    pub fn sdsc(mut data: Vec<u8>) -> Self {
        let blocks = data.len().div_ceil(512).max(16) as u64;
        let (csd, reported_blocks) = build_legacy_csd(blocks, 0);
        let needed_bytes = (reported_blocks as usize).saturating_mul(512);
        if data.len() < needed_bytes {
            data.resize(needed_bytes, 0);
        }
        Self {
            data,
            reported_blocks,
            high_capacity: false,
            state: CardState::Idle,
            app_cmd: false,
            rca: 0x2345,
            block_len: 512,
            bus_width: 1,
            high_speed: false,
            cid: [0x0353_4453, 0x4430_3247, 0x8023_4567, 0x8901_5a01],
            csd,
            ocr_poll_count: 0,
            ocr_first_poll_ns: None,
            faults: CardFaults {
                ocr_busy_polls: 2,
                ocr_ready_delay_ns: 2_000_000,
                supports_high_speed: false,
                ..CardFaults::default()
            },
            reads: Rc::new(Cell::new(0)),
            writes: Rc::new(Cell::new(0)),
        }
    }

    pub fn reads_counter(&self) -> Rc<Cell<u64>> {
        self.reads.clone()
    }

    pub fn writes_counter(&self) -> Rc<Cell<u64>> {
        self.writes.clone()
    }

    pub fn state(&self) -> CardState {
        self.state
    }

    pub fn bus_width(&self) -> u8 {
        self.bus_width
    }

    pub fn is_high_speed(&self) -> bool {
        self.high_speed
    }

    pub fn reported_blocks(&self) -> u64 {
        self.reported_blocks
    }

    pub fn data(&self) -> &[u8] {
        &self.data
    }

    fn r1(&self, extra: u32) -> u32 {
        (self.state.r1_code() << 9) | R1_READY_FOR_DATA | extra
    }

    fn effective_block_len(&self, block_size: u32) -> u32 {
        if self.high_capacity {
            block_size
        } else {
            self.block_len.max(1)
        }
    }

    fn read_blocks(&self, arg: u32, block_count: u32, block_size: u32) -> Option<Vec<u8>> {
        let eff_blk = self.effective_block_len(block_size);
        let byte_offset = if self.high_capacity {
            u64::from(arg).checked_mul(512)?
        } else {
            if !u64::from(arg).is_multiple_of(u64::from(eff_blk)) {
                return None;
            }
            u64::from(arg)
        };
        let total =
            usize::try_from(u64::from(block_count).checked_mul(u64::from(eff_blk))?).ok()?;
        let end_lba = byte_offset.checked_add(total as u64)?.div_ceil(512);
        if end_lba > self.reported_blocks {
            return None;
        }
        let mut out = vec![0u8; total];
        let start = byte_offset as usize;
        if start < self.data.len() {
            let avail = (self.data.len() - start).min(total);
            out[..avail].copy_from_slice(&self.data[start..start + avail]);
        }
        Some(out)
    }

    fn write_offset(&self, arg: u32, block_count: u32, block_size: u32) -> Option<u64> {
        let eff_blk = self.effective_block_len(block_size);
        let byte_offset = if self.high_capacity {
            u64::from(arg).checked_mul(512)?
        } else {
            if !u64::from(arg).is_multiple_of(u64::from(eff_blk)) {
                return None;
            }
            u64::from(arg)
        };
        let total = u64::from(block_count).checked_mul(u64::from(eff_blk))?;
        let end_lba = byte_offset.checked_add(total)?.div_ceil(512);
        if end_lba > self.reported_blocks {
            return None;
        }
        Some(byte_offset)
    }

    fn handle_command(
        &mut self,
        cmd_idx: u8,
        arg: u32,
        block_count: u32,
        block_size: u32,
        now_ns: u64,
    ) -> CardResponse {
        let is_app = std::mem::take(&mut self.app_cmd);

        if is_app {
            return self.handle_acmd(cmd_idx, arg, now_ns);
        }

        match cmd_idx {
            cmd::GO_IDLE_STATE => {
                self.state = CardState::Idle;
                self.bus_width = 1;
                self.high_speed = false;
                self.ocr_poll_count = 0;
                self.ocr_first_poll_ns = None;
                CardResponse::None
            }
            cmd::SEND_IF_COND_OR_EXT_CSD => {
                if self.state != CardState::Idle {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                if self.faults.sd_v1_no_cmd8 {
                    return CardResponse::Timeout;
                }
                // SD v2.0+ echoes VHS (bits 11:8) + check pattern (bits 7:0).
                if (arg & 0xf00) == 0x100 {
                    CardResponse::Short {
                        resp0: arg & 0xfff,
                        busy: false,
                    }
                } else {
                    CardResponse::Timeout
                }
            }
            cmd::APP_CMD => {
                // Valid in Idle (RCA=0) or Standby/Transfer (matching RCA).
                let req_rca = (arg >> 16) as u16;
                if self.state != CardState::Idle && req_rca != self.rca {
                    return CardResponse::Timeout;
                }
                self.app_cmd = true;
                CardResponse::Short {
                    resp0: self.r1(R1_APP_CMD),
                    busy: false,
                }
            }
            cmd::ALL_SEND_CID => {
                if self.state != CardState::Ready {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                self.state = CardState::Ident;
                CardResponse::Long(encode_sdhci_r2(self.cid))
            }
            cmd::SEND_RELATIVE_ADDR => {
                if !matches!(self.state, CardState::Ident | CardState::Standby) {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                self.state = CardState::Standby;
                let r6 =
                    (u32::from(self.rca) << 16) | (self.state.r1_code() << 9) | R1_READY_FOR_DATA;
                CardResponse::Short {
                    resp0: r6,
                    busy: false,
                }
            }
            cmd::SEND_CSD => {
                if self.state != CardState::Standby {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                let req_rca = (arg >> 16) as u16;
                if req_rca != self.rca {
                    return CardResponse::Timeout;
                }
                CardResponse::Long(encode_sdhci_r2(self.csd))
            }
            cmd::SELECT_CARD => {
                let req_rca = (arg >> 16) as u16;
                if req_rca == 0 {
                    self.state = CardState::Standby;
                    CardResponse::None
                } else if req_rca == self.rca {
                    let prev = self.r1(0);
                    self.state = CardState::Transfer;
                    CardResponse::Short {
                        resp0: prev,
                        busy: true,
                    }
                } else {
                    self.state = CardState::Standby;
                    CardResponse::Timeout
                }
            }
            cmd::SET_BLOCKLEN => {
                if self.state != CardState::Transfer {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                self.block_len = arg;
                CardResponse::Short {
                    resp0: self.r1(0),
                    busy: false,
                }
            }
            cmd::SWITCH_FUNC => {
                if self.state != CardState::Transfer {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                let switch_mode = (arg & (1 << 31)) != 0;
                let group1_req = (arg & 0x0f) as u8;
                let mut data = vec![0; size_of::<SwitchStatus>()];
                let status = SwitchStatus::mut_from_bytes(&mut data).unwrap();
                // Group 1: bit 0 = default, bit 1 = high speed.
                status
                    .group1_support
                    .set(if self.faults.supports_high_speed {
                        3
                    } else {
                        1
                    });
                let selected = if group1_req == 1
                    && self.faults.supports_high_speed
                    && !self.faults.refuse_high_speed_switch
                {
                    if switch_mode {
                        self.high_speed = true;
                    }
                    1
                } else if group1_req == 0 {
                    if switch_mode {
                        self.high_speed = false;
                    }
                    0
                } else {
                    0
                };
                status.selected_groups_2_and_1 = selected;
                CardResponse::DataRead {
                    resp0: self.r1(0),
                    data,
                }
            }
            cmd::READ_SINGLE_BLOCK | cmd::READ_MULTIPLE_BLOCK => {
                if self.state != CardState::Transfer {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                if self.faults.cmd_timeout_on_read > 0 {
                    self.faults.cmd_timeout_on_read -= 1;
                    return CardResponse::Timeout;
                }
                let count = if cmd_idx == cmd::READ_SINGLE_BLOCK {
                    1
                } else {
                    block_count.max(1)
                };
                let Some(data) = self.read_blocks(arg, count, block_size) else {
                    return CardResponse::Short {
                        resp0: self.r1(R1_OUT_OF_RANGE),
                        busy: false,
                    };
                };
                self.reads.set(self.reads.get() + u64::from(count));
                if cmd_idx == cmd::READ_MULTIPLE_BLOCK {
                    self.state = CardState::SendingData;
                }
                CardResponse::DataRead {
                    resp0: self.r1(0),
                    data,
                }
            }
            cmd::WRITE_SINGLE_BLOCK | cmd::WRITE_MULTIPLE_BLOCK => {
                if self.state != CardState::Transfer {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                let count = if cmd_idx == cmd::WRITE_SINGLE_BLOCK {
                    1
                } else {
                    block_count.max(1)
                };
                let Some(byte_offset) = self.write_offset(arg, count, block_size) else {
                    return CardResponse::Short {
                        resp0: self.r1(R1_OUT_OF_RANGE),
                        busy: false,
                    };
                };
                if cmd_idx == cmd::WRITE_MULTIPLE_BLOCK {
                    self.state = CardState::ReceivingData;
                }
                CardResponse::DataWrite {
                    resp0: self.r1(0),
                    byte_offset,
                }
            }
            cmd::STOP_TRANSMISSION => {
                self.state = CardState::Transfer;
                CardResponse::Short {
                    resp0: self.r1(0),
                    busy: true,
                }
            }
            cmd::SEND_STATUS => CardResponse::Short {
                resp0: self.r1(0),
                busy: false,
            },
            _ => CardResponse::Short {
                resp0: self.r1(R1_ILLEGAL_COMMAND),
                busy: false,
            },
        }
    }

    fn handle_acmd(&mut self, cmd_idx: u8, arg: u32, now_ns: u64) -> CardResponse {
        match cmd_idx {
            cmd::SD_APP_SEND_OP_COND => {
                if self.state != CardState::Idle {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                // Inquiry ACMD41 (SD Physical Layer §4.2.3.1): arg[23:0] == 0 queries OCR
                // without starting initialization or transitioning to Ready.
                if arg & 0x00ff_ffff == 0 {
                    return CardResponse::Short {
                        resp0: OCR_VDD_2V7_3V6,
                        busy: false,
                    };
                }
                let first_ns = *self.ocr_first_poll_ns.get_or_insert(now_ns);
                self.ocr_poll_count = self.ocr_poll_count.saturating_add(1);
                let elapsed = now_ns.saturating_sub(first_ns);
                let ready = self.ocr_poll_count > self.faults.ocr_busy_polls
                    && elapsed >= self.faults.ocr_ready_delay_ns;
                let mut ocr = OCR_VDD_2V7_3V6;
                if ready {
                    ocr |= OCR_BUSY;
                    if self.high_capacity && (arg & OCR_HCS) != 0 {
                        ocr |= OCR_HCS;
                    }
                    self.state = CardState::Ready;
                }
                CardResponse::Short {
                    resp0: ocr,
                    busy: false,
                }
            }
            cmd::SWITCH_FUNC => {
                // ACMD6: SET_BUS_WIDTH (0 = 1-bit, 2 = 4-bit)
                if self.state != CardState::Transfer {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                match arg & 0x3 {
                    0 => self.bus_width = 1,
                    2 => self.bus_width = 4,
                    _ => {}
                }
                CardResponse::Short {
                    resp0: self.r1(R1_APP_CMD),
                    busy: false,
                }
            }
            _ => CardResponse::Short {
                resp0: self.r1(R1_ILLEGAL_COMMAND),
                busy: false,
            },
        }
    }

    fn commit_write(&mut self, byte_offset: u64, payload: &[u8]) {
        let start = byte_offset as usize;
        let end = start.saturating_add(payload.len());
        if end > self.data.len() {
            self.data.resize(end, 0);
        }
        self.data[start..end].copy_from_slice(payload);
        self.writes
            .set(self.writes.get() + (payload.len().div_ceil(512) as u64));
    }

    fn finish_auto_cmd12(&mut self) {
        if matches!(
            self.state,
            CardState::SendingData | CardState::ReceivingData
        ) {
            self.state = CardState::Transfer;
        }
    }
}

/// eMMC device model (JEDEC eMMC 4.5+/5.1).
pub struct EmmcCard {
    data: Vec<u8>,
    reported_blocks: u64,
    high_capacity: bool,
    state: CardState,
    rca: u16,
    block_len: u32,
    bus_width: u8,
    hs_timing: u8,
    cid: [u32; 4],
    csd: [u32; 4],
    ext_csd: Box<ExtCsd>,
    ocr_poll_count: u32,
    ocr_first_poll_ns: Option<u64>,
    pub faults: CardFaults,
    reads: Rc<Cell<u64>>,
    writes: Rc<Cell<u64>>,
}

impl EmmcCard {
    /// Create a high-capacity (sector-addressed) eMMC device with valid `EXT_CSD.SEC_COUNT`.
    pub fn new(mut data: Vec<u8>) -> Self {
        let num_blocks = data.len().div_ceil(512).max(128) as u64;
        let needed_bytes = (num_blocks as usize).saturating_mul(512);
        if data.len() < needed_bytes {
            data.resize(needed_bytes, 0);
        }
        // Legacy CSD reports non-zero capacity; EXT_CSD[212..216] carries exact SEC_COUNT.
        let (csd, _) = build_legacy_csd(num_blocks.min(2_097_152), 3);
        let mut ext_csd = Box::new(ExtCsd::new_zeroed());
        ext_csd.revision = 8; // eMMC 5.1
        ext_csd.device_type = 0x57; // HS26 + HS52 + DDR52 + HS200 + HS400
        ext_csd
            .sector_count
            .set(u32::try_from(num_blocks).unwrap_or(u32::MAX));

        Self {
            data,
            reported_blocks: num_blocks,
            high_capacity: true,
            state: CardState::Idle,
            rca: 0,
            block_len: 512,
            bus_width: 1,
            hs_timing: 0,
            cid: [0x1501_0045, 0x4d4d_4330, 0x3801_2345, 0x6789_ab01],
            csd,
            ext_csd,
            ocr_poll_count: 0,
            ocr_first_poll_ns: None,
            faults: CardFaults {
                ocr_busy_polls: 3,
                ocr_ready_delay_ns: 3_000_000,
                supports_high_speed: true,
                ..CardFaults::default()
            },
            reads: Rc::new(Cell::new(0)),
            writes: Rc::new(Cell::new(0)),
        }
    }

    pub fn reads_counter(&self) -> Rc<Cell<u64>> {
        self.reads.clone()
    }

    pub fn writes_counter(&self) -> Rc<Cell<u64>> {
        self.writes.clone()
    }

    pub fn state(&self) -> CardState {
        self.state
    }

    pub fn bus_width(&self) -> u8 {
        self.bus_width
    }

    pub fn hs_timing(&self) -> u8 {
        self.hs_timing
    }

    pub fn reported_blocks(&self) -> u64 {
        self.reported_blocks
    }

    pub fn data(&self) -> &[u8] {
        &self.data
    }

    fn r1(&self, extra: u32) -> u32 {
        (self.state.r1_code() << 9) | R1_READY_FOR_DATA | extra
    }

    fn effective_block_len(&self, block_size: u32) -> u32 {
        if self.high_capacity {
            block_size
        } else {
            self.block_len.max(1)
        }
    }

    fn read_blocks(&self, arg: u32, block_count: u32, block_size: u32) -> Option<Vec<u8>> {
        let eff_blk = self.effective_block_len(block_size);
        let byte_offset = if self.high_capacity {
            u64::from(arg).checked_mul(512)?
        } else {
            if !u64::from(arg).is_multiple_of(u64::from(eff_blk)) {
                return None;
            }
            u64::from(arg)
        };
        let total =
            usize::try_from(u64::from(block_count).checked_mul(u64::from(eff_blk))?).ok()?;
        let end_lba = byte_offset.checked_add(total as u64)?.div_ceil(512);
        if end_lba > self.reported_blocks {
            return None;
        }
        let mut out = vec![0u8; total];
        let start = byte_offset as usize;
        if start < self.data.len() {
            let avail = (self.data.len() - start).min(total);
            out[..avail].copy_from_slice(&self.data[start..start + avail]);
        }
        Some(out)
    }

    fn write_offset(&self, arg: u32, block_count: u32, block_size: u32) -> Option<u64> {
        let eff_blk = self.effective_block_len(block_size);
        let byte_offset = if self.high_capacity {
            u64::from(arg).checked_mul(512)?
        } else {
            if !u64::from(arg).is_multiple_of(u64::from(eff_blk)) {
                return None;
            }
            u64::from(arg)
        };
        let total = u64::from(block_count).checked_mul(u64::from(eff_blk))?;
        let end_lba = byte_offset.checked_add(total)?.div_ceil(512);
        if end_lba > self.reported_blocks {
            return None;
        }
        Some(byte_offset)
    }

    fn handle_command(
        &mut self,
        cmd_idx: u8,
        arg: u32,
        block_count: u32,
        block_size: u32,
        now_ns: u64,
    ) -> CardResponse {
        match cmd_idx {
            cmd::GO_IDLE_STATE => {
                self.state = CardState::Idle;
                self.rca = 0;
                self.bus_width = 1;
                self.hs_timing = 0;
                self.ocr_poll_count = 0;
                self.ocr_first_poll_ns = None;
                CardResponse::None
            }
            cmd::SEND_OP_COND => {
                if self.state != CardState::Idle {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                let first_ns = *self.ocr_first_poll_ns.get_or_insert(now_ns);
                self.ocr_poll_count = self.ocr_poll_count.saturating_add(1);
                let elapsed = now_ns.saturating_sub(first_ns);
                let ready = self.ocr_poll_count > self.faults.ocr_busy_polls
                    && elapsed >= self.faults.ocr_ready_delay_ns;
                let mut ocr = OCR_VDD_1V8 | OCR_VDD_2V7_3V6;
                if ready {
                    ocr |= OCR_BUSY;
                    if self.high_capacity {
                        ocr |= OCR_HCS;
                    }
                    self.state = CardState::Ready;
                }
                CardResponse::Short {
                    resp0: ocr,
                    busy: false,
                }
            }
            cmd::ALL_SEND_CID => {
                if self.state != CardState::Ready {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                self.state = CardState::Ident;
                CardResponse::Long(encode_sdhci_r2(self.cid))
            }
            cmd::SEND_RELATIVE_ADDR => {
                // eMMC CMD3 = SET_RELATIVE_ADDR: host assigns RCA in arg[31:16].
                if self.state != CardState::Ident {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                self.rca = (arg >> 16) as u16;
                self.state = CardState::Standby;
                CardResponse::Short {
                    resp0: self.r1(0),
                    busy: false,
                }
            }
            cmd::SEND_CSD => {
                if self.state != CardState::Standby {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                if (arg >> 16) as u16 != self.rca {
                    return CardResponse::Timeout;
                }
                CardResponse::Long(encode_sdhci_r2(self.csd))
            }
            cmd::SELECT_CARD => {
                let req_rca = (arg >> 16) as u16;
                if req_rca == 0 {
                    self.state = CardState::Standby;
                    CardResponse::None
                } else if req_rca == self.rca {
                    let prev = self.r1(0);
                    self.state = CardState::Transfer;
                    CardResponse::Short {
                        resp0: prev,
                        busy: true,
                    }
                } else {
                    self.state = CardState::Standby;
                    CardResponse::Timeout
                }
            }
            cmd::SET_BLOCKLEN => {
                if self.state != CardState::Transfer {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                self.block_len = arg;
                CardResponse::Short {
                    resp0: self.r1(0),
                    busy: false,
                }
            }
            cmd::SEND_IF_COND_OR_EXT_CSD => {
                // eMMC CMD8 = SEND_EXT_CSD (512-byte data transfer)
                if self.state != CardState::Transfer {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                CardResponse::DataRead {
                    resp0: self.r1(0),
                    data: self.ext_csd.as_bytes().to_vec(),
                }
            }
            cmd::SWITCH_FUNC => {
                // eMMC CMD6 = SWITCH: [25:24]=Access, [23:16]=Index, [15:8]=Value
                if self.state != CardState::Transfer {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                let access = (arg >> 24) & 0x3;
                let index = ((arg >> 16) & 0xff) as usize;
                let value = ((arg >> 8) & 0xff) as u8;
                // JEDEC eMMC 5.1: EXT_CSD bytes 192..512 are read-only properties.
                if matches!(
                    access,
                    EXT_CSD_ACCESS_SET_BITS | EXT_CSD_ACCESS_CLEAR_BITS | EXT_CSD_ACCESS_WRITE_BYTE
                ) && index < EXT_CSD_WRITABLE_END
                {
                    let bytes = self.ext_csd.as_mut_bytes();
                    let next = match access {
                        EXT_CSD_ACCESS_SET_BITS => bytes[index] | value,
                        EXT_CSD_ACCESS_CLEAR_BITS => bytes[index] & !value,
                        _ => value,
                    };
                    bytes[index] = next;
                    if index == std::mem::offset_of!(ExtCsd, bus_width) {
                        self.bus_width = match next & 0x0f {
                            0 => 1,
                            1 | 5 => 4,
                            2 | 6 => 8,
                            _ => self.bus_width,
                        };
                    } else if index == std::mem::offset_of!(ExtCsd, hs_timing) {
                        self.hs_timing = next;
                    }
                }
                CardResponse::Short {
                    resp0: self.r1(0),
                    busy: true,
                }
            }
            cmd::READ_SINGLE_BLOCK | cmd::READ_MULTIPLE_BLOCK => {
                if self.state != CardState::Transfer {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                if self.faults.cmd_timeout_on_read > 0 {
                    self.faults.cmd_timeout_on_read -= 1;
                    return CardResponse::Timeout;
                }
                let count = if cmd_idx == cmd::READ_SINGLE_BLOCK {
                    1
                } else {
                    block_count.max(1)
                };
                let Some(data) = self.read_blocks(arg, count, block_size) else {
                    return CardResponse::Short {
                        resp0: self.r1(R1_OUT_OF_RANGE),
                        busy: false,
                    };
                };
                self.reads.set(self.reads.get() + u64::from(count));
                if cmd_idx == cmd::READ_MULTIPLE_BLOCK {
                    self.state = CardState::SendingData;
                }
                CardResponse::DataRead {
                    resp0: self.r1(0),
                    data,
                }
            }
            cmd::WRITE_SINGLE_BLOCK | cmd::WRITE_MULTIPLE_BLOCK => {
                if self.state != CardState::Transfer {
                    return CardResponse::StateViolation {
                        state: self.state.name(),
                    };
                }
                let count = if cmd_idx == cmd::WRITE_SINGLE_BLOCK {
                    1
                } else {
                    block_count.max(1)
                };
                let Some(byte_offset) = self.write_offset(arg, count, block_size) else {
                    return CardResponse::Short {
                        resp0: self.r1(R1_OUT_OF_RANGE),
                        busy: false,
                    };
                };
                if cmd_idx == cmd::WRITE_MULTIPLE_BLOCK {
                    self.state = CardState::ReceivingData;
                }
                CardResponse::DataWrite {
                    resp0: self.r1(0),
                    byte_offset,
                }
            }
            cmd::STOP_TRANSMISSION => {
                self.state = CardState::Transfer;
                CardResponse::Short {
                    resp0: self.r1(0),
                    busy: true,
                }
            }
            cmd::SEND_STATUS => CardResponse::Short {
                resp0: self.r1(0),
                busy: false,
            },
            _ => CardResponse::Short {
                resp0: self.r1(R1_ILLEGAL_COMMAND),
                busy: false,
            },
        }
    }

    fn commit_write(&mut self, byte_offset: u64, payload: &[u8]) {
        let start = byte_offset as usize;
        let end = start.saturating_add(payload.len());
        if end > self.data.len() {
            self.data.resize(end, 0);
        }
        self.data[start..end].copy_from_slice(payload);
        self.writes
            .set(self.writes.get() + (payload.len().div_ceil(512) as u64));
    }

    fn finish_auto_cmd12(&mut self) {
        if matches!(
            self.state,
            CardState::SendingData | CardState::ReceivingData
        ) {
            self.state = CardState::Transfer;
        }
    }
}

/// Media attached to an SDHCI slot.
pub enum Card {
    Sd(SdCard),
    Emmc(EmmcCard),
}

impl Card {
    pub fn effective_block_len(&self, block_size: u32) -> u32 {
        match self {
            Self::Sd(c) => c.effective_block_len(block_size),
            Self::Emmc(c) => c.effective_block_len(block_size),
        }
    }

    pub fn handle_command(
        &mut self,
        cmd_idx: u8,
        arg: u32,
        block_count: u32,
        block_size: u32,
        now_ns: u64,
    ) -> CardResponse {
        match self {
            Self::Sd(c) => c.handle_command(cmd_idx, arg, block_count, block_size, now_ns),
            Self::Emmc(c) => c.handle_command(cmd_idx, arg, block_count, block_size, now_ns),
        }
    }

    pub fn commit_write(&mut self, byte_offset: u64, payload: &[u8]) {
        match self {
            Self::Sd(c) => c.commit_write(byte_offset, payload),
            Self::Emmc(c) => c.commit_write(byte_offset, payload),
        }
    }

    /// Finish the data phase and return the stop response for SDHCI RESP3.
    pub fn finish_auto_cmd12(&mut self) -> u32 {
        match self {
            Self::Sd(c) => {
                c.finish_auto_cmd12();
                c.r1(0)
            }
            Self::Emmc(c) => {
                c.finish_auto_cmd12();
                c.r1(0)
            }
        }
    }

    /// Return a card stuck in `SendingData`/`ReceivingData` to `Transfer`.
    pub fn abort_transfer(&mut self) {
        match self {
            Self::Sd(c) => c.finish_auto_cmd12(),
            Self::Emmc(c) => c.finish_auto_cmd12(),
        }
    }

    pub fn reads_counter(&self) -> Rc<Cell<u64>> {
        match self {
            Self::Sd(c) => c.reads_counter(),
            Self::Emmc(c) => c.reads_counter(),
        }
    }

    pub fn writes_counter(&self) -> Rc<Cell<u64>> {
        match self {
            Self::Sd(c) => c.writes_counter(),
            Self::Emmc(c) => c.writes_counter(),
        }
    }
}
