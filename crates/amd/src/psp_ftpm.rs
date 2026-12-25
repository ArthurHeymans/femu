//! The firmware TPM of the AM4 PSP: a CRB in the PSP's BAR with its buffers in
//! DRAM, and the state it keeps in flash.
//!
//! The PSP doesn't write the flash itself. It asks the host's SMM handler over
//! the P2C mailbox SmmInfo registers, one request per SMI. A TPM command here
//! completes only after the requests it caused were answered, and data the
//! handler wrote has to read back, as firmware whose handler fails would hang.

use std::collections::VecDeque;

use femu_bus::{Device, Ram, Width};
use femu_pc::tpm::{Tpm2Config, Tpm2Engine};

/// The CRB control area in SMN, and its registers.
pub(crate) const CONTROL: std::ops::Range<u32> = 0x0381_0510..0x0381_0540;
const START: u32 = 0x0c;
const CMD_SIZE: u32 = 0x18;
const CMD_ADDR: u32 = 0x1c;
const RSP_ADDR: u32 = 0x28;

const READY: u32 = 1 << 31;
/// `PSP_NVRAM`, entry 04h of the PSP directory.
const NVRAM: u64 = 0;
const BLOCK: u64 = 0x1000;
/// When the PSP saves its state on its own after BootDone, in milliseconds:
/// while the boot loader runs, and under the OS.
const SAVES_MS: [u64; 3] = [5, 200, 4000];
/// Bytes per write: the vendor's buffer takes a page and the header.
const CHUNK: usize = 0x200;

#[derive(Debug, Clone, PartialEq, Eq)]
enum Request {
    Info,
    Erase { lba: u64 },
    Write { lba: u64, data: Vec<u8> },
    Read { lba: u64, expect: Vec<u8> },
}

impl Request {
    const fn command(&self) -> u32 {
        match self {
            Self::Info => 0x83,
            Self::Read { .. } => 0x84,
            Self::Write { .. } => 0x85,
            Self::Erase { .. } => 0x86,
        }
    }

    /// The command buffer: `{size, status, target, lba, ..}`.
    fn buffer(&self) -> Vec<u8> {
        let (lba, rest, data): (u64, Vec<u64>, &[u8]) = match self {
            Self::Info => (0, vec![0, 0], &[]),
            Self::Erase { lba } => (*lba, vec![1], &[]),
            Self::Write { lba, data } => (*lba, vec![0, data.len() as u64], data),
            Self::Read { lba, expect } => (*lba, vec![0, expect.len() as u64], &[0; CHUNK]),
        };
        let mut out = vec![0; 8];
        for word in [NVRAM, lba].iter().chain(&rest) {
            out.extend(word.to_le_bytes());
        }
        out.extend(data);
        let size = out.len() as u32;
        out[..4].copy_from_slice(&size.to_le_bytes());
        out
    }
}

pub(crate) struct PspFtpm {
    engine: Tpm2Engine,
    regs: [u32; 12],
    /// The P2C buffer, once SmmInfo named it.
    mailbox: Option<u64>,
    queue: VecDeque<Request>,
    sent: Option<Request>,
    /// Counts the state's versions; each goes to the next block.
    version: u64,
    blocks: u64,
    /// The current command waits for its state to be saved.
    saving: bool,
    /// When to save the state, in nanoseconds.
    saves: VecDeque<u64>,
    pub(crate) events: Vec<String>,
    /// Requests that failed: the PSP serves no TPM command after one.
    pub(crate) failures: u32,
}

impl PspFtpm {
    pub(crate) fn new() -> Self {
        Self {
            engine: Tpm2Engine::new(Tpm2Config::default()),
            regs: [0; 12],
            mailbox: None,
            queue: VecDeque::new(),
            sent: None,
            version: 0,
            blocks: 0,
            saving: false,
            saves: VecDeque::new(),
            events: Vec::new(),
            failures: 0,
        }
    }

    pub(crate) fn read(&self, addr: u32) -> u32 {
        self.regs[((addr - CONTROL.start) / 4) as usize]
    }

    pub(crate) fn write(&mut self, addr: u32, value: u32) {
        self.regs[((addr - CONTROL.start) / 4) as usize] = value;
    }

    const fn reg(&self, offset: u32) -> u32 {
        self.regs[(offset / 4) as usize]
    }

    /// SmmInfo: the PSP learns how large its region is.
    pub(crate) fn smm_info(&mut self, mailbox: u64) {
        self.mailbox = Some(mailbox);
        self.queue.push_front(Request::Info);
    }

    /// BootDone at `now`, in nanoseconds.
    pub(crate) fn boot_done(&mut self, now: u64) {
        self.saves = SAVES_MS.map(|ms| now + ms * 1_000_000).into();
    }

    /// A TPM command changed the state the TPM keeps.
    fn keep_state(&mut self) {
        // The size is known once `Info` was answered.
        let lba = 1 + self.version % self.blocks.max(2).saturating_sub(1);
        self.version += 1;
        let data: Vec<u8> = (0..CHUNK)
            .map(|i| (i as u64 ^ self.version ^ self.engine.command_count) as u8)
            .collect();
        self.queue.push_back(Request::Erase { lba });
        self.queue.push_back(Request::Write {
            lba,
            data: data.clone(),
        });
        self.queue.push_back(Request::Read { lba, expect: data });
    }

    /// Runs the PSP's side. True when it raises its SMI.
    pub(crate) fn tick(&mut self, ram: &mut Ram, now: u64) -> bool {
        if self.saves.front().is_some_and(|&due| due <= now) {
            self.saves.pop_front();
            if self.mailbox.is_some() {
                self.keep_state();
            }
        }
        let raised = self.mailbox.is_some_and(|mailbox| self.p2c(ram, mailbox));
        let idle = self.mailbox.is_none() || self.sent.is_none() && self.queue.is_empty();
        if self.reg(START) & 1 != 0 && idle && self.failures == 0 {
            self.execute(ram);
        }
        raised
    }

    fn execute(&mut self, ram: &mut Ram) {
        // The command ran before; its state is in the flash now.
        if std::mem::take(&mut self.saving) {
            self.regs[(START / 4) as usize] = 0;
            return;
        }
        let bytes = |ram: &mut Ram, at: u32, len: usize| -> Vec<u8> {
            (0..len as u64)
                .map(|i| ram.read(u64::from(at) + i, Width::B1) as u8)
                .collect()
        };
        let (at, room) = (self.reg(CMD_ADDR), self.reg(CMD_SIZE) as usize);
        let header = bytes(ram, at, 10);
        let len = u32::from_be_bytes([header[2], header[3], header[4], header[5]]) as usize;
        let command = bytes(ram, at, len.min(room));
        let code = u32::from_be_bytes([header[6], header[7], header[8], header[9]]);
        let response = self.engine.execute(&command);
        for (i, &byte) in response.iter().enumerate() {
            let to = u64::from(self.reg(RSP_ADDR)) + i as u64;
            ram.write(to, Width::B1, byte.into());
        }
        self.events.push(format!(
            "PSP fTPM command {code:#x}, {} bytes",
            command.len()
        ));
        // Startup, Shutdown and what defines or writes NV indices.
        const KEPT: [u32; 5] = [0x144, 0x145, 0x12a, 0x137, 0x121];
        if KEPT.contains(&code) && self.mailbox.is_some() {
            self.keep_state();
            self.saving = true;
        } else {
            self.regs[(START / 4) as usize] = 0;
        }
    }

    /// Take the answer of the last request and send the next.
    fn p2c(&mut self, ram: &mut Ram, mailbox: u64) -> bool {
        let command = ram.read(mailbox, Width::B4) as u32;
        let flags = ram.read(mailbox + 4, Width::B4) as u32;
        if command != 0 || flags & READY == 0 {
            return false;
        }
        if let Some(request) = self.sent.take() {
            self.answered(ram, mailbox, &request);
        }
        let Some(request) = self.queue.pop_front() else {
            return false;
        };
        for (i, byte) in request.buffer().into_iter().enumerate() {
            ram.write(mailbox + 8 + i as u64, Width::B1, byte.into());
        }
        ram.write(mailbox, Width::B4, request.command().into());
        self.sent = Some(request);
        true
    }

    fn answered(&mut self, ram: &mut Ram, mailbox: u64, request: &Request) {
        let status = ram.read(mailbox + 12, Width::B4) as u32;
        // Busy: the PSP asks again.
        if status == 0x0b {
            self.queue.push_front(request.clone());
            return;
        }
        let word = |ram: &mut Ram, at: u64| ram.read(mailbox + 8 + at, Width::B8);
        let good = status == 0
            && match request {
                Request::Info => {
                    self.blocks = word(ram, 32);
                    word(ram, 24) == BLOCK && self.blocks > 1
                }
                Request::Read { expect, .. } => expect
                    .iter()
                    .enumerate()
                    .all(|(i, &b)| ram.read(mailbox + 48 + i as u64, Width::B1) as u8 == b),
                Request::Erase { .. } | Request::Write { .. } => true,
            };
        let name = match request {
            Request::Info => format!("info: {} blocks", self.blocks),
            Request::Erase { lba } => format!("erase {lba}"),
            Request::Write { lba, data } => format!("write {lba}+{:#x}", data.len()),
            Request::Read { lba, expect } => format!("read {lba}+{:#x}", expect.len()),
        };
        let result = if good { "ok" } else { "FAILED" };
        self.events
            .push(format!("PSP P2C {name}: status {status:#x} {result}"));
        if !good {
            self.failures += 1;
            self.queue.clear();
        }
    }
}
