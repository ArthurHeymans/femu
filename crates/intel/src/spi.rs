//! SPI NOR flash and the Intel ICH7 / ICH8 SPI host controllers.
//!
//! Both ICH7 and ICH8 place their SPI register block inside RCBA at offset
//! `0x3020`. The backing flash image is shared between the memory-mapped BIOS
//! window (at the top of 4 GiB) and the SPI controller so that software
//! reads, programs, and erases are immediately coherent.

use std::ops::Range;

use femu_bus::{Device, Latch, Reg, Width};
use femu_spi::{DescriptorMap, Erase, NorFlash, NorFlashConfig, SpiViolation};
use tock_registers::register_bitfields;

/// Parsed Intel Flash Descriptor header (present on ICH8 and newer).
#[derive(Clone, Debug)]
pub struct FlashDescriptor {
    map: DescriptorMap,
    /// Raw `FREG0..FREG4` values from the region section.
    pub freg: [u32; 5],
}

impl FlashDescriptor {
    /// Reads the descriptor of `flash`, if it has one. The signature is at `0x10`
    /// on ICH8 and newer, and at `0x00` on early images.
    fn read(flash: &NorFlash) -> Option<Self> {
        let map = DescriptorMap::read(flash, 0x10).or_else(|| DescriptorMap::read(flash, 0x00))?;
        let freg = std::array::from_fn(|i| map.region(flash, i).unwrap_or(0x0000_1fff));
        Some(Self { map, freg })
    }

    /// Byte range of region `index` (0=IFD, 1=BIOS, 2=ME, 3=GbE, 4=PDR), if populated.
    pub fn region(&self, index: usize) -> Option<Range<usize>> {
        let reg = *self.freg.get(index)?;
        let base = ((reg & 0x1fff) as usize) << 12;
        let limit = (((reg >> 16) & 0x1fff) as usize) << 12;
        (limit >= base).then_some(base..limit + 0x1000)
    }
}

/// Shared SPI NOR flash chip backing both memory-mapped BIOS fetches and the
/// ICH SPI controller, delegating storage/program/erase semantics to [`NorFlash`].
#[derive(Clone)]
pub struct SpiFlash {
    nor: NorFlash,
    descriptor: Option<FlashDescriptor>,
    bios_region: Range<usize>,
}

impl SpiFlash {
    /// Creates a flash part from raw image bytes and a 3-byte JEDEC ID.
    /// If the image begins with a valid Intel Flash Descriptor, the memory-mapped
    /// BIOS window covers only the descriptor's BIOS region (`FREG1`); otherwise
    /// it covers the entire image.
    pub fn new(data: Vec<u8>, jedec_id: [u8; 3]) -> Self {
        let len = data.len();
        let nor = NorFlash::from_bytes(
            data,
            NorFlashConfig {
                jedec_id,
                strict_program_without_erase: false,
                strict_mmap_writes: false,
            },
        );
        let descriptor = FlashDescriptor::read(&nor);
        let bios_region = descriptor
            .as_ref()
            .and_then(|d| d.region(1))
            .filter(|r| r.end <= len)
            .unwrap_or(0..len);
        Self {
            nor,
            descriptor,
            bios_region,
        }
    }

    /// Underlying shared [`NorFlash`] instance.
    pub fn nor(&self) -> &NorFlash {
        &self.nor
    }

    /// Differs from an earlier value if the contents changed since.
    pub fn revision(&self) -> u64 {
        self.nor.revision()
    }

    /// Returns a copy of the entire flash image.
    pub fn snapshot(&self) -> Vec<u8> {
        self.nor.snapshot(0, self.nor.len())
    }

    /// Default JEDEC ID for a given flash size (Macronix MX25L series).
    pub fn default_jedec_id(len: usize) -> [u8; 3] {
        let exp = len.next_power_of_two().trailing_zeros() as u8;
        [0xc2, 0x20, exp]
    }

    pub fn descriptor(&self) -> Option<&FlashDescriptor> {
        self.descriptor.as_ref()
    }

    /// Length in bytes of the memory-mapped BIOS region.
    pub fn bios_len(&self) -> usize {
        self.bios_region.len()
    }

    /// Copies bytes from the memory-mapped BIOS region into `buf`.
    pub fn peek_bios(&self, offset: u64, buf: &mut [u8]) -> usize {
        let start = self.bios_region.start.saturating_add(offset as usize);
        self.nor.peek_range(start, self.bios_region.end, buf)
    }

    pub fn read_raw(&self, addr: u32, out: &mut [u8]) {
        self.nor.read_raw(addr, out);
    }

    /// Executes one SPI NOR opcode against the flash part.
    pub fn execute(&self, opcode: u8, addr: u32, write_data: &[u8], read_buf: &mut [u8]) -> bool {
        let jedec_id = self.nor.jedec_id();
        match opcode {
            _ if self.nor.ignores(opcode) => {
                read_buf.fill(0xff);
                true
            }
            // The chip ignores these. The controller does not know.
            0x02 | 0x20 | 0x52 | 0xd8 | 0xc7 | 0x60 if !self.nor.wel() => {
                self.nor
                    .record_violation(SpiViolation::WriteWithoutWren { opcode, addr });
                true
            }
            0x9f => {
                // RDID (JEDEC ID)
                for (i, slot) in read_buf.iter_mut().enumerate() {
                    *slot = *jedec_id.get(i).unwrap_or(&0xff);
                }
                true
            }
            0x90 => {
                // REMS (Manufacturer / Device ID)
                let pair = [jedec_id[0], jedec_id[2]];
                for (i, slot) in read_buf.iter_mut().enumerate() {
                    *slot = pair[i & 1];
                }
                true
            }
            0xab => {
                // RES (Electronic Signature)
                read_buf.fill(jedec_id[2]);
                true
            }
            0x05 => {
                // RDSR (Read Status Register)
                read_buf.fill(self.nor.status_now());
                true
            }
            0x01 => {
                // WRSR (Write Status Register)
                if let Some(&v) = write_data.first() {
                    self.nor.start_write_status(v);
                }
                true
            }
            0x06 => {
                // WREN
                self.nor.set_wel(true);
                true
            }
            // EWSR only allows a write of the status register.
            0x50 => true,
            0x04 => {
                // WRDI
                self.nor.set_wel(false);
                true
            }
            0x03 | 0x0b => {
                // Read / Fast Read
                self.nor.read_raw(addr, read_buf);
                true
            }
            0x02 => {
                // Page / Byte Program
                self.nor.start_program(addr, write_data);
                true
            }
            0x20 => {
                // 4 KiB Sector Erase
                self.nor.start_erase(addr, Erase::Sector4K);
                true
            }
            0x52 => {
                // 32 KiB Block Erase
                self.nor.start_erase(addr, Erase::Block32K);
                true
            }
            0xd8 => {
                // 64 KiB Block Erase
                self.nor.start_erase(addr, Erase::Block64K);
                true
            }
            0xc7 | 0x60 => {
                // Chip Erase
                self.nor.start_erase(0, Erase::Chip);
                true
            }
            _ => {
                read_buf.fill(0xff);
                true
            }
        }
    }

    pub fn read_fdoc(&self, fdoc: u32) -> u32 {
        self.descriptor
            .as_ref()
            .and_then(|descriptor| descriptor.map.observed(&self.nor, fdoc))
            .unwrap_or(0xffff_ffff)
    }
}

/// Memory-mapped read-only view of the BIOS region in `SpiFlash`.
impl Device for SpiFlash {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let mut buf = [0xffu8; 8];
        let n = width.bytes() as usize;
        self.peek_bios(offset, &mut buf[..n]);
        u64::from_le_bytes(buf) & width.mask()
    }

    fn write(&mut self, _offset: u64, _width: Width, _value: u64) {}
}

// ---------------------------------------------------------------------------
// ICH7 SPI controller (RCBA + 0x3020, 0x70 bytes)
// ---------------------------------------------------------------------------

register_bitfields![u16,
    pub ICH7_SPIS [
        SCIP OFFSET(0) NUMBITS(1) [],
        GRANT OFFSET(1) NUMBITS(1) [],
        CDS OFFSET(2) NUMBITS(1) [],
        FCERR OFFSET(3) NUMBITS(1) [],
        LOCK OFFSET(15) NUMBITS(1) []
    ],
    pub ICH7_SPIC [
        SCGO OFFSET(1) NUMBITS(1) [],
        ACS OFFSET(2) NUMBITS(1) [],
        SPOP OFFSET(3) NUMBITS(1) [],
        COP OFFSET(4) NUMBITS(3) [],
        DBC OFFSET(8) NUMBITS(6) [],
        DS OFFSET(14) NUMBITS(1) []
    ]
];

/// Intel ICH7 SPI host controller at `RCBA + 0x3020`.
#[derive(Device)]
pub struct Ich7Spi {
    /// SPI Status (`0x00`): `CDS`/`FCERR` are W1C, `LOCK` is write-1-to-lock.
    #[reg(0x00, mask = 0x8000, w1c = 0x000c, read = Self::read_spis, write = Self::spis_written)]
    pub spis: Reg<u16, ICH7_SPIS::Register>,
    /// SPI Control (`0x02`): writing `SCGO=1` executes the opcode in `OPMENU[COP]`.
    #[reg(0x02, write = Self::spic_written)]
    pub spic: Reg<u16, ICH7_SPIC::Register>,
    /// SPI Address (`0x04`): 24-bit flash address.
    #[reg(0x04)]
    pub spia: Reg<u32>,
    /// SPI Data 0..15 (`0x08..0x48`): 64-byte data buffer.
    #[block(0x08, len = 0x40)]
    pub spid: Latch<0x40>,
    #[block(0x48, len = 0x0c)]
    pub _res0: Latch<0x0c>,
    /// Prefix Opcode Configuration (`0x54`).
    #[reg(0x54, lock = self.locked())]
    pub preop: Reg<u16>,
    /// Opcode Type Configuration (`0x56`).
    #[reg(0x56, lock = self.locked())]
    pub optype: Reg<u16>,
    /// Opcode Menu Configuration (`0x58..0x60`).
    #[reg(0x58, lock = self.locked())]
    pub opmenu: [Reg<u8>; 8],
    /// Protected BIOS Ranges (`0x60..0x6c`).
    #[reg(0x60, lock = self.locked())]
    pub pbr: [Reg<u32>; 3],
    #[block(0x6c, len = 0x04)]
    pub _res1: Latch<0x04>,

    flash: SpiFlash,
    locked_flag: bool,
}

impl Ich7Spi {
    pub const RCBA_OFFSET: u64 = 0x3020;
    pub const LEN: u64 = 0x70;

    pub fn new(flash: SpiFlash) -> Self {
        Self {
            spis: Reg::default(),
            spic: Reg::default(),
            spia: Reg::default(),
            spid: Latch::default(),
            _res0: Latch::default(),
            preop: Reg::default(),
            optype: Reg::default(),
            opmenu: Default::default(),
            pbr: Default::default(),
            _res1: Latch::default(),
            flash,
            locked_flag: false,
        }
    }

    /// Resets ICH7 SPI registers (including `LOCK`) while preserving the flash image.
    /// The controller then waits for the chip, with SCIP set.
    pub fn reset_registers(&mut self) {
        self.locked_flag = false;
        self.reset();
        if self.flash.nor().busy() {
            self.spis.modify(ICH7_SPIS::SCIP::SET);
        }
    }

    fn locked(&self) -> bool {
        self.locked_flag
    }

    fn spis_written(&mut self, old: u16) {
        if (old | self.spis.get()) & ICH7_SPIS::LOCK::SET.value != 0 {
            self.locked_flag = true;
            self.spis.modify(ICH7_SPIS::LOCK::SET);
        }
    }

    fn read_spis(&mut self) -> u16 {
        self.finish_cycle();
        self.spis.get()
    }

    /// An atomic cycle goes on until the chip is done.
    fn finish_cycle(&mut self) {
        if self.spis.is_set(ICH7_SPIS::SCIP) && !self.flash.nor().busy() {
            self.spis
                .modify(ICH7_SPIS::SCIP::CLEAR + ICH7_SPIS::CDS::SET);
        }
    }

    fn spic_written(&mut self, _old: u16) {
        if !self.spic.is_set(ICH7_SPIC::SCGO) {
            return;
        }
        self.finish_cycle();
        if self.spis.is_set(ICH7_SPIS::SCIP) {
            self.spic.modify(ICH7_SPIC::SCGO::CLEAR);
            self.spis.modify(ICH7_SPIS::FCERR::SET);
            return;
        }
        let cop = self.spic.read(ICH7_SPIC::COP) as usize;
        let opcode = self.opmenu[cop].get();
        let optype = (self.optype.get() >> (2 * cop)) & 3;
        let is_write = optype & 1 != 0;
        let has_data = self.spic.is_set(ICH7_SPIC::DS);
        let count = if has_data {
            (self.spic.read(ICH7_SPIC::DBC) as usize) + 1
        } else {
            0
        };
        let addr = self.spia.get() & 0x00ff_ffff;

        if self.spic.is_set(ICH7_SPIC::ACS) {
            let prefix = if self.spic.is_set(ICH7_SPIC::SPOP) {
                (self.preop.get() >> 8) as u8
            } else {
                self.preop.get() as u8
            };
            self.flash.execute(prefix, 0, &[], &mut []);
        }

        let mut buf = [0u8; 64];
        if is_write {
            for (i, slot) in buf[..count].iter_mut().enumerate() {
                *slot = self.spid.read(i as u64, Width::B1) as u8;
            }
            self.flash.execute(opcode, addr, &buf[..count], &mut []);
        } else {
            self.flash.execute(opcode, addr, &[], &mut buf[..count]);
            for (i, &b) in buf[..count].iter().enumerate() {
                self.spid.write(i as u64, Width::B1, u64::from(b));
            }
        }

        self.spic.modify(ICH7_SPIC::SCGO::CLEAR);
        if self.spic.is_set(ICH7_SPIC::ACS) && self.flash.nor().busy() {
            self.spis.modify(ICH7_SPIS::SCIP::SET);
        } else {
            self.spis.modify(ICH7_SPIS::CDS::SET);
        }
    }
}

// ---------------------------------------------------------------------------
// ICH8 SPI controller (RCBA + 0x3020, 0x200 bytes)
// ---------------------------------------------------------------------------

register_bitfields![u16,
    pub ICH8_HSFS [
        FDONE OFFSET(0) NUMBITS(1) [],
        FCERR OFFSET(1) NUMBITS(1) [],
        AEL OFFSET(2) NUMBITS(1) [],
        BERASE OFFSET(3) NUMBITS(2) [],
        SCIP OFFSET(5) NUMBITS(1) [],
        FDOPSS OFFSET(13) NUMBITS(1) [],
        FDV OFFSET(14) NUMBITS(1) [],
        FLOCKDN OFFSET(15) NUMBITS(1) []
    ],
    pub ICH8_HSFC [
        FGO OFFSET(0) NUMBITS(1) [],
        FCYCLE OFFSET(1) NUMBITS(2) [
            Read = 0,
            Write = 2,
            Erase = 3
        ],
        FDBC OFFSET(8) NUMBITS(6) [],
        FSMIE OFFSET(15) NUMBITS(1) []
    ]
];

/// Bits of the ICH8 software sequencing status.
const SSFS_SCIP: u32 = 1 << 0;
const SSFS_FDONE: u32 = 1 << 2;

/// Intel ICH8 SPI host controller at `RCBA + 0x3020` (descriptor mode + SW/HW sequencing).
#[derive(Device)]
pub struct Ich8Spi {
    /// BIOS Flash Primary Region (`0x00`, read-only).
    #[reg(0x00, ro)]
    pub bfpr: Reg<u32>,
    /// Hardware Sequencing Flash Status (`0x04`).
    #[reg(0x04, mask = 0x8000, w1c = 0x0007, read = Self::read_hsfs, write = Self::hsfs_written)]
    pub hsfs: Reg<u16, ICH8_HSFS::Register>,
    /// Hardware Sequencing Flash Control (`0x06`).
    #[reg(0x06, write = Self::hsfc_written)]
    pub hsfc: Reg<u16, ICH8_HSFC::Register>,
    /// Flash Address (`0x08`).
    #[reg(0x08)]
    pub faddr: Reg<u32>,
    #[block(0x0c, len = 0x04)]
    pub _res0: Latch<0x04>,
    /// Flash Data 0..15 (`0x10..0x50`): 64-byte data buffer.
    #[block(0x10, len = 0x40)]
    pub fdata: Latch<0x40>,
    /// Flash Regions Access Permissions (`0x50`).
    #[reg(0x50, reset = 0x0000_0b0b)]
    pub frap: Reg<u32>,
    /// Flash Region 0..4 (`0x54..0x68`, read-only, populated from IFD).
    #[reg(0x54, ro)]
    pub freg: [Reg<u32>; 5],
    #[block(0x68, len = 0x0c)]
    pub _res1: Latch<0x0c>,
    /// Protected Range 0..4 (`0x74..0x88`, locked by `FLOCKDN`).
    #[reg(0x74, lock = self.locked())]
    pub pr: [Reg<u32>; 5],
    #[block(0x88, len = 0x08)]
    pub _res2: Latch<0x08>,
    /// Software Sequencing Flash Status (`0x90`, low byte, W1C bits 4:2) and
    /// Software Sequencing Flash Control (`0x91..0x94`, bits 31:8).
    #[reg(0x90, mask = 0xffff_ff00, w1c = 0x0000_001c, read = Self::read_ssfs, write = Self::ssfc_written)]
    pub ssfs_ssfc: Reg<u32>,
    /// Prefix Opcode Configuration (`0x94`).
    #[reg(0x94, lock = self.locked())]
    pub preop: Reg<u16>,
    /// Opcode Type Configuration (`0x96`).
    #[reg(0x96, lock = self.locked())]
    pub optype: Reg<u16>,
    /// Opcode Menu Configuration (`0x98..0xa0`).
    #[reg(0x98, lock = self.locked())]
    pub opmenu: [Reg<u8>; 8],
    #[block(0xa0, len = 0x10)]
    pub _res3: Latch<0x10>,
    /// Flash Descriptor Observability Control (`0xb0`).
    #[reg(0xb0)]
    pub fdoc: Reg<u32>,
    /// Flash Descriptor Observability Data (`0xb4`, read-only).
    #[reg(0xb4, ro, read = Self::read_fdod)]
    pub fdod: Reg<u32>,
    #[block(0xb8, len = 0x148)]
    pub high: Latch<0x148>,

    flash: SpiFlash,
    locked_flag: bool,
}

impl Ich8Spi {
    pub const RCBA_OFFSET: u64 = 0x3020;
    pub const LEN: u64 = 0x200;

    pub fn new(flash: SpiFlash) -> Self {
        let mut spi = Self {
            bfpr: Reg::default(),
            hsfs: Reg::default(),
            hsfc: Reg::default(),
            faddr: Reg::default(),
            _res0: Latch::default(),
            fdata: Latch::default(),
            frap: Reg::default(),
            freg: Default::default(),
            _res1: Latch::default(),
            pr: Default::default(),
            _res2: Latch::default(),
            ssfs_ssfc: Reg::default(),
            preop: Reg::default(),
            optype: Reg::default(),
            opmenu: Default::default(),
            _res3: Latch::default(),
            fdoc: Reg::default(),
            fdod: Reg::default(),
            high: Latch::default(),
            flash,
            locked_flag: false,
        };
        spi.reset_registers();
        spi
    }

    /// Resets SPI controller registers (including `FLOCKDN`) while preserving
    /// the backing flash image and descriptor-derived read-only fields.
    pub fn reset_registers(&mut self) {
        self.locked_flag = false;
        self.reset();
        if let Some(desc) = self.flash.descriptor().cloned() {
            self.bfpr.set(desc.freg[1]);
            for (slot, val) in self.freg.iter_mut().zip(desc.freg) {
                slot.set(val);
            }
            // FDV = 1 (valid descriptor), FDOPSS = 1 (no override strap),
            // BERASE = 1 (4 KiB sector erase).
            self.hsfs
                .modify(ICH8_HSFS::FDV::SET + ICH8_HSFS::FDOPSS::SET + ICH8_HSFS::BERASE.val(1));
        }
    }

    fn locked(&self) -> bool {
        self.locked_flag
    }

    fn hsfs_written(&mut self, old: u16) {
        if (old | self.hsfs.get()) & ICH8_HSFS::FLOCKDN::SET.value != 0 {
            self.locked_flag = true;
            self.hsfs.modify(ICH8_HSFS::FLOCKDN::SET);
        }
    }

    fn read_fdod(&mut self) -> u32 {
        self.flash.read_fdoc(self.fdoc.get())
    }

    fn read_hsfs(&mut self) -> u16 {
        self.finish_cycle();
        self.hsfs.get()
    }

    fn read_ssfs(&mut self) -> u32 {
        self.finish_cycle();
        self.ssfs_ssfc.get()
    }

    /// Hardware sequencing and atomic cycles go on until the chip is done.
    fn finish_cycle(&mut self) {
        if self.flash.nor().busy() {
            return;
        }
        if self.hsfs.is_set(ICH8_HSFS::SCIP) {
            self.hsfs
                .modify(ICH8_HSFS::SCIP::CLEAR + ICH8_HSFS::FDONE::SET);
        }
        let ssfs = self.ssfs_ssfc.get();
        if ssfs & SSFS_SCIP != 0 {
            self.ssfs_ssfc.set(ssfs & !SSFS_SCIP | SSFS_FDONE);
        }
    }

    fn hsfc_written(&mut self, _old: u16) {
        if !self.hsfc.is_set(ICH8_HSFC::FGO) {
            return;
        }
        self.finish_cycle();
        if self.hsfs.is_set(ICH8_HSFS::SCIP) {
            self.hsfc.modify(ICH8_HSFC::FGO::CLEAR);
            return;
        }
        let addr = self.faddr.get() & 0x01ff_ffff;
        let count = (self.hsfc.read(ICH8_HSFC::FDBC) as usize) + 1;
        let mut buf = [0xffu8; 64];
        let nor = self.flash.nor();
        let cycle = self.hsfc.read_as_enum(ICH8_HSFC::FCYCLE);
        match cycle {
            Some(ICH8_HSFC::FCYCLE::Value::Read) => {
                if !nor.ignores(0x03) {
                    nor.read_raw(addr, &mut buf[..count]);
                }
                for (i, &b) in buf[..count].iter().enumerate() {
                    self.fdata.write(i as u64, Width::B1, u64::from(b));
                }
            }
            Some(ICH8_HSFC::FCYCLE::Value::Write) => {
                for (i, slot) in buf[..count].iter_mut().enumerate() {
                    *slot = self.fdata.read(i as u64, Width::B1) as u8;
                }
                if self.flash.nor().enable_write(0x02) {
                    self.flash.nor().start_program(addr, &buf[..count]);
                }
            }
            Some(ICH8_HSFC::FCYCLE::Value::Erase) if nor.enable_write(0x20) => {
                match self.hsfs.read(ICH8_HSFS::BERASE) {
                    // No chip in this model has blocks of 256 bytes or 8 KiB.
                    0 => nor.erase_raw(addr, 256),
                    2 => nor.erase_raw(addr, 8 * 1024),
                    1 => _ = nor.start_erase(addr, Erase::Sector4K),
                    _ => _ = nor.start_erase(addr, Erase::Block64K),
                }
            }
            Some(ICH8_HSFC::FCYCLE::Value::Erase) => {}
            None => {}
        }
        self.hsfc.modify(ICH8_HSFC::FGO::CLEAR);
        if let Some(ICH8_HSFC::FCYCLE::Value::Write | ICH8_HSFC::FCYCLE::Value::Erase) = cycle {
            self.hsfs.modify(ICH8_HSFS::SCIP::SET);
            self.finish_cycle();
        } else {
            self.hsfs.modify(ICH8_HSFS::FDONE::SET);
        }
    }

    fn ssfc_written(&mut self, _old: u32) {
        self.finish_cycle();
        let raw = self.ssfs_ssfc.get();
        let ssfc = raw >> 8;
        // SSFC bit 1 (bit 9 of ssfs_ssfc) is SCGO, matching ICH7 SPIC.
        if ssfc & (1 << 1) == 0 {
            return;
        }
        if raw & SSFS_SCIP != 0 {
            self.ssfs_ssfc.set(raw & !(1 << 9));
            return;
        }
        let acs = ssfc & (1 << 2) != 0;
        let spop = ssfc & (1 << 3) != 0;
        let cop = ((ssfc >> 4) & 7) as usize;
        let dbc = ((ssfc >> 8) & 0x3f) as usize;
        let ds = ssfc & (1 << 14) != 0;

        let opcode = self.opmenu[cop].get();
        let optype = (self.optype.get() >> (2 * cop)) & 3;
        let is_write = optype & 1 != 0;
        let count = if ds { dbc + 1 } else { 0 };
        let addr = self.faddr.get() & 0x01ff_ffff;

        if acs {
            let prefix = if spop {
                (self.preop.get() >> 8) as u8
            } else {
                self.preop.get() as u8
            };
            self.flash.execute(prefix, 0, &[], &mut []);
        }

        let mut buf = [0u8; 64];
        if is_write {
            for (i, slot) in buf[..count].iter_mut().enumerate() {
                *slot = self.fdata.read(i as u64, Width::B1) as u8;
            }
            self.flash.execute(opcode, addr, &buf[..count], &mut []);
        } else {
            self.flash.execute(opcode, addr, &[], &mut buf[..count]);
            for (i, &b) in buf[..count].iter().enumerate() {
                self.fdata.write(i as u64, Width::B1, u64::from(b));
            }
        }

        // Clear SCGO (bit 9).
        let state = if acs && self.flash.nor().busy() {
            SSFS_SCIP
        } else {
            SSFS_FDONE
        };
        self.ssfs_ssfc.set(raw & !(1 << 9) | state);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ich7_spi_reads_jedec_id_and_programs_erases_flash() {
        let flash = SpiFlash::new(vec![0xff; 0x2000], [0xc2, 0x20, 0x15]);
        let mut spi = Ich7Spi::new(flash.clone());

        // Program menu: 0=RDID(0x9f), 1=READ(0x03), 2=PP(0x02), 3=SE4K(0x20).
        spi.write(
            0x58,
            Width::B4,
            u64::from(u32::from_le_bytes([0x9f, 0x03, 0x02, 0x20])),
        );
        spi.write(0x56, Width::B2, 0b11_11_10_00); // 0=R, 1=R+A, 2=W+A, 3=W+A
        spi.write(0x54, Width::B2, 0x5006); // prefix 0=WREN, 1=EWSR
        const ATOMIC: u64 = 1 << 2;
        const SECOND_PREFIX: u64 = 1 << 3;

        // RDID (3 bytes, cop=0, ds=1, dbc=2, scgo=1)
        spi.write(0x02, Width::B2, (1 << 14) | (2 << 8) | (1 << 1));
        assert_eq!(spi.read(0x00, Width::B2) & 0x04, 0x04); // CDS
        assert_eq!(spi.read(0x08, Width::B4) & 0xff_ffff, 0x15_20c2);

        // Program 4 bytes at offset 0x100
        spi.write(0x00, Width::B2, 0x04); // W1C CDS
        spi.write(0x04, Width::B4, 0x100);
        spi.write(0x08, Width::B4, 0xdead_beef);
        let program = (1 << 14) | (3 << 8) | (2 << 4) | (1 << 1);
        let mut mmio = flash.clone();
        for without_wren in [program, program | ATOMIC | SECOND_PREFIX] {
            spi.write(0x02, Width::B2, without_wren);
            assert_eq!(mmio.read(0x100, Width::B4), 0xffff_ffff);
            let addr = 0x100;
            let ignored = SpiViolation::WriteWithoutWren { opcode: 2, addr };
            assert_eq!(flash.nor().take_violations(), [ignored]);
        }
        spi.write(0x02, Width::B2, program | ATOMIC);

        // Verify coherent with memory-mapped BIOS read
        assert_eq!(mmio.read(0x100, Width::B4), 0xdead_beef);

        // Erase 4K sector at 0x0 and verify it returns to 0xffff_ffff
        spi.write(0x04, Width::B4, 0x100);
        spi.write(0x02, Width::B2, (3 << 4) | ATOMIC | (1 << 1));
        assert_eq!(mmio.read(0x100, Width::B4), 0xffff_ffff);
        assert_eq!(flash.nor().take_violations(), []);

        // An atomic cycle lasts until the chip is done, others do not.
        let clock = femu_bus::Clock::new();
        flash.nor().set_clock(clock.clone());
        spi.write(0x00, Width::B2, 0x04);
        spi.write(0x02, Width::B2, (3 << 4) | ATOMIC | (1 << 1));
        assert_eq!(spi.read(0x00, Width::B2) & 0x05, 0x01, "SCIP");
        clock.advance(Erase::Sector4K.duration_ns());
        assert_eq!(spi.read(0x00, Width::B2) & 0x05, 0x04, "CDS");
        spi.write(0x02, Width::B2, (1 << 14) | (2 << 8) | (1 << 1));
        assert_eq!(spi.read(0x08, Width::B4) & 0xff_ffff, 0x15_20c2);
        assert_eq!(flash.nor().take_violations(), []);

        // Lock freezes OPMENU
        spi.write(0x00, Width::B2, 0x8000);
        spi.write(0x58, Width::B1, 0xaa);
        assert_eq!(spi.read(0x58, Width::B1), 0x9f);
    }

    #[test]
    fn ich8_hardware_sequencing_waits_and_does_not_disturb_a_busy_chip() {
        let clock = femu_bus::Clock::new();
        let flash = SpiFlash::new(vec![0xff; 0x4000], [0xc2, 0x20, 0x16]);
        flash.nor().set_clock(clock.clone());
        let mut spi = Ich8Spi::new(flash.clone());
        const SCIP: u64 = 1 << 5;
        const FDONE: u64 = 1;
        const PROGRAM: u64 = 2 << 1 | 1;
        spi.write(0x08, Width::B4, 0x1000);
        spi.write(0x10, Width::B1, 0x5a);
        spi.write(0x06, Width::B2, PROGRAM);
        assert_eq!(spi.read(0x04, Width::B2) & (SCIP | FDONE), SCIP);
        clock.advance(femu_spi::PAGE_PROGRAM_NS);
        assert_eq!(spi.read(0x04, Width::B2) & (SCIP | FDONE), FDONE);
        assert_eq!(flash.nor().snapshot(0x1000, 1), [0x5a]);
        assert_eq!(flash.nor().take_violations(), []);

        // Software sequencing left the chip busy.
        flash.nor().set_wel(true);
        flash.nor().start_erase(0x2000, Erase::Sector4K);
        spi.write(0x08, Width::B4, 0x3000);
        spi.write(0x06, Width::B2, PROGRAM);
        assert_eq!(flash.nor().snapshot(0x3000, 1), [0xff]);
        assert!(!flash.nor().wel());
        let busy = SpiViolation::CommandWhileBusy { opcode: 2 };
        assert_eq!(flash.nor().take_violations(), [busy]);
    }
}
