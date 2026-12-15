//! ATA IDENTIFY DEVICE and IDENTIFY PACKET DEVICE.

use tock_registers::register_bitfields;
use zerocopy::little_endian::{U16, U32, U64};
use zerocopy::{FromBytes, Immutable, IntoBytes, KnownLayout, Unaligned};

use crate::response;

register_bitfields![u16,
    Capabilities [
        DMA OFFSET(8) NUMBITS(1) [],
        LBA OFFSET(9) NUMBITS(1) [],
        IORDY OFFSET(11) NUMBITS(1) []
    ],
    Valid [
        CHS OFFSET(0) NUMBITS(1) [],
        PIO OFFSET(1) NUMBITS(1) [],
        UDMA OFFSET(2) NUMBITS(1) []
    ],
    SectorSize [LOGICAL_OVER_256_WORDS OFFSET(12) NUMBITS(1) []],
    Commands [
        LBA48 OFFSET(10) NUMBITS(1) [],
        FLUSH_CACHE OFFSET(12) NUMBITS(1) [],
        FLUSH_CACHE_EXT OFFSET(13) NUMBITS(1) []
    ]
];

/// ATA strings put the first character in the high byte of each little-endian word.
fn write_text(words: &mut [U16], text: &str) {
    let mut bytes = text.bytes();
    for word in words {
        let high = bytes.next().unwrap_or(b' ');
        let low = bytes.next().unwrap_or(b' ');
        *word = U16::from_bytes([low, high]);
    }
}

/// Word numbers follow the ACS IDENTIFY DEVICE data table.
#[derive(FromBytes, IntoBytes, Immutable, KnownLayout, Unaligned)]
#[repr(C)]
struct Identify {
    configuration: U16,
    cylinders: U16,
    _word2: U16,
    heads: U16,
    _words4_5: [U16; 2],
    sectors_per_track: U16,
    _words7_9: [U16; 3],
    serial: [U16; 10],
    _words20_22: [U16; 3],
    firmware: [U16; 4],
    model: [U16; 20],
    max_multiple: U16,
    io32: U16,
    capabilities: U16,
    _word50: U16,
    pio_timing: U16,
    _word52: U16,
    valid_fields: U16,
    current_cylinders: U16,
    current_heads: U16,
    current_sectors_per_track: U16,
    chs_capacity: U32,
    multiple_setting: U16,
    lba28_sectors: U32,
    _word62: U16,
    multiword_dma: U16,
    pio_modes: U16,
    _words65_66: [U16; 2],
    pio_cycle_ns: U16,
    pio_iordy_cycle_ns: U16,
    _words69_75: [U16; 7],
    sata_capabilities: U16,
    _words77_79: [U16; 3],
    major_versions: U16,
    _words81_82: [U16; 2],
    commands_supported: U16,
    commands_supported_ext: U16,
    _word85: U16,
    commands_enabled: U16,
    commands_default: U16,
    udma_supported: u8,
    udma_selected: u8,
    _words89_99: [U16; 11],
    lba48_sectors: U64,
    _words104_105: [U16; 2],
    sector_size_info: U16,
    _words107_116: [U16; 10],
    logical_sector_words: U32,
    _words119_254: [U16; 136],
    signature: u8,
    checksum: u8,
}

const _: () = {
    assert!(size_of::<Identify>() == 512);
    assert!(std::mem::offset_of!(Identify, commands_supported) == 83 * 2);
    assert!(std::mem::offset_of!(Identify, lba48_sectors) == 100 * 2);
};

// A valid ATA command set word has bit 14 set and bit 15 clear.
const WORD_VALID: u16 = 0x4000;

impl Identify {
    fn identity(&mut self, serial: &str, model: &str) {
        write_text(&mut self.serial, serial);
        write_text(&mut self.firmware, "1.0");
        write_text(&mut self.model, model);
    }

    fn disk(&mut self, sectors: u64, commands: u16) {
        self.configuration.set(0x0040); // Fixed disk
        self.pio_modes.set(3); // PIO modes 3 and 4
        self.lba28_sectors.set(sectors.min(0x0fff_ffff) as u32);
        self.commands_supported.set(WORD_VALID | commands);
        self.commands_enabled.set(commands);
        if Commands::LBA48.is_set(commands) {
            self.lba48_sectors.set(sectors);
        }
    }
}

pub fn sata(model: &str, sectors: u64, lba48: bool, sector_size: u32, udma: Option<u8>) -> Vec<u8> {
    response(|id: &mut Identify| {
        id.identity("FEMUSATA0001", model);
        let mut commands = Commands::FLUSH_CACHE::SET;
        if lba48 {
            commands += Commands::LBA48::SET + Commands::FLUSH_CACHE_EXT::SET;
        }
        id.disk(sectors, commands.into());
        id.capabilities
            .set((Capabilities::DMA::SET + Capabilities::LBA::SET).into());
        id.valid_fields
            .set((Valid::PIO::SET + Valid::UDMA::SET).into());
        id.multiword_dma.set(7);
        id.sata_capabilities.set(6); // Gen1 and Gen2, no NCQ
        id.udma_supported = 0x7f;
        id.udma_selected = udma.map_or(0, |mode| 1 << mode);
        id.major_versions.set(0x01fe);
        if sector_size > 512 {
            id.sector_size_info
                .set(WORD_VALID | SectorSize::LOGICAL_OVER_256_WORDS::SET.value);
            id.logical_sector_words.set(sector_size / 2);
        }
    })
}

pub fn atapi(model: &str) -> Vec<u8> {
    response(|id: &mut Identify| {
        id.identity("FEMUATAPI001", model);
        id.configuration.set(0x8580); // Removable CD-ROM, 12-byte packets
        id.capabilities.set(Capabilities::DMA::SET.into());
    })
}

pub fn ide(
    model: &str,
    sectors: u64,
    cylinders: u16,
    heads: u16,
    sectors_per_track: u16,
) -> Vec<u8> {
    response(|id: &mut Identify| {
        id.identity("FEMU0000000000000001", model);
        id.disk(sectors, Commands::LBA48::SET.into());
        id.cylinders.set(cylinders);
        id.heads.set(heads);
        id.sectors_per_track.set(sectors_per_track);
        id.current_cylinders = id.cylinders;
        id.current_heads = id.heads;
        id.current_sectors_per_track = id.sectors_per_track;
        let chs = u32::from(cylinders) * u32::from(heads) * u32::from(sectors_per_track);
        id.chs_capacity.set(chs.min(id.lba28_sectors.get()));
        id.max_multiple.set(0x8001); // One sector per DRQ
        id.multiple_setting.set(0x0101);
        id.io32.set(1);
        id.capabilities
            .set((Capabilities::IORDY::SET + Capabilities::LBA::SET).into());
        id.pio_timing.set(0x0200);
        id.valid_fields
            .set((Valid::CHS::SET + Valid::PIO::SET).into());
        id.pio_cycle_ns.set(120);
        id.pio_iordy_cycle_ns.set(120);
        id.major_versions.set(0x007e); // ATA-1 through ATA-6
        id.commands_supported_ext.set(WORD_VALID);
        id.commands_default.set(WORD_VALID);
        id.signature = 0xa5;
        id.checksum = id.as_bytes().iter().copied().fold(0u8, u8::wrapping_sub);
    })
}
