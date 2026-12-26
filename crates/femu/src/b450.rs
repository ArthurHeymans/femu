//! AMD AM4 desktop boards with a Promontory B450 chipset: ASRock B450 Pro4 and
//! MSI MS-7B90 (B450M-S01, sold at retail as B450M BAZOOKA PLUS).

use std::error::Error;
use std::io::Write;
use std::ops::Range;

use femu_amd::am4::{Am4, Am4Config, Am4Memory, am4_cpu};
use femu_amd::am4_topology::Am4Topology;
use femu_amd::promontory::Promontory;
use femu_amd::psp_boot::{self, Am4Cpu};
use femu_aspeed::host::AstVga;
use femu_bus::Clock;
use femu_pc::Trace;
use femu_pc::superio::{NuvotonHwm, SuperIo};

use crate::cli::{Options, TpmKind};
use crate::runner;
use crate::summary::{print_nvme, print_spi100, print_violations};

/// The motherboard around the AM4 socket.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum B450Board {
    /// ASRock B450 Pro4.
    AsrockPro4,
    /// MSI MS-7B90 1.0.
    MsiMs7b90,
}

/// The Nuvoton Super I/O a board has on LPC.
struct BoardSuperIo {
    name: &'static str,
    /// Configuration index port, selected by the board's strap.
    config_port: u64,
    chip_id: u8,
    revision: u8,
    /// Hardware monitor I/O base the vendor firmware programs.
    hwm_base: u64,
}

impl B450Board {
    /// PCI subsystem vendor ID the board's firmware gives the chipset.
    const fn subsystem_vendor(self) -> u16 {
        match self {
            Self::AsrockPro4 => 0x1849,
            Self::MsiMs7b90 => 0x1462,
        }
    }

    /// Levels of the Promontory GPIOs the board straps or pulls.
    const fn chipset_gpio_levels(self) -> u32 {
        match self {
            Self::AsrockPro4 => 0,
            // Board ID on pins 7:5. `FchPromontoryGpioPei` of the MSI BIOS halts
            // unless it reads 110b; the levels of the other pins are not known.
            Self::MsiMs7b90 => 0b110 << 5,
        }
    }

    /// FCH GPIOs the board holds low. Undriven inputs read high.
    const fn fch_gpios_low(self) -> &'static [u16] {
        match self {
            Self::AsrockPro4 => &[],
            // USB over-current inputs, active high. The MSI BIOS powers the board
            // off 15 seconds after it finds one of them high.
            // Matisse and Vermeer reach the last two through the remote GPIO block at
            // fed81200, which is not modelled and reads low.
            Self::MsiMs7b90 => &[16, 17, 18, 24],
        }
    }

    const fn super_io(self) -> BoardSuperIo {
        match self {
            Self::AsrockPro4 => BoardSuperIo {
                name: "nct6791d",
                config_port: 0x2e,
                chip_id: 0xc8,
                revision: 0x03,
                hwm_base: 0x290,
            },
            Self::MsiMs7b90 => BoardSuperIo {
                name: "nct6797d",
                config_port: 0x4e,
                chip_id: 0xd4,
                revision: 0x51,
                hwm_base: 0xa20,
            },
        }
    }
}

/// More than the APOB takes.
const APOB_ROOM: u64 = 0x1_0000;

pub struct B450Options {
    pub board: B450Board,
    pub topology: Am4Topology,
    pub memory: Am4Memory,
    /// Fit a display card in the x16 slot.
    pub vga: bool,
    /// The PSP has a firmware TPM.
    pub ftpm: bool,
    pub spi_locked: bool,
    pub spi_protected_ranges: Vec<(String, Range<u32>)>,
}

/// Builds a 256-byte JEDEC DDR4 UDIMM SPD image (8 GiB 1Rx8 DDR4-3200) with a
/// valid CRC-16 over bytes `0..126` for SMBus0 DIMM0 (`0x50`).
fn ddr4_spd_256() -> Vec<u8> {
    let mut spd = vec![0u8; 256];
    spd[0] = 0x23; // 384 bytes used, 512 bytes total
    spd[1] = 0x11; // SPD revision 1.1
    spd[2] = 0x0c; // DDR4 SDRAM
    spd[3] = 0x02; // UDIMM
    spd[4] = 0x85; // 8 Gb die, 4 bank groups, 4 banks/group
    spd[5] = 0x21; // 16 row bits, 10 col bits
    spd[6] = 0x00; // monolithic
    spd[11] = 0x03; // 1.2V operable/endurant
    spd[12] = 0x01; // 1 rank, x8 device width
    spd[13] = 0x03; // 64-bit primary bus, no ECC
    spd[17] = 0x00; // MTB = 125 ps, FTB = 1 ps
    spd[18] = 0x05; // tCKAVGmin = 0.625 ns (DDR4-3200)
    spd[19] = 0x0d; // tCKAVGmax = 1.6 ns
    // CRC-16 (poly 0x1021, init 0) over bytes 0..126 stored little-endian at 126..128.
    let mut crc = 0u16;
    for &b in &spd[..126] {
        crc ^= u16::from(b) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    spd[126] = (crc & 0xff) as u8;
    spd[127] = (crc >> 8) as u8;
    spd
}

pub fn chipset(
    flash: Vec<u8>,
    clock: Clock,
    console: Box<dyn Write>,
    opts: &B450Options,
) -> Result<Am4, Box<dyn Error>> {
    let boot = psp_boot::load_am4_boot_image(&flash, opts.topology.cpu())?;
    eprintln!(
        "b450 ({:?}): EFS@{:#x} loaded 0x62 ({:#x} bytes) at {:#010x}, CS.base={:#010x}, $BL2 at {:#010x} (flash {:#x}), APOB at {:?}, {:?}",
        opts.topology.cpu(),
        boot.efs_off,
        boot.reset_image.len(),
        boot.reset_dst,
        boot.reset_cs_base,
        boot.bl2_ram_addr,
        boot.bios_dir_off,
        boot.apob_dst.map(|a| format!("{a:#010x}")),
        opts.topology,
    );

    let loaded = [
        boot.reset_dst + boot.reset_image.len() as u64,
        boot.bl2_ram_addr + boot.bl2_bytes.len() as u64,
        boot.apob_dst.unwrap_or(0) + APOB_ROOM,
    ];
    if loaded.iter().any(|&end| end > opts.memory.tom()) {
        return Err("--dram: too little below 4 GiB for what the PSP loads there".into());
    }

    let mut cfg = Am4Config::new(opts.topology);
    cfg.memory = opts.memory;
    cfg.spi.write_protected = opts.spi_locked;
    cfg.spi.protected_ranges = opts.spi_protected_ranges.clone();
    let mut am4 = Am4::new(flash, boot, clock.clone(), console, cfg);

    let sio = opts.board.super_io();
    am4.io.map(
        sio.config_port,
        SuperIo::LEN,
        sio.name,
        SuperIo::new(sio.chip_id, sio.revision),
    )?;
    am4.io.map(
        sio.hwm_base,
        NuvotonHwm::LEN,
        format!("{}-hwm", sio.name),
        NuvotonHwm::default(),
    )?;

    for &pin in opts.board.fch_gpios_low() {
        am4.gpio.set_line(pin, true);
    }

    // Discrete Promontory B450 chipset behind sb_link.
    am4.attach_promontory(Promontory::new(
        clock,
        opts.board.subsystem_vendor(),
        opts.board.chipset_gpio_levels(),
    ));

    // Populated DDR4-3200 UDIMM SPD on SMBus0 (0x50).
    am4.smbus0
        .bus
        .attach(0x50, femu_smbus::Eeprom::new(ddr4_spd_256()));

    if opts.ftpm {
        am4.attach_ftpm();
    }
    if opts.vga {
        am4.attach_vga(AstVga::ast2600());
    }

    Ok(am4)
}

pub fn run(
    options: &Options,
    flash: Vec<u8>,
    trace: Trace,
    board: B450Board,
    cpu: Am4Cpu,
) -> Result<(), Box<dyn Error>> {
    let topology = options.am4_topology(cpu).expect("validated by cli");
    let memory = options.am4_memory.unwrap_or_default();
    let opts = B450Options {
        board,
        topology,
        memory,
        vga: options.vga,
        ftpm: options.tpm == Some(TpmKind::Ftpm),
        spi_locked: options.spi_lock,
        spi_protected_ranges: options.spi_protect.clone(),
    };
    runner::rebooting(
        options,
        flash,
        trace,
        |current_flash, clock| {
            let mut chipset = chipset(
                current_flash,
                clock.clone(),
                options.console.writer(),
                &opts,
            )?;
            chipset.host_bridge.faults = options.faults.clone();
            Ok((chipset, am4_cpu(topology, memory)))
        },
        |machine| {
            let cs = &mut machine.system.chipset;
            print_spi100("b450 ", &cs.spi, false);
            if let Some(pt) = &cs.promontory {
                eprintln!(
                    "b450 promontory: fw_loaded={} uploaded_dwords={}",
                    pt.xhci.fw_loaded(),
                    pt.xhci.uploaded_dwords(),
                );
            }
            if let Some(ref nvme) = cs.nvme {
                print_nvme(
                    "b450 ",
                    nvme.reads,
                    nvme.writes,
                    nvme.dma_violations().len(),
                    None,
                );
            }
            print_violations("b450 gpio violation", cs.gpio.take_violations());
        },
    )
}
