//! ASRock B450 Pro4: AMD AM4 desktop platform (Summit/Pinnacle, Raven/Picasso,
//! Matisse, Renoir, Vermeer, Cezanne) + Promontory B450 + NCT6791D Super I/O.

use std::error::Error;
use std::io::Write;
use std::ops::Range;

use femu_amd::am4::{Am4, Am4Config, am4_cpu};
use femu_amd::am4_topology::Am4Topology;
use femu_amd::promontory::Promontory;
use femu_amd::psp_boot::{self, Am4Cpu};
use femu_bus::Clock;
use femu_pc::Trace;
use femu_pc::superio::{Nct6791dHwm, SuperIo};

use crate::cli::Options;
use crate::runner;
use crate::summary::{print_nvme, print_spi100, print_violations};

/// ASRock PCI subsystem vendor ID.
const ASROCK_SUBSYS_VENDOR: u16 = 0x1849;

pub struct B450Options {
    pub topology: Am4Topology,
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

    let mut cfg = Am4Config::new(opts.topology);
    cfg.spi.write_protected = opts.spi_locked;
    cfg.spi.protected_ranges = opts.spi_protected_ranges.clone();
    let mut am4 = Am4::new(flash, boot, clock.clone(), console, cfg);

    // NCT6791D Super I/O (chip ID 0xc8, rev 0x03) + banked HWM on LPC.
    am4.io
        .map(0x2e, SuperIo::LEN, "nct6791d", SuperIo::new(0xc8, 0x03))?;
    am4.io.map(
        0x290,
        Nct6791dHwm::LEN,
        "nct6791d-hwm",
        Nct6791dHwm::default(),
    )?;

    // Discrete Promontory B450 chipset behind sb_link.
    am4.attach_promontory(Promontory::new(clock, ASROCK_SUBSYS_VENDOR));

    // Populated DDR4-3200 UDIMM SPD on SMBus0 (0x50).
    am4.smbus0
        .bus
        .attach(0x50, femu_smbus::Eeprom::new(ddr4_spd_256()));

    Ok(am4)
}

pub fn run(
    options: &Options,
    flash: Vec<u8>,
    trace: Trace,
    cpu: Am4Cpu,
) -> Result<(), Box<dyn Error>> {
    let topology = Am4Topology::new(cpu, options.cores, options.smt)
        .ok_or("--cores: both CCDs need the same number of cores")?;
    let opts = B450Options {
        topology,
        spi_locked: options.spi_lock,
        spi_protected_ranges: options.spi_protect.clone(),
    };
    runner::rebooting(
        options,
        flash,
        trace,
        |current_flash, clock| {
            let chipset = chipset(
                current_flash,
                clock.clone(),
                options.console.writer(),
                &opts,
            )?;
            Ok((chipset, am4_cpu(topology)))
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
