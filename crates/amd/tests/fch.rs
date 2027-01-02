//! What the FCH of every chipset has in common, as firmware sees it.

use femu_amd::am4::{Am4, Am4Config};
use femu_amd::am4_topology::Am4Topology;
use femu_amd::dram::Dram;
use femu_amd::fabric::CoreCount;
use femu_amd::phoenix::{Phoenix, PhoenixConfig};
use femu_amd::psp_boot::{Am4Cpu, PspBootImage, PspBootSlot, Sp3Gen};
use femu_amd::smn::AmdSoc;
use femu_amd::sp3::{Sp3, Sp3Config};
use femu_amd::venice::{Venice, VeniceConfig};
use femu_amd::zeppelin::{Zeppelin, ZeppelinConfig};
use femu_bus::{Clock, Width};
use femu_pc::{Access, Chipset};

const PMIO: u64 = 0xfed8_0300;

fn boot() -> PspBootImage {
    PspBootImage {
        reset_image: Vec::new(),
        reset_dst: 0x0100_0000,
        reset_cs_base: 0x0100_0000,
        bl2_ram_addr: 0x0100_1000,
        bl2_bytes: Vec::new(),
        apob_dst: None,
        boot_slot: PspBootSlot::Single,
        bios_dir_off: 0,
        rom_page: 0,
        efs_off: 0,
        efs_gen_word: 0,
        flash_window_base: 0,
        active_slot_range: None,
        dram: Dram::default(),
    }
}

fn read_mmio(chipset: &mut impl Chipset, index: u8) -> u8 {
    let hit = chipset.memory(PMIO + u64::from(index), Access::default());
    let hit = hit.expect("PMIO in the ACPI MMIO block");
    hit.device.read(hit.offset, Width::B1) as u8
}

fn write_port(chipset: &mut impl Chipset, port: u16, value: u8) {
    let hit = chipset.port(port, Width::B1).expect("a PMIO port");
    hit.device.write(hit.offset, Width::B1, value.into());
}

fn read_pmio(chipset: &mut impl Chipset, index: u8) -> u8 {
    write_port(chipset, 0xcd6, index);
    let hit = chipset.port(0xcd7, Width::B1).expect("the PMIO data port");
    hit.device.read(hit.offset, Width::B1) as u8
}

/// Firmware of one stage uses the ports and that of the next the MMIO window.
fn pmio_has_one_set_of_registers(name: &str, mut chipset: impl Chipset) {
    for index in 0..=u8::MAX {
        let (port, mmio) = (
            read_pmio(&mut chipset, index),
            read_mmio(&mut chipset, index),
        );
        assert_eq!(port, mmio, "{name}: PMx{index:02X} out of reset");
    }
    // AcpiGpe0Blk
    write_port(&mut chipset, 0xcd6, 0x68);
    write_port(&mut chipset, 0xcd7, 0x40);
    assert_eq!(read_mmio(&mut chipset, 0x68), 0x40, "{name}");
    let hit = chipset.memory(PMIO + 0x69, Access::default()).unwrap();
    hit.device.write(hit.offset, Width::B1, 0x04);
    assert_eq!(read_pmio(&mut chipset, 0x69), 0x04, "{name}");
}

#[test]
fn the_pmio_ports_and_their_mmio_window_are_the_same_registers() {
    let flash = || vec![0xff; 0x10_0000];
    let console = || Box::new(std::io::sink());
    for soc in [AmdSoc::Phoenix, AmdSoc::Siena, AmdSoc::Genoa, AmdSoc::Turin] {
        let config = PhoenixConfig {
            soc,
            ..PhoenixConfig::default()
        };
        let chipset = Phoenix::with_config(flash(), boot(), Clock::new(), console(), config);
        pmio_has_one_set_of_registers(soc.name(), chipset);
    }
    let config = Sp3Config::s8030(Sp3Gen::Rome, CoreCount::ONE);
    let chipset = Sp3::new(flash(), boot(), Clock::new(), console(), config);
    pmio_has_one_set_of_registers("SP3", chipset);
    let config = VeniceConfig::default();
    let chipset = Venice::new(flash(), boot(), Clock::new(), console(), config);
    pmio_has_one_set_of_registers("Venice", chipset);
    let config = ZeppelinConfig::default();
    let chipset = Zeppelin::with_config(flash(), boot(), Clock::new(), console(), config);
    pmio_has_one_set_of_registers("Zeppelin", chipset);
    let config = Am4Config::new(Am4Topology::new(Am4Cpu::Vermeer, 4, false).unwrap());
    let chipset = Am4::new(flash(), boot(), Clock::new(), console(), config);
    pmio_has_one_set_of_registers("AM4", chipset);
}

/// Firmware that moves a block through the ports finds it at its new address.
#[test]
fn phoenix_decodes_the_pm_timer_where_the_pmio_ports_put_it() {
    let clock = Clock::new();
    let flash = vec![0xff; 0x1000];
    let mut phoenix = Phoenix::new(flash, boot(), clock, Box::new(std::io::sink()));
    for (index, value) in [(0x64, 0x08), (0x65, 0x04)] {
        write_port(&mut phoenix, 0xcd6, index);
        write_port(&mut phoenix, 0xcd7, value);
    }
    let hit = phoenix.port(0x408, Width::B4).map(|hit| hit.label);
    assert_eq!(hit.as_deref(), Some("pm_tmr"));
    assert!(phoenix.port(0x808, Width::B4).is_none());
}
