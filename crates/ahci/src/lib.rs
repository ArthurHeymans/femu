//! Strict AHCI 1.3.1 host controller, SATA disk, and SATAPI optical drive
//! plugging directly into [`femu_pci::PciFabric`].

#![forbid(unsafe_code)]

pub mod controller;
pub mod device;
pub mod violation;
mod wire;

pub use controller::{AHCI_MMIO_LEN, AhciConfig, AhciController};
pub use device::{AhciDevice, AtapiDrive, DriveFaults, LinkProfile, SataDisk};
pub use femu_storage::medium::Medium;
pub use violation::AhciViolation;

#[cfg(test)]
mod tests {
    use femu_bus::{Clock, Device, DmaPort, DmaViolation, Ram, Width};
    use femu_pci::{
        Bdf, CMD_BUS_MASTER, CMD_MEM_ENABLE, EndpointViolation, PciEndpoint, PciFabric,
    };

    use super::*;
    use crate::device::{ATA_CMD_READ_DMA_EXT, ATA_CMD_WRITE_DMA_EXT};

    fn write_cmd_header(ram: &mut Ram, clb: u64, slot: u8, write: bool, prdtl: u16, ctba: u64) {
        let addr = clb + u64::from(slot) * 32;
        let dw0 = 5u32 | (u32::from(prdtl) << 16) | if write { 1 << 6 } else { 0 };
        ram.write(addr, Width::B4, u64::from(dw0));
        ram.write(addr + 4, Width::B4, 0);
        ram.write(addr + 8, Width::B4, ctba & 0xffff_ffff);
        ram.write(addr + 12, Width::B4, ctba >> 32);
    }

    fn write_prdt(ram: &mut Ram, ctba: u64, idx: u64, dba: u64, byte_count: u32) {
        let addr = ctba + 0x80 + idx * 16;
        ram.write(addr, Width::B4, dba & 0xffff_ffff);
        ram.write(addr + 4, Width::B4, dba >> 32);
        ram.write(addr + 8, Width::B4, 0);
        ram.write(
            addr + 12,
            Width::B4,
            u64::from((byte_count - 1) | (1 << 31)),
        );
    }

    fn setup_port(ctrl: &mut AhciController, port: u64, clb: u64, fb: u64) {
        let base = 0x100 + port * 0x80;
        ctrl.write(base, Width::B4, clb & 0xffff_ffff);
        ctrl.write(base + 4, Width::B4, clb >> 32);
        ctrl.write(base + 8, Width::B4, fb & 0xffff_ffff);
        ctrl.write(base + 12, Width::B4, fb >> 32);
        let cmd = ctrl.read(base + 0x18, Width::B4);
        ctrl.write(base + 0x18, Width::B4, cmd | (1 << 4)); // FRE
        let cmd = ctrl.read(base + 0x18, Width::B4);
        ctrl.write(base + 0x18, Width::B4, cmd | 1); // ST
    }

    #[test]
    fn ich7m_map_pcs_and_intx_gate_disk_access() {
        use femu_pci::{CMD_INTX_DISABLE, PciEndpoint};
        let irq = femu_bus::Line::new();
        let mut hba = AhciController::ich7m(Clock::new(), irq.clone());
        hba.attach(0, AhciDevice::Sata(SataDisk::new("DISK", vec![0; 4096])));
        let bdf = Bdf::new(0, 31, 2);
        let cmd = CMD_MEM_ENABLE | CMD_BUS_MASTER;
        hba.pci.write(4, Width::B2, cmd.into());
        hba.pci.write(0x24, Width::B4, 0xf0000800);
        assert_eq!(hba.pci.read(2, Width::B2), 0x27c4);
        assert!(hba.mmio_windows().is_empty());
        hba.pci.write(0x90, Width::B1, 0x40);
        assert_eq!(hba.pci.read(2, Width::B2), 0x27c5);
        assert_eq!(hba.pci.read(8, Width::B4) >> 8, 0x010601);
        assert_eq!(hba.mmio_windows(), [(5, 0xf0000800, 1024)]);
        hba.write(0xc, Width::B4, 1);
        assert_eq!(hba.read(0xc, Width::B4), 1);
        hba.pci.write(0x92, Width::B1, 5);
        assert_eq!(hba.pci.read(0x92, Width::B1), 0x15);
        hba.write(4, Width::B4, 1 << 31);
        setup_port(&mut hba, 0, 0x1000, 0x2000);
        hba.write(0x114, Width::B4, 1);
        let mut ram = Ram::new(65536);
        write_cmd_header(&mut ram, 0x1000, 0, false, 1, 0x3000);
        ram.write(
            0x3000,
            Width::B4,
            0x008027 | (u64::from(ATA_CMD_READ_DMA_EXT) << 16),
        );
        ram.write(0x300c, Width::B4, 1);
        write_prdt(&mut ram, 0x3000, 0, 0x4000, 512);
        let mut fabric = PciFabric::with_clock(0, Clock::new());
        fabric.add_endpoint(bdf, Box::new(hba));
        let hba = fabric.endpoint_mut(bdf).unwrap();
        hba.config_mut()
            .write(4, Width::B2, (cmd | CMD_INTX_DISABLE).into());
        hba.bar_device().unwrap().write(0x138, Width::B4, 1);
        fabric.tick_all(&mut ram);
        let hba = fabric.endpoint_mut(bdf).unwrap();
        assert_eq!(hba.bar_device().unwrap().read(8, Width::B4), 1);
        hba.bar_device().unwrap().write(4, Width::B4, 1 << 31 | 2);
        assert!(!irq.level());
        hba.config_mut().write(4, Width::B2, cmd.into());
        fabric.tick_all(&mut ram);
        assert!(irq.level());
        let regs = fabric.endpoint_mut(bdf).unwrap().bar_device().unwrap();
        regs.write(0x110, Width::B4, 1);
        regs.write(8, Width::B4, 1);
        assert!(!irq.level());
    }

    /// Two commands, and a processor that touches their memory too early.
    #[test]
    fn check_dma_reports_accesses_to_the_memory_of_running_commands() {
        const LATENCY: u64 = 50_000;
        const HEADERS: u64 = 0x1000;
        const TABLES: [u64; 2] = [0x3000, 0x3200];
        const BUFFERS: [u64; 2] = [0x4000, 0x5000];
        let clock = Clock::new();
        let mut cfg = AhciConfig::intel_ich9(1);
        cfg.intel_pcs_quirk = false;
        cfg.stop_delay_ns = 1_000;
        let mut hba = AhciController::new(cfg, clock.clone());
        hba.attach(0, AhciDevice::Sata(SataDisk::new("DISK", vec![7; 4096])));
        let loans = hba.check_dma(LATENCY);
        let mut ram = Ram::new(65536);
        hba.write(4, Width::B4, 1 << 31);
        hba.process(&mut DmaPort::new(&mut ram, true));
        setup_port(&mut hba, 0, HEADERS, 0x2000);
        for slot in 0..2 {
            let (table, buffer) = (TABLES[slot], BUFFERS[slot]);
            write_cmd_header(&mut ram, HEADERS, slot as u8, false, 1, table);
            let fis = 0x008027 | (u64::from(ATA_CMD_READ_DMA_EXT) << 16);
            ram.write(table, Width::B4, fis);
            ram.write(table + 0xc, Width::B4, 1);
            write_prdt(&mut ram, table, 0, buffer, 512);
        }
        let access = |addr: u64, write| loans.check(addr..addr + 4, write, || "CPU 0".into());
        let found = |hba: &mut AhciController| -> Vec<String> {
            let found = hba.take_violations();
            found.iter().map(ToString::to_string).collect()
        };

        // Slot 1 starts first and is not put off by slot 0.
        hba.write(0x138, Width::B4, 1 << 1);
        hba.process(&mut DmaPort::new(&mut ram, true));
        clock.advance(LATENCY / 2);
        hba.write(0x138, Width::B4, 1 << 0);
        access(HEADERS + 2 * 32, true); // the header of a free slot
        access(TABLES[1], false);
        assert_eq!(found(&mut hba), [""; 0]);
        // A command that waits for its turn may not change either.
        hba.process(&mut DmaPort::new(&mut ram, true));
        access(TABLES[0] + 0x80, true);
        assert_eq!(found(&mut hba).len(), 1);
        access(HEADERS + 8, true);
        access(BUFFERS[1] + 508, false);
        access(BUFFERS[1] + 508, false);
        access(TABLES[1] + 0x80, true);
        assert_eq!(
            found(&mut hba),
            [
                "AHCI port 0 slot 0: CPU 0 wrote 0x1008 in the command header 0x1000..0x1020 before it was done",
                "AHCI port 0 slot 1: CPU 0 read 0x51fc in the data buffer 0x5000..0x5200 before it was done",
                "AHCI port 0 slot 1: CPU 0 wrote 0x3280 in the command table 0x3200..0x3290 before it was done",
            ]
        );
        clock.advance(LATENCY / 2);
        hba.tick(&mut femu_pci::PciDma::new(&mut ram, true));
        assert_eq!(hba.read(0x138, Width::B4), 1);
        assert_eq!(ram.read(BUFFERS[1], Width::B1), 7);
        access(BUFFERS[1], false);
        access(HEADERS + 32, true);
        assert_eq!(found(&mut hba), [""; 0]);

        // Aborting slot 0 clears PxCI at once, but the list stops later.
        hba.tick(&mut femu_pci::PciDma::new(&mut ram, true));
        let cmd = hba.read(0x118, Width::B4);
        hba.write(0x118, Width::B4, cmd & !1);
        assert_eq!(hba.read(0x138, Width::B4), 0);
        access(BUFFERS[0], true);
        assert_eq!(found(&mut hba).len(), 1);
        // The driver sees the list stop and goes on at once.
        clock.advance(1_000);
        assert_eq!(hba.read(0x118, Width::B4) & 1 << 15, 0);
        access(BUFFERS[0], false);
        assert_eq!(found(&mut hba), [""; 0]);
    }

    /// The capabilities as Linux on an X60 finds them.
    #[test]
    fn ich7m_lists_capabilities_by_mode() {
        let mut hba = AhciController::ich7m(Clock::new(), femu_bus::Line::new());
        assert_eq!(hba.pci.read(0x34, Width::B1), 0x70, "no MSI in IDE mode");
        assert_eq!(hba.pci.read(0x70, Width::B2), 0x0001);
        hba.pci.write(0x90, Width::B1, 0x40);
        assert_ne!(hba.pci.read(6, Width::B2) & 0x10, 0);
        assert_eq!(hba.pci.read(0x34, Width::B1), 0x80);
        assert_eq!(hba.pci.read(0x80, Width::B4), 0x7005);
        assert_eq!(hba.pci.read(0x70, Width::B4), 0x4002_a801);
        assert_eq!(hba.pci.read(0xa8, Width::B4), 0x0010_0012);
        // coreboot hides the SATA capability with SCRD.
        hba.pci.write(0x94, Width::B4, 1 << 30);
        assert_eq!(hba.pci.read(0x70, Width::B4), 0x4002_0001);
        assert_eq!(hba.pci.read(0xa8, Width::B8), 0);
    }

    #[test]
    fn a_pch_lists_its_capabilities() {
        use femu_pci::PciEndpoint;
        let mut hba = AhciController::new(AhciConfig::intel_cougar_point(6), Clock::new());
        for _ in 0..2 {
            let pci = &mut hba.pci;
            assert_ne!(pci.read(6, Width::B2) & 0x10, 0);
            let mut at = pci.read(0x34, Width::B1);
            let list = std::iter::from_fn(|| {
                let [id, next] = (pci.read(at, Width::B2) as u16).to_le_bytes();
                let found = (at != 0).then_some((at, id));
                at = next.into();
                found
            });
            let list: Vec<_> = list.collect();
            assert_eq!(list, [(0x80, 5), (0x70, 1), (0xa8, 0x12)]);
            assert_eq!(pci.read(0x82, Width::B2), 0, "32 bits, one message");
            pci.write(0x82, Width::B2, 0xffff);
            assert_eq!(pci.read(0x82, Width::B2), 1);

            // Only the configuration space is there in D3hot, and it stays.
            hba.assign_bars(&mut 0x8000_0000, &mut 0x1000);
            let windows = |hba: &AhciController| (hba.mmio_windows().len(), hba.io_windows().len());
            assert_eq!(windows(&hba), (3, 3));
            hba.pci.write(0x74, Width::B2, 3);
            assert_eq!(windows(&hba), (0, 0));
            hba.pci.write(0x74, Width::B2, 0);
            assert_eq!(windows(&hba), (3, 3));
            assert_eq!(hba.pci.read(0x82, Width::B2), 1);
            hba.pci.reset();
        }
    }

    /// AHCI 1.3.1 figure 22, with two ports that interrupt for a D2H FIS.
    #[test]
    fn ich7m_sends_the_messages_that_a_driver_waits_for() {
        use femu_pci::PciEndpoint;
        const MESSAGE: (u64, u16) = (0xfee0_1000, 0x4021);
        const IS: u64 = 8;
        let irq = femu_bus::Line::new();
        let mut hba = AhciController::ich7m(Clock::new(), irq.clone());
        hba.pci.write(0x90, Width::B1, 0x40);
        hba.pci.write(0x84, Width::B4, MESSAGE.0);
        hba.pci.write(0x88, Width::B2, MESSAGE.1.into());
        hba.pci.write(0x82, Width::B2, 1);
        hba.pci.write(0x92, Width::B1, 5);
        hba.write(4, Width::B4, 1 << 31 | 2);
        let mut ram = Ram::new(65536);
        for port in [0, 2] {
            let (list, table) = (0x1000 + port * 0x1000, 0x8000 + port * 0x100);
            let disk = SataDisk::new("DISK", vec![0; 4096]);
            hba.attach(port as usize, AhciDevice::Sata(disk));
            setup_port(&mut hba, port, list, list + 0x400);
            hba.write(0x114 + port * 0x80, Width::B4, 1);
            write_cmd_header(&mut ram, list, 0, false, 1, table);
            let fis = 0x008027 | (u64::from(ATA_CMD_READ_DMA_EXT) << 16);
            ram.write(table, Width::B4, fis);
            ram.write(table + 0xc, Width::B4, 1);
            write_prdt(&mut ram, table, 0, 0xa000, 512);
        }
        let mut read = |hba: &mut AhciController, port: u64| {
            hba.write(0x138 + port * 0x80, Width::B4, 1);
            hba.process(&mut DmaPort::new(&mut ram, true));
        };
        let handle_port = |hba: &mut AhciController, port: u64| {
            hba.write(0x110 + port * 0x80, Width::B4, 1);
        };
        let sent = |hba: &mut AhciController| {
            let message = hba.pending_msi();
            hba.msi_sent();
            message
        };

        read(&mut hba, 0);
        assert!(!irq.level(), "MSI replaces INTx");
        assert_eq!(sent(&mut hba), Some(MESSAGE));
        read(&mut hba, 2);
        assert_eq!(sent(&mut hba), Some(MESSAGE), "a second port");
        handle_port(&mut hba, 0);
        assert_eq!(sent(&mut hba), None);
        hba.write(IS, Width::B4, 1);
        assert_eq!(hba.read(IS, Width::B4), 4);
        assert_eq!(sent(&mut hba), Some(MESSAGE), "a port is left");
        // Another command ends before the driver clears IS.
        handle_port(&mut hba, 2);
        read(&mut hba, 2);
        assert_eq!(sent(&mut hba), None, "its bit was still set");
        hba.write(IS, Width::B4, 4);
        assert_eq!(hba.read(IS, Width::B4), 4);
        assert_eq!(sent(&mut hba), Some(MESSAGE), "it is set again");
        handle_port(&mut hba, 2);
        hba.write(IS, Width::B4, 4);
        assert_eq!((hba.read(IS, Width::B4), sent(&mut hba)), (0, None));

        // Nothing is sent in D3hot. The interrupt is still there in D0.
        read(&mut hba, 0);
        hba.pci.write(0x74, Width::B2, 3);
        hba.tick(&mut femu_pci::PciDma::new(&mut Ram::new(0), true));
        assert_eq!(hba.pending_msi(), None);
        hba.pci.write(0x74, Width::B2, 0);
        hba.tick(&mut femu_pci::PciDma::new(&mut Ram::new(0), true));
        assert_eq!(hba.pending_msi(), Some(MESSAGE));
        hba.write(4, Width::B4, 1 << 31);
        assert_eq!(hba.pending_msi(), None, "GHC.IE is clear");
        hba.write(4, Width::B4, 1 << 31 | 2);
        assert_eq!(hba.pending_msi(), Some(MESSAGE));
        hba.write(4, Width::B4, 1 << 31 | 3);
        assert_eq!(hba.pending_msi(), None, "the HBA resets");
    }
    #[test]
    fn intel_sir_index_selects_the_strd_dword() {
        let mut ctrl = AhciController::new(AhciConfig::intel_cougar_point(6), Clock::new());
        let pci = &mut ctrl.pci;
        // coreboot bd82x6x sir_write().
        for (index, value) in [(0x28, 0x0a00_0033), (0x54, 0x0055_55aa)] {
            pci.write(0xa0, Width::B4, index);
            pci.write(0xa4, Width::B4, value);
        }
        // A partial write keeps the other bytes of the dword just selected,
        // and index bits 1:0 are reserved.
        pci.write(0xa0, Width::B1, 0x2b);
        pci.write(0xa6, Width::B2, 0xa000);
        assert_eq!(pci.read(0xa4, Width::B4), 0xa000_0033);
        pci.write(0xa0, Width::B1, 0x54);
        assert_eq!(pci.read(0xa4, Width::B4), 0x0055_55aa);
    }

    /// As Libreboot and the vendor BIOS of the X220 do it, and Linux after.
    #[test]
    fn firmware_sets_up_the_ports_once_before_it_enables_ahci() {
        const HOT_PLUG: u64 = 1 << 18;
        const RESERVED: u64 = 1 << 20;
        let clock = Clock::new();
        let config = AhciConfig::intel_cougar_point(6).set_up_by_firmware();
        let mut ctrl = AhciController::new(config, clock.clone());
        ctrl.write(0x0c, Width::B4, 0x07);
        for port in 0..2 {
            let cmd = ctrl.read(0x118 + 0x80 * port, Width::B4);
            let hot_plug = if port == 1 { HOT_PLUG } else { 0 };
            ctrl.write(0x118 + 0x80 * port, Width::B4, cmd | hot_plug);
        }
        assert!(ctrl.take_violations().is_empty());
        assert_eq!(ctrl.read(0x298, Width::B4), 0);
        assert_eq!(ctrl.take_violations().len(), 1, "port 3 is not in PI");

        ctrl.write(0x04, Width::B4, 1 << 31);
        ctrl.write(0x04, Width::B4, 1 << 31 | 1);
        clock.advance(ctrl.next_event_ns().unwrap());
        ctrl.write(0x04, Width::B4, 1 << 31);
        ctrl.write(0x0c, Width::B4, 0x3f);
        ctrl.write(0x118, Width::B4, HOT_PLUG);
        assert_eq!(ctrl.read(0x0c, Width::B4), 0x07);
        assert_eq!(ctrl.read(0x118, Width::B4) & HOT_PLUG, 0);
        assert_eq!(ctrl.read(0x198, Width::B4) & HOT_PLUG, HOT_PLUG);
        ctrl.write(0x218, Width::B4, HOT_PLUG | RESERVED);
        let set_up = ctrl.read(0x218, Width::B4) & (HOT_PLUG | RESERVED);
        assert_eq!(set_up, HOT_PLUG);

        // Any other use of a port still needs GHC.AE.
        ctrl.write(0x04, Width::B4, 0);
        ctrl.write(0x118, Width::B4, 1 << 1);
        assert_eq!(ctrl.take_violations().len(), 1);
    }

    #[test]
    fn intel_pcs_quirk_and_sss_gate_link_until_enabled() {
        let clock = Clock::new();
        let mut ctrl = AhciController::new(AhciConfig::intel_cougar_point(2), clock.clone());
        ctrl.attach(
            0,
            AhciDevice::Sata(SataDisk::new("TESTDISK", vec![0; 4096])),
        );

        ctrl.write(0x04, Width::B4, 1 << 31);
        ctrl.write(0x04, Width::B4, 1); // HR
        assert_eq!(ctrl.read(0x04, Width::B4) & 1, 1);
        let next = ctrl.next_event_ns().expect("reset deadline");
        clock.advance(next - clock.now());
        assert_eq!(ctrl.read(0x04, Width::B4) & 1, 0);
        ctrl.write(0x04, Width::B4, 1 << 31);

        // Port 0 link is down until both SUD and Intel PCS (PCI 0x92) are set.
        assert_eq!(ctrl.read(0x128, Width::B4) & 0xf, 0);
        ctrl.write(0x118, Width::B4, 1 << 1);
        assert_eq!(ctrl.read(0x128, Width::B4) & 0xf, 0);

        ctrl.pci.write(0x92, Width::B2, 0x0001);
        assert_eq!(ctrl.read(0x128, Width::B4) & 0xf, 3);
        assert_eq!(ctrl.read(0x124, Width::B4), 0x0000_0101);
        assert!(ctrl.take_violations().is_empty());
    }

    #[test]
    fn strict_port_state_machine_catches_illegal_writes() {
        let clock = Clock::new();
        let mut cfg = AhciConfig::intel_ich9(1);
        cfg.stop_delay_ns = 0;
        let mut ctrl = AhciController::new(cfg, clock);
        ctrl.attach(0, AhciDevice::Sata(SataDisk::new("DISK", vec![0; 4096])));
        ctrl.write(0x04, Width::B4, 1 << 31);

        let cmd = ctrl.read(0x118, Width::B4);
        ctrl.write(0x118, Width::B4, cmd | 1);
        ctrl.write(0x100, Width::B4, 0x1000);
        ctrl.write(0x118, Width::B4, cmd | 1 | (1 << 4));
        ctrl.write(0x118, Width::B4, cmd | 1);

        let v = ctrl.take_violations();
        assert!(v.contains(&AhciViolation::StartWithoutFre { port: 0 }));
        assert!(v.contains(&AhciViolation::ClbWriteWhileRunning { port: 0 }));
        assert!(v.contains(&AhciViolation::ClearFreWhileRunning { port: 0 }));
    }

    #[test]
    fn pci_fabric_mounts_ahci_enforces_bme_and_handoff_dma_trap() {
        let clock = Clock::new();
        let mut fabric = PciFabric::with_clock(0, clock.clone());
        let bdf = Bdf::new(0, 0x1f, 2);

        let mut cfg = AhciConfig::legacy_32bit(1);
        cfg.bios_handoff_delay_ns = 0;
        cfg.supports_sss = false;
        cfg.stop_delay_ns = 0;
        let mut ctrl = AhciController::new(cfg, clock);
        let mut img = vec![0u8; 4096];
        img[512..516].copy_from_slice(b"CRAB");
        ctrl.attach(0, AhciDevice::Sata(SataDisk::new("DISK32", img)));
        fabric.add_endpoint(bdf, Box::new(ctrl));

        let (abar, len) = fabric.endpoint(bdf).unwrap().mmio_window().unwrap();
        assert_eq!(len, AHCI_MMIO_LEN);

        // Enable AHCI + setup port 0 via PciFabric MMIO routing.
        let hit = fabric.mmio_hit(abar + 0x04).unwrap();
        hit.device.write(hit.offset, Width::B4, 1 << 31);
        {
            let ep = fabric
                .endpoint_mut(bdf)
                .unwrap()
                .as_any_mut()
                .downcast_mut::<AhciController>()
                .unwrap();
            setup_port(ep, 0, 0x1000, 0x2000);
        }

        let mut ram = Ram::new(64 * 1024);
        write_cmd_header(&mut ram, 0x1000, 0, false, 1, 0x3000);
        ram.write(
            0x3000,
            Width::B4,
            u64::from(0x0000_8027 | (u32::from(ATA_CMD_READ_DMA_EXT) << 16)),
        );
        ram.write(0x3004, Width::B4, 0x4000_0001);
        ram.write(0x300c, Width::B4, 1);
        write_prdt(&mut ram, 0x3000, 0, 0x4000, 512);

        // Enable Bus Master and execute READ DMA EXT through PciFabric::tick_all.
        fabric.endpoint_mut(bdf).unwrap().config_mut().write(
            0x04,
            Width::B2,
            u64::from(CMD_MEM_ENABLE | CMD_BUS_MASTER),
        );
        let hit = fabric.mmio_hit(abar + 0x138).unwrap();
        hit.device.write(hit.offset, Width::B4, 1);
        fabric.tick_all(&mut ram);
        assert_eq!(
            ram.read(0x4000, Width::B4),
            u64::from(u32::from_le_bytes(*b"CRAB"))
        );
        assert!(fabric.take_violations().is_empty());

        // Arm handoff and issue WRITE DMA EXT -> AccessAfterHandoff caught via PciFabric.
        fabric.arm_handoff();
        write_cmd_header(&mut ram, 0x1000, 0, true, 1, 0x3000);
        ram.write(
            0x3000,
            Width::B4,
            u64::from(0x0000_8027 | (u32::from(ATA_CMD_WRITE_DMA_EXT) << 16)),
        );
        let hit = fabric.mmio_hit(abar + 0x138).unwrap();
        hit.device.write(hit.offset, Width::B4, 1);
        fabric.tick_all(&mut ram);
        let violations = fabric.take_violations();
        assert!(violations.iter().any(|v| matches!(
            v,
            EndpointViolation::Dma {
                bdf: b,
                violation: DmaViolation::AccessAfterHandoff { .. }
            } if *b == bdf
        )));
    }

    #[test]
    fn software_reset_and_pio_identify_write_fis_without_violations() {
        let clock = Clock::new();
        let irq = femu_bus::Line::default();
        let mut cfg = AhciConfig::intel_cougar_point(1);
        cfg.supports_sss = false;
        cfg.stop_delay_ns = 0;
        let mut ctrl = AhciController::new(cfg, clock.clone()).with_irq_line(irq.clone());
        ctrl.pci.func.header.interrupt_pin.set(2);
        ctrl.attach(0, AhciDevice::Sata(SataDisk::new("TESTSSD", vec![0; 4096])));
        ctrl.pci.write(0x92, Width::B2, 0x0001);
        clock.advance(5_000_000);
        ctrl.write(0x04, Width::B4, (1 << 31) | (1 << 1)); // AE | IE
        setup_port(&mut ctrl, 0, 0x1000, 0x2000);
        ctrl.write(0x114, Width::B4, 0x3); // PxIE: DHRS | PSS

        let mut ram = Ram::new(64 * 1024);
        // 1. Software Reset (H2D Register FIS, C=0, SRST=1 then SRST=0).
        write_cmd_header(&mut ram, 0x1000, 0, false, 0, 0x3000);
        ram.write(0x3000, Width::B4, 0x0000_0027);
        ram.write(0x300c, Width::B4, 0x0400_0000); // Control.SRST = 1
        ctrl.write(0x138, Width::B4, 1);
        ctrl.process(&mut DmaPort::new(&mut ram, true));
        assert_eq!(ctrl.read(0x138, Width::B4), 0);
        assert_ne!(ctrl.read(0x120, Width::B4) & 0x80, 0); // BSY while SRST asserted

        ram.write(0x300c, Width::B4, 0x0000_0000); // Control.SRST = 0
        ctrl.write(0x138, Width::B4, 1);
        ctrl.process(&mut DmaPort::new(&mut ram, true));
        assert_eq!(ctrl.read(0x138, Width::B4), 0);
        assert_eq!(ctrl.read(0x124, Width::B4), 0x0000_0101); // SATA_SIG_ATA
        assert_eq!(ram.read(0x2040, Width::B4), 0x0140_4034); // D2H FIS, I=1, DRDY, diag=1
        assert_eq!(ram.read(0x2044, Width::B1), 0x01); // LBA low = (sig >> 8)
        assert_eq!(ram.read(0x204c, Width::B1), 0x01); // count = sig & 0xff
        assert!(irq.level());

        // Clear PxIS + HBA_IS -> IRQ deasserts.
        ctrl.write(0x110, Width::B4, 0xffff_ffff);
        ctrl.write(0x08, Width::B4, 0xffff_ffff);
        assert!(!irq.level());

        // 2. PIO IDENTIFY DEVICE writes PIO Setup FIS (0x5f) at FB+0x20 and asserts IRQ.
        write_cmd_header(&mut ram, 0x1000, 0, false, 1, 0x3000);
        ram.write(
            0x3000,
            Width::B4,
            u64::from(0x0000_8027 | (u32::from(device::ATA_CMD_IDENTIFY) << 16)),
        );
        write_prdt(&mut ram, 0x3000, 0, 0x4000, 512);
        ctrl.write(0x138, Width::B4, 1);
        ctrl.process(&mut DmaPort::new(&mut ram, true));
        assert_eq!(ctrl.read(0x138, Width::B4), 0);
        assert_eq!(ram.read(0x2020, Width::B1), 0x5f);
        assert_eq!(ram.read(0x2030, Width::B2), 512); // PIO transfer count
        // Read as firmware does, independently of the emulator's IDENTIFY layout.
        assert_eq!(
            ram.read(0x4000 + 27 * 2, Width::B2),
            u64::from(u16::from_be_bytes(*b"TE"))
        );
        assert_eq!(ram.read(0x4000 + 83 * 2, Width::B2), 0x7400); // LBA48 and both flush commands
        assert_eq!(ram.read(0x4000 + 86 * 2, Width::B2), 0x3400);
        assert_eq!(ram.read(0x4000 + 100 * 2, Width::B8), 8);
        assert_ne!(ctrl.read(0x110, Width::B4) & (1 << 1), 0);
        assert!(irq.level());
        assert!(ctrl.take_violations().is_empty());

        // 3. Platform reset clears HBA/port state, PCS enable, and IRQ, keeping interrupt_pin.
        ctrl.pci.reset();
        ctrl.reset();
        assert!(!irq.level());
        assert_eq!(ctrl.read(0x04, Width::B4), 0);
        assert_eq!(ctrl.pci.func.header.interrupt_pin.get(), 2);
        assert_eq!(ctrl.pci.read(0x92, Width::B2), 0);
    }
}
