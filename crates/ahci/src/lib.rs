//! Strict AHCI 1.3.1 host controller, SATA disk, and SATAPI optical drive
//! plugging directly into [`femu_pci::PciFabric`].

#![forbid(unsafe_code)]

pub mod controller;
pub mod device;
pub mod violation;

pub use controller::{AHCI_MMIO_LEN, AhciConfig, AhciController};
pub use device::{AhciDevice, AtapiDrive, DriveFaults, LinkProfile, SataDisk};
pub use violation::AhciViolation;

#[cfg(test)]
mod tests {
    use femu_bus::{Clock, Device, DmaViolation, Ram, Width};
    use femu_pci::{Bdf, CMD_BUS_MASTER, CMD_MEM_ENABLE, EndpointViolation, PciFabric};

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
}
