//! Strict SDHCI host controller and SD/eMMC card state machines plugging
//! directly into [`femu_pci::PciFabric`] (`PciEndpoint`) and fixed MMIO boards
//! (`MmioPeripheral`).

#![forbid(unsafe_code)]

pub mod card;
pub mod controller;
pub mod violation;

pub use card::{Card, CardFaults, CardState, EmmcCard, SdCard, encode_sdhci_r2};
pub use controller::{
    CAP_SUPPORT_1V8, CAP_SUPPORT_3V0, CAP_SUPPORT_3V3, CAP_SUPPORT_8BIT, CAP_SUPPORT_64BIT,
    CAP_SUPPORT_ADMA2, CAP_SUPPORT_HIGHSPEED, CAP_SUPPORT_SDMA, HostFaults, SDHCI_MMIO_LEN,
    SdhciConfig, SdhciController, SdhciPersonality,
};
pub use violation::Violation;

#[cfg(test)]
mod tests {
    use femu_bus::{Clock, Device, DmaBus, DmaContext, MmioPeripheral, Ram, Width};
    use femu_pci::{Bdf, CMD_BUS_MASTER, CMD_MEM_ENABLE, PciFabric};

    use super::*;

    fn advance_until_idle(ctrl: &mut SdhciController, clock: &Clock, ram: &mut Ram) {
        for _ in 0..32 {
            let Some(next) = ctrl.next_event_ns() else {
                break;
            };
            clock.advance(next.saturating_sub(clock.now()).max(1));
            ctrl.process(ram);
        }
    }

    fn init_controller_regs(ctrl: &mut SdhciController, clock: &Clock, ram: &mut Ram) {
        if let Some(pci) = ctrl.pci.as_mut() {
            pci.write(0x04, Width::B2, 0x0006);
        }
        // Reset all
        ctrl.write(0x2f, Width::B1, 0x01);
        advance_until_idle(ctrl, clock, ram);
        assert_eq!(ctrl.read(0x2f, Width::B1), 0);
        // Enable 3.3V bus power
        ctrl.write(0x29, Width::B1, 0x0f);
        // Enable interrupts
        ctrl.write(0x34, Width::B4, 0x03ff_01ff);
        // Enable internal clock (div = 250 -> 400 kHz from 200 MHz)
        ctrl.write(0x2c, Width::B2, (250u64 << 8) | 0x01);
        assert_eq!(ctrl.read(0x2c, Width::B2) & 0x02, 0);
        advance_until_idle(ctrl, clock, ram);
        assert_ne!(ctrl.read(0x2c, Width::B2) & 0x02, 0);
        // Enable SD clock
        ctrl.write(0x2c, Width::B2, (250u64 << 8) | 0x07);
    }

    fn issue_cmd(
        ctrl: &mut SdhciController,
        clock: &Clock,
        ram: &mut Ram,
        cmd_idx: u8,
        arg: u32,
        cmd_flags: u16,
    ) -> u32 {
        ctrl.write(0x30, Width::B4, 0xffff_ffff);
        ctrl.write(0x08, Width::B4, u64::from(arg));
        let cmd_reg = (u16::from(cmd_idx) << 8) | cmd_flags;
        ctrl.write(0x0e, Width::B2, u64::from(cmd_reg));
        advance_until_idle(ctrl, clock, ram);
        ctrl.read(0x30, Width::B4) as u32
    }

    fn init_sdhc_to_transfer(ctrl: &mut SdhciController, clock: &Clock, ram: &mut Ram) {
        init_controller_regs(ctrl, clock, ram);
        assert_ne!(issue_cmd(ctrl, clock, ram, 0, 0, 0) & 0x01, 0);
        assert_ne!(issue_cmd(ctrl, clock, ram, 8, 0x1aa, 0x1a) & 0x01, 0);
        assert_eq!(ctrl.read(0x10, Width::B4) & 0xfff, 0x1aa);
        let mut ready = false;
        for _ in 0..10 {
            assert_ne!(issue_cmd(ctrl, clock, ram, 55, 0, 0x1a) & 0x01, 0);
            assert_ne!(issue_cmd(ctrl, clock, ram, 41, 0x4030_0000, 0x02) & 0x01, 0);
            let ocr = ctrl.read(0x10, Width::B4) as u32;
            if ocr & card::OCR_BUSY != 0 {
                assert_ne!(ocr & card::OCR_HCS, 0);
                ready = true;
                break;
            }
            clock.advance(1_000_000);
        }
        assert!(
            ready,
            "SDHC card should become ready after virtual-time polls"
        );
        assert_ne!(issue_cmd(ctrl, clock, ram, 2, 0, 0x09) & 0x01, 0);
        assert_ne!(issue_cmd(ctrl, clock, ram, 3, 0, 0x1a) & 0x01, 0);
        let rca = (ctrl.read(0x10, Width::B4) as u32) & 0xffff_0000;
        assert_ne!(issue_cmd(ctrl, clock, ram, 9, rca, 0x09) & 0x01, 0);
        assert_ne!(issue_cmd(ctrl, clock, ram, 7, rca, 0x1b) & 0x01, 0);
    }

    #[test]
    fn r2_shift_round_trips_correctly() {
        let canonical = [0x400e_0032, 0x5b59_0000, 0x0001_7f80, 0x0a40_0001];
        let shifted = encode_sdhci_r2(canonical);
        let normalized = [
            (shifted[3] << 8) | (shifted[2] >> 24),
            (shifted[2] << 8) | (shifted[1] >> 24),
            (shifted[1] << 8) | (shifted[0] >> 24),
            shifted[0] << 8,
        ];
        assert_eq!(normalized[0], canonical[0]);
        assert_eq!(normalized[1], canonical[1]);
        assert_eq!(normalized[2], canonical[2]);
        assert_eq!(normalized[3], canonical[3] & 0xffff_ff00);
    }

    #[test]
    fn sdma_4k_boundary_interrupt_and_resume() {
        let clock = Clock::new();
        let mut ram = Ram::new(256 * 1024);
        let mut disk = vec![0u8; 512 * 1024];
        for (i, b) in disk.iter_mut().enumerate().take(8192) {
            *b = (i.wrapping_mul(13) & 0xff) as u8;
        }
        let mut ctrl = SdhciController::new(
            SdhciConfig::pci_v3(),
            clock.clone(),
            Some(Card::Sd(SdCard::sdhc(disk.clone()))),
        );
        init_sdhc_to_transfer(&mut ctrl, &clock, &mut ram);

        ctrl.write(0x00, Width::B4, 0x0001_0000);
        ctrl.write(0x04, Width::B2, 512);
        ctrl.write(0x06, Width::B2, 12);
        ctrl.write(0x0c, Width::B2, 0x0037);
        let st = issue_cmd(&mut ctrl, &clock, &mut ram, 18, 0, 0x3a);
        assert_ne!(
            st & 0x08,
            0,
            "expected DMA_INT at 4 KiB boundary, status={st:#x}"
        );
        assert_eq!(st & 0x02, 0, "transfer must not complete before resume");
        assert!(ctrl.dat_inhibit(), "DAT_INHIBIT derived while SDMA paused");
        assert!(!ctrl.cmd_inhibit(), "CMD_INHIBIT cleared after CMD18");
        assert_eq!(ctrl.read(0x00, Width::B4), 0x0001_1000);
        assert_eq!(ctrl.sdma_boundary_interrupts, 1);

        ctrl.write(0x30, Width::B4, 0x08);
        ctrl.write(0x00, Width::B4, 0x0001_1000);
        advance_until_idle(&mut ctrl, &clock, &mut ram);
        let st2 = ctrl.read(0x30, Width::B4) as u32;
        assert_ne!(st2 & 0x02, 0, "expected TRANSFER_COMPLETE after resume");
        assert!(!ctrl.dat_inhibit());
        assert!(ctrl.take_violations().is_empty());

        let ram_bytes = ram.bytes().unwrap();
        assert_eq!(&ram_bytes[0x1_0000..0x1_0000 + 6144], &disk[..6144]);
    }

    #[test]
    fn pio_read_and_write_round_trip() {
        let clock = Clock::new();
        let mut ram = Ram::new(64 * 1024);
        let disk = vec![0u8; 512 * 1024];
        let mut ctrl = SdhciController::new(
            SdhciConfig::pci_v3(),
            clock.clone(),
            Some(Card::Sd(SdCard::sdhc(disk))),
        );
        init_sdhc_to_transfer(&mut ctrl, &clock, &mut ram);

        ctrl.write(0x04, Width::B2, 512);
        ctrl.write(0x06, Width::B2, 1);
        ctrl.write(0x0c, Width::B2, 0x0002);
        let st = issue_cmd(&mut ctrl, &clock, &mut ram, 24, 3, 0x3a);
        assert_ne!(st & (1 << 4), 0, "expected BUFFER_WRITE_READY");
        for i in 0..128u32 {
            ctrl.write(0x20, Width::B4, u64::from(0xabcd_0000 | i));
        }
        assert_ne!(ctrl.read(0x30, Width::B4) & 0x02, 0);

        ctrl.write(0x04, Width::B2, 512);
        ctrl.write(0x06, Width::B2, 1);
        ctrl.write(0x0c, Width::B2, 0x0012);
        let st = issue_cmd(&mut ctrl, &clock, &mut ram, 17, 3, 0x3a);
        assert_ne!(st & (1 << 5), 0, "expected BUFFER_READ_READY");
        for i in 0..128u32 {
            assert_eq!(ctrl.read(0x20, Width::B4) as u32, 0xabcd_0000 | i);
        }
        assert_ne!(ctrl.read(0x30, Width::B4) & 0x02, 0);
        assert!(ctrl.take_violations().is_empty());
    }

    #[test]
    fn adma2_32bit_read_transfer() {
        let clock = Clock::new();
        let mut ram = Ram::new(256 * 1024);
        let mut disk = vec![0u8; 512 * 1024];
        for (i, b) in disk.iter_mut().enumerate().take(1024) {
            *b = (0xa5 ^ (i as u8)).wrapping_add(i as u8);
        }
        let mut ctrl = SdhciController::new(
            SdhciConfig::pci_v3(),
            clock.clone(),
            Some(Card::Sd(SdCard::sdhc(disk.clone()))),
        );
        init_sdhc_to_transfer(&mut ctrl, &clock, &mut ram);

        ram.write(0x2000, Width::B4, (512u64 << 16) | 0x0021);
        ram.write(0x2004, Width::B4, 0x0000_4000);
        ram.write(0x2008, Width::B4, (512u64 << 16) | 0x0023);
        ram.write(0x200c, Width::B4, 0x0000_6000);

        ctrl.write(0x28, Width::B1, 0x10);
        ctrl.write(0x58, Width::B4, 0x0000_2000);
        ctrl.write(0x04, Width::B2, 512);
        ctrl.write(0x06, Width::B2, 2);
        ctrl.write(0x0c, Width::B2, 0x0037);
        let st = issue_cmd(&mut ctrl, &clock, &mut ram, 18, 0, 0x3a);
        assert_ne!(st & 0x02, 0, "expected TRANSFER_COMPLETE");
        assert_eq!(ctrl.adma2_transfers, 1);
        assert!(ctrl.take_violations().is_empty());

        let ram_bytes = ram.bytes().unwrap();
        assert_eq!(&ram_bytes[0x4000..0x4200], &disk[0..512]);
        assert_eq!(&ram_bytes[0x6000..0x6200], &disk[512..1024]);
    }

    #[test]
    fn fault_injection_requires_cmd_and_dat_reset_recovery() {
        let clock = Clock::new();
        let mut ram = Ram::new(128 * 1024);
        let mut cfg = SdhciConfig::pci_v3();
        cfg.faults.inject_cmd_timeout = 1;
        cfg.faults.inject_data_timeout = 1;
        let mut ctrl = SdhciController::new(
            cfg,
            clock.clone(),
            Some(Card::Sd(SdCard::sdhc(vec![0x5a; 512 * 1024]))),
        );
        init_controller_regs(&mut ctrl, &clock, &mut ram);

        let st = issue_cmd(&mut ctrl, &clock, &mut ram, 0, 0, 0);
        assert_ne!(st & (1 << 16), 0);
        assert_ne!(
            ctrl.read(0x24, Width::B4) & 0x01,
            0,
            "CMD_INHIBIT must stay set"
        );

        ctrl.write(0x2f, Width::B1, 0x02);
        advance_until_idle(&mut ctrl, &clock, &mut ram);
        assert_eq!(ctrl.read(0x24, Width::B4) & 0x01, 0);

        assert_ne!(issue_cmd(&mut ctrl, &clock, &mut ram, 0, 0, 0) & 0x01, 0);
        assert_ne!(
            issue_cmd(&mut ctrl, &clock, &mut ram, 8, 0x1aa, 0x1a) & 0x01,
            0
        );
        for _ in 0..10 {
            issue_cmd(&mut ctrl, &clock, &mut ram, 55, 0, 0x1a);
            issue_cmd(&mut ctrl, &clock, &mut ram, 41, 0x4030_0000, 0x02);
            if ctrl.read(0x10, Width::B4) & u64::from(card::OCR_BUSY) != 0 {
                break;
            }
            clock.advance(1_000_000);
        }
        issue_cmd(&mut ctrl, &clock, &mut ram, 2, 0, 0x09);
        issue_cmd(&mut ctrl, &clock, &mut ram, 3, 0, 0x1a);
        let rca = (ctrl.read(0x10, Width::B4) as u32) & 0xffff_0000;
        issue_cmd(&mut ctrl, &clock, &mut ram, 7, rca, 0x1b);

        ctrl.write(0x00, Width::B4, 0x0001_0000);
        ctrl.write(0x04, Width::B2, 512);
        ctrl.write(0x06, Width::B2, 1);
        ctrl.write(0x0c, Width::B2, 0x0013);
        let st = issue_cmd(&mut ctrl, &clock, &mut ram, 17, 0, 0x3a);
        assert_ne!(st & (1 << 20), 0, "expected DATA_TIMEOUT");
        assert_ne!(
            ctrl.read(0x24, Width::B4) & 0x02,
            0,
            "DAT_INHIBIT must stay set"
        );

        ctrl.write(0x2f, Width::B1, 0x04);
        advance_until_idle(&mut ctrl, &clock, &mut ram);
        assert_eq!(ctrl.read(0x24, Width::B4) & 0x02, 0);
        assert!(ctrl.take_violations().is_empty());
    }

    #[test]
    fn emmc_init_ext_csd_and_switch_via_mmio_peripheral() {
        let clock = Clock::new();
        let mut ram = Ram::new(128 * 1024);
        let mut dma_bus = DmaBus::default();
        let mut ctrl = SdhciController::new(
            SdhciConfig::amd_fch_emmc(),
            clock.clone(),
            Some(Card::Emmc(EmmcCard::new(vec![0x33; 1024 * 512]))),
        );
        assert_eq!(MmioPeripheral::label(&ctrl), "sdhci_mmio");
        init_controller_regs(&mut ctrl, &clock, &mut ram);
        assert_eq!(ctrl.read(0x24, Width::B4) & (1 << 16), 0);

        assert_ne!(issue_cmd(&mut ctrl, &clock, &mut ram, 0, 0, 0) & 0x01, 0);
        let mut ready = false;
        for _ in 0..10 {
            issue_cmd(&mut ctrl, &clock, &mut ram, 1, 0x40ff_8080, 0x02);
            if ctrl.read(0x10, Width::B4) & u64::from(card::OCR_BUSY) != 0 {
                ready = true;
                break;
            }
            clock.advance(1_000_000);
        }
        assert!(ready);
        issue_cmd(&mut ctrl, &clock, &mut ram, 2, 0, 0x09);
        issue_cmd(&mut ctrl, &clock, &mut ram, 3, 1 << 16, 0x1a);
        issue_cmd(&mut ctrl, &clock, &mut ram, 9, 1 << 16, 0x09);
        issue_cmd(&mut ctrl, &clock, &mut ram, 7, 1 << 16, 0x1b);

        ctrl.write(0x00, Width::B4, 0x0001_0000);
        ctrl.write(0x04, Width::B2, 512);
        ctrl.write(0x06, Width::B2, 1);
        ctrl.write(0x0c, Width::B2, 0x0013);
        ctrl.write(0x30, Width::B4, 0xffff_ffff);
        ctrl.write(0x08, Width::B4, 0);
        ctrl.write(0x0e, Width::B2, (8u64 << 8) | 0x3a);
        for _ in 0..16 {
            let Some(next) = MmioPeripheral::next_event_ns(&ctrl) else {
                break;
            };
            clock.advance(next.saturating_sub(clock.now()).max(1));
            let mut ctx = DmaContext::new(&mut ram, &mut dma_bus, true);
            MmioPeripheral::tick(&mut ctrl, &mut ctx);
        }
        assert_ne!(ctrl.read(0x30, Width::B4) & 0x02, 0);
        let ram_bytes = ram.bytes().unwrap();
        let sec_count = u32::from_le_bytes(
            ram_bytes[0x1_0000 + 212..0x1_0000 + 216]
                .try_into()
                .unwrap(),
        );
        assert_eq!(sec_count, 1024);

        issue_cmd(&mut ctrl, &clock, &mut ram, 6, 0x03b7_0200, 0x1b);
        issue_cmd(&mut ctrl, &clock, &mut ram, 6, 0x03b9_0100, 0x1b);
        if let Some(Card::Emmc(emmc)) = ctrl.card() {
            assert_eq!(emmc.bus_width(), 8);
            assert_eq!(emmc.hs_timing(), 1);
        } else {
            panic!("expected eMMC card");
        }
        assert!(MmioPeripheral::take_violations(&mut ctrl).is_empty());
    }

    #[test]
    fn pci_endpoint_mounts_on_pci_fabric() {
        let clock = Clock::new();
        let mut ram = Ram::new(64 * 1024);
        let mut fabric = PciFabric::with_clock(0, clock.clone());
        let ctrl = SdhciController::new(SdhciConfig::pci_v3(), clock, None);
        let bdf = Bdf::new(0, 4, 0);
        fabric.add_endpoint(bdf, Box::new(ctrl));

        let (bar0, len) = fabric.endpoint(bdf).unwrap().mmio_window().unwrap();
        assert_eq!(len, SDHCI_MMIO_LEN);

        let id = fabric
            .endpoint_mut(bdf)
            .unwrap()
            .config_mut()
            .read(0x00, Width::B4);
        assert_eq!(id, 0x0007_1b36);
        fabric.endpoint_mut(bdf).unwrap().config_mut().write(
            0x04,
            Width::B2,
            u64::from(CMD_MEM_ENABLE | CMD_BUS_MASTER),
        );
        let hit = fabric.mmio_hit(bar0 + 0xfc).expect("SDHCI BAR0 hit");
        let ver = hit.device.read(hit.offset, Width::B4);
        assert_eq!((ver >> 16) & 0xff, 2); // SDHCI v3.00
        fabric.tick_all(&mut ram);
        assert!(fabric.take_violations().is_empty());
    }

    #[test]
    fn sdma_exact_boundary_emits_transfer_complete_and_dma_int() {
        let clock = Clock::new();
        let mut ram = Ram::new(256 * 1024);
        let disk = vec![0x42u8; 512 * 1024];
        let mut ctrl = SdhciController::new(
            SdhciConfig::pci_v3(),
            clock.clone(),
            Some(Card::Sd(SdCard::sdhc(disk))),
        );
        init_sdhc_to_transfer(&mut ctrl, &clock, &mut ram);

        // 8 * 512 = 4096 bytes starting at 0x10000 finishes exactly on the 4 KiB SDMA boundary.
        ctrl.write(0x00, Width::B4, 0x0001_0000);
        ctrl.write(0x04, Width::B2, 512);
        ctrl.write(0x06, Width::B2, 8);
        ctrl.write(0x0c, Width::B2, 0x0037);
        let st = issue_cmd(&mut ctrl, &clock, &mut ram, 18, 0, 0x3a);
        assert_ne!(st & 0x02, 0, "expected TRANSFER_COMPLETE, status={st:#x}");
        assert_ne!(
            st & 0x08,
            0,
            "expected DMA_INT simultaneously, status={st:#x}"
        );
        assert!(!ctrl.dat_inhibit());
        assert_eq!(ctrl.sdma_boundary_interrupts, 1);
    }

    #[test]
    fn inquiry_acmd41_does_not_initialize_or_advance_to_ready() {
        let clock = Clock::new();
        let mut ram = Ram::new(64 * 1024);
        let mut sd = SdCard::sdhc(vec![0u8; 512 * 1024]);
        sd.faults.ocr_busy_polls = 0;
        sd.faults.ocr_ready_delay_ns = 0;
        let mut ctrl =
            SdhciController::new(SdhciConfig::pci_v3(), clock.clone(), Some(Card::Sd(sd)));
        init_controller_regs(&mut ctrl, &clock, &mut ram);
        assert_ne!(issue_cmd(&mut ctrl, &clock, &mut ram, 0, 0, 0) & 0x01, 0);
        assert_ne!(
            issue_cmd(&mut ctrl, &clock, &mut ram, 8, 0x1aa, 0x1a) & 0x01,
            0
        );

        // Inquiry ACMD41 (arg[23:0] == 0) must not start init or set OCR_BUSY.
        for _ in 0..3 {
            assert_ne!(
                issue_cmd(&mut ctrl, &clock, &mut ram, 55, 0, 0x1a) & 0x01,
                0
            );
            assert_ne!(
                issue_cmd(&mut ctrl, &clock, &mut ram, 41, 0x4000_0000, 0x02) & 0x01,
                0
            );
            let ocr = ctrl.read(0x10, Width::B4) as u32;
            assert_eq!(
                ocr & card::OCR_BUSY,
                0,
                "inquiry ACMD41 must keep OCR_BUSY=0"
            );
            let Some(Card::Sd(sd)) = ctrl.card() else {
                panic!("expected SD card");
            };
            assert_eq!(sd.state(), CardState::Idle);
        }
    }

    #[test]
    fn adma2_length_mismatch_sets_adma_error() {
        let clock = Clock::new();
        let mut ram = Ram::new(256 * 1024);
        let disk = vec![0x77u8; 512 * 1024];
        let mut ctrl = SdhciController::new(
            SdhciConfig::pci_v3(),
            clock.clone(),
            Some(Card::Sd(SdCard::sdhc(disk))),
        );
        init_sdhc_to_transfer(&mut ctrl, &clock, &mut ram);

        // Single 512B descriptor (END=1) for a 2-block (1024B) transfer -> underflow mismatch.
        ram.write(0x2000, Width::B4, (512u64 << 16) | 0x0023);
        ram.write(0x2004, Width::B4, 0x0000_4000);
        ctrl.write(0x28, Width::B1, 0x10);
        ctrl.write(0x58, Width::B4, 0x0000_2000);
        ctrl.write(0x04, Width::B2, 512);
        ctrl.write(0x06, Width::B2, 2);
        ctrl.write(0x0c, Width::B2, 0x0037);
        let st = issue_cmd(&mut ctrl, &clock, &mut ram, 18, 0, 0x3a);
        assert_ne!(st & (1 << 25), 0, "expected INT_ADMA_ERROR, status={st:#x}");
        assert_eq!(
            st & 0x02,
            0,
            "must not set TRANSFER_COMPLETE on length mismatch"
        );
        assert_ne!(
            ctrl.read(0x54, Width::B4) & 0x04,
            0,
            "expected ADMA length mismatch bit"
        );
    }
}
