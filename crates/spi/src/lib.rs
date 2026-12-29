//! Strict SPI NOR flash model, Intel ICH9/PCH100/PCH300 and AMD FCH SPI100 controllers,
//! 16 MiB mmap aliasing, and IFD/FMAP/PSP A/B flash layout builders.

#![forbid(unsafe_code)]

pub mod amd;
mod chip;
pub mod flash;
pub mod intel;
pub mod layout;
pub mod violation;

pub use amd::{
    AMD_SPI100_FIFO_SIZE, AMD_SPI100_MMIO_LEN, AmdSpi100Config, AmdSpi100Controller, AmdSpi100Stats,
};
pub use chip::{Erase, PAGE_PROGRAM_NS, TEAR_ERASE_MASK};
pub use flash::{MAX_SPI_MMAP_WINDOW, NorFlash, NorFlashConfig, SpiMmapWindow};
pub use intel::{
    BIOS_CNTL_BLE, BIOS_CNTL_BWE, BIOS_CNTL_SMM_BWP, INTEL_SPI_MMIO_LEN, IntelSpiConfig,
    IntelSpiController, IntelSpiPersonality, IntelSpiStats, ProtectedRange,
};
pub use layout::{
    AmdPspAbLayout, DescriptorMap, FmapAreaSpec, IFD_SIGNATURE, ImageSlotHeader, fletcher32,
    wrap_bios_region, write_amd_psp_ab, write_fmap, write_intel_ifd,
};
pub use violation::SpiViolation;

#[cfg(test)]
mod tests {
    use super::*;
    use femu_bus::{Clock, Device, Width};
    use femu_pci::Bdf;

    #[test]
    fn intel_pch100_hidden_d31_f5_and_bios_cntl_enforcement() {
        let clock = Clock::new();
        let flash = NorFlash::new_erased(16 * 1024 * 1024, NorFlashConfig::w25q128jv());
        write_intel_ifd(&flash, 0x1000, 0x00ff_ffff);

        let mut cfg = IntelSpiConfig::pch100_hidden();
        cfg.bios_cntl_init = BIOS_CNTL_BLE | BIOS_CNTL_SMM_BWP;
        cfg.ble_reverts_bwe = true;
        cfg.cycle_delay_ns = 1_000;
        let mut spi = IntelSpiController::new(cfg, flash.clone(), clock.clone());

        // Hidden D31:F5: offset 0x00 reads 0xFFFF_FFFF while 0x10 (SPIBAR) and 0xDC (BIOS_CNTL) are live.
        let spi_bdf = Bdf::new(0, 0x1f, 5);
        assert_eq!(spi.pci_read(spi_bdf, 0x00, Width::B4), Some(0xffff_ffff));
        assert_eq!(spi.pci_read(spi_bdf, 0x10, Width::B4), Some(0xfe01_0000));
        assert_eq!(
            spi.pci_read(spi_bdf, 0xdc, Width::B1),
            Some(u64::from(BIOS_CNTL_BLE | BIOS_CNTL_SMM_BWP))
        );

        // Attempting to set BWE=1 and clear BLE/SMM_BWP outside SMM must fail to clear BLE/SMM_BWP and revert BWE.
        spi.pci_write(spi_bdf, 0xdc, Width::B1, u64::from(BIOS_CNTL_BWE));
        assert_eq!(
            spi.bios_cntl() & (BIOS_CNTL_BWE | BIOS_CNTL_BLE | BIOS_CNTL_SMM_BWP),
            BIOS_CNTL_BLE | BIOS_CNTL_SMM_BWP
        );

        // Hardware-sequencing write to BIOS region while protected must set FCERR + AEL.
        spi.write(0x08, Width::B4, 0x0010_0000);
        spi.write(0x10, Width::B4, 0x1234_5678);
        spi.write(0x06, Width::B2, (3 << 8) | (2 << 1) | 1); // FDBC=3, Write(2), FGO=1
        assert_ne!(spi.read(0x04, Width::B2) & (1 << 5), 0); // SCIP active
        clock.advance(1_000);
        spi.tick();
        let hsfs = spi.read(0x04, Width::B2);
        assert_eq!(hsfs & 0x07, 0x07); // FDONE | FCERR | AEL
        assert_eq!(flash.snapshot(0x0010_0000, 4), vec![0xff; 4]);
    }

    #[test]
    fn intel_pr0_blocks_writes_and_unaligned_erase_records_violation() {
        let clock = Clock::new();
        let flash = NorFlash::new_erased(16 * 1024 * 1024, NorFlashConfig::w25q128jv());
        write_intel_ifd(&flash, 0x1000, 0x00ff_ffff);

        let mut cfg = IntelSpiConfig::pch100_visible();
        cfg.bios_cntl_init = BIOS_CNTL_BWE;
        cfg.cycle_delay_ns = 0;
        cfg.protected_ranges[0] = ProtectedRange::new(0x0020_0000, 0x0020_ffff, false, true);
        cfg.strict_protected_violation = true;
        let mut spi = IntelSpiController::new(cfg, flash.clone(), clock);

        // Write into PR0 must fail with FCERR+AEL and record ProtectedRangeAccess.
        spi.write(0x08, Width::B4, 0x0020_1000);
        spi.write(0x10, Width::B4, 0xdead_beef);
        spi.write(0x06, Width::B2, (3 << 8) | (2 << 1) | 1);
        assert_eq!(spi.read(0x04, Width::B2) & 0x07, 0x07);

        // Unaligned 64 KiB erase at 0x0030_1000 must record UnalignedErase.
        spi.write(0x04, Width::B2, 0x07); // W1C
        spi.write(0x08, Width::B4, 0x0030_1000);
        spi.write(0x06, Width::B2, (4 << 1) | 1); // FCYCLE=4 (64 KiB erase)
        let violations = spi.take_violations();
        assert!(
            violations
                .iter()
                .any(|v| matches!(v, SpiViolation::ProtectedRangeAccess { range_index: 0, .. }))
        );
        assert!(violations.iter().any(|v| matches!(
            v,
            SpiViolation::UnalignedErase {
                addr: 0x0030_1000,
                granularity: 0x1_0000,
                ..
            }
        )));
    }

    #[test]
    fn a_page_program_wraps_inside_its_page_and_is_reported() {
        let flash = NorFlash::new_erased(0x1000, NorFlashConfig::w25q128jv());
        flash.program_page(0x3f0, &[0x11; 16]);
        assert_eq!(flash.take_violations(), [], "up to the end of the page");
        flash.program_page(0x1fe, &[1, 2, 3, 4]);
        assert_eq!(flash.snapshot(0x1fe, 4), [1, 2, 0xff, 0xff]);
        assert_eq!(flash.snapshot(0x100, 3), [3, 4, 0xff]);
        let crossed = SpiViolation::ProgramCrossesPage {
            addr: 0x1fe,
            len: 4,
        };
        assert_eq!(flash.take_violations(), [crossed]);

        // The last page of an image of an odd size ends with it.
        let flash = NorFlash::new_erased(0x1064, NorFlashConfig::w25q128jv());
        flash.set_wel(true);
        let page = flash.start_program(0x1062, &[1, 2, 3]);
        assert_eq!(page, Some(0x1000..0x1064));
        assert_eq!(flash.snapshot(0x1062, 2), [1, 2]);
        assert_eq!(flash.snapshot(0x1000, 1), [3]);
        assert_eq!(flash.snapshot(0, 1), [0xff]);
    }

    /// The PSP writes any length at once, which is a program for each page.
    #[test]
    fn a_planned_cut_counts_the_pages_of_a_long_write() {
        let flash = NorFlash::new_erased(0x2000, NorFlashConfig::w25q128jv());
        flash.erase_raw(0, 0x1000);
        flash.plan_power_cut(3, 0.5);
        flash.program_raw(0x1f0, &[0; 0x300]);
        assert!(flash.cut_happened());
        assert_eq!(flash.snapshot(0x1f0, 0x190), [0; 0x190]);
        assert_eq!(flash.snapshot(0x380, 0x170), [0xff; 0x170]);
        flash.erase_raw(0, 0x1000);
        assert_eq!(flash.snapshot(0x1f0, 1), [0], "no power");

        // It does not end a command that was running.
        let clock = Clock::new();
        let flash = NorFlash::new_erased(0x2000, NorFlashConfig::w25q128jv());
        flash.set_clock(clock.clone());
        flash.set_wel(true);
        flash.start_program(0x1000, &[0; 4]);
        clock.advance(PAGE_PROGRAM_NS / 2);
        flash.program_raw(0, &[0]);
        assert!(flash.busy());
        flash.power_off();
        assert_eq!(flash.snapshot(0x1000, 4), [0, 0, 0xff, 0xff]);
        assert_eq!(flash.snapshot(0, 1), [0]);
    }

    #[test]
    fn thirty_two_mib_flash_aliases_16_mib_mmap_window() {
        let flash = NorFlash::new_erased(32 * 1024 * 1024, NorFlashConfig::w25q256jv());
        flash.load_slice(0x0000_1000, b"LOW16MB!");
        flash.load_slice(0x0100_1000, b"HI_16MB!");

        // Intel top-of-4GiB 16 MiB window maps flash[16MiB..32MiB] at 0xFF00_0000..0x1_0000_0000.
        let mut intel_win = flash.mmap_window(0xff00_0000, 16 * 1024 * 1024, 32 * 1024 * 1024);
        assert_eq!(intel_win.window_len, MAX_SPI_MMAP_WINDOW);
        let mut buf = [0u8; 8];
        intel_win.peek(0x1000, &mut buf);
        assert_eq!(&buf, b"HI_16MB!");
        assert_eq!(
            intel_win.read(0x1000, Width::B4),
            u64::from(u32::from_le_bytes(*b"HI_1"))
        );

        // AMD ROM2 bottom 16 MiB window maps flash[0..16MiB] at 0xFF00_0000..0x1_0000_0000.
        let amd_win = flash.mmap_window(0xff00_0000, 0, 16 * 1024 * 1024);
        amd_win.peek(0x1000, &mut buf);
        assert_eq!(&buf, b"LOW16MB!");
    }

    #[test]
    fn amd_spi100_fifo_rx_after_tx_and_slot_bounds() {
        let clock = Clock::new();
        let flash = NorFlash::new_erased(32 * 1024 * 1024, NorFlashConfig::w25q256jv());
        write_amd_psp_ab(&flash, AmdPspAbLayout::default());
        flash.load_slice(0x0120_0000, b"SLOT_B_DATA!");

        let mut cfg = AmdSpi100Config::phoenix();
        cfg.cycle_delay_ns = 500;
        cfg.protected_ranges
            .push(("COREBOOT_A".into(), 0x0004_0000..0x0100_0000));
        let mut spi = AmdSpi100Controller::new(cfg, flash.clone(), clock.clone());

        // 4-byte READ (0x13) at 0x0120_0000 (above 16 MiB)
        spi.write(0x45, Width::B1, 0x13);
        spi.write(0x48, Width::B1, 4); // tx = 4 addr bytes
        spi.write(0x4b, Width::B1, 12); // rx = 12 bytes
        spi.write(
            0x80,
            Width::B4,
            u64::from(u32::from_le_bytes([0x01, 0x20, 0x00, 0x00])),
        );
        spi.write(0x47, Width::B1, 0x80); // trigger
        assert_ne!(spi.read(0x4c, Width::B4) & (1 << 31), 0); // BUSY
        clock.advance(500);
        spi.tick();
        assert_eq!(spi.read(0x4c, Width::B4) & (1 << 31), 0);

        // RX data sits at FIFO_BASE + tx (0x84..0x90)
        let mut out = [0u8; 12];
        for (i, slot) in out.iter_mut().enumerate() {
            *slot = spi.read(0x84 + i as u64, Width::B1) as u8;
        }
        assert_eq!(&out, b"SLOT_B_DATA!");

        // Attempting to erase inside protected Slot A (0x0005_0000) triggers SlotBoundsViolation.
        spi.write(0x45, Width::B1, 0x06); // WREN
        spi.write(0x48, Width::B1, 0);
        spi.write(0x4b, Width::B1, 0);
        spi.write(0x47, Width::B1, 0x80);
        clock.advance(500);
        spi.tick();

        spi.write(0x45, Width::B1, 0x21); // 4B 4K erase
        spi.write(0x48, Width::B1, 4);
        spi.write(0x4b, Width::B1, 0);
        spi.write(
            0x80,
            Width::B4,
            u64::from(u32::from_le_bytes([0x00, 0x05, 0x00, 0x00])),
        );
        spi.write(0x47, Width::B1, 0x80);
        clock.advance(500);
        spi.tick();
        assert!(spi.take_violations().iter().any(|v| matches!(
            v,
            SpiViolation::SlotBoundsViolation { range, .. } if range == "COREBOOT_A"
        )));
    }

    /// The status register is the only thing that tells AMD firmware when the
    /// chip is done.
    #[test]
    fn amd_firmware_has_to_wait_for_the_chip() {
        let clock = Clock::new();
        let flash = NorFlash::new_erased(16 << 20, NorFlashConfig::w25q128jv());
        let mut spi =
            AmdSpi100Controller::new(AmdSpi100Config::sp3(0), flash.clone(), clock.clone());
        let mut run = |opcode: u64, tx: &[u8], rx: u64| {
            for (at, &byte) in (0x80..).zip(tx) {
                spi.write(at, Width::B1, byte.into());
            }
            spi.write(0x45, Width::B1, opcode);
            spi.write(0x48, Width::B1, tx.len() as u64);
            spi.write(0x4b, Width::B1, rx);
            spi.write(0x47, Width::B1, 0x80);
            spi.read(0x80 + tx.len() as u64, Width::B1)
        };
        run(0x06, &[], 0);
        run(0xd8, &[0, 0, 0], 0);
        assert_eq!(run(0x05, &[], 1), 1, "WIP");
        run(0x06, &[], 0);
        run(0x02, &[0, 0, 0, 0xaa], 0);
        assert_eq!(flash.snapshot(0, 1), [0xff], "ignored");
        assert_eq!(
            flash.take_violations(),
            [0x06, 0x02].map(|opcode| SpiViolation::CommandWhileBusy { opcode })
        );
        clock.advance(Erase::Block64K.duration_ns());
        assert_eq!(run(0x05, &[], 1), 0);
        run(0x06, &[], 0);
        run(0x02, &[0, 0, 0, 0xaa], 0);
        assert_eq!(flash.snapshot(0, 1), [0xaa]);
        assert_eq!(flash.take_violations(), []);
    }

    #[test]
    fn intel_hardware_sequencing_waits_for_the_chip() {
        let clock = Clock::new();
        let flash = NorFlash::new_erased(16 << 20, NorFlashConfig::w25q128jv());
        let mut cfg = IntelSpiConfig::pch100_visible();
        cfg.bios_cntl_init = BIOS_CNTL_BWE;
        cfg.cycle_delay_ns = 0;
        (cfg.flockdn, cfg.sseq_lockdn) = (false, false);
        let mut spi = IntelSpiController::new(cfg, flash.clone(), clock.clone());
        let (scip, done) = (1 << 5, 1);
        for (cycle, duration) in [
            ((3 << 8) | (2 << 1), PAGE_PROGRAM_NS),
            (3 << 1, Erase::Sector4K.duration_ns()),
        ] {
            spi.write(0x04, Width::B2, done);
            spi.write(0x08, Width::B4, 0x2000);
            spi.write(0x06, Width::B2, cycle | 1);
            assert_eq!(spi.read(0x04, Width::B2) & (scip | done), scip);
            clock.advance(duration);
            assert_eq!(spi.read(0x04, Width::B2) & (scip | done), done);
        }
        assert_eq!((flash.program_count(), flash.erase_count()), (1, 1));
        assert_eq!(spi.take_violations(), []);

        // A software cycle meanwhile does not end it. RDSR is in the menu.
        spi.write(0xa8, Width::B1, 0x05);
        spi.write(0x04, Width::B2, done);
        spi.write(0x06, Width::B2, (3 << 1) | 1);
        spi.write(0xa1, Width::B2, 1 << 14 | 1 << 1);
        assert_eq!(spi.read(0xa0, Width::B1) & 0b101, 0b100, "FDONE");
        assert_eq!(spi.read(0x10, Width::B1), 1, "WIP");
        assert_eq!(spi.read(0x04, Width::B2) & (scip | done), scip);
        clock.advance(Erase::Sector4K.duration_ns());
        assert_eq!(spi.read(0x04, Width::B2) & (scip | done), done);
    }

    #[test]
    fn amd_spi100_wrapped_bounds_rom_page_and_restricted_lock() {
        let clock = Clock::new();
        let flash = NorFlash::new_erased(16 * 1024 * 1024, NorFlashConfig::w25q128jv());
        let mut cfg = AmdSpi100Config::sp3(1);
        cfg.protected_ranges.push(("SLOT_A".into(), 0x0..0x1000));
        let mut spi = AmdSpi100Controller::new(cfg, flash.clone(), clock);

        // SPIx5C is independent of the flash chip's WREAR/EAR register.
        assert_eq!(spi.rom_page(), 1);
        assert_eq!(flash.ext_addr(), 0);

        // 4B Page Program at 0x0100_0000 wraps modulo 16 MiB to byte 0 (inside SLOT_A).
        spi.write(0x45, Width::B1, 0x06); // WREN
        spi.write(0x48, Width::B1, 0);
        spi.write(0x4b, Width::B1, 0);
        spi.write(0x47, Width::B1, 0x80);

        spi.write(0x45, Width::B1, 0x12); // 4B Page Program
        spi.write(0x48, Width::B1, 8);
        spi.write(0x4b, Width::B1, 0);
        spi.write(
            0x80,
            Width::B4,
            u64::from(u32::from_le_bytes([0x01, 0x00, 0x00, 0x00])),
        );
        spi.write(0x84, Width::B4, 0xdead_beef);
        spi.write(0x47, Width::B1, 0x80);
        assert_eq!(spi.stats().programs, 0);
        assert_eq!(spi.stats().illegal_accesses, 1);
        let mut b0 = [0u8; 4];
        flash.read_raw(0, &mut b0);
        assert_eq!(b0, [0xff; 4]);

        // Restricted opcodes block execution and cannot be cleared once locked.
        spi.write(0x04, Width::B1, 0x20);
        spi.set_write_protected(true);
        spi.write(0x04, Width::B1, 0x00);
        assert_eq!(spi.read(0x04, Width::B1), 0x20);

        // SPIx00 byte-2 bit 7 (SpiHostAccessRomEn) is write-0-only.
        assert_ne!(spi.read(0x02, Width::B1) & 0x80, 0);
        spi.write(0x02, Width::B1, 0x00);
        assert_eq!(spi.read(0x02, Width::B1) & 0x80, 0);
        spi.write(0x02, Width::B1, 0x80);
        assert_eq!(spi.read(0x02, Width::B1) & 0x80, 0);
    }

    /// The order of MSI's AmdSpiRomProtectDxe, and FlashDriverSmm opening it.
    #[test]
    fn only_smm_writes_a_flash_with_locked_protection() {
        let flash = NorFlash::new_erased(16 << 20, NorFlashConfig::w25q128jv());
        let mut spi = AmdSpi100Controller::new(AmdSpi100Config::zeppelin(), flash, Clock::new());
        let mut lpc = spi.rom_protect();
        spi.write(0x1d, Width::B1, 0x08);
        spi.write(0x1d, Width::B1, 0x28);
        lpc.write(0, Width::B4, 0xff00_05ff);
        let mut erase = |smm: bool, open: bool| {
            spi.set_smm(smm);
            if open {
                lpc.write(0, Width::B4, 0);
                spi.write(0x1d, Width::B1, 0x08);
                spi.write(0x1d, Width::B1, 0x00);
            }
            let erases = spi.stats().erases_4k;
            for (opcode, tx) in [(0x06, 0), (0x20, 3)] {
                spi.write(0x45, Width::B1, opcode);
                spi.write(0x48, Width::B1, tx);
                spi.write(0x4b, Width::B1, 0);
                spi.write(0x47, Width::B1, 0x80);
            }
            spi.stats().erases_4k - erases
        };
        assert_eq!(erase(false, false), 0);
        assert_eq!(erase(false, true), 0, "the lock holds outside SMM");
        assert_eq!(erase(true, false), 0, "SMM has to open it");
        assert_eq!(erase(true, true), 1);

        // Without ROM access the host can't lift the opcode's restriction.
        spi.set_smm(false);
        spi.write(0x09, Width::B1, 0x06);
        spi.write(0x02, Width::B1, 0x00);
        spi.write(0x09, Width::B1, 0x00);
        spi.write(0x02, Width::B1, 0xc0);
        assert_eq!(spi.read(0x09, Width::B1), 0x06);
        assert_eq!(spi.read(0x02, Width::B1) & 0xc0, 0);
        spi.set_smm(true);
        spi.write(0x02, Width::B1, 0xc0);
        spi.write(0x09, Width::B1, 0x00);
        assert_eq!(spi.read(0x09, Width::B1), 0);
    }
}
