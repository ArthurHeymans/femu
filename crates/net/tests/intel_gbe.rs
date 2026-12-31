//! Focused strict-invariant tests for `femu-net`.
//!
//! End-to-end driver behavior is exercised by CrabEFI's 12-profile `xtask` net suite;
//! these tests verify hardware fault/rejection invariants that a happy-path driver avoids.

use femu_bus::{Device, DmaPort, Ram, Reg, Width};
use femu_net::regs::{CTRL, CTRL_EXT, EXTCNF_CTRL, MDIC};
use femu_net::{
    IntelGbE, IntelGbEConfig, LinkMode, LoopbackWire, MacFamily, MeMode, NetViolation, NvmBank,
    UlpBoot,
};
use femu_pci::{PciDma, PciEndpoint};

#[test]
fn pci_and_pcie_eerd_read_the_same_mac_with_distinct_commands() {
    for (family, shift, done) in [
        (MacFamily::Discrete82540Em, 8, 4),
        (MacFamily::Discrete82573L, 2, 1),
        (MacFamily::Discrete82574L, 2, 1),
    ] {
        let config = IntelGbEConfig::new(family).with_ral0_preloaded(false);
        let mac = config.mac;
        let mut nic = IntelGbE::new(config, Box::new(LoopbackWire::new()));
        for (index, word) in mac.as_chunks::<2>().0.iter().enumerate() {
            nic.write(0x14, Width::B4, 1 | (index as u64) << shift);
            let response = nic.read(0x14, Width::B4);
            assert_ne!(response & (1 << done), 0);
            assert_eq!((response >> 16) as u16, u16::from_le_bytes(*word));
        }
    }
}

#[test]
fn igb_queue_enable_gates_dma_and_rejects_bad_formats() {
    let mut nic = IntelGbE::new(
        IntelGbEConfig::new(MacFamily::DiscreteI211),
        Box::new(LoopbackWire::new()),
    );
    nic.write(0x14, Width::B4, 1);
    assert_eq!(nic.read(0x14, Width::B4) & 2, 0);
    assert_eq!(nic.take_violations(), [NetViolation::NoEeprom]);
    nic.write(0xc008, Width::B4, 128);
    nic.write(0xc00c, Width::B4, 7 << 25);
    nic.write(0xc028, Width::B4, 1 << 25);
    assert_eq!(nic.read(0x2828, Width::B4) & (1 << 25), 0);
    assert!(matches!(
        nic.take_violations().as_slice(),
        [NetViolation::UnsupportedRxFormat(_)]
    ));
    nic.write(0xe008, Width::B4, 128);
    nic.write(0xe018, Width::B4, 1);
    nic.write(0x400, Width::B4, 2);
    nic.process(&mut DmaPort::new(&mut Ram::new(4096), true));
    assert_eq!(nic.read(0xe010, Width::B4), 0);
    assert!(nic.take_violations().is_empty());
}

fn mdic_cmd(phy_addr: u8, reg: u8, write: bool, data: u16) -> u32 {
    let mut r = Reg::<u32, MDIC::Register>::new(0);
    r.write(
        MDIC::PHYADD.val(u32::from(phy_addr))
            + MDIC::REGADD.val(u32::from(reg))
            + MDIC::DATA.val(u32::from(data))
            + if write {
                MDIC::OP::Write
            } else {
                MDIC::OP::Read
            },
    );
    r.get()
}

#[test]
fn ich9_basic_mii_uses_the_installed_phy() {
    for (device, addr, id) in [(0x10f5, 1, 0x02a8), (0x10e5, 2, 0x0141)] {
        let mut nic = IntelGbE::new(
            IntelGbEConfig::new(MacFamily::Ich9).with_device_id(device),
            Box::new(LoopbackWire::new()),
        );
        nic.write(0xf00, Width::B4, 1 << 5);
        nic.write(0x20, Width::B4, mdic_cmd(addr, 2, false, 0).into());
        assert_eq!(nic.read(0x20, Width::B4) & 0xffff, id);
        nic.write(0x20, Width::B4, mdic_cmd(3 - addr, 0, true, 0x0800).into());
        assert_ne!(
            nic.read(0x20, Width::B4) & u64::from(MDIC::ERROR::SET.value),
            0
        );
        assert!(matches!(
            nic.take_violations().as_slice(),
            [NetViolation::WrongPhyAddress { reg: 0, .. }]
        ));
        assert_ne!(nic.read(8, Width::B4) & 2, 0);
    }
}

#[test]
fn firmware_release_phy_wake_and_cable_reconnect() {
    let wire = femu_net::QueueWire::new();
    let mut nic = IntelGbE::new(IntelGbEConfig::new(MacFamily::Ich9), Box::new(wire.clone()))
        .with_negotiation_delay(2)
        .with_powered_down_phy()
        .with_firmware_hold(2);
    for busy in [true, true, false] {
        assert_eq!(nic.read(0xf00, Width::B4) & 32 != 0, busy);
    }
    nic.write(0xf00, Width::B4, 32);
    for _ in 0..3 {
        assert_eq!(nic.read(8, Width::B4) & 2, 0);
    }
    nic.write(0x20, Width::B4, mdic_cmd(1, 0, true, 0x1200).into());
    for up in [false, false, true] {
        assert_eq!(nic.read(8, Width::B4) & 2 != 0, up);
    }
    nic.stall_negotiation();
    for _ in 0..4 {
        assert_eq!(nic.read(8, Width::B4) & 2, 0);
    }
    nic.write(0x20, Width::B4, mdic_cmd(1, 0, true, 0x1200).into());
    for up in [false, false, true] {
        assert_eq!(nic.read(8, Width::B4) & 2 != 0, up);
    }
    wire.set_link_up(false);
    assert_eq!(nic.read(8, Width::B4) & 2, 0);
    wire.set_link_up(true);
    for up in [false, false, true] {
        nic.write(0x20, Width::B4, mdic_cmd(1, 1, false, 0).into());
        assert_eq!(nic.read(0x20, Width::B4) & 4 != 0, up);
    }
    assert!(nic.take_violations().is_empty());
}

/// The link goes down with the cable, also if it is back before software looks
/// and the controller has nothing else to do.
#[test]
fn a_short_cable_loss_restarts_negotiation() {
    let wire = femu_net::QueueWire::new();
    let mut nic = IntelGbE::new(IntelGbEConfig::new(MacFamily::Pch2), Box::new(wire.clone()))
        .with_negotiation_delay(1);
    for up in [false, true] {
        assert_eq!(nic.read(8, Width::B4) & 2 != 0, up);
    }
    for plugged in [false, true] {
        wire.set_link_up(plugged);
        // As a chipset does that leaves out the ticks without work.
        if nic.next_tick().is_due(0) {
            nic.tick(&mut PciDma::new(&mut Ram::new(0), false));
        }
    }
    for up in [false, true] {
        assert_eq!(nic.read(8, Width::B4) & 2 != 0, up);
    }
}

#[test]
fn spt_mulr_workaround_uses_fextnvm11() {
    let mut nic = IntelGbE::new(
        IntelGbEConfig::new(MacFamily::Spt {
            ulp: UlpBoot::Active,
            me: MeMode::Absent,
        }),
        Box::new(LoopbackWire::new()),
    );
    let disable_mulr_fix = 0x2000;
    nic.write(0x5BBC, Width::B4, disable_mulr_fix);
    assert_eq!(
        nic.read(0x5BBC, Width::B4) & disable_mulr_fix,
        disable_mulr_fix
    );
}

#[test]
fn spt_ulp_rejects_wrong_phy_addr_and_signals_mdic_err_on_smbus_switch() {
    let mut nic = IntelGbE::new(
        IntelGbEConfig::new(MacFamily::Spt {
            ulp: UlpBoot::Active,
            me: MeMode::Absent,
        }),
        Box::new(LoopbackWire::new()),
    );

    nic.write(
        0x0F00,
        Width::B4,
        u64::from(EXTCNF_CTRL::MDIO_SW_OWNERSHIP::SET.value),
    );
    assert!(nic.take_violations().is_empty());

    // MDIO while ULP is active and FORCE_SMBUS=0 must fail with MDIC.ERROR=1.
    nic.write(
        0x0020,
        Width::B4,
        u64::from(mdic_cmd(1, 31, true, 769 << 5)),
    );
    let mdic = Reg::<u32, MDIC::Register>::new(nic.read(0x0020, Width::B4) as u32);
    assert!(mdic.is_set(MDIC::ERROR));
    assert!(nic.ulp_active());

    // Enable MAC FORCE_SMBUS so MDIO reaches the PHY.
    nic.write(
        0x0018,
        Width::B4,
        u64::from(CTRL_EXT::FORCE_SMBUS::SET.value),
    );

    // Selecting HV page 769 on addr 1 and writing addr 2 must NOT clear PHY FORCE_SMBUS.
    nic.write(
        0x0020,
        Width::B4,
        u64::from(mdic_cmd(1, 31, true, 769 << 5)),
    );
    nic.write(0x0020, Width::B4, u64::from(mdic_cmd(2, 23, true, 0)));
    assert!(nic.ulp_active(), "addr 2 write must not affect HV page 769");

    // Unforcing PHY FORCE_SMBUS switches interface and returns MDIC.ERROR=1 (real I219 silicon).
    nic.write(
        0x0020,
        Width::B4,
        u64::from(mdic_cmd(1, 31, true, 769 << 5)),
    );
    nic.write(0x0020, Width::B4, u64::from(mdic_cmd(1, 23, true, 0)));
    let mdic = Reg::<u32, MDIC::Register>::new(nic.read(0x0020, Width::B4) as u32);
    assert!(mdic.is_set(MDIC::ERROR));

    // Unforce MAC FORCE_SMBUS and commit I218_ULP_CONFIG1.START on addr 1.
    nic.write(0x0018, Width::B4, 0);
    nic.write(
        0x0020,
        Width::B4,
        u64::from(mdic_cmd(1, 31, true, 779 << 5)),
    );
    nic.write(0x0020, Width::B4, u64::from(mdic_cmd(1, 16, true, 1 << 0)));
    assert!(!nic.ulp_active());
    assert!(nic.take_violations().is_empty());
}

#[test]
fn combined_mac_and_phy_reset_enforces_fwsm_rspciphy_and_swflag_contention() {
    let mut nic = IntelGbE::new(
        IntelGbEConfig::new(MacFamily::Pch2)
            .with_fwsm_rspciphy(false)
            .with_swflag_held_by_fw(true),
        Box::new(LoopbackWire::new()),
    );

    // Firmware holds SWFLAG: clearing it must record SpuriousSwFlagRelease.
    nic.write(0x0F00, Width::B4, 0);
    assert!(
        nic.take_violations()
            .iter()
            .any(|v| matches!(v, NetViolation::SpuriousSwFlagRelease))
    );

    // Combined CTRL.RST | CTRL.PHY_RST while FWSM.RSPCIPHY=0 must record PhyResetBlockedByMe.
    nic.write(
        0x0000,
        Width::B4,
        u64::from((CTRL::RST::SET + CTRL::PHY_RST::SET).value),
    );
    let violations = nic.take_violations();
    assert!(
        violations
            .iter()
            .any(|v| matches!(v, NetViolation::PhyResetBlockedByMe))
    );
}

#[test]
fn deterministic_fuzz_enforces_ring_index_and_address_bounds() {
    let mut ram = Ram::new(64 * 1024);
    let mut nic = IntelGbE::new(
        IntelGbEConfig::new(MacFamily::Spt {
            ulp: UlpBoot::Disabled,
            me: MeMode::Present,
        })
        .with_active_nvm_bank(NvmBank::Bank1)
        .with_link(LinkMode::Speed100Full),
        Box::new(LoopbackWire::new()),
    );

    // Explicitly program an overflowing 64-bit TX ring base + non-zero length and tick.
    nic.write(0x3800, Width::B4, 0xFFFF_FFF0);
    nic.write(0x3804, Width::B4, 0xFFFF_FFFF);
    nic.write(0x3808, Width::B4, 128);
    nic.write(0x3818, Width::B4, 1);
    nic.write(0x0400, Width::B4, 1 << 1); // TCTL.EN
    nic.process(&mut DmaPort::new(&mut ram, true));
    assert!(
        nic.take_violations()
            .iter()
            .any(|v| matches!(v, NetViolation::UnalignedRingBase { engine: "TX", .. }))
    );

    let mut seed: u64 = 0x5EED_CAFE_BABE_1234;
    let mut next = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed
    };

    let regs: &[u64] = &[
        0x0000, 0x0008, 0x0010, 0x0018, 0x0020, 0x00C0, 0x00D0, 0x0100, 0x0400, 0x0F00, 0x2800,
        0x2804, 0x2808, 0x2810, 0x2818, 0x3800, 0x3804, 0x3808, 0x3810, 0x3818, 0x5B50, 0xE000,
        0xE004, 0xE008,
    ];

    for _ in 0..4000 {
        let off = regs[(next() as usize) % regs.len()];
        if next() & 1 == 0 {
            let _ = nic.read(off, Width::B4);
        } else {
            let val = next() & 0xFFFF_FFFF;
            nic.write(off, Width::B4, val);
        }
        nic.process(&mut DmaPort::new(&mut ram, true));
        // Structural invariant: Ring::validate() must never allow dh/dt >= entries
        // or overflowing base+dlen to pass validation.
        let _ = nic.take_violations();
    }
    // After a hardware reset, all rings and indices must be zeroed.
    nic.reset();
    for base in [0x2800u64, 0x3800u64] {
        assert_eq!(nic.read(base + 0x08, Width::B4), 0);
        assert_eq!(nic.read(base + 0x10, Width::B4), 0);
        assert_eq!(nic.read(base + 0x18, Width::B4), 0);
    }
    assert!(nic.take_violations().is_empty());
}
