//! Typed Intel GbE hardware models and configuration.

/// Integrated or discrete PHY generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhyGen {
    /// M88E1111 / M88E1141 (82573L).
    M88,
    I350,
    I210,
    Hv82578,
    /// Discrete 82574 BM PHY.
    Bm,
    /// ICH9 BM with page-zero MII on MDIO address 2.
    IntegratedBm,
    /// IGP03E1000 (ICH8 / 82566).
    Igp3,
    /// 82577 HV PHY (5-series PCH, PHY ID `0x0154_0050`).
    Hv82577,
    /// 82579 HV PHY (6-series PCH2, PHY ID `0x0154_0090`).
    Hv82579,
    /// I217 / I218 / I219 PHY (HV addressing + ULP pages 769/770/779).
    I217,
}

impl PhyGen {
    pub const fn phy_id(self) -> (u16, u16) {
        match self {
            Self::M88 => (0x0141, 0x0CC0),
            Self::I350 => (0x0154, 0x03b0),
            Self::I210 => (0x0141, 0x0c00),
            Self::Hv82578 => (0x004d, 0xd040),
            Self::Bm | Self::IntegratedBm => (0x0141, 0x0CB1),
            Self::Igp3 => (0x02A8, 0x0390),
            Self::Hv82577 => (0x0154, 0x0050),
            Self::Hv82579 => (0x0154, 0x0090),
            Self::I217 => (0x0154, 0x00A0),
        }
    }
}

/// Non-volatile memory transport exposed by the MAC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NvmKind {
    /// Discrete SPI/Microwire EEPROM via EERD / EECD.
    Eerd,
    /// Address loaded from internal NVM, no external EEPROM access.
    Flashless,
    /// ICH8–LPT GbE flash controller in PCI BAR1 (4 KiB).
    FlashBar1,
    /// SPT+ GbE flash controller embedded at BAR0 offset 0xE000.
    FlashBar0E000,
}

/// Active GbE flash bank on ICH/PCH/SPT controllers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum NvmBank {
    #[default]
    Bank0,
    Bank1,
}

/// Negotiated Ethernet link mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LinkMode {
    Down,
    Speed10Full,
    Speed100Full,
    #[default]
    Speed1000Full,
}

impl LinkMode {
    pub const fn is_up(self) -> bool {
        !matches!(self, Self::Down)
    }

    /// MAC STATUS.SPEED encoding (`00`=10M, `01`=100M, `10`=1000M).
    pub const fn mac_speed_code(self) -> u32 {
        match self {
            Self::Down | Self::Speed10Full => 0,
            Self::Speed100Full => 1,
            Self::Speed1000Full => 2,
        }
    }
}

/// Initial SPT Ultra-Low-Power state at power-on / handoff.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum UlpBoot {
    #[default]
    Disabled,
    Active,
}

/// Management Engine presence on SPT+ platforms.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MeMode {
    #[default]
    Absent,
    Present,
}

/// Supported Intel GbE controller families.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MacFamily {
    /// PCI 82540EM with the original 8254x EERD encoding.
    Discrete82540Em,
    /// 82573L discrete PCIe GbE.
    Discrete82573L,
    /// 82574L discrete PCIe GbE.
    Discrete82574L,
    /// I210 discrete PCIe GbE (8086:1533, onboard on Tyan S8040).
    DiscreteI210,
    DiscreteI210Flashless,
    DiscreteI211,
    DiscreteI350,
    Discrete82576,
    /// ICH8 integrated GbE (82566MM/DM).
    Ich8,
    /// ICH9 integrated GbE (82567LM/LF).
    Ich9,
    /// 5-series PCH integrated GbE (82577LM/LC).
    Pch,
    /// 6-series PCH2 integrated GbE (82579LM/V).
    Pch2,
    /// 8-series LPT integrated GbE (I217-LM/V).
    Lpt,
    /// 100-series SPT+ integrated GbE (I219-LM/V).
    Spt {
        ulp: UlpBoot,
        me: MeMode,
    },
}

/// Static hardware specification derived from [`MacFamily`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MacSpec {
    pub device_id: u16,
    pub revision: u8,
    pub phy: PhyGen,
    pub nvm: NvmKind,
    /// Offset 0x0010 is EECD on discrete/ICH8/ICH9; FEXTNVM6 on PCH/PCH2/LPT/SPT.
    pub has_eecd: bool,
    /// Offset 0x0028 is FEXTNVM on ICH/PCH/SPT; FCAL on discrete.
    pub has_fextnvm: bool,
    /// PCH+ uses STATUS.LAN_INIT_DONE after reset instead of EECD.AUTO_RD.
    pub uses_lan_init_done: bool,
    /// ICH/PCH/SPT uses EXTCNF_CTRL.SWFLAG for PHY/MAC reset synchronization.
    pub has_swflag: bool,
    /// Bit 31 of ICR says that it interrupts, and a read then clears it. The
    /// 82540 has no such bit, and any read clears its causes.
    pub icr_int_asserted: bool,
}

impl MacFamily {
    pub const fn spec(self) -> MacSpec {
        match self {
            Self::Discrete82540Em => MacSpec {
                device_id: 0x100e,
                revision: 2,
                icr_int_asserted: false,
                ..Self::Discrete82573L.spec()
            },
            Self::Discrete82573L => MacSpec {
                device_id: 0x109A,
                revision: 0x00,
                phy: PhyGen::M88,
                nvm: NvmKind::Eerd,
                has_eecd: true,
                has_fextnvm: false,
                uses_lan_init_done: false,
                has_swflag: false,
                icr_int_asserted: true,
            },
            Self::Discrete82574L => MacSpec {
                device_id: 0x10D3,
                revision: 0x00,
                phy: PhyGen::Bm,
                nvm: NvmKind::Eerd,
                has_eecd: true,
                has_fextnvm: false,
                uses_lan_init_done: false,
                has_swflag: false,
                icr_int_asserted: true,
            },
            Self::Discrete82576 => MacSpec {
                device_id: 0x10c9,
                ..Self::Discrete82573L.spec()
            },
            Self::DiscreteI350 => MacSpec {
                device_id: 0x1521,
                phy: PhyGen::I350,
                ..Self::DiscreteI210.spec()
            },
            Self::DiscreteI210Flashless => MacSpec {
                device_id: 0x157b,
                nvm: NvmKind::Flashless,
                ..Self::DiscreteI210.spec()
            },
            Self::DiscreteI211 => MacSpec {
                device_id: 0x1539,
                ..Self::DiscreteI210Flashless.spec()
            },
            Self::DiscreteI210 => MacSpec {
                device_id: 0x1533,
                revision: 0x03,
                phy: PhyGen::I210,
                nvm: NvmKind::Eerd,
                has_eecd: true,
                has_fextnvm: false,
                uses_lan_init_done: false,
                has_swflag: false,
                icr_int_asserted: true,
            },
            Self::Ich8 => MacSpec {
                device_id: 0x1049,
                revision: 0x03,
                phy: PhyGen::Igp3,
                nvm: NvmKind::FlashBar1,
                has_eecd: true,
                has_fextnvm: true,
                uses_lan_init_done: false,
                has_swflag: true,
                icr_int_asserted: true,
            },
            Self::Ich9 => MacSpec {
                device_id: 0x10F5,
                revision: 0x03,
                phy: PhyGen::Igp3,
                nvm: NvmKind::FlashBar1,
                has_eecd: true,
                has_fextnvm: true,
                uses_lan_init_done: false,
                has_swflag: true,
                icr_int_asserted: true,
            },
            Self::Pch => MacSpec {
                device_id: 0x10EA,
                revision: 0x06,
                phy: PhyGen::Hv82577,
                nvm: NvmKind::FlashBar1,
                has_eecd: false,
                has_fextnvm: true,
                uses_lan_init_done: true,
                has_swflag: true,
                icr_int_asserted: true,
            },
            Self::Pch2 => MacSpec {
                device_id: 0x1502,
                revision: 0x04,
                phy: PhyGen::Hv82579,
                nvm: NvmKind::FlashBar1,
                has_eecd: false,
                has_fextnvm: true,
                uses_lan_init_done: true,
                has_swflag: true,
                icr_int_asserted: true,
            },
            Self::Lpt => MacSpec {
                device_id: 0x153A,
                revision: 0x04,
                phy: PhyGen::I217,
                nvm: NvmKind::FlashBar1,
                has_eecd: false,
                has_fextnvm: true,
                uses_lan_init_done: true,
                has_swflag: true,
                icr_int_asserted: true,
            },
            Self::Spt { .. } => MacSpec {
                device_id: 0x156F,
                revision: 0x21,
                phy: PhyGen::I217,
                nvm: NvmKind::FlashBar0E000,
                has_eecd: false,
                has_fextnvm: true,
                uses_lan_init_done: true,
                has_swflag: true,
                icr_int_asserted: true,
            },
        }
    }

    pub const fn ulp_boot(self) -> UlpBoot {
        match self {
            Self::Spt { ulp, .. } => ulp,
            _ => UlpBoot::Disabled,
        }
    }

    pub const fn me_mode(self) -> MeMode {
        match self {
            Self::Spt { me, .. } => me,
            _ => MeMode::Absent,
        }
    }

    pub const fn is_igb(self) -> bool {
        matches!(
            self,
            Self::Discrete82576
                | Self::DiscreteI350
                | Self::DiscreteI210
                | Self::DiscreteI210Flashless
                | Self::DiscreteI211
        )
    }

    pub const fn is_spt(self) -> bool {
        matches!(self, Self::Spt { .. })
    }
}

/// Construction configuration for [`crate::IntelGbE`].
///
/// The hardware personality is immutable once the device is created.
#[derive(Debug, Clone)]
pub struct IntelGbEConfig {
    pub family: MacFamily,
    pub device_id: u16,
    pub mac: [u8; 6],
    pub active_nvm_bank: NvmBank,
    pub link: LinkMode,
    /// Whether power-on auto-read preloads RAL0/RAH0 from NVM.
    /// Set `false` to exercise firmware NVM/flash MAC fallback paths.
    pub ral0_preloaded: bool,
    /// `FWSM.RSPCIPHY`: when `false`, management firmware blocks PHY reset.
    pub fwsm_rspciphy: bool,
    /// When `true`, firmware/ME starts holding `EXTCNF_CTRL.SWFLAG`.
    pub swflag_held_by_fw: bool,
    pub bar0_base: u64,
    pub bar1_base: u64,
    pub interrupt_line: u8,
}

impl IntelGbEConfig {
    pub const fn new(family: MacFamily) -> Self {
        let spec = family.spec();
        Self {
            family,
            device_id: spec.device_id,
            mac: [0x52, 0x54, 0x00, 0x12, 0x34, 0x56],
            active_nvm_bank: NvmBank::Bank0,
            link: LinkMode::Speed1000Full,
            ral0_preloaded: true,
            fwsm_rspciphy: true,
            swflag_held_by_fw: false,
            bar0_base: 0xF000_0000,
            bar1_base: 0xF002_0000,
            interrupt_line: 11,
        }
    }

    /// Resolve the PHY after PCI identity overrides. Only integrated BM uses
    /// the split MDIO map; the discrete 82574 uses address 1 for basic MII.
    pub const fn phy(&self) -> PhyGen {
        match (self.family, self.device_id) {
            (MacFamily::Pch, 0x10ef | 0x10f0) => PhyGen::Hv82578,
            (MacFamily::Ich9, 0x10e5) => PhyGen::IntegratedBm,
            _ => self.family.spec().phy,
        }
    }

    pub const fn with_device_id(mut self, device_id: u16) -> Self {
        self.device_id = device_id;
        self
    }

    pub const fn with_mac(mut self, mac: [u8; 6]) -> Self {
        self.mac = mac;
        self
    }

    pub const fn with_active_nvm_bank(mut self, bank: NvmBank) -> Self {
        self.active_nvm_bank = bank;
        self
    }

    pub const fn with_link(mut self, link: LinkMode) -> Self {
        self.link = link;
        self
    }

    pub const fn with_ral0_preloaded(mut self, preloaded: bool) -> Self {
        self.ral0_preloaded = preloaded;
        self
    }

    pub const fn with_fwsm_rspciphy(mut self, allowed: bool) -> Self {
        self.fwsm_rspciphy = allowed;
        self
    }

    pub const fn with_swflag_held_by_fw(mut self, held: bool) -> Self {
        self.swflag_held_by_fw = held;
        self
    }

    pub const fn with_bar0_base(mut self, base: u64) -> Self {
        self.bar0_base = base;
        self
    }

    pub const fn with_bar1_base(mut self, base: u64) -> Self {
        self.bar1_base = base;
        self
    }

    pub const fn with_interrupt_line(mut self, irq: u8) -> Self {
        self.interrupt_line = irq;
        self
    }
}
