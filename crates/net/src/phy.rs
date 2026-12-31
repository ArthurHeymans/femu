//! Intel GbE PHY model (M88, BM, IGP3, HV, I217) and SPT ULP state machine.

use std::collections::BTreeMap;

use crate::model::{LinkMode, MeMode, PhyGen, UlpBoot};

/// Standard IEEE 802.3 Clause 22 register numbers.
const MII_BMCR: u8 = 0;
const MII_BMSR: u8 = 1;
const MII_PHYSID1: u8 = 2;
const MII_PHYSID2: u8 = 3;
const MII_ADVERTISE: u8 = 4;
const MII_LPA: u8 = 5;
const MII_CTRL1000: u8 = 9;
const MII_STAT1000: u8 = 10;
const MII_ESTATUS: u8 = 15;

const M88_PHY_SPEC_STATUS: u8 = 17;
const IGP3_PHY_PORT_STATUS: u8 = 17;
const BM_PHY_PAGE_SELECT: u8 = 22;
const HV_M_STATUS: u8 = 26;
const IGP_PHY_PAGE_SELECT: u8 = 31;

/// HV/I217 ULP pages (addressed at MDIO address 1).
pub const HV_PAGE_CV_SMB_CTRL: u16 = 769;
pub const HV_REG_CV_SMB_CTRL: u8 = 23;

pub const HV_PAGE_PM_CTRL: u16 = 770;
pub const HV_REG_PM_CTRL: u8 = 17;

pub const HV_PAGE_ULP_CONFIG1: u16 = 779;
pub const HV_REG_ULP_CONFIG1: u8 = 16;

const CV_SMB_CTRL_FORCE_SMBUS: u16 = 1 << 0;
const I218_ULP_CONFIG1_START: u16 = 1 << 0;
const I218_ULP_CONFIG1_IND: u16 = 1 << 2;
const I218_ULP_CONFIG1_STICKY_ULP: u16 = 1 << 4;
const I218_ULP_CONFIG1_INBAND_EXIT: u16 = 1 << 5;
const I218_ULP_CONFIG1_WOL_HOST: u16 = 1 << 6;

/// MDIO access rejection reason.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhyError {
    /// MDIO path is disconnected while SPT ULP is active.
    InUlp,
    /// PHY address is invalid for this PHY generation / register.
    WrongAddress,
}

/// Single-owner SPT Ultra-Low-Power state machine.
///
/// Tracks `CTRL_EXT.FORCE_SMBUS` (MAC side) against `CV_SMB_CTRL.FORCE_SMBUS`
/// (PHY side). While ULP is active, MDIO succeeds only when both sides agree.
#[derive(Debug, Clone)]
pub struct UlpMachine {
    active: bool,
    mac_force_smbus: bool,
    phy_force_smbus: bool,
    me_mode: MeMode,
}

impl UlpMachine {
    pub fn new(boot: UlpBoot, me_mode: MeMode) -> Self {
        let active = matches!(boot, UlpBoot::Active);
        Self {
            active,
            mac_force_smbus: false,
            phy_force_smbus: active,
            me_mode,
        }
    }

    pub const fn is_active(&self) -> bool {
        self.active
    }

    pub const fn mac_force_smbus(&self) -> bool {
        self.mac_force_smbus
    }

    pub const fn phy_force_smbus(&self) -> bool {
        self.phy_force_smbus
    }

    /// MDIO is reachable when ULP is off or both MAC and PHY agree on SMBus mode.
    pub const fn mdio_reachable(&self) -> bool {
        !self.active || (self.mac_force_smbus == self.phy_force_smbus)
    }

    pub fn set_mac_force_smbus(&mut self, force: bool) {
        self.mac_force_smbus = force;
    }

    /// ME-assisted ULP exit triggered via `H2ME.ENFORCE_SETTINGS` with `H2ME.ULP = 0`.
    pub fn me_enforce_exit(&mut self) -> bool {
        if self.me_mode != MeMode::Present {
            return false;
        }
        self.active = false;
        self.phy_force_smbus = false;
        true
    }

    fn set_phy_force_smbus(&mut self, force: bool) {
        self.phy_force_smbus = force;
    }

    fn commit_reset_ulp(&mut self) {
        self.active = false;
        self.phy_force_smbus = false;
    }
}

/// Stateful Ethernet PHY model.
#[derive(Debug, Clone)]
pub struct IntelPhy {
    kind: PhyGen,
    link: LinkMode,
    target: LinkMode,
    cable: bool,
    negotiation_polls: u32,
    remaining: Option<u32>,
    ulp: UlpMachine,
    /// Page selected on MDIO address 1 (IGP/BM/HV high pages via reg 31, or M88 via reg 22).
    page_addr1: u16,
    /// Page selected on MDIO address 2 (BM low pages via reg 22).
    page_addr2: u16,
    /// Backing storage keyed by `(phy_addr, page, reg)`.
    regs: BTreeMap<(u8, u16, u8), u16>,
    /// Clause 22 control register.
    bmcr: u16,
    advertise: u16,
    ctrl1000: u16,
}

impl IntelPhy {
    pub fn new(kind: PhyGen, link: LinkMode, ulp_boot: UlpBoot, me_mode: MeMode) -> Self {
        let mut phy = Self {
            kind,
            link,
            target: link,
            cable: true,
            negotiation_polls: 0,
            remaining: Some(0),
            ulp: UlpMachine::new(ulp_boot, me_mode),
            page_addr1: 0,
            page_addr2: 0,
            regs: BTreeMap::new(),
            bmcr: 0x1140, // Auto-neg enabled, 1000M FD
            advertise: 0x0DE1,
            ctrl1000: 0x0300,
        };
        phy.init_ulp_regs();
        phy
    }

    fn init_ulp_regs(&mut self) {
        if self.ulp.is_active() {
            self.regs.insert(
                (1, HV_PAGE_CV_SMB_CTRL, HV_REG_CV_SMB_CTRL),
                CV_SMB_CTRL_FORCE_SMBUS,
            );
            self.regs.insert(
                (1, HV_PAGE_ULP_CONFIG1, HV_REG_ULP_CONFIG1),
                I218_ULP_CONFIG1_START
                    | I218_ULP_CONFIG1_IND
                    | I218_ULP_CONFIG1_STICKY_ULP
                    | I218_ULP_CONFIG1_INBAND_EXIT
                    | I218_ULP_CONFIG1_WOL_HOST,
            );
            self.regs
                .insert((1, HV_PAGE_PM_CTRL, HV_REG_PM_CTRL), 0x0001);
        }
    }

    pub fn ulp(&self) -> &UlpMachine {
        &self.ulp
    }

    pub fn ulp_mut(&mut self) -> &mut UlpMachine {
        &mut self.ulp
    }

    pub fn link(&self) -> LinkMode {
        self.link
    }

    pub fn set_link(&mut self, link: LinkMode) {
        self.target = link;
        self.delay_negotiation(self.negotiation_polls);
    }

    fn refresh(&mut self) {
        self.link = if self.cable && self.remaining == Some(0) && self.bmcr & (1 << 11) == 0 {
            self.target
        } else {
            LinkMode::Down
        };
    }

    /// Whether the cable was connected at the last look.
    pub(crate) fn cable(&self) -> bool {
        self.cable
    }

    pub(crate) fn set_cable(&mut self, connected: bool) {
        if connected != self.cable {
            self.cable = connected;
            self.delay_negotiation(self.negotiation_polls);
        }
    }

    pub(crate) fn delay_negotiation(&mut self, polls: u32) {
        self.negotiation_polls = polls;
        self.remaining = Some(if self.bmcr & (1 << 12) != 0 { polls } else { 0 });
        self.refresh();
    }

    pub(crate) fn poll_link(&mut self) {
        if self.cable && self.bmcr & (1 << 11) == 0 {
            self.remaining = self.remaining.map(|n| n.saturating_sub(1));
            self.refresh();
        }
    }

    pub(crate) fn stall_negotiation(&mut self) {
        self.remaining = None;
        self.refresh();
    }

    pub(crate) fn power_down(&mut self) {
        self.bmcr |= 1 << 11;
        self.refresh();
    }

    pub fn reset(&mut self) {
        self.page_addr1 = 0;
        self.page_addr2 = 0;
        self.bmcr = 0x1140;
        self.delay_negotiation(self.negotiation_polls);
        self.advertise = 0x0DE1;
        self.ctrl1000 = 0x0300;
    }

    /// Perform an MDIO read.
    pub fn read(&mut self, phy_addr: u8, reg: u8) -> Result<u16, PhyError> {
        if !self.ulp.mdio_reachable() {
            return Err(PhyError::InUlp);
        }
        self.validate_addr(phy_addr, reg)?;

        match self.kind {
            PhyGen::M88 | PhyGen::I210 | PhyGen::I350 => {
                if reg == BM_PHY_PAGE_SELECT {
                    return Ok(self.page_addr1);
                }
                if self.page_addr1 == 0 {
                    Ok(self.read_page0(phy_addr, reg))
                } else {
                    Ok(self
                        .regs
                        .get(&(1, self.page_addr1, reg))
                        .copied()
                        .unwrap_or(0))
                }
            }
            PhyGen::Igp3 => {
                if reg == IGP_PHY_PAGE_SELECT {
                    return Ok(self.page_addr1 << 5);
                }
                if self.page_addr1 == 0 {
                    Ok(self.read_page0(phy_addr, reg))
                } else {
                    Ok(self
                        .regs
                        .get(&(1, self.page_addr1, reg))
                        .copied()
                        .unwrap_or(0))
                }
            }
            PhyGen::Bm | PhyGen::IntegratedBm => {
                if phy_addr == 1 {
                    if reg == IGP_PHY_PAGE_SELECT {
                        return Ok(self.page_addr1 << 5);
                    }
                    if self.page_addr1 == 0 {
                        Ok(self.read_page0(1, reg))
                    } else {
                        Ok(self
                            .regs
                            .get(&(1, self.page_addr1, reg))
                            .copied()
                            .unwrap_or(0))
                    }
                } else {
                    if reg == BM_PHY_PAGE_SELECT {
                        return Ok(self.page_addr2);
                    }
                    if self.page_addr2 == 0 {
                        Ok(self.read_page0(2, reg))
                    } else {
                        Ok(self
                            .regs
                            .get(&(2, self.page_addr2, reg))
                            .copied()
                            .unwrap_or(0))
                    }
                }
            }
            PhyGen::Hv82577 | PhyGen::Hv82578 | PhyGen::Hv82579 | PhyGen::I217 => {
                if phy_addr == 1 {
                    if reg == IGP_PHY_PAGE_SELECT {
                        return Ok(self.page_addr1 << 5);
                    }
                    let effective_page = if self.page_addr1 == 0 {
                        768
                    } else {
                        self.page_addr1
                    };
                    if effective_page == HV_PAGE_CV_SMB_CTRL && reg == HV_REG_CV_SMB_CTRL {
                        let base = self
                            .regs
                            .get(&(1, HV_PAGE_CV_SMB_CTRL, HV_REG_CV_SMB_CTRL))
                            .copied()
                            .unwrap_or(0);
                        return Ok(if self.ulp.phy_force_smbus() {
                            base | CV_SMB_CTRL_FORCE_SMBUS
                        } else {
                            base & !CV_SMB_CTRL_FORCE_SMBUS
                        });
                    }
                    Ok(self
                        .regs
                        .get(&(1, effective_page, reg))
                        .copied()
                        .unwrap_or(0))
                } else {
                    // MDIO address 2 always targets page 0 (Clause 22 + HV_M_STATUS).
                    Ok(self.read_page0(2, reg))
                }
            }
        }
    }

    /// Perform an MDIO write.
    pub fn write(&mut self, phy_addr: u8, reg: u8, val: u16) -> Result<(), PhyError> {
        if !self.ulp.mdio_reachable() {
            return Err(PhyError::InUlp);
        }
        self.validate_addr(phy_addr, reg)?;

        match self.kind {
            PhyGen::M88 | PhyGen::I210 | PhyGen::I350 => {
                if reg == BM_PHY_PAGE_SELECT {
                    self.page_addr1 = val;
                    return Ok(());
                }
                if self.page_addr1 == 0 {
                    self.write_page0(1, reg, val);
                } else {
                    self.regs.insert((1, self.page_addr1, reg), val);
                }
            }
            PhyGen::Igp3 => {
                if reg == IGP_PHY_PAGE_SELECT {
                    self.page_addr1 = val >> 5;
                    return Ok(());
                }
                if self.page_addr1 == 0 {
                    self.write_page0(1, reg, val);
                } else {
                    self.regs.insert((1, self.page_addr1, reg), val);
                }
            }
            PhyGen::Bm | PhyGen::IntegratedBm => {
                if phy_addr == 1 {
                    if reg == IGP_PHY_PAGE_SELECT {
                        self.page_addr1 = val >> 5;
                        return Ok(());
                    }
                    if self.page_addr1 == 0 {
                        self.write_page0(1, reg, val);
                    } else {
                        self.regs.insert((1, self.page_addr1, reg), val);
                    }
                } else {
                    if reg == BM_PHY_PAGE_SELECT {
                        self.page_addr2 = val;
                        return Ok(());
                    }
                    if self.page_addr2 == 0 {
                        self.write_page0(2, reg, val);
                    } else {
                        self.regs.insert((2, self.page_addr2, reg), val);
                    }
                }
            }
            PhyGen::Hv82577 | PhyGen::Hv82578 | PhyGen::Hv82579 | PhyGen::I217 => {
                if phy_addr == 1 {
                    if reg == IGP_PHY_PAGE_SELECT {
                        self.page_addr1 = val >> 5;
                        return Ok(());
                    }
                    let effective_page = if self.page_addr1 == 0 {
                        768
                    } else {
                        self.page_addr1
                    };
                    if effective_page == HV_PAGE_CV_SMB_CTRL && reg == HV_REG_CV_SMB_CTRL {
                        let was_forced = self.ulp.phy_force_smbus();
                        let now_forced = val & CV_SMB_CTRL_FORCE_SMBUS != 0;
                        self.ulp.set_phy_force_smbus(now_forced);
                        self.regs.insert((1, effective_page, reg), val);
                        // Switching PHY interface out of SMBus mode drops the MDIO
                        // transaction mid-flight and raises MDIC.ERROR on real silicon.
                        if was_forced && !now_forced {
                            return Err(PhyError::InUlp);
                        }
                        return Ok(());
                    }
                    if effective_page == HV_PAGE_ULP_CONFIG1
                        && reg == HV_REG_ULP_CONFIG1
                        && val & I218_ULP_CONFIG1_START != 0
                        && val & (I218_ULP_CONFIG1_IND | I218_ULP_CONFIG1_STICKY_ULP) == 0
                    {
                        self.ulp.commit_reset_ulp();
                        // Self-clearing START bit.
                        self.regs
                            .insert((1, effective_page, reg), val & !I218_ULP_CONFIG1_START);
                        return Ok(());
                    }
                    self.regs.insert((1, effective_page, reg), val);
                } else {
                    if reg == IGP_PHY_PAGE_SELECT && (val >> 5) >= 768 {
                        return Err(PhyError::WrongAddress);
                    }
                    self.write_page0(2, reg, val);
                }
            }
        }
        Ok(())
    }

    fn validate_addr(&self, phy_addr: u8, reg: u8) -> Result<(), PhyError> {
        match self.kind {
            PhyGen::M88 | PhyGen::I210 | PhyGen::I350 | PhyGen::Igp3 => {
                if phy_addr == 1 {
                    Ok(())
                } else {
                    Err(PhyError::WrongAddress)
                }
            }
            PhyGen::IntegratedBm => {
                let addr = if reg == IGP_PHY_PAGE_SELECT
                    || (phy_addr == 1 && self.page_addr1 >= 768)
                    || (reg == 25 && self.page_addr2 == 0)
                {
                    1
                } else {
                    2
                };
                if phy_addr == addr {
                    Ok(())
                } else {
                    Err(PhyError::WrongAddress)
                }
            }
            PhyGen::Bm => {
                if phy_addr == 1 || phy_addr == 2 {
                    Ok(())
                } else {
                    Err(PhyError::WrongAddress)
                }
            }
            PhyGen::Hv82577 | PhyGen::Hv82578 | PhyGen::Hv82579 | PhyGen::I217 => match phy_addr {
                1 | 2 => Ok(()),
                _ => Err(PhyError::WrongAddress),
            },
        }
    }

    fn read_page0(&mut self, phy_addr: u8, reg: u8) -> u16 {
        let (id1, id2) = self.kind.phy_id();
        match reg {
            MII_BMCR => self.bmcr,
            MII_BMSR => {
                // 100BASE-TX FD/HD, 10BASE-T FD/HD, extended status, autoneg capable.
                let mut v = 0x7949;
                if self.link.is_up() {
                    v |= 1 << 2;
                    if self.bmcr & (1 << 12) != 0 {
                        v |= 1 << 5;
                    }
                }
                self.poll_link();
                v
            }
            MII_PHYSID1 => id1,
            MII_PHYSID2 => id2,
            MII_ADVERTISE => self.advertise,
            MII_LPA => match self.link {
                LinkMode::Down => 0x0000,
                LinkMode::Speed10Full => 0x4061,
                LinkMode::Speed100Full | LinkMode::Speed1000Full => 0x45E1,
            },
            MII_CTRL1000 => self.ctrl1000,
            MII_STAT1000 => match self.link {
                LinkMode::Speed1000Full => 0x3800, // 1000BASE-T FD partner + local/remote RX OK
                _ => 0x0000,
            },
            MII_ESTATUS => 0x3000, // 1000BASE-T FD/HD capable
            M88_PHY_SPEC_STATUS
                if matches!(
                    self.kind,
                    PhyGen::M88
                        | PhyGen::I210
                        | PhyGen::Bm
                        | PhyGen::IntegratedBm
                        | PhyGen::Hv82578
                ) =>
            {
                if !self.link.is_up() {
                    return 0x0000;
                }
                let speed = match self.link {
                    LinkMode::Speed10Full => 0x0000,
                    LinkMode::Speed100Full => 0x4000,
                    LinkMode::Speed1000Full => 0x8000,
                    LinkMode::Down => 0,
                };
                speed | 0x2000 | 0x0800 | 0x0400 // FD | speed/duplex resolved | link up
            }
            IGP3_PHY_PORT_STATUS if self.kind == PhyGen::Igp3 => {
                if !self.link.is_up() {
                    return 0x0000;
                }
                let speed = match self.link {
                    LinkMode::Speed10Full => 0x4000,
                    LinkMode::Speed100Full => 0x8000,
                    LinkMode::Speed1000Full => 0xC000,
                    LinkMode::Down => 0,
                };
                speed | 0x2000 | 0x0400 // FD | link up
            }
            HV_M_STATUS
                if matches!(
                    self.kind,
                    PhyGen::Hv82577 | PhyGen::Hv82579 | PhyGen::I217 | PhyGen::I350
                ) =>
            {
                if !self.link.is_up() {
                    return 0x0000;
                }
                let speed = match self.link {
                    LinkMode::Speed10Full => 0x0000,
                    LinkMode::Speed100Full => 0x0100,
                    LinkMode::Speed1000Full => 0x0200,
                    LinkMode::Down => 0,
                };
                0x1000 | speed | 0x0080 | 0x0040 // AUTONEG_COMPLETE | speed | FD | link up
            }
            _ => self.regs.get(&(phy_addr, 0, reg)).copied().unwrap_or(0),
        }
    }

    fn write_page0(&mut self, phy_addr: u8, reg: u8, val: u16) {
        match reg {
            MII_BMCR => {
                if val & (1 << 15) != 0 {
                    // Self-clearing soft reset.
                    self.reset();
                } else {
                    let restart = val & (1 << 9) != 0 || (val ^ self.bmcr) & 0x1800 != 0;
                    self.bmcr = val & !(1 << 9);
                    if restart {
                        self.delay_negotiation(self.negotiation_polls);
                    }
                }
            }
            MII_ADVERTISE => self.advertise = val,
            MII_CTRL1000 => self.ctrl1000 = val,
            _ => {
                self.regs.insert((phy_addr, 0, reg), val);
            }
        }
    }
}
