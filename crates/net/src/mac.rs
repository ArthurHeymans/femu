//! Intel GbE MAC/PCI endpoint model (82573/82574 and ICH8–SPT integrated LAN).

use std::any::Any;

use femu_bus::{Device, DmaBus, DmaConfig, DmaPort, Latch, Line, NextTick, Reg, Width};
use femu_pci::{
    Bdf, CMD_BUS_MASTER, EndpointViolation, Header, Identity, PciDma, PciEndpoint, QuiesceIssue,
};

use crate::model::{IntelGbEConfig, LinkMode, MacFamily, MacSpec, MeMode, NvmBank, NvmKind};
use crate::nvm::Nvm;
use crate::phy::{IntelPhy, PhyError};
use crate::regs::{
    CTRL, CTRL_EXT, EECD, EERD, EXTCNF_CTRL, FWSM, H2ME, ICR, MCAST_HASH, MDIC, RAH, RCTL, RFCTL,
    STATUS, TCTL,
};
use crate::ring::{Engine, Ring, RxEngine, TxAssembler};
use crate::violation::NetViolation;
use crate::wire::WireBackend;

const INTEL_VENDOR_ID: u16 = 0x8086;
const BAR0_LEN: u64 = 128 * 1024;
const BAR1_LEN: u64 = 4 * 1024;
const BAR2_IO_LEN: u16 = 32;
const BAR2_IO_OFFSET: u64 = BAR0_LEN;
const NUM_RAR: usize = 15;
const NUM_MTA: usize = 128;
const QUEUE_ENABLE: u32 = 1 << 25;
const CSR_STATUS: u64 = 0x0008;
const CSR_ICR: u64 = 0x00C0;
const CSR_ICS: u64 = 0x00C8;
const CSR_IMS: u64 = 0x00D0;
const CSR_IMC: u64 = 0x00D8;
const CSR_IAM: u64 = 0x00E0;
const CSR_EXTCNF_CTRL: u64 = 0x0F00;

/// Returns `true` for write-only/W1C/W1S CSRs and CSRs whose read has side effects
/// (`STATUS` polls PHY link, `ICR` clears on read). `EXTCNF_CTRL` uses `peek_extcnf_ctrl`
/// for partial writes so byte 0 (`MDIO_SW_OWNERSHIP`) is preserved without consuming a FW hold.
const fn csr_write_skips_rmw(off: u64) -> bool {
    matches!(off, CSR_STATUS | CSR_ICR | CSR_ICS | CSR_IMS | CSR_IMC)
}

/// Computes the 12-bit multicast table hash index from destination MAC bytes `dst[4..6]`.
fn multicast_hash(rctl: &Reg<u32, RCTL::Register>, dst: &[u8]) -> usize {
    let raw = Reg::<u16, MCAST_HASH::Register>::new(u16::from_le_bytes([dst[4], dst[5]]));
    let field = match rctl.read_as_enum(RCTL::MO) {
        Some(RCTL::MO::Value::Bits47_36) | None => MCAST_HASH::MO0,
        Some(RCTL::MO::Value::Bits46_35) => MCAST_HASH::MO1,
        Some(RCTL::MO::Value::Bits45_34) => MCAST_HASH::MO2,
        Some(RCTL::MO::Value::Bits43_32) => MCAST_HASH::MO3,
    };
    usize::from(raw.read(field))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SwFlagOwner {
    Software,
    Firmware(Option<u32>),
}

/// Which I219 descriptor cache retains work until explicitly drained.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RetainedRing {
    #[default]
    None,
    Tx,
    Rx,
}

#[derive(Device)]
struct NicConfig {
    #[block(0, len = 0x40)]
    header: Header,
    /// SPT-LP device-specific PCI config registers (`0x40..0xe4`);
    /// `IntelGbE::config_mut` exposes this range only for `MacFamily::Spt`.
    #[block(0x40, len = 0x60)]
    specific_lo: Latch<0x60>,
    /// `LANDIS` (`0xa0`, bit 0 disables LAN). Locked by `LOCKLANDIS.LOCK`.
    #[reg(0xa0, mask = 1, lock = self.landis_locked())]
    landis: Reg<u32>,
    /// `LOCKLANDIS` (`0xa4`, bit 0 write-once lock for `LANDIS`).
    #[reg(0xa4, mask = 1, lock = self.landis_locked())]
    locklandis: Reg<u32>,
    /// Remaining SPT-LP config registers (`0xa8..0xe4`, e.g. `LTR`).
    #[block(0xa8, len = 0x3c)]
    specific_hi: Latch<0x3c>,
    #[reg(0xe4, ro, read = Self::ring_status)]
    desc_ring_status: Reg<u32>,
    retained: RetainedRing,
}

impl NicConfig {
    fn landis_locked(&self) -> bool {
        self.locklandis.get() & 1 != 0
    }

    fn ring_status(&mut self) -> u32 {
        u32::from(self.retained != RetainedRing::None) << 8
    }
}

/// PCI STATUS: an INTx interrupt is pending.
const PCI_STATUS_INTERRUPT: u16 = 1 << 3;
const DISABLE_MULR_FIX: u32 = 1 << 13;
const IOSFPC_TX_FIX: u32 = 1 << 16;
const TARC_REQUESTS: u32 = 3 << 28;
const TARC_TWO_REQUESTS: u32 = 2 << 28;

#[derive(Default)]
struct Spt {
    iosfpc: u32,
    tarc: u32,
    fextnvm11: u32,
    hung: bool,
    tx_reported: bool,
}

/// Complete Intel GbE controller model implementing [`Device`] and [`PciEndpoint`].
pub struct IntelGbE {
    family: MacFamily,
    spec: MacSpec,
    mac: [u8; 6],
    active_nvm_bank: NvmBank,
    ral0_preloaded: bool,
    fwsm_rspciphy: bool,

    pci: NicConfig,
    io_addr: u32,
    irq_line: Option<Line>,
    dma: DmaBus,
    wire: Box<dyn WireBackend>,

    // Core CSRs
    ctrl: Reg<u32, CTRL::Register>,
    ctrl_ext: Reg<u32, CTRL_EXT::Register>,
    eecd: Reg<u32, EECD::Register>,
    fextnvm6: u32,
    fextnvm: u32,
    fcal: u32,
    fcah: u32,
    fct: u32,
    fcttv: u32,
    eerd: Reg<u32, EERD::Register>,
    mdic: Reg<u32, MDIC::Register>,
    extcnf_ctrl: Reg<u32, EXTCNF_CTRL::Register>,
    fwsm: Reg<u32, FWSM::Register>,
    h2me: Reg<u32, H2ME::Register>,
    icr: Reg<u32, ICR::Register>,
    ims: u32,
    iam: u32,
    itr: u32,
    rctl: Reg<u32, RCTL::Register>,
    tctl: Reg<u32, TCTL::Register>,
    tipg: u32,
    rfctl: Reg<u32, RFCTL::Register>,
    ledctl: u32,
    pba: u32,
    pbs: u32,
    kumeran_ctrl: u32,
    kabgtxd: u32,
    fextnvm3: u32,
    fextnvm4: u32,
    fextnvm7: u32,
    spt: Spt,
    retain: RetainedRing,
    lan_init_done: bool,
    swflag_owner: Option<SwFlagOwner>,

    // Receive address filters
    ral: [u32; NUM_RAR],
    rah: [u32; NUM_RAR],
    mta: [u32; NUM_MTA],

    // Subsystems
    blocked_queue: Option<Engine>,
    rx_ring: Ring,
    tx_ring: Ring,
    tx_asm: TxAssembler,
    rx_engine: RxEngine,
    phy: IntelPhy,
    nvm: Nvm,

    // Counters & violations
    tx_frames: u64,
    rx_frames: u64,
    resets: u64,
    violations: Vec<NetViolation>,
}

impl IntelGbE {
    pub fn new(config: IntelGbEConfig, wire: Box<dyn WireBackend>) -> Self {
        let spec = config.family.spec();
        let mut pci = Header::new(Identity {
            vendor: INTEL_VENDOR_ID,
            device: config.device_id,
            revision: spec.revision,
            class: 0x02_00_00,
            header_type: 0x00,
        });
        pci.subsystem
            .set(u32::from(INTEL_VENDOR_ID) | (u32::from(config.device_id) << 16));
        pci.interrupt_pin.set(1);
        pci.interrupt_line.set(config.interrupt_line);

        pci.set_mmio_bar(0, BAR0_LEN as u32);
        pci.write(0x10, Width::B4, config.bar0_base);
        if spec.nvm == NvmKind::FlashBar1 {
            pci.set_mmio_bar(1, BAR1_LEN as u32);
            pci.write(0x14, Width::B4, config.bar1_base);
        }
        if config.family == MacFamily::Pch2 {
            pci.set_io_bar(2, u32::from(BAR2_IO_LEN));
        }

        let nvm = Nvm::build(config.family, config.mac, config.active_nvm_bank);
        let phy = IntelPhy::new(
            config.phy(),
            config.link,
            config.family.ulp_boot(),
            config.family.me_mode(),
        );

        let mut dev = Self {
            family: config.family,
            spec,
            mac: config.mac,
            active_nvm_bank: config.active_nvm_bank,
            ral0_preloaded: config.ral0_preloaded,
            fwsm_rspciphy: config.fwsm_rspciphy,
            pci: NicConfig {
                header: pci,
                specific_lo: Latch::default(),
                landis: Reg::new(0),
                locklandis: Reg::new(0),
                specific_hi: Latch::default(),
                desc_ring_status: Reg::new(0),
                retained: RetainedRing::None,
            },
            io_addr: 0,
            irq_line: None,
            dma: DmaBus::new(DmaConfig::default()),
            wire,
            ctrl: Reg::new(0),
            ctrl_ext: Reg::new(0),
            eecd: Reg::new(0),
            fextnvm6: 0,
            fextnvm: 0x4000_0000,
            fcal: 0,
            fcah: 0,
            fct: 0,
            fcttv: 0,
            eerd: Reg::new(0),
            mdic: Reg::new(0),
            extcnf_ctrl: Reg::new(0),
            fwsm: Reg::new(0),
            h2me: Reg::new(0),
            icr: Reg::new(0),
            ims: 0,
            iam: 0,
            itr: 0,
            rctl: Reg::new(0),
            tctl: Reg::new(0),
            tipg: 0x0060_200A,
            rfctl: Reg::new(0),
            ledctl: 0,
            pba: 0x0000_0014,
            pbs: 0x0000_0028,
            kumeran_ctrl: 0,
            kabgtxd: 0,
            fextnvm3: 0,
            fextnvm4: 0,
            fextnvm7: 0,
            spt: Spt::default(),
            retain: RetainedRing::None,
            lan_init_done: true,
            swflag_owner: if config.swflag_held_by_fw && spec.has_swflag {
                Some(SwFlagOwner::Firmware(None))
            } else {
                None
            },
            ral: [0; NUM_RAR],
            rah: [0; NUM_RAR],
            mta: [0; NUM_MTA],
            blocked_queue: None,
            rx_ring: Ring::new(Engine::Rx),
            tx_ring: Ring::new(Engine::Tx),
            tx_asm: TxAssembler::default(),
            rx_engine: RxEngine::default(),
            phy,
            nvm,
            tx_frames: 0,
            rx_frames: 0,
            resets: 0,
            violations: Vec::new(),
        };

        dev.init_power_on_regs();
        dev
    }

    /// Retain the selected cache after real DMA on SPT. Normal profiles do
    /// not inject this intermittent silicon condition.
    pub fn with_retained_ring(mut self, ring: RetainedRing) -> Self {
        if self.family.is_spt() {
            self.retain = ring;
        }
        self
    }

    /// Return link down for this many STATUS/BMSR polls on each negotiation.
    pub fn with_negotiation_delay(mut self, polls: u32) -> Self {
        self.phy.delay_negotiation(polls);
        self
    }

    /// Inject an incomplete negotiation. Polling alone will not bring the
    /// link up. Restart, reset or a new connection starts a fresh attempt.
    pub fn stall_negotiation(&mut self) {
        self.phy.stall_negotiation();
    }

    /// Model a firmware handoff with BMCR.PDOWN set until PHY reset or wake.
    pub fn with_powered_down_phy(mut self) -> Self {
        self.phy.power_down();
        self
    }

    /// Firmware holds SWFLAG for exactly `polls` reads of EXTCNF_CTRL.
    pub fn with_firmware_hold(mut self, polls: u32) -> Self {
        if self.spec.has_swflag {
            self.swflag_owner = (polls > 0).then_some(SwFlagOwner::Firmware(Some(polls)));
        }
        self
    }

    /// Simulate an igb queue that never acknowledges an enable request.
    pub fn with_stalled_queue(mut self, engine: Engine) -> Self {
        assert!(self.family.is_igb());
        self.blocked_queue = Some(engine);
        self
    }

    fn write_queue(&mut self, engine: Engine, offset: u64, mut val: u32) {
        let ring = match engine {
            Engine::Rx => &mut self.rx_ring,
            Engine::Tx => &mut self.tx_ring,
        };
        if self.family.is_igb() && offset == 0x28 && val & QUEUE_ENABLE != 0 {
            if self.blocked_queue == Some(engine) {
                val &= !QUEUE_ENABLE;
            } else if let Err(issue) = ring.validate() {
                self.violations.push(issue);
                val &= !QUEUE_ENABLE;
            } else if engine == Engine::Rx && !matches!((ring.srrctl >> 25) & 7, 0 | 1) {
                self.violations
                    .push(NetViolation::UnsupportedRxFormat(ring.srrctl));
                val &= !QUEUE_ENABLE;
            }
        }
        ring.write_reg(offset, val);
    }

    pub fn with_irq_line(mut self, line: Line) -> Self {
        self.irq_line = Some(line);
        self
    }

    pub fn set_link(&mut self, link: LinkMode) {
        self.phy.set_link(link);
        self.raise_icr(ICR::LSC::SET.value);
    }

    pub fn tx_frames(&self) -> u64 {
        self.tx_frames
    }

    pub fn rx_frames(&self) -> u64 {
        self.rx_frames
    }

    pub fn resets(&self) -> u64 {
        self.resets
    }

    pub fn ulp_active(&self) -> bool {
        self.phy.ulp().is_active()
    }

    pub fn dma_master_enabled(&self) -> bool {
        self.family == MacFamily::Discrete82540Em || !self.ctrl.is_set(CTRL::GIO_MASTER_DISABLE)
    }

    /// Verify that the controller is fully quiesced (RX/TX disabled, interrupts masked,
    /// and PCI bus mastering off).
    pub fn check_quiesced(&self) -> Result<(), Vec<&'static str>> {
        let mut issues = Vec::new();
        if self.rctl.is_set(RCTL::EN) {
            issues.push("RCTL.EN still set");
        }
        if self.tctl.is_set(TCTL::EN) {
            issues.push("TCTL.EN still set");
        }
        if self.family.is_igb() && (self.rx_ring.dctl | self.tx_ring.dctl) & QUEUE_ENABLE != 0 {
            issues.push("igb queue still enabled");
        }
        if self.ims != 0 {
            issues.push("IMS non-zero");
        }
        if self.pci.header.command.get() & 0x0004 != 0 {
            issues.push("PCI Bus Master Enable still set");
        }
        if issues.is_empty() {
            Ok(())
        } else {
            Err(issues)
        }
    }

    pub fn take_violations(&mut self) -> Vec<NetViolation> {
        let mut out = std::mem::take(&mut self.violations);
        out.extend(self.rx_ring.take_violations());
        out.extend(self.tx_ring.take_violations());
        if let Some(flash) = self.nvm.flash_mut() {
            out.extend(flash.take_violations());
        }
        out.extend(
            self.dma
                .take_violations()
                .into_iter()
                .map(NetViolation::Dma),
        );
        out
    }

    fn init_power_on_regs(&mut self) {
        self.ctrl
            .write(CTRL::FD::SET + CTRL::SLU::SET + CTRL::SPEED::Speed1000);
        self.eecd.write(
            EECD::PRES::SET
                + EECD::AUTO_RD::SET
                + EECD::SIZE::SET
                + if self.active_nvm_bank == NvmBank::Bank1 {
                    EECD::SEC1VAL::SET
                } else {
                    EECD::SEC1VAL::CLEAR
                },
        );
        self.mdic.write(MDIC::READY::SET);
        self.fextnvm = 0x4000_0000;
        self.lan_init_done = true;

        self.fwsm.set(0);
        if self.fwsm_rspciphy {
            self.fwsm.modify(FWSM::RSPCIPHY::SET);
        }
        if self.family.me_mode() == MeMode::Present {
            self.fwsm.modify(FWSM::FW_VALID::SET + FWSM::FW_MODE.val(2));
            if self.phy.ulp().is_active() {
                self.fwsm.modify(FWSM::ULP_CFG_DONE::SET);
            }
        }

        if self.phy.ulp().is_active() {
            self.h2me.write(H2ME::ULP::SET);
        } else {
            self.h2me.set(0);
        }

        self.ral.fill(0);
        self.rah.fill(0);
        if self.ral0_preloaded {
            self.load_ral0_from_mac();
        }
    }

    fn load_ral0_from_mac(&mut self) {
        let m = self.mac;
        self.ral[0] = u32::from_le_bytes([m[0], m[1], m[2], m[3]]);
        let mut rah = Reg::<u32, RAH::Register>::new(0);
        rah.write(RAH::RAH.val(u32::from(u16::from_le_bytes([m[4], m[5]]))) + RAH::AV::SET);
        self.rah[0] = rah.get();
    }

    fn hardware_reset(&mut self) {
        self.spt = Spt::default();
        self.pci.retained = RetainedRing::None;
        self.rctl.set(0);
        self.tctl.set(0);
        self.icr.set(0);
        self.ims = 0;
        self.iam = 0;
        self.rx_ring.reset();
        self.tx_ring.reset();
        self.tx_asm.clear();
        self.rx_engine.clear();
        self.phy.reset();
        self.swflag_owner = None;
        self.init_power_on_regs();
        self.update_irq();
    }

    fn perform_mac_reset(&mut self, with_phy_rst: bool) {
        if self.pci.retained != RetainedRing::None && self.tx_ring.dlen != 0 {
            self.violations
                .push(NetViolation::ResetWithRetainedDescriptors);
            self.spt.hung = true;
            self.ctrl.modify(CTRL::RST::SET);
            return;
        }
        self.spt = Spt::default();
        self.pci.retained = RetainedRing::None;
        if self.spec.has_swflag && self.swflag_owner != Some(SwFlagOwner::Software) {
            self.violations.push(NetViolation::MissingSwFlag {
                operation: "CTRL.RST",
            });
        }
        if with_phy_rst {
            if self.spec.has_swflag && !self.fwsm.is_set(FWSM::RSPCIPHY) {
                self.violations.push(NetViolation::PhyResetBlockedByMe);
            } else {
                self.phy.reset();
            }
        }
        self.resets += 1;
        // Hardware auto-clears EXTCNF_CTRL.SWFLAG on MAC reset.
        if self.swflag_owner == Some(SwFlagOwner::Software) {
            self.swflag_owner = None;
        }
        self.ctrl
            .write(CTRL::FD::SET + CTRL::SLU::SET + CTRL::SPEED::Speed1000);
        self.rctl.set(0);
        self.tctl.set(0);
        self.icr.set(0);
        self.ims = 0;
        self.iam = 0;
        self.rx_ring.reset();
        self.tx_ring.reset();
        self.tx_asm.clear();
        self.rx_engine.clear();
        self.lan_init_done = true;
        if self.ral0_preloaded {
            self.load_ral0_from_mac();
        }
        self.update_irq();
    }

    fn read_status(&mut self) -> u32 {
        self.phy.set_cable(self.wire.link_up());
        let link = self.phy.link();
        self.phy.poll_link();
        let mut st = Reg::<u32, STATUS::Register>::new(0);
        if link.is_up() {
            st.modify(STATUS::LU::SET + STATUS::FD::SET + STATUS::SPEED.val(link.mac_speed_code()));
        }
        if self.lan_init_done {
            st.modify(STATUS::LAN_INIT_DONE::SET);
        }
        if self.family != MacFamily::Discrete82540Em && self.dma_master_enabled() {
            st.modify(STATUS::GIO_MASTER_ENABLE::SET);
        }
        st.get()
    }

    fn peek_extcnf_ctrl(&self) -> u32 {
        let mut r = Reg::<u32, EXTCNF_CTRL::Register>::new(self.extcnf_ctrl.get());
        if self.swflag_owner.is_some() {
            r.modify(EXTCNF_CTRL::MDIO_SW_OWNERSHIP::SET);
        } else {
            r.modify(EXTCNF_CTRL::MDIO_SW_OWNERSHIP::CLEAR);
        }
        r.get()
    }

    fn read_extcnf_ctrl(&mut self) -> u32 {
        let val = self.peek_extcnf_ctrl();
        if let Some(SwFlagOwner::Firmware(Some(left))) = self.swflag_owner {
            self.swflag_owner = (left > 1).then_some(SwFlagOwner::Firmware(Some(left - 1)));
        }
        val
    }

    fn write_extcnf_ctrl(&mut self, val: u32) {
        let incoming = Reg::<u32, EXTCNF_CTRL::Register>::new(val);
        let req_sw = incoming.is_set(EXTCNF_CTRL::MDIO_SW_OWNERSHIP);
        match (self.swflag_owner, req_sw) {
            (None, true) => {
                self.swflag_owner = Some(SwFlagOwner::Software);
            }
            (Some(SwFlagOwner::Software), false) => {
                self.swflag_owner = None;
            }
            (Some(SwFlagOwner::Firmware(_)), false) => {
                // Firmware still owns the flag; software tried to clear it.
                self.violations.push(NetViolation::SpuriousSwFlagRelease);
            }
            (None, false)
            | (Some(SwFlagOwner::Software), true)
            | (Some(SwFlagOwner::Firmware(_)), true) => {}
        }
        self.extcnf_ctrl.set(val);
    }

    fn handle_mdic_write(&mut self, val: u32) {
        self.phy.set_cable(self.wire.link_up());
        let req = Reg::<u32, MDIC::Register>::new(val);
        let phy_addr = req.read(MDIC::PHYADD) as u8;
        let reg = req.read(MDIC::REGADD) as u8;
        let data = req.read(MDIC::DATA) as u16;

        if self.spec.has_swflag && self.swflag_owner != Some(SwFlagOwner::Software) {
            self.violations
                .push(NetViolation::MissingSwFlag { operation: "MDIC" });
        }

        let res = match req.read_as_enum(MDIC::OP) {
            Some(MDIC::OP::Value::Read) => self.phy.read(phy_addr, reg),
            Some(MDIC::OP::Value::Write) => self.phy.write(phy_addr, reg, data).map(|()| data),
            None => Err(PhyError::WrongAddress),
        };

        let mut out = Reg::<u32, MDIC::Register>::new(val);
        out.modify(MDIC::READY::SET);
        match res {
            Ok(d) => {
                out.modify(MDIC::DATA.val(u32::from(d)) + MDIC::ERROR::CLEAR);
            }
            Err(PhyError::InUlp) => {
                // Hardware signals MDIC.ERROR when the PHY is unreachable in ULP mode;
                // drivers probe MDIC before setting CTRL_EXT.FORCE_SMBUS to detect ULP.
                out.modify(MDIC::ERROR::SET + MDIC::DATA.val(0xFFFF));
            }
            Err(PhyError::WrongAddress) => {
                // Reading MII_PHYSID1/2 (regs 2/3) on unpopulated MDIO addresses is a normal
                // bus discovery scan; only flag non-probe reads or writes as a violation.
                let is_id_probe = matches!(req.read_as_enum(MDIC::OP), Some(MDIC::OP::Value::Read))
                    && matches!(reg, 2 | 3);
                if !is_id_probe {
                    self.violations
                        .push(NetViolation::WrongPhyAddress { phy_addr, reg });
                }
                out.modify(MDIC::ERROR::SET + MDIC::DATA.val(0xFFFF));
            }
        }
        self.mdic.set(out.get());
        if req.is_set(MDIC::INT_EN) {
            self.raise_icr(ICR::MDAC::SET.value);
        }
    }

    fn rx_buf_size(&self) -> usize {
        if ((self.rx_ring.srrctl >> 25) & 0x7) != 0 {
            let kb = (self.rx_ring.srrctl & 0x7f) as usize;
            if kb != 0 {
                return kb * 1024;
            }
        }
        let bsex = self.rctl.is_set(RCTL::BSEX);
        match (bsex, self.rctl.read(RCTL::BSIZE)) {
            (false, 0) => 2048,
            (false, 1) => 1024,
            (false, 2) => 512,
            (false, 3) => 256,
            (true, 1) => 16384,
            (true, 2) => 8192,
            (true, 3) => 4096,
            _ => 2048,
        }
    }

    fn frame_accepted(&self, frame: &[u8]) -> bool {
        if frame.len() < 6 {
            return false;
        }
        let dst = &frame[0..6];
        if self.rctl.is_set(RCTL::UPE) {
            return true;
        }
        if dst == [0xFF; 6] {
            return self.rctl.is_set(RCTL::BAM);
        }
        if dst[0] & 1 != 0 {
            if self.rctl.is_set(RCTL::MPE) {
                return true;
            }
            let hash = multicast_hash(&self.rctl, dst);
            let word = self.mta[hash / 32];
            let bit = u32::try_from(hash % 32).unwrap_or(0);
            if word.wrapping_shr(bit) & 1 != 0 {
                return true;
            }
        }
        for i in 0..NUM_RAR {
            let rah = Reg::<u32, RAH::Register>::new(self.rah[i]);
            if !rah.is_set(RAH::AV) {
                continue;
            }
            let lo = self.ral[i].to_le_bytes();
            let hi = (rah.read(RAH::RAH) as u16).to_le_bytes();
            if dst == [lo[0], lo[1], lo[2], lo[3], hi[0], hi[1]] {
                return true;
            }
        }
        false
    }

    fn raise_icr(&mut self, bits: u32) {
        let next = self.icr.get() | bits;
        self.icr.set(next);
        self.update_irq();
    }

    fn interrupt_asserted(&self) -> bool {
        self.icr.get() & self.ims != 0
    }

    /// Also run every tick, so a change of `COMMAND.INTX_DISABLE` takes effect.
    fn update_irq(&mut self) {
        let pending = self.interrupt_asserted();
        let header = &mut self.pci.header;
        let status = header.status.get() & !PCI_STATUS_INTERRUPT;
        let pending_bit = if pending { PCI_STATUS_INTERRUPT } else { 0 };
        header.status.set(status | pending_bit);
        femu_pci::update_intx_line(self.irq_line.as_ref(), pending, header.command.get());
    }

    /// 82574 datasheet 10.2.4.1: a read clears the causes if they did
    /// interrupt or all are masked.
    fn read_icr(&mut self) -> u32 {
        let causes = self.icr.get();
        let asserted = self.interrupt_asserted();
        let has_flag = self.spec.icr_int_asserted;
        self.auto_mask(asserted);
        if asserted || self.ims == 0 || !has_flag {
            self.icr.set(0);
        }
        self.update_irq();
        causes | ICR::INT_ASSERTED.val((asserted && has_flag).into()).value
    }

    fn write_icr(&mut self, clear: u32) {
        self.auto_mask(self.interrupt_asserted());
        let causes = self.icr.get() & !clear;
        self.icr.set(causes);
        self.update_irq();
    }

    /// 10.2.4.8: an access to ICR while it interrupts can mask causes.
    fn auto_mask(&mut self, asserted: bool) {
        if asserted && self.spec.icr_int_asserted && self.ctrl_ext.is_set(CTRL_EXT::IAME) {
            self.ims &= !self.iam;
        }
    }

    /// A flush descriptor advances TDH without completing a packet. Only a
    /// completed packet is subject to the SPT transmit errata.
    fn spt_tx_progress(&mut self, completed_packet: bool) {
        if self.spt.fextnvm11 & DISABLE_MULR_FIX != 0 {
            if self.pci.retained == RetainedRing::Tx && self.tx_ring.dh == self.tx_ring.dt {
                self.pci.retained = RetainedRing::None;
            }
        } else if self.retain == RetainedRing::Tx {
            self.pci.retained = RetainedRing::Tx;
        }
        if completed_packet
            && !self.spt.tx_reported
            && (self.spt.iosfpc & IOSFPC_TX_FIX == 0
                || self.spt.tarc & TARC_REQUESTS != TARC_TWO_REQUESTS)
        {
            self.violations.push(NetViolation::SptTxErrata {
                iosfpc: self.spt.iosfpc,
                tarc: self.spt.tarc,
            });
            self.spt.tx_reported = true;
        }
    }

    /// Run one TX + RX DMA cycle against guest RAM.
    pub fn process(&mut self, port: &mut DmaPort<'_>) {
        self.phy.set_cable(self.wire.link_up());
        if self.spt.hung || !self.dma_master_enabled() || !port.is_master() {
            return;
        }

        if self.tctl.is_set(TCTL::EN)
            && (!self.family.is_igb() || self.tx_ring.dctl & QUEUE_ENABLE != 0)
        {
            let head = self.tx_ring.dh;
            let pad = self.tctl.is_set(TCTL::PSP);
            let res = self.tx_asm.process(
                &mut self.tx_ring,
                pad,
                &mut self.dma,
                port,
                &mut self.violations,
            );
            if self.family.is_spt() && head != self.tx_ring.dh {
                self.spt_tx_progress(!res.frames.is_empty());
            }
            for frame in res.frames {
                if !self.phy.link().is_up() {
                    continue;
                }
                self.tx_frames += 1;
                self.wire.on_tx(&frame);
            }
            let mut irq = 0u32;
            if res.txdw {
                irq |= ICR::TXDW::SET.value;
            }
            if res.txqe {
                irq |= ICR::TXQE::SET.value;
            }
            if irq != 0 {
                self.raise_icr(irq);
            }
        }

        if self.rctl.is_set(RCTL::EN)
            && self.phy.link().is_up()
            && (!self.family.is_igb() || self.rx_ring.dctl & QUEUE_ENABLE != 0)
        {
            while let Some(frame) = self.wire.poll_rx() {
                if self.frame_accepted(&frame) && !self.rx_engine.enqueue(frame) {
                    self.raise_icr(ICR::RXO::SET.value);
                }
            }
            let buf_size = self.rx_buf_size();
            let extended_rx =
                self.rfctl.is_set(RFCTL::EXSTEN) || ((self.rx_ring.srrctl >> 25) & 0x7) != 0;
            let res = self.rx_engine.process(
                &mut self.rx_ring,
                buf_size,
                extended_rx,
                &mut self.dma,
                port,
                &mut self.violations,
            );
            if self.retain == RetainedRing::Rx
                && res.delivered > 0
                && self.spt.fextnvm11 & DISABLE_MULR_FIX == 0
            {
                self.pci.retained = RetainedRing::Rx;
            }
            self.rx_frames += res.delivered as u64;
            let mut irq = 0u32;
            if res.rxt0 {
                irq |= ICR::RXT0::SET.value;
            }
            if res.rxo {
                irq |= ICR::RXO::SET.value;
            }
            if irq != 0 {
                self.raise_icr(irq);
            }
        }
    }

    fn read_csr32(&mut self, offset: u64) -> u32 {
        match offset {
            0x0000 => self.ctrl.get(),
            CSR_STATUS => self.read_status(),
            0x000C => {
                // STRAP: on SPT+, bits [5:1] encode (nvm_size_4k - 1). 1 => 8 KiB (two 4 KiB banks).
                if self.family.is_spt() { 1 << 1 } else { 0 }
            }
            0x0010 => {
                if self.spec.has_eecd {
                    self.eecd.get()
                } else {
                    self.fextnvm6
                }
            }
            0x0014 => self.eerd.get(),
            0x0018 => self.ctrl_ext.get(),
            0x0020 => self.mdic.get(),
            0x0028 => {
                if self.spec.has_fextnvm {
                    self.fextnvm
                } else {
                    self.fcal
                }
            }
            0x002C => self.fcah,
            0x0030 => self.fct,
            0x0034 => self.kumeran_ctrl,
            CSR_ICR => self.read_icr(),
            0x00C4 => self.itr,
            CSR_IMS => self.ims,
            CSR_IAM => self.iam,
            0x0100 => self.rctl.get(),
            0x0170 => self.fcttv,
            0x0400 => self.tctl.get(),
            0x0410 => self.tipg,
            0x0E00 => self.ledctl,
            CSR_EXTCNF_CTRL => self.read_extcnf_ctrl(),
            0x1000 => self.pba,
            0x1008 => self.pbs,
            0x003C => self.fextnvm3,
            0x0024 => self.fextnvm4,
            0x00E4 => self.fextnvm7,
            0x5BBC if self.family.is_spt() => self.spt.fextnvm11,
            0x0F28 if self.family.is_spt() => self.spt.iosfpc,
            0x3840 if self.family.is_spt() => self.spt.tarc,
            0x5B54 => self.fwsm.get(),
            0x5B50 => self.h2me.get(),
            0x5008 => self.rfctl.get(),
            0x3004 => self.kabgtxd,
            0x2800..=0x2830 => self.rx_ring.read_reg(offset - 0x2800),
            0xC000..=0xC030 if self.family.is_igb() => self.rx_ring.read_reg(offset - 0xC000),
            0x3800..=0x3830 => self.tx_ring.read_reg(offset - 0x3800),
            0xE000..=0xE030 if self.family.is_igb() => self.tx_ring.read_reg(offset - 0xE000),
            0x5200..=0x53FC => {
                let idx = ((offset - 0x5200) / 4) as usize;
                self.mta.get(idx).copied().unwrap_or(0)
            }
            0x5400..=0x5474 => {
                let idx = ((offset - 0x5400) / 8) as usize;
                if offset.is_multiple_of(8) {
                    self.ral.get(idx).copied().unwrap_or(0)
                } else {
                    self.rah.get(idx).copied().unwrap_or(0)
                }
            }
            _ => 0,
        }
    }

    fn write_csr32(&mut self, offset: u64, val: u32) {
        if self.spt.hung {
            return;
        }
        match offset {
            0x0000 => {
                let req = Reg::<u32, CTRL::Register>::new(val);
                if req.is_set(CTRL::RST) {
                    self.perform_mac_reset(req.is_set(CTRL::PHY_RST));
                    return;
                }
                if req.is_set(CTRL::PHY_RST) {
                    if self.spec.has_swflag && !self.fwsm.is_set(FWSM::RSPCIPHY) {
                        self.violations.push(NetViolation::PhyResetBlockedByMe);
                    } else {
                        self.phy.reset();
                    }
                    // PHY_RST is self-clearing.
                    self.ctrl.set(val & !CTRL::PHY_RST::SET.value);
                    return;
                }
                self.ctrl.set(val);
            }
            CSR_STATUS => {
                // Software clears STATUS.LAN_INIT_DONE by writing 0 to bit 9.
                if self.spec.uses_lan_init_done
                    && !Reg::<u32, STATUS::Register>::new(val).is_set(STATUS::LAN_INIT_DONE)
                {
                    self.lan_init_done = false;
                }
            }
            0x0010 => {
                if self.spec.has_eecd {
                    // Preserve read-only PRES/AUTO_RD/SIZE/SEC1VAL bits.
                    let ro_mask = (EECD::PRES::SET
                        + EECD::AUTO_RD::SET
                        + EECD::SIZE::SET
                        + EECD::SEC1VAL::SET)
                        .value;
                    let rw = val & !ro_mask;
                    let ro = self.eecd.get() & ro_mask;
                    let gnt = if Reg::<u32, EECD::Register>::new(val).is_set(EECD::REQ) {
                        EECD::GNT::SET.value
                    } else {
                        0
                    };
                    self.eecd.set((rw & !EECD::GNT::SET.value) | gnt | ro);
                } else {
                    self.fextnvm6 = val;
                }
            }
            0x0014 => {
                let req = Reg::<u32, EERD::Register>::new(val);
                if req.is_set(EERD::START) && self.spec.nvm == NvmKind::Flashless {
                    self.violations.push(NetViolation::NoEeprom);
                    self.eerd.set(0);
                } else if req.is_set(EERD::START) && self.spec.nvm == NvmKind::Eerd {
                    if self.family == MacFamily::Discrete82540Em {
                        let address = (val >> 8) & 0xff;
                        let data = self.nvm.read_eeprom_word(address as u16);
                        self.eerd
                            .set((u32::from(data) << 16) | (address << 8) | 0x10);
                        return;
                    }
                    let addr = req.read(EERD::ADDR) as u16;
                    let word = self.nvm.read_eeprom_word(addr);
                    self.eerd.write(
                        EERD::ADDR.val(u32::from(addr))
                            + EERD::DATA.val(u32::from(word))
                            + EERD::DONE::SET,
                    );
                } else {
                    self.eerd.set(val);
                }
            }
            0x0018 => {
                let req = Reg::<u32, CTRL_EXT::Register>::new(val);
                self.phy
                    .ulp_mut()
                    .set_mac_force_smbus(req.is_set(CTRL_EXT::FORCE_SMBUS));
                self.ctrl_ext.set(val & !CTRL_EXT::EE_RST::SET.value);
            }
            0x0020 => self.handle_mdic_write(val),
            0x0028 => {
                if self.spec.has_fextnvm {
                    self.fextnvm = val;
                } else {
                    self.fcal = val;
                }
            }
            0x002C => self.fcah = val,
            0x0030 => self.fct = val,
            0x0034 => self.kumeran_ctrl = val,
            0x003C => self.fextnvm3 = val,
            0x0024 => self.fextnvm4 = val,
            0x00E4 => self.fextnvm7 = val,
            CSR_ICR => self.write_icr(val),
            0x00C4 => self.itr = val,
            CSR_ICS => self.raise_icr(val & !ICR::INT_ASSERTED::SET.value),
            CSR_IMS => {
                self.ims |= val;
                self.update_irq();
            }
            CSR_IAM => self.iam = val,
            CSR_IMC => {
                self.ims &= !val;
                self.update_irq();
            }
            0x0100 => {
                let was_enabled = self.rctl.is_set(RCTL::EN);
                self.rctl.set(val);
                // Latch descriptor-granularity thresholds on RX enable.
                if self.pci.retained == RetainedRing::Rx
                    && !was_enabled
                    && self.rctl.is_set(RCTL::EN)
                    && self.spt.fextnvm11 & DISABLE_MULR_FIX != 0
                    && self.rx_ring.dctl & 0x0100_3fff == 0x0100_011f
                {
                    self.pci.retained = RetainedRing::None;
                }
            }
            0x0170 => self.fcttv = val,
            0x0400 => self.tctl.set(val),
            0x0410 => self.tipg = val,
            0x0E00 => self.ledctl = val,
            CSR_EXTCNF_CTRL => self.write_extcnf_ctrl(val),
            0x1000 => self.pba = val,
            0x1008 => self.pbs = val,
            0x3004 => self.kabgtxd = val,
            0x5008 => self.rfctl.set(val),
            0x5BBC if self.family.is_spt() => self.spt.fextnvm11 = val,
            0x0F28 if self.family.is_spt() => self.spt.iosfpc = val,
            0x3840 if self.family.is_spt() => self.spt.tarc = val,
            0x5B50 => {
                let req = Reg::<u32, H2ME::Register>::new(val);
                if req.is_set(H2ME::ENFORCE_SETTINGS)
                    && !req.is_set(H2ME::ULP)
                    && self.phy.ulp_mut().me_enforce_exit()
                {
                    // ME cleared ULP, FWSM.ULP_CFG_DONE, and ENFORCE_SETTINGS.
                    self.fwsm.modify(FWSM::ULP_CFG_DONE::CLEAR);
                    self.h2me.set(0);
                    return;
                }
                self.h2me.set(val);
            }
            0x2800..=0x2830 => self.write_queue(Engine::Rx, offset - 0x2800, val),
            0xC000..=0xC030 if self.family.is_igb() => {
                self.write_queue(Engine::Rx, offset - 0xC000, val)
            }
            0x3800..=0x3830 => self.write_queue(Engine::Tx, offset - 0x3800, val),
            0xE000..=0xE030 if self.family.is_igb() => {
                self.write_queue(Engine::Tx, offset - 0xE000, val)
            }
            0x5200..=0x53FC => {
                let idx = ((offset - 0x5200) / 4) as usize;
                if let Some(slot) = self.mta.get_mut(idx) {
                    *slot = val;
                }
            }
            0x5400..=0x5474 => {
                let idx = ((offset - 0x5400) / 8) as usize;
                if offset.is_multiple_of(8) {
                    if let Some(slot) = self.ral.get_mut(idx) {
                        *slot = val;
                    }
                } else if let Some(slot) = self.rah.get_mut(idx) {
                    *slot = val;
                }
            }
            _ => {}
        }
    }
}

impl Device for IntelGbE {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        // Software sees the cable as it is, whenever the last tick was.
        self.phy.set_cable(self.wire.link_up());
        if offset >= BAR2_IO_OFFSET {
            let rel = offset - BAR2_IO_OFFSET;
            return match rel {
                0..4 => (u64::from(self.io_addr) >> (rel * 8)) & width.mask(),
                4..8 => {
                    let target = u64::from(self.io_addr) + (rel - 4);
                    if target + width.bytes() <= BAR0_LEN {
                        self.read(target, width) & width.mask()
                    } else {
                        0
                    }
                }
                _ => 0,
            };
        }
        if self.spec.nvm == NvmKind::FlashBar0E000
            && (0xE000..0xF000).contains(&offset)
            && let Some(flash) = self.nvm.flash_mut()
        {
            return flash.read_reg(offset - 0xE000, width);
        }
        let off = offset & !3;
        let lane = usize::try_from(offset % 4).unwrap_or(0);
        let len = usize::try_from(width.bytes()).unwrap_or(0).min(4 - lane);
        let dword = self.read_csr32(off).to_le_bytes();
        let mut out = [0u8; 8];
        out[..len].copy_from_slice(&dword[lane..lane + len]);
        u64::from_le_bytes(out)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.phy.set_cable(self.wire.link_up());
        if offset >= BAR2_IO_OFFSET {
            let rel = offset - BAR2_IO_OFFSET;
            match rel {
                0..4 => {
                    let shift = rel * 8;
                    let mask = width.mask() << shift;
                    let merged =
                        (u64::from(self.io_addr) & !mask) | ((value & width.mask()) << shift);
                    self.io_addr = merged as u32;
                }
                4..8 => {
                    let target = u64::from(self.io_addr) + (rel - 4);
                    if target + width.bytes() <= BAR0_LEN {
                        self.write(target, width, value);
                    }
                }
                _ => {}
            }
            return;
        }
        if self.spec.nvm == NvmKind::FlashBar0E000
            && (0xE000..0xF000).contains(&offset)
            && let Some(flash) = self.nvm.flash_mut()
        {
            flash.write_reg(offset - 0xE000, width, value);
            return;
        }
        let off = offset & !3;
        let lane = usize::try_from(offset % 4).unwrap_or(0);
        let len = usize::try_from(width.bytes()).unwrap_or(0).min(4 - lane);
        let mut dword = if width != Width::B4 {
            if off == CSR_EXTCNF_CTRL {
                self.peek_extcnf_ctrl().to_le_bytes()
            } else if !csr_write_skips_rmw(off) {
                self.read_csr32(off).to_le_bytes()
            } else {
                [0u8; 4]
            }
        } else {
            [0u8; 4]
        };
        dword[lane..lane + len].copy_from_slice(&value.to_le_bytes()[..len]);
        self.write_csr32(off, u32::from_le_bytes(dword));
    }

    fn reset(&mut self) {
        self.io_addr = 0;
        self.hardware_reset();
    }
}

impl PciEndpoint for IntelGbE {
    fn label(&self) -> &'static str {
        "intel-gbe"
    }

    fn config(&self) -> &Header {
        &self.pci.header
    }

    fn config_mut(&mut self) -> &mut dyn Device {
        if self.family.is_spt() {
            &mut self.pci
        } else {
            &mut self.pci.header
        }
    }

    fn mmio_window(&self) -> Option<(u64, u64)> {
        if self.pci.header.command.get() & 2 == 0 {
            return None;
        }
        let base = u64::from(self.pci.header.bar[0].get() & !0xF);
        (base != 0).then_some((base, BAR0_LEN))
    }

    fn mmio_windows(&self) -> Vec<(u8, u64, u64)> {
        if self.pci.header.command.get() & 2 == 0 {
            return Vec::new();
        }
        let mut wins = Vec::with_capacity(2);
        let b0 = u64::from(self.pci.header.bar[0].get() & !0xF);
        if b0 != 0 {
            wins.push((0, b0, BAR0_LEN));
        }
        if self.spec.nvm == NvmKind::FlashBar1 {
            let b1 = u64::from(self.pci.header.bar[1].get() & !0xF);
            if b1 != 0 {
                wins.push((1, b1, BAR1_LEN));
            }
        }
        wins
    }

    fn io_windows(&self) -> Vec<(u8, u16, u16)> {
        if self.family != MacFamily::Pch2 || self.pci.header.command.get() & 1 == 0 {
            return Vec::new();
        }
        let raw = self.pci.header.bar[2].get();
        if raw & 1 == 0 {
            return Vec::new();
        }
        let base = (raw & !0x3) as u16;
        if base == 0 {
            Vec::new()
        } else {
            vec![(2, base, BAR2_IO_LEN)]
        }
    }

    fn bar_device(&mut self) -> Option<&mut dyn Device> {
        Some(self)
    }

    fn reset_endpoint(&mut self) {
        let pin = self.pci.header.interrupt_pin.get();
        self.pci.reset();
        self.pci.header.interrupt_pin.set(pin);
        self.io_addr = 0;
        self.hardware_reset();
    }

    fn bar_device_for(&mut self, bar: u8) -> Option<&mut dyn Device> {
        match bar {
            0 | 2 => Some(self),
            1 if self.spec.nvm == NvmKind::FlashBar1 => {
                self.nvm.flash_mut().map(|f| f as &mut dyn Device)
            }
            _ => None,
        }
    }

    fn io_bar_offset(&self, bar: u8) -> u64 {
        if bar == 2 { BAR2_IO_OFFSET } else { 0 }
    }

    fn tick(&mut self, dma: &mut PciDma<'_>) {
        self.process(dma);
        self.update_irq();
    }

    /// Only enabled descriptor rings and the cable give the controller work of
    /// its own: frames come in from the wire, and it reaches the rings only as
    /// a bus master. Everything else changes with an access to its registers,
    /// which ticks it anyway.
    fn next_tick(&self) -> NextTick {
        let bme = self.pci.header.command.get() & CMD_BUS_MASTER != 0;
        let rings = self.rctl.is_set(RCTL::EN) || self.tctl.is_set(TCTL::EN);
        let runs = bme && rings && self.dma_master_enabled() && !self.spt.hung;
        if runs || self.wire.link_up() != self.phy.cable() {
            NextTick::Every
        } else {
            NextTick::OnAccess
        }
    }

    fn take_violations(&mut self, bdf: Bdf) -> Vec<EndpointViolation> {
        EndpointViolation::from_device(bdf, "intel-gbe", IntelGbE::take_violations(self))
    }

    fn arm_handoff(&mut self) {
        self.dma.set_quiesced(true);
    }

    fn check_quiesced(&mut self, bdf: Bdf) -> Vec<QuiesceIssue> {
        QuiesceIssue::still_running(bdf, "intel-gbe", IntelGbE::check_quiesced(self))
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{LoopbackWire, UlpBoot};

    fn spt() -> IntelGbE {
        let mut nic = IntelGbE::new(
            IntelGbEConfig::new(MacFamily::Spt {
                ulp: UlpBoot::Disabled,
                me: MeMode::Absent,
            }),
            Box::new(LoopbackWire::new()),
        );
        nic.write(0x3808, Width::B4, 128);
        nic.write(0xf00, Width::B4, 1 << 5);
        nic
    }

    fn nic(family: MacFamily) -> IntelGbE {
        IntelGbE::new(IntelGbEConfig::new(family), Box::new(LoopbackWire::new()))
    }

    #[test]
    fn a_read_of_icr_clears_masked_causes_on_the_82540_only() {
        for (family, second) in [
            (MacFamily::Discrete82540Em, 0),
            (MacFamily::Discrete82574L, 4),
        ] {
            let mut nic = nic(family);
            nic.write(CSR_IMS, Width::B4, 1);
            nic.write(CSR_ICS, Width::B4, 4);
            assert_eq!(nic.read(CSR_ICR, Width::B4), 4);
            assert_eq!(nic.read(CSR_ICR, Width::B4), second);
        }
    }

    #[test]
    fn an_access_to_icr_that_interrupts_masks_the_causes_in_iam() {
        let iame = CTRL_EXT::IAME::SET.value;
        let access: [fn(&mut IntelGbE); 2] = [
            |nic| nic.write(CSR_ICR, Width::B4, 4),
            |nic| {
                nic.read(CSR_ICR, Width::B4);
            },
        ];
        for access in access {
            let mut nic = nic(MacFamily::Discrete82574L);
            nic.write(0x0018, Width::B4, iame.into());
            nic.write(CSR_IAM, Width::B4, 1);
            nic.write(CSR_IMS, Width::B4, 5);
            access(&mut nic);
            assert_eq!(nic.ims, 5);
            nic.write(CSR_ICS, Width::B4, 4);
            access(&mut nic);
            assert_eq!(nic.ims, 4);
        }
    }

    #[test]
    fn tx_needs_both_workarounds() {
        for (iosfpc, tarc, safe) in [
            (0, 0x20000000, false),
            (0x10000, 0x30000000, false),
            (0x10000, 0x20000000, true),
        ] {
            let mut nic = spt();
            nic.write(0xf28, Width::B4, iosfpc);
            nic.write(0x3840, Width::B4, tarc);
            nic.spt_tx_progress(true);
            assert_eq!(nic.take_violations().is_empty(), safe);
        }
    }

    #[test]
    fn retained_tx_blocks_mac_reset_until_device_reset() {
        let mut nic = spt().with_retained_ring(RetainedRing::Tx);
        nic.spt_tx_progress(true);
        assert_eq!(nic.config_mut().read(0xe4, Width::B2), 0x100);
        nic.config_mut().write(0xe4, Width::B2, 0);
        nic.write(0, Width::B4, 1 << 26);
        assert!(
            nic.take_violations()
                .contains(&NetViolation::ResetWithRetainedDescriptors)
        );
        nic.write(0, Width::B4, 0);
        assert_ne!(nic.read(0, Width::B4) & (1 << 26), 0);
        nic.reset();
        assert_eq!(nic.read(0, Width::B4) & (1 << 26), 0);
        assert_eq!(nic.config_mut().read(0xe4, Width::B2), 0);
    }

    #[test]
    fn tx_drain_cannot_discard_retained_rx() {
        for ring in [RetainedRing::Tx, RetainedRing::Rx] {
            let mut nic = spt();
            nic.pci.retained = ring;
            nic.write(0x5bbc, Width::B4, 0x2000);
            nic.spt_tx_progress(false);
            if ring == RetainedRing::Rx {
                assert_eq!(nic.config_mut().read(0xe4, Width::B2), 0x100);
                nic.write(0x2828, Width::B4, 0x0100_011f);
                nic.write(0x100, Width::B4, 2);
                nic.write(0x100, Width::B4, 0);
            }
            assert_eq!(nic.config_mut().read(0xe4, Width::B2), 0);
            nic.write(0, Width::B4, 1 << 26);
            assert_eq!(nic.resets(), 1);
            assert!(nic.take_violations().is_empty());
        }
    }

    #[test]
    fn pch2_exposes_bar2_iobara_indirect_access() {
        let mut nic = IntelGbE::new(
            IntelGbEConfig::new(MacFamily::Pch2).with_bar0_base(0),
            Box::new(LoopbackWire::new()),
        );
        // BAR2 is a 32-byte I/O BAR (bit 0 = 1).
        nic.config_mut().write(0x18, Width::B4, 0xffff_ffff);
        assert_eq!(nic.config_mut().read(0x18, Width::B4), 0xffff_ffe1);
        nic.config_mut().write(0x18, Width::B4, 0x5080);
        nic.config_mut().write(0x04, Width::B2, 0x0001); // IO enable
        assert_eq!(nic.io_windows(), vec![(2, 0x5080, 32)]);

        // Indirect read of STATUS (0x08) through IOADDR (+0) / IODATA (+4) matches MMIO.
        let bias = nic.io_bar_offset(2);
        let direct_status = nic.read(0x08, Width::B4);
        nic.write(bias, Width::B4, 0x08);
        assert_eq!(nic.read(bias + 4, Width::B4), direct_status);
    }
}
