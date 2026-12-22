//! The uncore of Haswell-EP: PCI functions on a bus of their own, whose
//! number firmware programs (E5 v3 vol. 2 §3 to §5).

use std::collections::BTreeMap;
use std::ops::{Deref, DerefMut, Range};

use femu_bus::{Device, Latch, Reg, Width};
use femu_pci::{Bdf, Header, Identity};
use tock_registers::register_bitfields;

use super::dram::{self, Dram};
use super::imc::Imc;
use crate::ich::{decode_ecam, pam_allows, within};

register_bitfields![u64,
    /// Rules divide the address space from 0 up, in 64 MiB granules. The
    /// upper half is the rule's interleave list.
    DRAM_RULE [
        ENABLE OFFSET(0) NUMBITS(1) [],
        ATTRIBUTE OFFSET(2) NUMBITS(2) [
            Dram = 0
        ],
        LAST_GRANULE OFFSET(6) NUMBITS(20) []
    ],
    MMCFG_RULE [
        ENABLE OFFSET(0) NUMBITS(1) [],
        LENGTH OFFSET(1) NUMBITS(2) [
            Mib256 = 0,
            Mib128 = 1,
            Mib64 = 2
        ],
        /// In 64 MiB granules, whatever the length.
        BASE OFFSET(26) NUMBITS(20) []
    ]
];

register_bitfields![u32,
    TAD [
        LAST_GRANULE OFFSET(12) NUMBITS(20) []
    ],
    CPUBUSNO [
        UNCORE OFFSET(8) NUMBITS(8) [],
        VALID OFFSET(31) NUMBITS(1) []
    ],
    BIOS_MAILBOX_INTERFACE [
        COMMAND OFFSET(0) NUMBITS(8) [],
        ADDRESS OFFSET(8) NUMBITS(21) [],
        RUN_BUSY OFFSET(31) NUMBITS(1) []
    ],
    /// Firmware sets RST_CPL1 to 4; pCode answers in PCODE_INIT_DONE1 to 4.
    BIOS_RESET_CPL [
        RST_CPL OFFSET(1) NUMBITS(4) [],
        PCODE_INIT_DONE OFFSET(9) NUMBITS(4) []
    ],
    MC_BIOS_REQ [
        RATIO OFFSET(0) NUMBITS(6) [],
        TYPE OFFSET(8) NUMBITS(4) [],
        RUN_BUSY OFFSET(31) NUMBITS(1) []
    ],
    CAPID0 [
        /// Two-socket EP part.
        DE_SKTR_EP2S OFFSET(2) NUMBITS(1) [],
        /// LLC ways per slice.
        LLC_WAY_EN OFFSET(9) NUMBITS(3) [
            Ways20 = 0b100
        ]
    ],
    CAPID1 [
        /// Fastest memory the part supports.
        DMFC OFFSET(26) NUMBITS(3) [
            Ddr4_1866 = 0b100
        ]
    ]
];

/// Device and function on the uncore bus.
pub type Function = (u8, u8);

pub const REVISION: u8 = 0x02;
/// The uncore bus of socket 0 until firmware programs CPUBUSNO.
const RESET_BUS: u8 = 1;
const GRANULE_SHIFT: u32 = 26;

pub const fn system_peripheral(device: u16) -> Identity {
    Identity::intel(device, REVISION, 0x08_80_00, 0x80)
}

const fn performance_counters(device: u16) -> Identity {
    Identity::intel(device, REVISION, 0x11_01_00, 0x80)
}

/// A PCI function with the standard header. `regs` covers its registers from
/// 40h up, at the offsets the datasheet gives them.
#[derive(Device)]
pub struct PciFunction<R: Device = Latch<0x1000>> {
    #[block(0x00, len = 0x40)]
    pub header: Header,
    #[rest]
    regs: R,
}

impl<R: Device + Default> PciFunction<R> {
    pub fn new(identity: Identity) -> Self {
        Self::with_registers(identity, R::default())
    }
}

impl<R: Device> PciFunction<R> {
    fn with_registers(identity: Identity, mut regs: R) -> Self {
        regs.reset();
        Self {
            header: Header::new(identity),
            regs,
        }
    }
}

impl<R: Device> Deref for PciFunction<R> {
    type Target = R;

    fn deref(&self) -> &R {
        &self.regs
    }
}

impl<R: Device> DerefMut for PciFunction<R> {
    fn deref_mut(&mut self) -> &mut R {
        &mut self.regs
    }
}

/// SAD target (`15.4`): what each address range routes to.
#[derive(Device, Default)]
struct SadTarget {
    #[reg(0x40)]
    pam: [Reg<u8>; 7],
    #[reg(0x60)]
    dram_rules: [Reg<u64, DRAM_RULE::Register>; 20],
    #[rest]
    rest: Latch<0x1000>,
}

/// SAD (`15.5`).
#[derive(Device, Default)]
struct Sad {
    #[reg(0xc0)]
    mmcfg_rule: Reg<u64, MMCFG_RULE::Register>,
    #[rest]
    rest: Latch<0x1000>,
}

/// UBOX (`16.6`).
#[derive(Device, Default)]
struct UboxMisc {
    /// The cores that passed their self test.
    #[reg(0xb4, ro, reset = self.cores)]
    bist_results: Reg<u32>,
    #[rest]
    rest: Latch<0x1000>,
    cores: u32,
}

/// UBOX scratchpads and bus numbers (`16.7`).
#[derive(Device, Default)]
struct UboxScratchpad {
    /// Kept across a warm reset.
    #[reg(0x40)]
    sticky: [Reg<u32>; 8],
    /// pCode leaves its progress here: the LLC self test is complete.
    #[reg(0x60, reset = 0x0200)]
    nonsticky0: Reg<u32>,
    #[reg(0xd0, reset = (CPUBUSNO::VALID::SET + CPUBUSNO::UNCORE.val(RESET_BUS.into())).value)]
    cpubusno: Reg<u32, CPUBUSNO::Register>,
    #[rest]
    rest: Latch<0x1000>,
}

impl UboxScratchpad {
    fn warm_reset(&mut self) {
        let sticky = self.sticky.each_ref().map(|register| register.get());
        self.reset();
        for (register, value) in self.sticky.iter_mut().zip(sticky) {
            register.set(value);
        }
    }
}

/// Home agent 0 (`18.0`): which addresses its memory answers.
#[derive(Device, Default)]
struct HomeAgent {
    #[reg(0x40)]
    tad: [Reg<u32, TAD::Register>; 12],
    #[rest]
    rest: Latch<0x1000>,
}

/// PCU function 1 (`30.1`): the mailbox to pCode and the memory PLL request.
#[derive(Device, Default)]
struct PcuMailbox {
    #[reg(0x8c)]
    bios_mailbox_data: Reg<u32>,
    #[reg(0x90, write = Self::mailbox_written)]
    bios_mailbox_interface: Reg<u32, BIOS_MAILBOX_INTERFACE::Register>,
    #[reg(0x94, write = Self::reset_cpl_written)]
    bios_reset_cpl: Reg<u32, BIOS_RESET_CPL::Register>,
    #[reg(0x98, write = Self::pll_requested)]
    mc_bios_req: Reg<u32, MC_BIOS_REQ::Register>,
    /// The ratio the memory PLL runs at.
    #[reg(0x9c)]
    mc_bios_data: Reg<u32>,
    #[rest]
    rest: Latch<0x1000>,

    events: Vec<String>,
}

impl PcuMailbox {
    /// guess: the public datasheet does not document the commands, so all of
    /// them succeed and the log names them as unmodelled.
    fn mailbox_written(&mut self, _old: u32) {
        let interface = &self.bios_mailbox_interface;
        if interface.is_set(BIOS_MAILBOX_INTERFACE::RUN_BUSY) {
            self.events.push(format!(
                "PCU1 mailbox (unmodeled) cmd={:#04x} addr={:#x} data={:#010x}",
                interface.read(BIOS_MAILBOX_INTERFACE::COMMAND),
                interface.read(BIOS_MAILBOX_INTERFACE::ADDRESS),
                self.bios_mailbox_data.get()
            ));
            self.bios_mailbox_interface.set(0);
        }
    }

    fn reset_cpl_written(&mut self, _old: u32) {
        let complete = self.bios_reset_cpl.read(BIOS_RESET_CPL::RST_CPL);
        let done = self.bios_reset_cpl.read(BIOS_RESET_CPL::PCODE_INIT_DONE);
        self.bios_reset_cpl
            .modify(BIOS_RESET_CPL::PCODE_INIT_DONE.val(done | complete));
    }

    fn pll_requested(&mut self, _old: u32) {
        self.mc_bios_req.modify(MC_BIOS_REQ::RUN_BUSY::CLEAR);
    }

    /// pCode relocks the memory PLL at the requested ratio.
    fn warm_reset(&mut self) {
        let request = self.mc_bios_req.get();
        let ratio = match self.mc_bios_req.read(MC_BIOS_REQ::RATIO) {
            ratio @ 1.. if self.mc_bios_req.read(MC_BIOS_REQ::TYPE) <= 1 => ratio,
            _ => self.mc_bios_data.get(),
        };
        self.reset();
        self.mc_bios_req.set(request);
        self.mc_bios_data.set(ratio);
    }
}

/// PCU function 3 (`30.3`): what the part's fuses enable, for a Xeon E5-2620
/// v3 (low core count die, one home agent, DDR4-1866).
#[derive(Device, Default)]
struct PcuFuses {
    #[reg(0x84, ro, reset = (CAPID0::DE_SKTR_EP2S::SET + CAPID0::LLC_WAY_EN::Ways20).value)]
    capid0: Reg<u32, CAPID0::Register>,
    #[reg(0x88, ro, reset = CAPID1::DMFC::Ddr4_1866.value)]
    capid1: Reg<u32, CAPID1::Register>,
    /// Links, memory channels and die: nothing is disabled.
    #[reg(0x8c, ro)]
    capid2_to_4: [Reg<u32>; 3],
    /// LLC slices.
    #[reg(0x98, ro, reset = self.cores)]
    capid5: Reg<u32>,
    #[reg(0x9c, ro, reset = self.cores)]
    capid6: Reg<u32>,
    /// One thread per core.
    #[reg(0xb0, ro, reset = 0x0100)]
    smt_control: Reg<u32>,
    #[reg(0xb4, ro, reset = self.cores)]
    resolved_cores: Reg<u32>,
    #[rest]
    rest: Latch<0x1000>,
    cores: u32,
}

/// Functions that hold what firmware writes.
const OTHERS: [(Function, Identity); 29] = [
    ((0x08, 0), system_peripheral(0x2f80)),    // QPI 0
    ((0x08, 3), system_peripheral(0x2f83)),    // QPI 0 link and PHY
    ((0x09, 0), system_peripheral(0x2f90)),    // QPI 1
    ((0x09, 3), system_peripheral(0x2f93)),    // QPI 1 link and PHY
    ((0x0b, 0), system_peripheral(0x2f81)),    // R3QPI 0
    ((0x0b, 1), performance_counters(0x2f36)), // R3QPI 0
    ((0x0c, 0), system_peripheral(0x2fe0)),    // Cbo 0
    ((0x0c, 1), system_peripheral(0x2fe1)),    // Cbo 1
    ((0x0c, 2), system_peripheral(0x2fe2)),    // Cbo 2
    ((0x0c, 3), system_peripheral(0x2fe3)),    // Cbo 3
    ((0x0c, 4), system_peripheral(0x2fe4)),    // Cbo 4
    ((0x0c, 5), system_peripheral(0x2fe5)),    // Cbo 5
    ((0x0f, 0), system_peripheral(0x2ff8)),    // Cbo broadcast
    ((0x0f, 1), system_peripheral(0x2ff9)),    // Cbo broadcast
    ((0x0f, 2), system_peripheral(0x2ffa)),    // Cbo broadcast
    ((0x0f, 3), system_peripheral(0x2ffb)),    // Cbo broadcast
    ((0x0f, 6), system_peripheral(0x2ffe)),    // SAD target
    ((0x10, 0), system_peripheral(0x2f1d)),    // R2PCIe
    ((0x10, 5), system_peripheral(0x2f1e)),    // UBOX DECS
    ((0x12, 1), performance_counters(0x2f30)), // Home agent 0
    ((0x13, 2), system_peripheral(0x2faa)),    // iMC 0 channel 0
    ((0x13, 3), system_peripheral(0x2fab)),    // iMC 0 channel 1
    ((0x13, 4), system_peripheral(0x2fac)),    // iMC 0 channel 2
    ((0x13, 5), system_peripheral(0x2fad)),    // iMC 0 channel 3
    ((0x1e, 0), system_peripheral(0x2f98)),    // PCU 0
    ((0x1e, 2), system_peripheral(0x2f9a)),    // PCU 2
    ((0x1e, 4), system_peripheral(0x2f9c)),    // PCU 4
    ((0x1f, 0), system_peripheral(0x2f88)),    // VCU 0
    ((0x1f, 2), system_peripheral(0x2f8a)),    // VCU 2
];

/// All functions on the uncore bus. As a device it is the function that
/// [`Self::select`] chose last.
///
/// Some registers act on another function: a test started in the CPGC reports
/// in the channels, for example. That happens here, after the write.
pub struct Uncore {
    selected: Function,
    sad_target: PciFunction<SadTarget>,
    sad: PciFunction<Sad>,
    ubox_misc: PciFunction<UboxMisc>,
    ubox_scratchpad: PciFunction<UboxScratchpad>,
    home_agent: PciFunction<HomeAgent>,
    pub imc: PciFunction<Imc>,
    dram: Dram,
    pcu_mailbox: PciFunction<PcuMailbox>,
    pcu_fuses: PciFunction<PcuFuses>,
    others: BTreeMap<Function, PciFunction>,
    /// The addresses that SAD and TAD route to memory.
    memory: Vec<Range<u64>>,
}

/// Finds the device behind a function, borrowed as `$($borrow)+`. `$get` and
/// `$dram` are the matching lookups for the functions that are not fields.
macro_rules! find {
    ($uncore:ident, $function:ident, $get:ident, $dram:ident, $($borrow:tt)+) => {
        Some(match $function {
            Uncore::SAD_TARGET => $($borrow)+ $uncore.sad_target,
            (0x0f, 5) => $($borrow)+ $uncore.sad,
            (0x10, 6) => $($borrow)+ $uncore.ubox_misc,
            (0x10, 7) => $($borrow)+ $uncore.ubox_scratchpad,
            Uncore::HOME_AGENT => $($borrow)+ $uncore.home_agent,
            (0x13, 0) => $($borrow)+ $uncore.imc,
            (0x1e, 1) => $($borrow)+ $uncore.pcu_mailbox,
            (0x1e, 3) => $($borrow)+ $uncore.pcu_fuses,
            _ => match $uncore.others.$get(&$function) {
                Some(other) => other,
                None => return $uncore.dram.$dram($function),
            },
        })
    };
}

impl Uncore {
    const SAD_TARGET: Function = (0x0f, 4);
    const HOME_AGENT: Function = (0x12, 0);

    /// `cores` has a bit for every active core.
    pub fn new(cores: u32) -> Self {
        let fuses = PcuFuses {
            cores,
            ..PcuFuses::default()
        };
        let ubox = UboxMisc {
            cores,
            ..UboxMisc::default()
        };
        Self {
            selected: Self::SAD_TARGET,
            sad_target: PciFunction::new(system_peripheral(0x2ffc)),
            sad: PciFunction::new(system_peripheral(0x2ffd)),
            ubox_misc: PciFunction::with_registers(performance_counters(0x2f7d), ubox),
            ubox_scratchpad: PciFunction::new(system_peripheral(0x2f1f)),
            home_agent: PciFunction::new(system_peripheral(0x2fa0)),
            imc: PciFunction::new(system_peripheral(0x2fa8)),
            dram: Dram::new(),
            pcu_mailbox: PciFunction::new(system_peripheral(0x2f99)),
            pcu_fuses: PciFunction::with_registers(system_peripheral(0x2fc0), fuses),
            others: OTHERS.map(|(at, id)| (at, PciFunction::new(id))).into(),
            memory: Vec::new(),
        }
    }

    fn function(&self, function: Function) -> Option<&dyn Device> {
        find!(self, function, get, function, &)
    }

    fn function_mut(&mut self, function: Function) -> Option<&mut dyn Device> {
        find!(self, function, get_mut, function_mut, &mut)
    }

    /// Directs the next access to `bdf`. Returns whether it is an uncore
    /// function.
    pub fn select(&mut self, bdf: Bdf) -> bool {
        self.selected = (bdf.device, bdf.function);
        bdf.bus == self.bus() && self.function(self.selected).is_some()
    }

    fn bus(&self) -> u8 {
        let cpubusno = &self.ubox_scratchpad.cpubusno;
        match cpubusno.read(CPUBUSNO::UNCORE) as u8 {
            bus @ 1.. if cpubusno.is_set(CPUBUSNO::VALID) => bus,
            _ => RESET_BUS,
        }
    }

    /// CPUBUSNO, which is also an MSR.
    pub fn cpubusno(&self) -> u32 {
        self.ubox_scratchpad.cpubusno.get()
    }

    /// The function and register that `addr` reaches in the MMCFG window.
    pub fn decode_mmcfg(&self, addr: u64) -> Option<(Bdf, u64)> {
        use MMCFG_RULE::LENGTH::Value as Length;

        let rule = &self.sad.mmcfg_rule;
        let len = match rule.read_as_enum(MMCFG_RULE::LENGTH)? {
            Length::Mib256 => 256 << 20,
            Length::Mib128 => 128 << 20,
            Length::Mib64 => 64 << 20,
        };
        let base = rule.read(MMCFG_RULE::BASE) << GRANULE_SHIFT;
        let offset = within(addr, base, len).filter(|_| rule.is_set(MMCFG_RULE::ENABLE))?;
        Some(decode_ecam(offset))
    }

    /// Whether an access to `addr` goes to memory.
    pub fn routes_to_memory(&self, addr: u64, write: bool) -> bool {
        let pam = || {
            self.sad_target
                .pam
                .each_ref()
                .map(|register| register.get())
        };
        self.memory.iter().any(|range| range.contains(&addr))
            && (addr >= 1 << 20 || pam_allows(addr, write, &pam()))
    }

    fn decode_memory(&mut self) {
        // The rules of the home agent also start at 0 and leave no holes, so
        // only the last one matters.
        let top = self
            .home_agent
            .tad
            .iter()
            .filter(|rule| rule.get() != 0)
            .map(|rule| (u64::from(rule.read(TAD::LAST_GRANULE)) + 1) << GRANULE_SHIFT)
            .max()
            .unwrap_or(0);
        let mut start = 0;
        self.memory.clear();
        for rule in &self.sad_target.dram_rules {
            if !rule.is_set(DRAM_RULE::ENABLE) {
                continue;
            }
            let end = (rule.read(DRAM_RULE::LAST_GRANULE) + 1) << GRANULE_SHIFT;
            if rule.matches_all(DRAM_RULE::ATTRIBUTE::Dram) {
                self.memory.push(start..end.min(top));
            }
            start = start.max(end);
        }
    }

    /// Decoded SMBus and mailbox transactions since the last call.
    pub fn take_events(&mut self) -> Vec<String> {
        let mut events = self.imc.take_events();
        events.append(&mut self.pcu_mailbox.events);
        events
    }

    pub fn warm_reset(&mut self) {
        self.sad_target.reset();
        self.sad.reset();
        self.ubox_misc.reset();
        self.ubox_scratchpad.header.reset();
        self.ubox_scratchpad.warm_reset();
        self.home_agent.reset();
        self.imc.reset();
        self.dram.reset();
        self.pcu_mailbox.header.reset();
        self.pcu_mailbox.warm_reset();
        self.pcu_fuses.reset();
        self.others.values_mut().for_each(Device::reset);
        self.decode_memory();
    }
}

impl Device for Uncore {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.function_mut(self.selected)
            .map_or(width.mask(), |function| function.read(offset, width))
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        if let Some(function) = self.function_mut(self.selected) {
            function.write(offset, width, value);
        }
        match self.selected {
            dram::CPGC => self.dram.cpgc_written(offset),
            Self::SAD_TARGET | Self::HOME_AGENT => self.decode_memory(),
            _ => {}
        }
    }

    fn storage_only(&self, offset: u64) -> bool {
        self.function(self.selected)
            .is_some_and(|function| function.storage_only(offset))
    }

    fn name(&self, offset: u64) -> Option<String> {
        self.function(self.selected)?.name(offset)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GIB: u64 = 1 << 30;

    fn write(uncore: &mut Uncore, (device, function): Function, register: u64, value: u32) {
        assert!(uncore.select(Bdf::new(uncore.bus(), device, function)));
        uncore.write(register, Width::B4, value.into());
    }

    fn read(uncore: &mut Uncore, (device, function): Function, register: u64) -> u32 {
        assert!(uncore.select(Bdf::new(uncore.bus(), device, function)));
        uncore.read(register, Width::B4) as u32
    }

    #[test]
    fn the_mmcfg_base_does_not_depend_on_the_length() {
        const SAD: Function = (0x0f, 5);
        let mut uncore = Uncore::new(1);
        write(&mut uncore, SAD, 0xc0, 0x7c00_0000);
        assert_eq!(uncore.decode_mmcfg(0x7c00_0000), None);
        write(&mut uncore, SAD, 0xc0, 0x7c00_0001);
        assert_eq!(uncore.decode_mmcfg(0x7bff_ffff), None);
        let ubox = (Bdf::new(0xff, 0x10, 7), 0xd0);
        assert_eq!(uncore.decode_mmcfg(0x7c00_0000 + 0xff8_70d0), Some(ubox));
        write(&mut uncore, SAD, 0xc0, 0x7c00_0001 | 2 << 1);
        assert_eq!(uncore.decode_mmcfg(0x8000_0000), None, "64 MiB");
    }

    #[test]
    fn memory_needs_a_sad_rule_a_tad_rule_and_pam() {
        let last = |end: u64| (end / (64 << 20) - 1) as u32;
        let mut uncore = Uncore::new(1);
        assert!(!uncore.routes_to_memory(0x1000, false));
        // SAD: memory up to 2 GiB, then MMIO up to 4 GiB, then memory.
        write(
            &mut uncore,
            Uncore::SAD_TARGET,
            0x60,
            last(2 * GIB) << 6 | 1,
        );
        write(
            &mut uncore,
            Uncore::SAD_TARGET,
            0x68,
            last(4 * GIB) << 6 | 1 << 2 | 1,
        );
        write(
            &mut uncore,
            Uncore::SAD_TARGET,
            0x70,
            last(8 * GIB) << 6 | 1,
        );
        assert!(!uncore.routes_to_memory(0x1000, false));
        write(&mut uncore, Uncore::HOME_AGENT, 0x40, last(GIB) << 12);
        write(&mut uncore, Uncore::HOME_AGENT, 0x44, last(6 * GIB) << 12);
        let routed = [0x1000, 2 * GIB - 1, 2 * GIB, 4 * GIB, 6 * GIB - 1, 6 * GIB]
            .map(|addr| uncore.routes_to_memory(addr, false));
        assert_eq!(routed, [true, true, false, true, true, false]);

        // PAM0 makes F0000h read-only memory.
        write(&mut uncore, Uncore::SAD_TARGET, 0x40, 0x10);
        assert!(uncore.routes_to_memory(0xf_0000, false));
        assert!(!uncore.routes_to_memory(0xf_0000, true));
        assert!(!uncore.routes_to_memory(0xa_0000, false));
    }

    #[test]
    fn a_warm_reset_relocks_the_memory_pll_and_keeps_sticky_state() {
        const PCU: Function = (0x1e, 1);
        const SCRATCHPAD: Function = (0x10, 7);
        let mut uncore = Uncore::new(0x3f);
        write(&mut uncore, SCRATCHPAD, 0x5c, 0x1234);
        write(&mut uncore, SCRATCHPAD, 0xd0, 0x8000_ff00);
        assert_eq!(uncore.bus(), 0xff);
        write(&mut uncore, PCU, 0x98, 0x8000_000e);
        assert_eq!(read(&mut uncore, PCU, 0x98), 0xe);
        assert_eq!(read(&mut uncore, PCU, 0x9c), 0);

        uncore.warm_reset();
        assert_eq!(uncore.bus(), RESET_BUS);
        assert_eq!(read(&mut uncore, PCU, 0x9c), 0xe);
        assert_eq!(read(&mut uncore, SCRATCHPAD, 0x5c), 0x1234);
        assert_eq!(read(&mut uncore, (0x1e, 3), 0xb4), 0x3f);
    }
}
