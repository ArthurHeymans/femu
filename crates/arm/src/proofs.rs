//! Bounded Kani proofs for ARMv6 arithmetic, CP15 invariants, VMSAv6 MMU/TLB
//! refinement, and ARM/Thumb instruction decoding and execution safety.

use femu_bus::Width;

use crate::arith;
use crate::arm;
use crate::cp15::{ArmArch, Cp15, Cp15Effect, SCTLR_M, SCTLR_U, SCTLR_XP};
use crate::cpu::{CPSR_A, CPSR_F, CPSR_I, CPSR_MODE_MASK, CPSR_T, Cpu, Exception, Mode};
use crate::mmu::{self, AccessKind, Tlb};
use crate::{Env, thumb};

struct StubEnv {
    l1: u32,
    l2: u32,
    l1_addr: u32,
    read_val: u32,
    unmodelled_called: bool,
    global_monitor: bool,
}

impl StubEnv {
    fn new(l1: u32, l2: u32, l1_addr: u32) -> Self {
        Self {
            l1,
            l2,
            l1_addr,
            read_val: 0,
            unmodelled_called: false,
            global_monitor: false,
        }
    }
}

impl Env for StubEnv {
    fn read_phys(&mut self, addr: u32, _width: Width) -> u32 {
        if addr == self.l1_addr {
            self.l1
        } else {
            self.l2
        }
    }

    fn write_phys(&mut self, _addr: u32, _width: Width, _value: u32) {}

    fn fetch_phys(&mut self, _addr: u32, _width: Width) -> Option<u32> {
        Some(self.read_val)
    }

    fn global_exclusive_monitor(&self) -> bool {
        self.global_monitor
    }

    fn cp15_unmodelled(
        &mut self,
        _crn: u8,
        _opc1: u8,
        _crm: u8,
        _opc2: u8,
        _write: bool,
        _val: u32,
    ) {
        self.unmodelled_called = true;
    }
}

fn any_access_kind() -> AccessKind {
    match kani::any::<u8>() % 3 {
        0 => AccessKind::Read,
        1 => AccessKind::Write,
        _ => AccessKind::Fetch,
    }
}

fn any_cp15_valid() -> Cp15 {
    Cp15 {
        arch: ArmArch::Armv6,
        midr: kani::any(),
        rmr: kani::any(),
        ctr: kani::any(),
        sctlr: (kani::any::<u32>() & !0x78) | 0x78,
        actlr: kani::any(),
        cpacr: kani::any(),
        ttbr0: kani::any(),
        ttbr1: kani::any(),
        ttbcr: kani::any::<u32>() & 0x7,
        dacr: kani::any(),
        dfsr: kani::any(),
        ifsr: kani::any(),
        dfar: kani::any(),
        ifar: kani::any(),
        prrr: kani::any(),
        nmrr: kani::any(),
        vbar: kani::any::<u32>() & !0x1f,
        fcseidr: kani::any::<u32>() & 0xfe00_0000,
        contextidr: kani::any(),
        tpidrurw: kani::any(),
        tpidruro: kani::any(),
        tpidrprw: kani::any(),
        csselr: kani::any(),
        cbar: kani::any(),
        ppremap: kani::any(),
        pmnc: kani::any(),
        ccnt: kani::any(),
        timer_hz: 1_200_000_000,
        cntfrq: kani::any(),
        cntp_cval: kani::any(),
        cntp_ctl: kani::any(),
        cntv_cval: kani::any(),
        cntv_ctl: kani::any(),
        cntp_irq: None,
        cntv_irq: None,
    }
}

fn any_valid_mode() -> Mode {
    match kani::any::<u8>() % 7 {
        0 => Mode::User,
        1 => Mode::Fiq,
        2 => Mode::Irq,
        3 => Mode::Svc,
        4 => Mode::Abort,
        5 => Mode::Undef,
        _ => Mode::System,
    }
}

fn any_cpu_for_exec() -> Cpu {
    let mut cpu = Cpu::reset();
    let mode = any_valid_mode();
    let flags = kani::any::<u32>() & !CPSR_MODE_MASK;
    cpu.cpsr = flags | (mode as u32);
    cpu.r = kani::any();
    cpu.cp15 = any_cp15_valid();
    cpu.exclusive_addr = if kani::any() { Some(kani::any()) } else { None };
    cpu
}

fn ref_lsl(val: u32, amount: u32, c_in: bool) -> (u32, bool) {
    if amount == 0 {
        (val, c_in)
    } else if amount <= 32 {
        let wide = u64::from(val) << amount;
        (wide as u32, (wide >> 32) & 1 != 0)
    } else {
        (0, false)
    }
}

fn ref_lsr(val: u32, amount: u32, c_in: bool) -> (u32, bool) {
    if amount == 0 {
        (val, c_in)
    } else if amount <= 32 {
        let wide = u64::from(val) << 1;
        let shifted = wide >> amount;
        ((shifted >> 1) as u32, shifted & 1 != 0)
    } else {
        (0, false)
    }
}

fn ref_asr(val: u32, amount: u32, c_in: bool) -> (u32, bool) {
    if amount == 0 {
        (val, c_in)
    } else {
        let eff = amount.min(32);
        let wide = i64::from(val as i32) << 1;
        let shifted = wide >> eff;
        ((shifted >> 1) as u32, shifted & 1 != 0)
    }
}

fn ref_ror(val: u32, amount: u32) -> (u32, bool) {
    let r = amount & 31;
    if r == 0 {
        (val, val & 0x8000_0000 != 0)
    } else {
        let doubled = u64::from(val) | (u64::from(val) << 32);
        let res = (doubled >> r) as u32;
        (res, res & 0x8000_0000 != 0)
    }
}

#[kani::proof]
#[kani::solver(cadical)]
fn shift_imm_matches_wide_reference() {
    let val: u32 = kani::any();
    let shift_type: u32 = kani::any();
    let amount: u32 = kani::any();
    kani::assume(amount < 32);
    let c_in: bool = kani::any();
    let got = arith::shift_imm(val, shift_type, amount, c_in);
    let expected = match shift_type & 3 {
        0 => ref_lsl(val, amount, c_in),
        1 => ref_lsr(val, if amount == 0 { 32 } else { amount }, c_in),
        2 => ref_asr(val, if amount == 0 { 32 } else { amount }, c_in),
        _ => {
            if amount == 0 {
                // RRX: 33-bit rotate right through carry.
                let wide = u64::from(val) | (u64::from(c_in) << 32);
                ((wide >> 1) as u32, wide & 1 != 0)
            } else {
                ref_ror(val, amount)
            }
        }
    };
    assert_eq!(got, expected);
}

#[kani::proof]
#[kani::solver(cadical)]
fn shift_reg_matches_wide_reference() {
    let val: u32 = kani::any();
    let shift_type: u32 = kani::any();
    let amount: u32 = kani::any();
    let c_in: bool = kani::any();
    let got = arith::shift_reg(val, shift_type, amount, c_in);
    let s = amount & 0xff;
    let expected = if s == 0 {
        (val, c_in)
    } else {
        match shift_type & 3 {
            0 => ref_lsl(val, s, c_in),
            1 => ref_lsr(val, s, c_in),
            2 => ref_asr(val, s, c_in),
            _ => ref_ror(val, s),
        }
    };
    assert_eq!(got, expected);
}

// Checks TLB consistency against a fresh page-table walk across DACR changes
// (not a full VMSAv6 specification proof).
#[kani::proof]
#[kani::solver(cadical)]
fn mmu_tlb_hit_matches_walk_across_dacr_changes() {
    let mut cp15 = any_cp15_valid();
    cp15.sctlr |= SCTLR_M;
    let va: u32 = kani::any();
    let kind1 = any_access_kind();
    let kind2 = any_access_kind();
    let priv1: bool = kani::any();
    let priv2: bool = kani::any();
    let l1: u32 = kani::any();
    let l2: u32 = kani::any();

    let mva = if va < 0x0200_0000 {
        va | cp15.fcseidr
    } else {
        va
    };
    let n = cp15.ttbcr & 0x7;
    let use_ttbr0 = n == 0 || (mva >> (32 - n)) == 0;
    let l1_base = if use_ttbr0 {
        cp15.ttbr0 & (0xffff_ffffu32 << (14 - n))
    } else {
        cp15.ttbr1 & 0xffff_c000
    };
    let l1_addr = l1_base | (((mva >> 20) & 0xfff) << 2);

    let mut env = StubEnv::new(l1, l2, l1_addr);
    let mut tlb = Tlb::default();
    let _ = tlb.translate(&cp15, &mut env, va, kind1, priv1);

    // Change DACR without flushing the TLB (CP15 c3 does not flush TLB).
    cp15.dacr = kani::any();

    let cached_res = tlb.translate(&cp15, &mut env, va, kind2, priv2);
    let mut fresh_tlb = Tlb::default();
    let fresh_res = fresh_tlb.translate(&cp15, &mut env, va, kind2, priv2);
    assert_eq!(cached_res, fresh_res);
}

#[kani::proof]
fn cp15_write_preserves_invariants_and_flush_effects() {
    let mut cp15 = any_cp15_valid();
    let mut env = StubEnv::new(0, 0, 0);
    let crn: u8 = kani::any();
    let opc1: u8 = kani::any();
    let crm: u8 = kani::any();
    let opc2: u8 = kani::any();
    let val: u32 = kani::any();
    kani::assume(crn < 16 && opc1 < 8 && crm < 16 && opc2 < 8);

    let old_sctlr = cp15.sctlr;
    let effect = cp15.write(&mut env, crn, opc1, crm, opc2, val);

    // State invariants must hold after every CP15 write.
    assert_eq!(cp15.sctlr & 0x78, 0x78);
    assert!(cp15.ttbcr <= 7);
    assert_eq!(cp15.vbar & 0x1f, 0);
    assert_eq!(cp15.fcseidr & 0x01ff_ffff, 0);

    // Any change to translation control bits must request a TLB flush.
    if (crn, opc1, crm, opc2) == (1, 0, 0, 0)
        && ((old_sctlr ^ cp15.sctlr) & (SCTLR_M | SCTLR_XP | SCTLR_U)) != 0
    {
        assert_eq!(effect, Cp15Effect::FlushTlb);
    }
    if matches!(
        (crn, opc1, crm, opc2),
        (2, 0, 0, 0 | 1 | 2) | (8, 0, _, _) | (13, 0, 0, 0 | 1)
    ) {
        assert_eq!(effect, Cp15Effect::FlushTlb);
    }
}

#[kani::proof]
#[kani::solver(cadical)]
fn take_exception_sets_cpsr_and_preserves_spsr() {
    let mut cpu = any_cpu_for_exec();
    let old_cpsr = cpu.cpsr;
    let exc = match kani::any::<u8>() % 6 {
        0 => Exception::Undef,
        1 => Exception::Svc,
        2 => Exception::PrefetchAbort,
        3 => Exception::DataAbort,
        4 => Exception::Irq,
        _ => Exception::Fiq,
    };
    cpu.take_exception(exc);
    assert_eq!(cpu.cpsr & CPSR_T != 0, cpu.cp15.thumb_exceptions());
    assert_ne!(cpu.cpsr & CPSR_I, 0);
    assert_eq!(cpu.spsr(), old_cpsr);
    assert!(cpu.exclusive_addr.is_none());
    assert!(!cpu.halted);
    assert!(cpu.pc_written);
    if matches!(exc, Exception::Fiq) {
        assert_ne!(cpu.cpsr & CPSR_F, 0);
    }
    if matches!(
        exc,
        Exception::DataAbort | Exception::PrefetchAbort | Exception::Irq | Exception::Fiq
    ) {
        assert_ne!(cpu.cpsr & CPSR_A, 0);
    }
}

#[expect(dead_code, reason = "referenced only via #[kani::stub]")]
fn stub_read_mem<E: Env>(
    _cpu: &mut Cpu,
    _env: &mut E,
    _va: u32,
    _width: Width,
    _force_user: bool,
) -> Result<u32, mmu::MmuFault> {
    if kani::any() {
        Ok(kani::any())
    } else {
        Err(mmu::MmuFault {
            fsr: kani::any(),
            far: kani::any(),
        })
    }
}

#[expect(dead_code, reason = "referenced only via #[kani::stub]")]
fn stub_write_mem<E: Env>(
    _cpu: &mut Cpu,
    _env: &mut E,
    _va: u32,
    _width: Width,
    _val: u32,
    _force_user: bool,
) -> Result<(), mmu::MmuFault> {
    if kani::any() {
        Ok(())
    } else {
        Err(mmu::MmuFault {
            fsr: kani::any(),
            far: kani::any(),
        })
    }
}

#[expect(dead_code, reason = "referenced only via #[kani::stub]")]
fn stub_tlb_translate<E: Env>(
    _tlb: &mut Tlb,
    _cp15: &Cp15,
    _env: &mut E,
    _va: u32,
    _kind: AccessKind,
    _privileged: bool,
) -> Result<u32, mmu::MmuFault> {
    if kani::any() {
        Ok(kani::any())
    } else {
        Err(mmu::MmuFault {
            fsr: kani::any(),
            far: kani::any(),
        })
    }
}

#[expect(dead_code, reason = "referenced only via #[kani::stub]")]
fn stub_take_exception(_cpu: &mut Cpu, _exc: Exception) {}

fn check_thumb_group<const TOP3: u16>() {
    let mut cpu = any_cpu_for_exec();
    cpu.cp15.sctlr &= !SCTLR_M;
    let mut env = StubEnv::new(0, 0, 0);
    env.read_val = kani::any();
    env.global_monitor = kani::any();
    let instr = (TOP3 << 13) | (kani::any::<u16>() & 0x1fff);
    let _ = thumb::exec(&mut cpu, &mut env, instr);
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::solver(cadical)]
fn thumb_exec_g0_shift_add_sub() {
    check_thumb_group::<0>();
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::solver(cadical)]
fn thumb_exec_g1_imm() {
    check_thumb_group::<1>();
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::solver(cadical)]
fn thumb_exec_g2_alu_ldst() {
    check_thumb_group::<2>();
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::solver(cadical)]
fn thumb_exec_g3_ldst_imm() {
    check_thumb_group::<3>();
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::solver(cadical)]
fn thumb_exec_g4_ldst_hw_sp() {
    check_thumb_group::<4>();
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::unwind(10)]
#[kani::solver(cadical)]
fn thumb_exec_g5_add_pc_sp_misc() {
    check_thumb_group::<5>();
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::unwind(10)]
#[kani::solver(cadical)]
fn thumb_exec_g6_ldm_stm_b_svc() {
    check_thumb_group::<6>();
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::solver(cadical)]
fn thumb_exec_g7_branch() {
    check_thumb_group::<7>();
}

fn check_arm_op1<const COND: u32, const OP1: u32>() {
    let mut cpu = any_cpu_for_exec();
    cpu.cp15.sctlr &= !SCTLR_M;
    let mut env = StubEnv::new(0, 0, 0);
    env.read_val = kani::any();
    env.global_monitor = kani::any();
    let base = (COND << 28) | (OP1 << 25);
    let instr = base | (kani::any::<u32>() & 0x01ff_ffff);
    let _ = arm::exec(&mut cpu, &mut env, instr);
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::solver(cadical)]
fn arm_exec_uncond() {
    let mut cpu = any_cpu_for_exec();
    cpu.cp15.sctlr &= !SCTLR_M;
    let mut env = StubEnv::new(0, 0, 0);
    env.read_val = kani::any();
    env.global_monitor = kani::any();
    let instr = 0xf000_0000 | (kani::any::<u32>() & 0x0fff_ffff);
    let _ = arm::exec(&mut cpu, &mut env, instr);
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::solver(cadical)]
fn arm_exec_op1_0_dp_mul_sync() {
    check_arm_op1::<0xe, 0>();
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::solver(cadical)]
fn arm_exec_op1_1_dp_imm() {
    check_arm_op1::<0xe, 1>();
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::solver(cadical)]
fn arm_exec_op1_2_ldst_imm() {
    check_arm_op1::<0xe, 2>();
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::solver(cadical)]
fn arm_exec_op1_3_ldst_reg_media() {
    check_arm_op1::<0xe, 3>();
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::unwind(18)]
#[kani::solver(cadical)]
fn arm_exec_op1_4_ldm_stm() {
    check_arm_op1::<0xe, 4>();
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::solver(cadical)]
fn arm_exec_op1_5_branch() {
    check_arm_op1::<0xe, 5>();
}

#[kani::proof]
#[kani::stub(Cpu::read_mem, stub_read_mem)]
#[kani::stub(Cpu::write_mem, stub_write_mem)]
#[kani::stub(Tlb::translate, stub_tlb_translate)]
#[kani::stub(Cpu::take_exception, stub_take_exception)]
#[kani::solver(cadical)]
fn arm_exec_op1_6_7_coproc_svc() {
    let mut cpu = any_cpu_for_exec();
    cpu.cp15.sctlr &= !SCTLR_M;
    let mut env = StubEnv::new(0, 0, 0);
    env.read_val = kani::any();
    env.global_monitor = kani::any();
    let op1 = if kani::any() { 6u32 } else { 7u32 };
    let instr = 0xe000_0000 | (op1 << 25) | (kani::any::<u32>() & 0x01ff_ffff);
    let _ = arm::exec(&mut cpu, &mut env, instr);
}
