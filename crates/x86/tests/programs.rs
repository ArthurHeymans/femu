//! Small assembled programs that exercise what arithmetic alone does not:
//! operand decoding, the stack, string instructions, mode switches,
//! interrupts and faults.

use femu_x86::{CF, Cpu, DecodeCache, Env, Fault, IF, Outcome, Trap, Width, ZF, gpr, seg};
use iced_x86::IcedError;
use iced_x86::code_asm::*;

/// Real-mode segment the programs are loaded and run at.
const CODE_SEGMENT: u16 = 0x1000;
const CODE_BASE: usize = 0x1_0000;

#[derive(Clone)]
struct Flat {
    ram: Vec<u8>,
    port_writes: Vec<(u16, u64)>,
}

impl Env for Flat {
    fn mem_read(&mut self, addr: u64, width: Width) -> u64 {
        let at = addr as usize;
        let mut bytes = [0u8; 8];
        bytes[..width.bytes() as usize].copy_from_slice(&self.ram[at..at + width.bytes() as usize]);
        u64::from_le_bytes(bytes)
    }

    fn mem_write(&mut self, addr: u64, width: Width, value: u64) {
        let at = addr as usize;
        let bytes = value.to_le_bytes();
        self.ram[at..at + width.bytes() as usize].copy_from_slice(&bytes[..width.bytes() as usize]);
    }

    fn peek(&mut self, addr: u64, buf: &mut [u8]) -> bool {
        buf.copy_from_slice(&self.ram[addr as usize..][..buf.len()]);
        true
    }

    fn io_read(&mut self, port: u16, _width: Width) -> u64 {
        u64::from(port) + 1
    }

    fn io_write(&mut self, port: u16, _width: Width, value: u64) {
        self.port_writes.push((port, value));
    }

    fn cpuid(&mut self, leaf: u32, _subleaf: u32) -> [u32; 4] {
        [leaf, 1, 2, 3]
    }

    fn rdmsr(&mut self, index: u32) -> Option<u64> {
        (index == 0x10).then_some(0x1122_3344_5566_7788)
    }

    fn wrmsr(&mut self, _index: u32, _value: u64) -> Option<()> {
        None
    }

    fn rdtsc(&mut self) -> u64 {
        0
    }
}

type Assemble = fn(&mut CodeAssembler) -> Result<(), IcedError>;

fn assemble(bitness: u32, origin: u64, program: Assemble) -> Vec<u8> {
    let mut a = CodeAssembler::new(bitness).unwrap();
    program(&mut a).unwrap();
    a.assemble(origin).unwrap()
}

/// A machine with 2 MiB of RAM, the program at `CODE_SEGMENT:0` in real mode
/// and a stack below it.
fn machine(program: Assemble) -> (Cpu, Flat) {
    let mut env = Flat {
        ram: vec![0; 0x20_0000],
        port_writes: Vec::new(),
    };
    let code = assemble(16, 0, program);
    env.ram[CODE_BASE..CODE_BASE + code.len()].copy_from_slice(&code);
    let mut cpu = Cpu::reset(0);
    cpu.seg[seg::CS].selector = CODE_SEGMENT;
    cpu.seg[seg::CS].base = CODE_BASE as u64;
    cpu.ip = 0;
    cpu.gpr[gpr::SP] = 0x8000;
    (cpu, env)
}

/// One step, which must be the same from a decode cache.
#[track_caller]
fn step(cpu: &mut Cpu, env: &mut (impl Env + Clone)) -> Result<Outcome, Trap> {
    let (mut cached, mut cached_env) = (cpu.clone(), env.clone());
    let mut cache = DecodeCache::new(cpu.features);
    let outcome = cpu.step(env);
    assert_eq!(cached.step_cached(&mut cached_env, &mut cache), outcome);
    assert_eq!(cached, *cpu);
    outcome
}

/// Runs until HLT and returns the number of steps taken. A second processor
/// runs the same program from a decode cache and must agree at every step.
#[track_caller]
fn run_to_halt(cpu: &mut Cpu, env: &mut Flat) -> usize {
    let (mut cached, mut cached_env) = (cpu.clone(), env.clone());
    let mut cache = DecodeCache::new(cpu.features);
    for steps in 1..100_000 {
        let outcome = cpu.step(env);
        assert_eq!(
            cached.step_cached(&mut cached_env, &mut cache),
            outcome,
            "cached step {steps}"
        );
        assert_eq!(cached, *cpu, "cached step {steps}");
        match outcome {
            Ok(Outcome::Retired) => {}
            Ok(Outcome::Halted | Outcome::Asleep) => {
                assert!(cached_env.ram == env.ram, "cached memory differs");
                return steps;
            }
            Err(trap) => panic!("{trap:?} at {:04x}:{:x}", cpu.seg[seg::CS].selector, cpu.ip),
        }
    }
    panic!("no HLT");
}

fn reg32(cpu: &Cpu, index: usize) -> u32 {
    cpu.gpr[index] as u32
}

#[test]
fn operand_forms() {
    let (mut cpu, mut env) = machine(|a| {
        // High-byte registers are not registers 4 to 7.
        a.mov(ebx, 0x1122_3344u32)?;
        a.mov(ah, 0x7f)?;
        a.mov(al, 1)?;
        a.add(ah, al)?; // 0x80: overflow, no carry
        a.seto(cl)?;
        a.mov(ch, bh)?; // 0x33
        // Sign- and zero-extension, and an 8-bit immediate widened to 32.
        a.movsx(edx, ah)?; // 0xffffff80
        a.movzx(si, ah)?; // 0x0080
        a.add(edx, -2)?; // 0xffffff7e
        // 16-bit addressing wraps at 64 KiB and BP defaults to SS.
        a.mov(bp, 0xfffeu32)?;
        a.mov(di, 5)?;
        a.mov(word_ptr(bp + di), 0xbeefu32)?; // ss:0003
        a.lea(di, word_ptr(bp + di + 0x10))?; // 0x0013
        a.hlt()?;
        Ok(())
    });
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(reg32(&cpu, gpr::AX) & 0xffff, 0x8001);
    assert_eq!(reg32(&cpu, gpr::CX) & 0xffff, 0x3301);
    assert_eq!(reg32(&cpu, gpr::DX), 0xffff_ff7e);
    assert_eq!(reg32(&cpu, gpr::SI), 0x80);
    assert_eq!(reg32(&cpu, gpr::DI), 0x13);
    assert_eq!(&env.ram[3..5], [0xef, 0xbe]);
    // The 16-bit writes left the upper half of EBX alone.
    assert_eq!(reg32(&cpu, gpr::BX), 0x1122_3344);
}

#[test]
fn stack_pointer_corner_cases() {
    let (mut cpu, mut env) = machine(|a| {
        a.mov(eax, 0xaabb_ccddu32)?;
        a.push(eax)?; // 32-bit push from 16-bit code
        a.push(sp)?; // pushes the value from before the push
        a.pop(bx)?;
        a.mov(bp, sp)?;
        a.push(0x1234)?;
        a.pop(word_ptr(esp))?; // addressed after SP moved back up
        a.pusha()?;
        a.mov(di, 0xffffu32)?;
        a.popa()?;
        a.pop(ecx)?;
        a.hlt()?;
        Ok(())
    });
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(reg32(&cpu, gpr::BX), 0x7ffc);
    assert_eq!(reg32(&cpu, gpr::DI), 0);
    // POP [ESP] overwrote the low half of the EAX pushed first.
    assert_eq!(reg32(&cpu, gpr::CX), 0xaabb_1234);
    assert_eq!(reg32(&cpu, gpr::SP), 0x8000);
}

/// MMX registers as the scratch storage early firmware uses them for.
#[test]
fn mmx_registers_hold_values() {
    let (mut cpu, mut env) = machine(|a| {
        a.mov(eax, 0x8765_4321u32)?;
        a.movd(mm5, eax)?;
        a.movq(mm2, mm5)?;
        a.movq(qword_ptr(0x1000), mm2)?;
        a.mov(eax, 0)?;
        a.movd(ebx, mm2)?;
        a.movq(mm7, qword_ptr(0x1008))?;
        a.hlt()?;
        Ok(())
    });
    env.ram[0x1008..0x1010].copy_from_slice(&0x1122_3344_5566_7788u64.to_le_bytes());
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(reg32(&cpu, gpr::BX), 0x8765_4321);
    assert_eq!(&env.ram[0x1000..0x1008], 0x8765_4321u64.to_le_bytes());
    assert_eq!(cpu.fpu.registers[7].significand, 0x1122_3344_5566_7788);
}

/// The x87 compares from before the P6 report through the status word, which
/// code moves to the flags with FNSTSW AX and SAHF.
#[test]
fn x87_compares_set_the_status_word_and_pop() {
    const LESS: u16 = 0x0100;
    const EQUAL: u16 = 0x4000;
    const UNORDERED: u16 = 0x4500;
    const CONDITION: u16 = 0x4700;
    const INVALID: u16 = 1;

    let (mut cpu, mut env) = machine(|a| {
        a.fld(qword_ptr(0x1000))?; // 1.0
        a.fcom(dword_ptr(0x1010))?; // with 2.0
        a.fnstsw(word_ptr(0x2000))?;
        a.fld(qword_ptr(0x1000))?;
        a.fucompp()?; // 1.0 with 1.0
        a.fnstsw(word_ptr(0x2002))?;
        a.fld(qword_ptr(0x1000))?;
        a.ftst()?;
        a.fnstsw(word_ptr(0x2004))?;
        a.fld(qword_ptr(0x1008))?; // NaN
        a.fucomp(st0, st1)?;
        a.fnstsw(word_ptr(0x2006))?;
        a.fcomp(qword_ptr(0x1008))?;
        a.fnstsw(word_ptr(0x2008))?;
        a.hlt()?;
        Ok(())
    });
    env.ram[0x1000..0x1008].copy_from_slice(&1f64.to_le_bytes());
    env.ram[0x1008..0x1010].copy_from_slice(&f64::NAN.to_le_bytes());
    env.ram[0x1010..0x1014].copy_from_slice(&2f32.to_le_bytes());
    run_to_halt(&mut cpu, &mut env);

    let status: [u16; 5] = std::array::from_fn(|i| {
        u16::from_le_bytes(env.ram[0x2000 + 2 * i..][..2].try_into().unwrap())
    });
    assert_eq!(
        status.map(|sw| sw & CONDITION),
        [LESS, EQUAL, 0, UNORDERED, UNORDERED]
    );
    // Only the ordered compare objects to a quiet NaN.
    assert_eq!(status.map(|sw| sw & INVALID), [0, 0, 0, 0, INVALID]);
    assert_eq!(cpu.fpu.status >> 11 & 7, 0, "every operand was popped");
}

/// A task switch. The x87 and MMX registers are one file, which FXSAVE stores
/// from ST(0) up with a bit per physical register that holds a value (SDM
/// Vol. 1 10.5.1).
#[test]
fn fxsave_and_fxrstor_keep_the_x87_stack() {
    let (mut cpu, mut env) = machine(|a| {
        a.fninit()?;
        a.fld(qword_ptr(0x1000))?;
        a.fild(qword_ptr(0x1008))?;
        a.fxsave(ptr(0x2000))?;
        // The other task uses MMX.
        a.fninit()?;
        a.movq(mm1, qword_ptr(0x1000))?;
        a.fxsave(ptr(0x2200))?;
        a.emms()?;
        a.fxrstor(ptr(0x2000))?;
        a.fstp(tword_ptr(0x1010))?;
        a.fstp(qword_ptr(0x1020))?;
        a.hlt()?;
        Ok(())
    });
    env.ram[0x1000..0x1008].copy_from_slice(&1.5f64.to_le_bytes());
    env.ram[0x1008..0x1010].copy_from_slice(&(i64::MIN + 1).to_le_bytes());
    run_to_halt(&mut cpu, &mut env);

    let status_and_tag = |at: usize| {
        let status = u16::from_le_bytes(env.ram[at + 2..at + 4].try_into().unwrap());
        (status, env.ram[at + 4])
    };
    let float80 = |at: usize| {
        let significand = u64::from_le_bytes(env.ram[at..at + 8].try_into().unwrap());
        let sign_exponent = u16::from_le_bytes(env.ram[at + 8..at + 10].try_into().unwrap());
        (sign_exponent, significand)
    };
    let integer = (0x8000 | (16383 + 62), u64::MAX - 1);
    assert_eq!(float80(0x1010), integer, "ST(0) after FXRSTOR");
    assert_eq!(float80(0x2020), integer, "ST(0) in the image");
    assert_eq!(float80(0x2030), (16383, 3 << 62), "ST(1) in the image");
    assert_eq!(status_and_tag(0x2000), (6 << 11, 0b1100_0000));
    // An MMX write makes every register valid and sets TOP to 0.
    assert_eq!(float80(0x2230), (0xffff, 1.5f64.to_bits()), "MM1");
    assert_eq!(status_and_tag(0x2200), (0, 0xff));
    assert_eq!(&env.ram[0x1020..0x1028], 1.5f64.to_le_bytes());
}

/// An MMX value is no x87 operand, and neither is the difference of two
/// infinities a number. Both set IE and give the indefinite value (SDM Vol. 1
/// table 8-10).
#[test]
fn invalid_x87_arithmetic_sets_the_status_word() {
    let (mut cpu, mut env) = machine(|a| {
        a.mov(eax, 1)?;
        a.movd(mm0, eax)?;
        a.fadd_2(st0, st0)?;
        a.fnstsw(word_ptr(0x2000))?;
        a.fstp(tword_ptr(0x2010))?;
        a.fninit()?;
        a.fld(qword_ptr(0x1000))?;
        a.fsub_2(st0, st0)?;
        a.fnstsw(word_ptr(0x2002))?;
        a.fstp(tword_ptr(0x2020))?;
        a.hlt()?;
        Ok(())
    });
    env.ram[0x1000..0x1008].copy_from_slice(&f64::INFINITY.to_le_bytes());
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(
        [env.ram[0x2000] & 1, env.ram[0x2002] & 1],
        [1, 1],
        "FSW.IE after the MMX value and after the infinities"
    );
    let indefinite = [0, 0, 0, 0, 0, 0, 0, 0xc0, 0xff, 0xff];
    assert_eq!(env.ram[0x2010..0x201a], indefinite);
    assert_eq!(env.ram[0x2020..0x202a], indefinite);
}

/// An 80-bit exponent reaches far beyond that of a double. The difference of
/// two such numbers is not that of two infinities.
#[test]
fn x87_arithmetic_has_the_range_of_an_80_bit_number() {
    let (mut cpu, mut env) = machine(|a| {
        a.fld(tword_ptr(0x1000))?;
        a.fsub_2(st0, st0)?;
        a.fnstsw(word_ptr(0x2000))?;
        a.fstp(tword_ptr(0x2010))?;
        a.hlt()?;
        Ok(())
    });
    // 2^2000
    env.ram[0x1000..0x1008].copy_from_slice(&(1u64 << 63).to_le_bytes());
    env.ram[0x1008..0x100a].copy_from_slice(&(16383 + 2000u16).to_le_bytes());
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(env.ram[0x2000..0x2002], 0x3800u16.to_le_bytes(), "FSW");
    assert_eq!(env.ram[0x2010..0x201a], [0; 10]);
}

/// Both numbers are just below the middle of two results. Rounding to 53 bits
/// on the way would put them on it, and then up to the even one.
#[test]
fn x87_stores_round_once() {
    let (mut cpu, mut env) = machine(|a| {
        a.fld(tword_ptr(0x1000))?;
        a.fstp(qword_ptr(0x2000))?;
        a.fld(tword_ptr(0x1010))?;
        a.fstp(dword_ptr(0x2008))?;
        a.hlt()?;
        Ok(())
    });
    // A subnormal f64, and 1 + 1.5 * 2^-23.
    env.ram[0x1000..0x1008].copy_from_slice(&0x8000_0000_0017_ffffu64.to_le_bytes());
    env.ram[0x1008..0x100a].copy_from_slice(&(16383 - 1031u16).to_le_bytes());
    env.ram[0x1010..0x1018].copy_from_slice(&0x8000_017f_ffff_ffffu64.to_le_bytes());
    env.ram[0x1018..0x101a].copy_from_slice(&16383u16.to_le_bytes());
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(env.ram[0x2000..0x2008], 0x0800_0000_0001u64.to_le_bytes());
    assert_eq!(env.ram[0x2008..0x200c], 0x3f80_0001u32.to_le_bytes());
}

/// PUNPCKxx and PSHUFB share mnemonics between their MMX and XMM forms. The
/// MMX form works on 8 bytes and leaves the XMM register of that number alone.
#[test]
fn mmx_unpack_and_shuffle_leave_xmm_registers_alone() {
    let (mut cpu, mut env) = machine(|a| {
        a.punpcklbw(mm0, mm1)?;
        a.punpckhwd(mm2, mm1)?;
        a.pshufb(mm3, mm4)?;
        a.hlt()?;
        Ok(())
    });
    let xmm = std::array::from_fn(|i| 0xaaaa_0000 + i as u128);
    cpu.xmm = xmm;
    cpu.fpu.registers[0].significand = 0x0706_0504_0302_0100;
    cpu.fpu.registers[1].significand = 0x1716_1514_1312_1110;
    cpu.fpu.registers[2].significand = 0x0706_0504_0302_0100;
    cpu.fpu.registers[3].significand = 0x0706_0504_0302_0100;
    // Reverses the bytes. Bit 3 of an index is ignored; bit 7 stores zero.
    cpu.fpu.registers[4].significand = 0x8101_0203_0405_060f;
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(cpu.fpu.registers[0].significand, 0x1303_1202_1101_1000);
    assert_eq!(cpu.fpu.registers[2].significand, 0x1716_0706_1514_0504);
    assert_eq!(cpu.fpu.registers[3].significand, 0x0001_0203_0405_0607);
    assert_eq!(cpu.xmm, xmm);
}

/// CMPXCHG8B, which 32-bit code uses for 64-bit atomics.
#[test]
fn compare_and_exchange_eight_bytes() {
    let (mut cpu, mut env) = machine(|a| {
        a.mov(edx, 0x1122_3344u32)?;
        a.mov(eax, 0x5566_7788u32)?;
        a.mov(ecx, 0xaaaa_bbbbu32)?;
        a.mov(ebx, 0xcccc_ddddu32)?;
        a.cmpxchg8b(qword_ptr(0x1000))?; // equal: stores ECX:EBX
        a.setz(byte_ptr(0x1010))?;
        a.cmpxchg8b(qword_ptr(0x1000))?; // differs now: loads EDX:EAX
        a.setz(byte_ptr(0x1011))?;
        a.hlt()?;
        Ok(())
    });
    env.ram[0x1000..0x1008].copy_from_slice(&0x1122_3344_5566_7788u64.to_le_bytes());
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(
        &env.ram[0x1000..0x1008],
        0xaaaa_bbbb_cccc_ddddu64.to_le_bytes()
    );
    assert_eq!(&env.ram[0x1010..0x1012], [1, 0]);
    assert_eq!(
        (reg32(&cpu, gpr::DX), reg32(&cpu, gpr::AX)),
        (0xaaaa_bbbb, 0xcccc_dddd)
    );
}

/// An SMI and RSM: the handler runs at SMBASE + 8000h, relocates SMBASE
/// through the state save area, and everything else comes back as it was,
/// including the halt the SMI interrupted.
#[test]
fn system_management_mode_round_trip() {
    let (mut cpu, mut env) = machine(|a| {
        a.mov(ebx, 0x1234_5678u32)?;
        a.mov(esp, 0x7000)?;
        a.stc()?;
        a.hlt()?;
        Ok(())
    });
    let handler = assemble(16, 0x8000, |a| {
        a.mov(esi, 0x3_fef8u32)?;
        a.mov(dword_ptr(esi), 0x4_0000u32)?;
        a.mov(ebx, 0)?;
        a.rsm()?;
        Ok(())
    });
    env.ram[0x3_8000..0x3_8000 + handler.len()].copy_from_slice(&handler);
    run_to_halt(&mut cpu, &mut env);
    let mut expected = cpu.clone();

    cpu.enter_smm(&mut env);
    assert!(cpu.smm && !cpu.halted);
    assert_eq!(cpu.pc(), 0x3_8000);
    run_to_halt(&mut cpu, &mut env);
    expected.smbase = 0x4_0000;
    assert_eq!(cpu, expected);

    // Outside system management mode RSM is not an instruction.
    let (mut cpu, mut env) = machine(|a| a.rsm());
    assert_eq!(
        step(&mut cpu, &mut env),
        Err(Trap::Fault(Fault::InvalidOpcode))
    );
}

#[test]
fn em64t101_relocates_iedbase_across_smis() {
    let (mut cpu, mut env) = machine(|a| a.hlt());
    cpu.smm_format = femu_x86::SmmFormat::IntelEm64t101;
    let handler = assemble(16, 0x8000, |a| {
        a.mov(esi, 0x3_feecu32)?;
        a.mov(dword_ptr(esi), 0x7fc0_0000u32)?;
        a.rsm()?;
        Ok(())
    });
    env.ram[0x3_8000..0x3_8000 + handler.len()].copy_from_slice(&handler);
    cpu.enter_smm(&mut env);
    assert_eq!(env.mem_read(0x3_fefc, Width::B4), 0x30101);
    run_to_halt(&mut cpu, &mut env);
    env.mem_write(0x3_feec, Width::B4, 0);
    cpu.enter_smm(&mut env);
    assert_eq!(env.mem_read(0x3_feec, Width::B4), 0x7fc0_0000);
}

/// From 16-bit code LOOP and JCXZ count in CX and ignore the rest of ECX.
#[test]
fn loop_counter_width() {
    let (mut cpu, mut env) = machine(|a| {
        let mut again = a.create_label();
        let mut skipped = a.create_label();
        a.mov(ecx, 0x0001_0003u32)?;
        a.set_label(&mut again)?;
        a.inc(ax)?;
        a.loop_(again)?;
        a.jcxz(skipped)?;
        a.mov(ax, 0xdeadu32)?;
        a.set_label(&mut skipped)?;
        a.hlt()?;
        Ok(())
    });
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(reg32(&cpu, gpr::AX), 3);
    assert_eq!(reg32(&cpu, gpr::CX), 0x0001_0000);
}

#[test]
fn repeated_string_instructions() {
    let (mut cpu, mut env) = machine(|a| {
        // Copy forwards.
        a.mov(si, 0x1000)?;
        a.mov(di, 0x4000)?;
        a.mov(cx, 5000)?;
        a.rep().movsb()?;
        // Fill backwards.
        a.std()?;
        a.mov(di, 0x6002)?;
        a.mov(ax, 0xa5a5u32)?;
        a.mov(cx, 2)?;
        a.rep().stosw()?;
        a.cld()?;
        // Find a byte.
        a.mov(di, 0x1000)?;
        a.mov(al, 0x99u32)?;
        a.mov(cx, 0x100)?;
        a.repne().scasb()?;
        a.hlt()?;
        Ok(())
    });
    for (i, byte) in env.ram[0x1000..0x1000 + 5000].iter_mut().enumerate() {
        *byte = (i % 251) as u8;
    }
    env.ram[0x1000 + 0x40] = 0x99;
    let expected = env.ram[0x1000..0x1000 + 5000].to_vec();

    // A long repeat is restartable: one step does part of it and leaves the
    // instruction pointer on it, with the registers describing the rest.
    for _ in 0..3 {
        step(&mut cpu, &mut env).unwrap();
    }
    let copy = cpu.ip;
    step(&mut cpu, &mut env).unwrap();
    assert_eq!(cpu.ip, copy);
    let left = reg32(&cpu, gpr::CX);
    assert!((1..5000).contains(&left), "{left} iterations left");
    assert_eq!(reg32(&cpu, gpr::SI), 0x1000 + 5000 - left);

    run_to_halt(&mut cpu, &mut env);
    assert_eq!(&env.ram[0x4000..0x4000 + 5000], &expected[..]);
    assert_eq!(&env.ram[0x6000..0x6004], [0xa5; 4]);
    assert_eq!(env.ram[0x5fff], 0);
    assert_eq!(env.ram[0x6004], 0);
    // SCASB stopped one past the match with ZF set.
    assert_eq!(reg32(&cpu, gpr::DI), 0x1041);
    assert_eq!(reg32(&cpu, gpr::CX), 0x100 - 0x41);
    assert_ne!(cpu.flags & ZF, 0);
}

#[test]
fn repeated_compare_stops_at_the_first_difference() {
    let (mut cpu, mut env) = machine(|a| {
        a.mov(si, 0x1000)?;
        a.mov(di, 0x2000)?;
        a.mov(cx, 100)?;
        a.repe().cmpsb()?;
        a.hlt()?;
        Ok(())
    });
    env.ram[0x1000..0x1010].fill(0x11);
    env.ram[0x2000..0x2010].fill(0x11);
    env.ram[0x2007] = 0x12;
    run_to_halt(&mut cpu, &mut env);
    // Both pointers are past the differing byte, which compared below.
    assert_eq!(reg32(&cpu, gpr::SI), 0x1008);
    assert_eq!(reg32(&cpu, gpr::CX), 92);
    assert_eq!(cpu.flags & (ZF | CF), CF);
}

#[test]
fn bit_strings_and_table_lookup() {
    let (mut cpu, mut env) = machine(|a| {
        a.mov(bx, 0x1000)?;
        a.mov(ax, 35)?;
        a.bts(word_ptr(bx), ax)?; // bit 3 of the word at 0x1004
        a.mov(ax, -1)?;
        a.bts(word_ptr(bx), ax)?; // bit 15 of the word at 0x0ffe
        a.bt(word_ptr(bx), 35)?; // an immediate offset wraps: bit 3 at 0x1000
        a.setb(dl)?;
        a.mov(al, 2)?;
        a.xlatb()?;
        a.hlt()?;
        Ok(())
    });
    env.ram[0x1002] = 0x5a;
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(env.ram[0x1004], 0x08);
    assert_eq!(env.ram[0x0fff], 0x80);
    assert_eq!(reg32(&cpu, gpr::DX) & 0xff, 0);
    assert_eq!(reg32(&cpu, gpr::AX) & 0xff, 0x5a);
}

#[test]
fn software_and_external_interrupts() {
    let (mut cpu, mut env) = machine(|a| {
        a.stc()?;
        a.sti()?;
        a.int(0x21)?;
        a.mov(dx, ax)?;
        a.hlt()?; // woken by vector 0x70
        a.mov(cx, bx)?;
        a.hlt()?;
        // The INT 21h handler.
        a.mov(ax, 0x4321)?;
        a.pushf()?;
        a.pop(si)?;
        a.clc()?;
        a.iret()?;
        // The external interrupt handler.
        a.mov(bx, 0x7070)?;
        a.iret()?;
        Ok(())
    });
    // Find the handlers by their first instruction: mov ax/bx, imm16.
    let code = &env.ram[CODE_BASE..CODE_BASE + 0x40];
    let handler = code
        .windows(3)
        .position(|w| w == [0xb8, 0x21, 0x43])
        .unwrap() as u16;
    let external = code
        .windows(3)
        .position(|w| w == [0xbb, 0x70, 0x70])
        .unwrap() as u16;
    for (vector, offset) in [(0x21, handler), (0x70, external)] {
        env.ram[vector * 4..vector * 4 + 2].copy_from_slice(&offset.to_le_bytes());
        env.ram[vector * 4 + 2..vector * 4 + 4].copy_from_slice(&CODE_SEGMENT.to_le_bytes());
    }

    run_to_halt(&mut cpu, &mut env);
    assert_eq!(reg32(&cpu, gpr::DX), 0x4321);
    // Inside the handler interrupts were off; IRET brought back IF and CF.
    assert_eq!(reg32(&cpu, gpr::SI) & IF, 0);
    assert_eq!(cpu.flags & (IF | CF), IF | CF);
    assert_eq!(reg32(&cpu, gpr::SP), 0x8000);

    assert!(cpu.interruptible());
    cpu.interrupt(&mut env, 0x70).unwrap();
    run_to_halt(&mut cpu, &mut env);
    assert_eq!(reg32(&cpu, gpr::CX), 0x7070);
}

#[test]
fn a_fault_leaves_the_instruction_unexecuted() {
    let (mut cpu, mut env) = machine(|a| {
        a.mov(ax, 0x1234)?;
        a.mov(cx, 0)?;
        a.push(ax)?;
        a.div(cx)?;
        a.hlt()?;
        a.hlt()?;
        Ok(())
    });
    // The handler is the second HLT.
    let code = &env.ram[CODE_BASE..CODE_BASE + 0x20];
    let handler = code.windows(2).position(|w| w == [0xf4, 0xf4]).unwrap() as u16 + 1;
    env.ram[..2].copy_from_slice(&handler.to_le_bytes());
    env.ram[2..4].copy_from_slice(&CODE_SEGMENT.to_le_bytes());
    for _ in 0..3 {
        step(&mut cpu, &mut env).unwrap();
    }
    let before = cpu.clone();
    assert_eq!(
        step(&mut cpu, &mut env),
        Err(Trap::Fault(Fault::DivideError))
    );
    assert_eq!(cpu, before);

    // Delivered, the fault returns to the DIV itself.
    cpu.deliver(&mut env, Fault::DivideError).unwrap();
    assert_eq!(cpu.ip, u64::from(handler));
    let frame = cpu.gpr[gpr::SP] as usize;
    assert_eq!(&env.ram[frame..frame + 2], (before.ip as u16).to_le_bytes());

    // A faulting MSR access and an instruction without semantics.
    let (mut cpu, mut env) = machine(|a| {
        a.mov(ecx, 0x10)?;
        a.rdmsr()?;
        a.wrmsr()?;
        Ok(())
    });
    step(&mut cpu, &mut env).unwrap();
    step(&mut cpu, &mut env).unwrap();
    assert_eq!(
        (reg32(&cpu, gpr::DX), reg32(&cpu, gpr::AX)),
        (0x1122_3344, 0x5566_7788)
    );
    assert_eq!(
        step(&mut cpu, &mut env),
        Err(Trap::Fault(Fault::GeneralProtection(0)))
    );

    let (mut cpu, mut env) = machine(|a| a.fsin());
    let before = cpu.clone();
    assert!(
        matches!(step(&mut cpu, &mut env), Err(Trap::Unimplemented(what)) if what.contains("fsin"))
    );
    assert_eq!(cpu, before);
}

#[test]
fn i386_int80_uses_the_tss_stack_and_iret_restores_user_esp() {
    let (mut cpu, mut env) = machine(|a| a.nop());
    cpu.cr0 |= 1;
    cpu.gdtr.base = 0x4000;
    cpu.gdtr.limit = 0x2f;
    cpu.idtr.base = 0x6000;
    cpu.idtr.limit = 0x7ff;
    env.mem_write(0x4008, Width::B8, 0x00cf_9a00_0000_ffff); // kernel CS
    env.mem_write(0x4010, Width::B8, 0x00cf_9200_0000_ffff); // kernel SS
    env.mem_write(0x4018, Width::B8, 0x00cf_f200_0000_ffff); // user SS
    env.mem_write(0x4020, Width::B8, 0x00cf_fa00_0000_ffff); // user CS
    env.mem_write(0x4028, Width::B8, 0x0000_8900_5000_0067); // TSS
    env.mem_write(0x5004, Width::B4, 0x9000);
    env.mem_write(0x5008, Width::B2, 0x10);
    env.mem_write(0x6400, Width::B8, 0x0000_ee00_0008_7000); // INT 80h
    cpu.seg[seg::CS].selector = 8;
    cpu.seg[seg::CS].base = 0;
    cpu.seg[seg::CS].big = true;
    cpu.ip = CODE_BASE as u64;
    let entry = assemble(32, cpu.ip, |a| {
        a.mov(ax, 0x28)?;
        a.ltr(ax)?;
        a.push(0x1b)?;
        a.push(0x1_8000)?;
        a.push(2)?;
        a.push(0x23)?;
        a.push(0x1_1000)?;
        a.iretd()
    });
    env.ram[CODE_BASE..CODE_BASE + entry.len()].copy_from_slice(&entry);
    let user = assemble(32, 0x1_1000, |a| a.int(0x80));
    env.ram[0x1_1000..0x1_1000 + user.len()].copy_from_slice(&user);
    let handler = assemble(32, 0x7000, |a| a.iretd());
    env.ram[0x7000..0x7000 + handler.len()].copy_from_slice(&handler);
    for _ in 0..9 {
        step(&mut cpu, &mut env).unwrap();
    }
    assert_eq!(
        (cpu.ip, cpu.cpl(), cpu.gpr[gpr::SP]),
        (0x7000, 0, 0x9000 - 20)
    );
    assert_eq!(env.mem_read(0x9000 - 8, Width::B4), 0x1_8000);
    step(&mut cpu, &mut env).unwrap();
    assert_eq!(
        (cpu.ip, cpu.cpl(), cpu.gpr[gpr::SP]),
        (0x1_1002, 3, 0x1_8000)
    );
}

#[test]
fn pae_32bit_paging_translates_2m_and_4k_pages() {
    let mut env = Flat {
        ram: vec![0; 0x10_0000],
        port_writes: Vec::new(),
    };
    let mut w64 = |addr: usize, v: u64| env.ram[addr..addr + 8].copy_from_slice(&v.to_le_bytes());
    // PDPT at 0x2000 -> PD at 0x3000 -> PT at 0x4000.
    // PDE[0] = 2 MiB identity page (0x0..0x20_0000) for code/stack.
    // PDE[1] -> PT at 0x4000; PTE[0] maps vaddr 0x0020_0000 -> paddr 0x0002_0000.
    w64(0x2000, 0x3000 | 1);
    w64(0x3000, 0x83); // P | RW | PS (2 MiB, base 0)
    w64(0x3008, 0x4000 | 0x03); // P | RW
    w64(0x4000, 0x0002_0000 | 0x03); // P | RW

    let mut a = CodeAssembler::new(32).unwrap();
    a.mov(eax, 0x2000u32).unwrap();
    a.mov(cr3, eax).unwrap();
    a.mov(eax, cr4).unwrap();
    a.or(eax, 1 << 5).unwrap(); // CR4.PAE
    a.mov(cr4, eax).unwrap();
    a.mov(eax, cr0).unwrap();
    a.or(eax, 0x8000_0001u32).unwrap(); // CR0.PG | CR0.PE
    a.mov(cr0, eax).unwrap();
    a.mov(dword_ptr(0x0020_0000u32), 0x1234_5678u32).unwrap();
    a.mov(ebx, dword_ptr(0x0020_0000u32)).unwrap();
    a.hlt().unwrap();
    let code = a.assemble(0x1_0000).unwrap();
    env.ram[0x1_0000..0x1_0000 + code.len()].copy_from_slice(&code);

    let mut cpu = Cpu::reset(0);
    cpu.cr0 = 1; // PE
    cpu.seg[seg::CS] = femu_x86::Segment {
        selector: 0x08,
        base: 0,
        limit: 0xffff_ffff,
        big: true,
        long: false,
    };
    for s in [seg::DS, seg::ES, seg::SS] {
        cpu.seg[s] = femu_x86::Segment {
            selector: 0x10,
            base: 0,
            limit: 0xffff_ffff,
            big: true,
            long: false,
        };
    }
    cpu.ip = 0x1_0000;

    for _ in 0..32 {
        if matches!(step(&mut cpu, &mut env).unwrap(), Outcome::Halted) {
            break;
        }
    }
    assert_eq!(cpu.gpr[gpr::BX], 0x1234_5678);
    assert_eq!(
        u32::from_le_bytes(env.ram[0x0002_0000..0x0002_0004].try_into().unwrap()),
        0x1234_5678
    );
    let pte = u64::from_le_bytes(env.ram[0x4000..0x4008].try_into().unwrap());
    assert_eq!(pte & 0x60, 0x60, "PTE Accessed|Dirty set on write");
}

#[test]
fn sse2_double_precision_and_movlpd_movhpd() {
    let mut env = Flat {
        ram: vec![0; 0x2_0000],
        port_writes: Vec::new(),
    };
    // Seed memory at 0x1_8000: two f64s (3.5, -2.25) and two i32s (7, -4).
    env.ram[0x1_8000..0x1_8008].copy_from_slice(&3.5f64.to_bits().to_le_bytes());
    env.ram[0x1_8008..0x1_8010].copy_from_slice(&(-2.25f64).to_bits().to_le_bytes());
    env.ram[0x1_8010..0x1_8014].copy_from_slice(&7i32.to_le_bytes());
    env.ram[0x1_8014..0x1_8018].copy_from_slice(&(-4i32).to_le_bytes());

    let mut a = CodeAssembler::new(64).unwrap();
    a.movlpd(xmm0, qword_ptr(0x1_8000u64)).unwrap();
    a.movhpd(xmm0, qword_ptr(0x1_8008u64)).unwrap(); // xmm0 = [3.5, -2.25]
    a.cvtdq2pd(xmm1, qword_ptr(0x1_8010u64)).unwrap(); // xmm1 = [7.0, -4.0]
    a.addpd(xmm0, xmm1).unwrap(); // xmm0 = [10.5, -6.25]
    a.subsd(xmm0, xmm1).unwrap(); // xmm0 = [3.5, -6.25]
    a.mulsd(xmm0, xmm1).unwrap(); // xmm0 = [24.5, -6.25]
    a.divpd(xmm0, xmm1).unwrap(); // xmm0 = [3.5, 1.5625]
    a.cvtpd2dq(xmm2, xmm0).unwrap(); // xmm2 = [4, 2] (round-to-even)
    a.cvttpd2dq(xmm3, xmm0).unwrap(); // xmm3 = [3, 1] (truncate)
    a.movlpd(qword_ptr(0x1_8020u64), xmm0).unwrap();
    a.movhpd(qword_ptr(0x1_8028u64), xmm0).unwrap();
    a.hlt().unwrap();
    let code = a.assemble(0x1_0000).unwrap();
    env.ram[0x1_0000..0x1_0000 + code.len()].copy_from_slice(&code);

    let mut cpu = Cpu::reset(0);
    cpu.cr0 = 0x8000_0001;
    cpu.cr4 = (1 << 5) | (1 << 9); // PAE | OSFXSR
    cpu.efer = (1 << 8) | (1 << 10);
    // Identity map 0..1G via PML4@0x2000 -> PDPT@0x3000.
    env.ram[0x2000..0x2008].copy_from_slice(&(0x3000u64 | 3).to_le_bytes());
    env.ram[0x3000..0x3008].copy_from_slice(&(0x83u64).to_le_bytes());
    cpu.cr3 = 0x2000;
    cpu.seg[seg::CS] = femu_x86::Segment {
        selector: 0x08,
        base: 0,
        limit: 0xffff_ffff,
        big: false,
        long: true,
    };
    cpu.ip = 0x1_0000;

    for _ in 0..32 {
        if matches!(step(&mut cpu, &mut env).unwrap(), Outcome::Halted) {
            break;
        }
    }
    let lo = f64::from_bits(u64::from_le_bytes(
        env.ram[0x1_8020..0x1_8028].try_into().unwrap(),
    ));
    let hi = f64::from_bits(u64::from_le_bytes(
        env.ram[0x1_8028..0x1_8030].try_into().unwrap(),
    ));
    assert_eq!(lo, 3.5);
    assert_eq!(hi, 1.5625);
    assert_eq!(cpu.xmm[2] as u64, (4u64) | (2u64 << 32));
    assert_eq!(cpu.xmm[3] as u64, (3u64) | (1u64 << 32));
}

#[test]
fn tlb_survives_live_pde_split_until_cr3_reload() {
    let mut env = Flat {
        ram: vec![0; 0x20_000],
        port_writes: Vec::new(),
    };
    let put_u64 = |ram: &mut [u8], addr: usize, val: u64| {
        ram[addr..addr + 8].copy_from_slice(&val.to_le_bytes());
    };
    // PML4@0x1000 -> PDPT@0x2000 -> PD@0x3000 -> 2 MiB identity page.
    put_u64(&mut env.ram, 0x1000, 0x2000 | 0x3);
    put_u64(&mut env.ram, 0x2000, 0x3000 | 0x3);
    put_u64(&mut env.ram, 0x3000, 0x83);
    // Replacement 4 KiB PT at 0x6000 mapping only page 0x4000 (code page).
    put_u64(&mut env.ram, 0x6000 + 4 * 8, 0x4000 | 0x3);

    // Assemble EDK2 CpuDxe Split2MPageTo4K sequence at 0x4000 using iced-x86.
    let mut a = CodeAssembler::new(64).unwrap();
    a.and(qword_ptr(rbx), 0x67i32).unwrap();
    a.or(qword_ptr(rbx), rdx).unwrap();
    a.mov(rax, cr3).unwrap();
    a.mov(cr3, rax).unwrap();
    a.hlt().unwrap();
    let code = a.assemble(0x4000).unwrap();
    env.ram[0x4000..0x4000 + code.len()].copy_from_slice(&code);

    let mut cpu = Cpu::reset(0);
    cpu.cr0 = 0x8005_0033;
    cpu.cr3 = 0x1000;
    cpu.cr4 = 0x20;
    cpu.efer = (1 << 8) | (1 << 10);
    cpu.seg[seg::CS] = femu_x86::Segment {
        selector: 0x08,
        base: 0,
        limit: 0xffff_ffff,
        big: false,
        long: true,
    };
    cpu.gpr[gpr::BX] = 0x3000;
    cpu.gpr[gpr::DX] = 0x6000;
    cpu.ip = 0x4000;

    for _ in 0..8 {
        if matches!(step(&mut cpu, &mut env).unwrap(), Outcome::Halted) {
            break;
        }
    }
    assert!(cpu.halted);
    let pde = u64::from_le_bytes(env.ram[0x3000..0x3008].try_into().unwrap());
    assert_eq!(pde & !0x60, 0x6003);
}

/// A processor may keep a translation it walked for an instruction that
/// faulted later: putting the instruction back leaves the TLB alone, until
/// software reloads CR3.
#[test]
fn a_faulting_instruction_keeps_what_it_walked() {
    let mut env = Flat {
        ram: vec![0; 0x20_000],
        port_writes: Vec::new(),
    };
    let put_u64 = |ram: &mut [u8], addr: usize, val: u64| {
        ram[addr..addr + 8].copy_from_slice(&val.to_le_bytes());
    };
    // PML4@0x1000 -> PDPT@0x2000 -> PD@0x3000 -> PT@0x6000, 4 KiB pages:
    // code at 0x4000 and data at 0x8000, both identity mapped; 0x9000 is
    // not present.
    put_u64(&mut env.ram, 0x1000, 0x2000 | 0x3);
    put_u64(&mut env.ram, 0x2000, 0x3000 | 0x3);
    put_u64(&mut env.ram, 0x3000, 0x6000 | 0x3);
    put_u64(&mut env.ram, 0x6000 + 4 * 8, 0x4000 | 0x3);
    put_u64(&mut env.ram, 0x6000 + 8 * 8, 0x8000 | 0x3);
    env.ram[0x8000..0x8004].copy_from_slice(&0x1111_1111u32.to_le_bytes());
    env.ram[0xa000..0xa004].copy_from_slice(&0x2222_2222u32.to_le_bytes());

    let mut a = CodeAssembler::new(64).unwrap();
    a.movsd().unwrap();
    a.mov(eax, dword_ptr(0x8000)).unwrap();
    a.mov(rcx, cr3).unwrap();
    a.mov(cr3, rcx).unwrap();
    a.mov(ebx, dword_ptr(0x8000)).unwrap();
    a.hlt().unwrap();
    let code = a.assemble(0x4000).unwrap();
    env.ram[0x4000..0x4000 + code.len()].copy_from_slice(&code);

    let mut cpu = Cpu::reset(0);
    cpu.cr0 = 0x8005_0033;
    cpu.cr3 = 0x1000;
    cpu.cr4 = 0x20;
    cpu.efer = (1 << 8) | (1 << 10);
    cpu.seg[seg::CS] = femu_x86::Segment {
        selector: 0x08,
        base: 0,
        limit: 0xffff_ffff,
        big: false,
        long: true,
    };
    cpu.gpr[gpr::SI] = 0x8000;
    cpu.gpr[gpr::DI] = 0x9000;
    cpu.ip = 0x4000;

    // MOVSD reads 0x8000 and faults writing 0x9000, and goes back.
    let fault = step(&mut cpu, &mut env).unwrap_err();
    assert!(
        matches!(fault, Trap::Fault(Fault::PageFault { addr: 0x9000, .. })),
        "{fault:?}"
    );
    assert_eq!((cpu.ip, cpu.gpr[gpr::SI]), (0x4000, 0x8000));

    // Software moves the data page without INVLPG.
    put_u64(&mut env.ram, 0x6000 + 8 * 8, 0xa000 | 0x3);
    cpu.ip = 0x4001;
    for _ in 0..8 {
        if matches!(step(&mut cpu, &mut env).unwrap(), Outcome::Halted) {
            break;
        }
    }
    assert!(cpu.halted);
    assert_eq!(
        cpu.gpr[gpr::AX] as u32,
        0x1111_1111,
        "the cached translation"
    );
    assert_eq!(cpu.gpr[gpr::BX] as u32, 0x2222_2222, "after the CR3 reload");
}

/// The idle loop of an application processor: interrupts off, asleep until
/// another processor stores to the monitored line.
#[test]
fn mwait_sleeps_until_the_monitored_line_changes() {
    const MAILBOX: usize = 0x4040;
    let (mut cpu, mut env) = machine(|a| {
        a.cli()?;
        a.xor(ecx, ecx)?;
        a.xor(edx, edx)?;
        for _ in 0..2 {
            a.mov(ax, MAILBOX as u32)?;
            a.monitor()?;
            a.nop()?;
            a.mwait()?;
            a.inc(ebx)?;
        }
        a.hlt()?;
        Ok(())
    });
    assert_eq!(run_to_halt(&mut cpu, &mut env), 7);
    assert!(cpu.in_mwait());

    // A store next to the line does not wake the processor, one inside it does.
    env.ram[MAILBOX + 64] = 1;
    cpu.poll_monitor(&mut env);
    assert_eq!(cpu.step(&mut env), Ok(Outcome::Asleep));
    env.ram[MAILBOX + 63] = 1;
    cpu.poll_monitor(&mut env);

    // INC, MOV, MONITOR; then a store that lands before MWAIT keeps it awake.
    for _ in 0..3 {
        assert_eq!(cpu.step(&mut env), Ok(Outcome::Retired));
    }
    env.ram[MAILBOX] = 1;
    run_to_halt(&mut cpu, &mut env);
    assert!(!cpu.in_mwait(), "the final HLT is not an MWAIT");
    assert_eq!(reg32(&cpu, gpr::BX), 2);
}

/// An SMI ends MWAIT; RSM must not put the processor back to sleep with
/// nothing left to wake it.
#[test]
fn rsm_returns_behind_an_interrupted_mwait() {
    let (mut cpu, mut env) = machine(|a| {
        a.xor(ecx, ecx)?;
        a.xor(edx, edx)?;
        a.mov(ax, 0x4040u32)?;
        a.monitor()?;
        a.mwait()?;
        a.mov(bx, 0x1234u32)?;
        a.hlt()?;
        Ok(())
    });
    let handler = assemble(16, 0x8000, |a| a.rsm());
    let entry = cpu.smbase as usize + 0x8000;
    env.ram[entry..entry + handler.len()].copy_from_slice(&handler);

    run_to_halt(&mut cpu, &mut env);
    assert!(cpu.in_mwait());
    cpu.enter_smm(&mut env);
    run_to_halt(&mut cpu, &mut env);
    assert!(!cpu.in_mwait());
    assert_eq!(reg32(&cpu, gpr::BX) & 0xffff, 0x1234);
}

/// Real mode to 32-bit protected mode and back, assembled with iced-x86.
#[test]
fn protected_mode_round_trip() {
    use iced_x86::{Code, Encoder, Instruction};

    const GDT: usize = CODE_BASE + 0x800;
    const GDTR: u32 = 0x900;
    const FLAT_CODE: usize = 0x1_1000;
    const MARK: u32 = 0x0012_3456;

    let (mut cpu, mut env) = machine(|a| {
        a.mov(ax, u32::from(CODE_SEGMENT))?;
        a.mov(ds, ax)?;
        a.lgdt(ptr(GDTR))?;
        a.mov(eax, cr0)?;
        a.or(al, 1)?;
        a.mov(cr0, eax)?;
        let mut enc = Encoder::new(16);
        enc.encode(
            &Instruction::with_far_branch(Code::Jmp_ptr1632, 0x08, FLAT_CODE as u32)?,
            0,
        )?;
        a.db(&enc.take_buffer())?;
        Ok(())
    });
    let descriptors: [u64; 4] = [
        0,
        0x00cf_9a00_0000_ffff, // 0x08: flat 32-bit code
        0x00cf_9200_0000_ffff, // 0x10: flat data
        0x0000_9a01_0000_ffff, // 0x18: 16-bit code at CODE_BASE
    ];
    for (i, descriptor) in descriptors.iter().enumerate() {
        env.ram[GDT + i * 8..GDT + i * 8 + 8].copy_from_slice(&descriptor.to_le_bytes());
    }
    let gdtr = CODE_BASE + GDTR as usize;
    env.ram[gdtr..gdtr + 2].copy_from_slice(&0x1fu16.to_le_bytes());
    env.ram[gdtr + 2..gdtr + 6].copy_from_slice(&(GDT as u32).to_le_bytes());

    let flat = assemble(32, FLAT_CODE as u64, |a| {
        a.mov(ax, 0x10)?;
        a.mov(ds, ax)?;
        a.mov(ss, ax)?;
        a.mov(esp, 0x9000)?;
        a.mov(dword_ptr(MARK), 0xcafe_f00du32)?;
        a.push(0x55)?;
        a.jmp_far(0x18, 0x0040)?;
        Ok(())
    });
    env.ram[FLAT_CODE..FLAT_CODE + flat.len()].copy_from_slice(&flat);

    let leave = assemble(16, 0x40, |a| {
        a.mov(eax, cr0)?;
        a.and(al, 0xfeu32)?;
        a.mov(cr0, eax)?;
        a.jmp_far(CODE_SEGMENT, 0x0060)?;
        Ok(())
    });
    env.ram[CODE_BASE + 0x40..CODE_BASE + 0x40 + leave.len()].copy_from_slice(&leave);

    let real = assemble(16, 0x60, |a| {
        a.mov(ax, 0x2000)?;
        a.mov(es, ax)?;
        a.mov(byte_ptr(5).es(), 0x77)?;
        // DS was not reloaded, so it still reaches above 1 MiB.
        a.mov(esi, MARK)?;
        a.mov(ebx, dword_ptr(esi))?;
        a.hlt()?;
        Ok(())
    });
    env.ram[CODE_BASE + 0x60..CODE_BASE + 0x60 + real.len()].copy_from_slice(&real);

    run_to_halt(&mut cpu, &mut env);
    assert!(!cpu.protected());
    assert_eq!(cpu.bitness(), 16);
    assert_eq!(reg32(&cpu, gpr::BX), 0xcafe_f00d);
    assert_eq!(env.ram[0x2_0005], 0x77);
    assert_eq!(
        &env.ram[0x8ffc..0x9000],
        [0x55, 0, 0, 0],
        "the 32-bit stack was used"
    );
    assert_eq!(cpu.seg[seg::DS].base, 0);
    assert_eq!(cpu.seg[seg::DS].limit, 0xffff_ffff);
    assert_eq!(cpu.seg[seg::ES].base, 0x2_0000);
    assert_eq!(cpu.seg[seg::CS].base, CODE_BASE as u64);
}

#[test]
fn long_mode_page_fault_swapgs_and_syscall_sysret() {
    use femu_x86::{CpuVendor, Segment, Table};

    let mut env = Flat {
        ram: vec![0; 0x20_000],
        port_writes: Vec::new(),
    };
    let put_u64 = |ram: &mut [u8], addr: usize, val: u64| {
        ram[addr..addr + 8].copy_from_slice(&val.to_le_bytes());
    };

    // Identity-map 0..2 MiB with 2 MiB leaf page (Present | Writable | User).
    put_u64(&mut env.ram, 0x1000, 0x2000 | 0x7); // PML4[0] -> PDPT
    put_u64(&mut env.ram, 0x2000, 0x3000 | 0x7); // PDPT[0] -> PD
    put_u64(&mut env.ram, 0x3000, 0x87); // PD[0] -> 2 MiB identity

    let entry = assemble(64, 0x4000, |a| {
        a.swapgs()?;
        a.sysretq()?;
        Ok(())
    });
    let user = assemble(64, 0x4010, |a| {
        a.mov(rax, qword_ptr(0x20_0000u64))?;
        Ok(())
    });
    let sc = assemble(64, 0x4020, |a| {
        a.syscall()?;
        Ok(())
    });
    let done = assemble(64, 0x4030, |a| {
        a.hlt()?;
        Ok(())
    });
    env.ram[0x4000..0x4000 + entry.len()].copy_from_slice(&entry);
    env.ram[0x4010..0x4010 + user.len()].copy_from_slice(&user);
    env.ram[0x4020..0x4020 + sc.len()].copy_from_slice(&sc);
    env.ram[0x4030..0x4030 + done.len()].copy_from_slice(&done);

    let mut cpu = Cpu::reset(0);
    cpu.cr0 = 0x8005_0033;
    cpu.cr3 = 0x1000;
    cpu.cr4 = 0x20;
    cpu.efer = 0x0501; // LME | LMA | SCE
    cpu.seg[seg::CS] = Segment {
        selector: 0x10,
        base: 0,
        limit: 0xffff_ffff,
        big: false,
        long: true,
    };
    cpu.gdtr = Table {
        base: 0x5000,
        limit: 0x3f,
    };
    cpu.star = (0x0010u64 << 32) | (0x0018u64 << 48);
    cpu.lstar = 0x4030;
    cpu.fmask = 0x200;
    cpu.seg[seg::GS].base = 0x1111_2222;
    cpu.kernel_gs_base = 0xaaaa_bbbb;
    cpu.gpr[gpr::CX] = 0x4010; // SYSRET RIP
    cpu.gpr[11] = 0x202; // SYSRET RFLAGS (IF=1)
    cpu.ip = 0x4000;

    // SWAPGS exchanges GS.base and KERNEL_GS_BASE.
    step(&mut cpu, &mut env).unwrap();
    assert_eq!(cpu.seg[seg::GS].base, 0xaaaa_bbbb);
    assert_eq!(cpu.kernel_gs_base, 0x1111_2222);

    // SYSRETQ transitions to ring 3 at RCX (0x4010) with CS=0x2b, SS=0x23.
    step(&mut cpu, &mut env).unwrap();
    assert_eq!(cpu.cpl(), 3);
    assert_eq!(cpu.ip, 0x4010);
    assert_eq!(cpu.seg[seg::CS].selector, 0x2b);
    assert_eq!(cpu.seg[seg::SS].selector, 0x23);

    // Accessing unmapped 0x20_0000 in ring 3 raises #PF with error=4 (user read, not present).
    assert_eq!(
        step(&mut cpu, &mut env),
        Err(Trap::Fault(Fault::PageFault {
            addr: 0x20_0000,
            error: 4,
        }))
    );

    // SYSCALL returns to ring 0 at LSTAR (0x4030) and masks IF via FMASK.
    cpu.ip = 0x4020;
    step(&mut cpu, &mut env).unwrap();
    assert_eq!(cpu.cpl(), 0);
    assert_eq!(cpu.ip, 0x4030);
    assert_eq!(cpu.gpr[gpr::CX], 0x4020 + u64::try_from(sc.len()).unwrap());
    assert_eq!(cpu.flags & 0x200, 0);

    // Non-canonical RCX on SYSRETQ faults in CPL 0 on Intel, loads RCX on AMD.
    cpu.ip = 0x4003; // sysretq
    cpu.gpr[gpr::CX] = 0x0001_0000_0000_0000;
    cpu.vendor = CpuVendor::Intel;
    assert_eq!(
        step(&mut cpu, &mut env),
        Err(Trap::Fault(Fault::GeneralProtection(0)))
    );
    cpu.vendor = CpuVendor::Amd;
    step(&mut cpu, &mut env).unwrap();
    assert_eq!(cpu.ip, 0x0001_0000_0000_0000);
}

#[test]
fn compat_mode_sysret_and_int_through_16byte_idt_gates() {
    use femu_x86::{Segment, Table};

    let mut env = Flat {
        ram: vec![0; 0x20_000],
        port_writes: Vec::new(),
    };
    let put_u64 = |ram: &mut [u8], addr: usize, val: u64| {
        ram[addr..addr + 8].copy_from_slice(&val.to_le_bytes());
    };
    // Identity-map 0..2 MiB (Present | Writable | User).
    put_u64(&mut env.ram, 0x1000, 0x2000 | 0x7);
    put_u64(&mut env.ram, 0x2000, 0x3000 | 0x7);
    put_u64(&mut env.ram, 0x3000, 0x87);

    // GDT@0x4000:
    //   0x08: ring 0 64-bit code
    //   0x10: ring 0 data
    //   0x18: ring 3 32-bit compat code (STAR[63:48] | 3 = 0x1b)
    //   0x20: ring 3 data (STAR[63:48]+8 | 3 = 0x23)
    //   0x28..0x37: 64-bit TSS @ 0x5000 (RSP0 = 0x9000)
    put_u64(&mut env.ram, 0x4008, 0x00af_9a00_0000_ffff);
    put_u64(&mut env.ram, 0x4010, 0x00cf_9200_0000_ffff);
    put_u64(&mut env.ram, 0x4018, 0x00cf_fa00_0000_ffff);
    put_u64(&mut env.ram, 0x4020, 0x00cf_f200_0000_ffff);
    put_u64(&mut env.ram, 0x4028, 0x0000_8900_5000_0067);
    put_u64(&mut env.ram, 0x4030, 0);
    put_u64(&mut env.ram, 0x5004, 0x9000);

    // 16-byte IDT gate at vector 0x80 (offset 0x800): DPL=3, interrupt gate, CS=0x08, RIP=0x1_2000.
    let handler_ip = 0x1_2000u64;
    let gate_lo = (handler_ip & 0xffff)
        | (0x0008u64 << 16)
        | (0xee00u64 << 32)
        | ((handler_ip & 0xffff_0000) << 32);
    put_u64(&mut env.ram, 0x6000 + 0x80 * 16, gate_lo);
    put_u64(&mut env.ram, 0x6000 + 0x80 * 16 + 8, handler_ip >> 32);

    let r0 = assemble(64, 0x1_0000, |a| a.sysret());
    let compat = assemble(32, 0x1_1000, |a| a.int(0x80));
    let handler = assemble(64, 0x1_2000, |a| a.iretq());
    env.ram[0x1_0000..0x1_0000 + r0.len()].copy_from_slice(&r0);
    env.ram[0x1_1000..0x1_1000 + compat.len()].copy_from_slice(&compat);
    env.ram[0x1_2000..0x1_2000 + handler.len()].copy_from_slice(&handler);

    let mut cpu = Cpu::reset(0);
    cpu.cr0 = 0x8000_0001;
    cpu.cr3 = 0x1000;
    cpu.cr4 = 0x20;
    cpu.efer = 0x501; // SCE | LME | LMA
    cpu.gdtr = Table {
        base: 0x4000,
        limit: 0x37,
    };
    cpu.idtr = Table {
        base: 0x6000,
        limit: 0xfff,
    };
    cpu.tr = Segment {
        selector: 0x28,
        base: 0x5000,
        limit: 0x67,
        big: false,
        long: false,
    };
    cpu.seg[seg::CS] = Segment {
        selector: 0x08,
        base: 0,
        limit: u32::MAX,
        big: false,
        long: true,
    };
    cpu.star = 0x0018u64 << 48;
    cpu.gpr[gpr::CX] = 0x1_1000;
    cpu.gpr[11] = 0x202;
    cpu.ip = 0x1_0000;

    // Non-REX.W SYSRET enters 32-bit compatibility mode (CS.L=0, CS.D=1).
    step(&mut cpu, &mut env).unwrap();
    assert_eq!(cpu.cpl(), 3);
    assert_eq!(cpu.seg[seg::CS].selector, 0x1b);
    assert_eq!(cpu.seg[seg::SS].selector, 0x23);
    assert!(cpu.seg[seg::CS].big && !cpu.seg[seg::CS].long);

    // INT 0x80 from compat mode must use the 16-byte IA-32e IDT gate.
    step(&mut cpu, &mut env).unwrap();
    assert_eq!((cpu.ip, cpu.cpl()), (0x1_2000, 0));
    assert!(cpu.long_mode());

    // IRETQ returns cleanly back to compat-mode ring 3.
    step(&mut cpu, &mut env).unwrap();
    assert_eq!((cpu.ip, cpu.cpl()), (0x1_1002, 3));

    // Ring 3 may not call a DPL 0 gate: #GP names the IDT entry, and the
    // processor stays in ring 3. An external interrupt ignores the gate's DPL.
    put_u64(&mut env.ram, 0x6000 + 0x80 * 16, gate_lo & !(3 << 45));
    cpu.ip = 0x1_1000;
    assert_eq!(
        cpu.step(&mut env),
        Err(Trap::Fault(Fault::GeneralProtection(0x80 << 3 | 2)))
    );
    assert_eq!((cpu.ip, cpu.cpl()), (0x1_1000, 3));
    cpu.interrupt(&mut env, 0x80).unwrap();
    assert_eq!((cpu.ip, cpu.cpl()), (0x1_2000, 0));
}

#[test]
fn long_mode_ring3_retfq_syscall_call_gate_cr8_and_iretq() {
    use std::collections::BTreeMap;

    #[derive(Clone)]
    struct LongEnv {
        ram: Vec<u8>,
        msrs: BTreeMap<u32, u64>,
    }
    impl Env for LongEnv {
        fn mem_read(&mut self, addr: u64, width: Width) -> u64 {
            let at = addr as usize;
            let mut b = [0u8; 8];
            b[..width.bytes() as usize].copy_from_slice(&self.ram[at..at + width.bytes() as usize]);
            u64::from_le_bytes(b)
        }
        fn mem_write(&mut self, addr: u64, width: Width, value: u64) {
            let at = addr as usize;
            let b = value.to_le_bytes();
            self.ram[at..at + width.bytes() as usize].copy_from_slice(&b[..width.bytes() as usize]);
        }
        fn io_read(&mut self, _: u16, _: Width) -> u64 {
            0
        }
        fn io_write(&mut self, _: u16, _: Width, _: u64) {}
        fn cpuid(&mut self, leaf: u32, _: u32) -> [u32; 4] {
            [leaf, 0, 0, 0]
        }
        fn rdmsr(&mut self, index: u32) -> Option<u64> {
            Some(*self.msrs.get(&index).unwrap_or(&0))
        }
        fn wrmsr(&mut self, index: u32, value: u64) -> Option<()> {
            self.msrs.insert(index, value);
            Some(())
        }
        fn rdtsc(&mut self) -> u64 {
            0
        }
    }

    let mut env = LongEnv {
        ram: vec![0u8; 0x4_0000],
        msrs: BTreeMap::new(),
    };

    // Identity-mapped 2 MiB page tables (Present | Writable | User): PML4@0x1000 -> PDPT@0x2000 -> PD@0x3000.
    env.mem_write(0x1000, Width::B8, 0x2007);
    env.mem_write(0x2000, Width::B8, 0x3007);
    env.mem_write(0x3000, Width::B8, 0x0087);

    // GDT@0x4000:
    // 0x08: Ring 0 64-bit code
    // 0x10: Ring 0 data
    // 0x18: Ring 3 data (SS=0x1b, STAR[63:48]+8)
    // 0x20: Ring 3 64-bit code (CS=0x23, STAR[63:48]+16)
    // 0x28..0x37: 64-bit TSS @ 0x5000 (RSP0 = 0x1_8000)
    // 0x38..0x47: 64-bit Call Gate -> 0x08:0x1_2000 (DPL=3)
    env.mem_write(0x4008, Width::B8, 0x00af_9a00_0000_ffff);
    env.mem_write(0x4010, Width::B8, 0x00cf_9200_0000_ffff);
    env.mem_write(0x4018, Width::B8, 0x00cf_f200_0000_ffff);
    env.mem_write(0x4020, Width::B8, 0x00af_fa00_0000_ffff);
    env.mem_write(0x4028, Width::B8, 0x0000_8900_5000_0067);
    env.mem_write(0x4030, Width::B8, 0);
    env.mem_write(0x5004, Width::B8, 0x1_8000); // TSS.RSP0
    let gate_target = 0x1_2000u64;
    let gate_lo = (gate_target & 0xffff)
        | (0x0008u64 << 16)
        | (0xec00u64 << 32)
        | ((gate_target & 0xffff_0000) << 32);
    env.mem_write(0x4038, Width::B8, gate_lo);
    env.mem_write(0x4040, Width::B8, gate_target >> 32);

    env.msrs
        .insert(0xc000_0081, (0x0010u64 << 48) | (0x0008u64 << 32));
    env.msrs.insert(0xc000_0082, 0x1_1000);
    env.msrs.insert(0xc000_0084, 0x0200);
    env.msrs.insert(0xc000_0101, 0xaaaa);
    env.msrs.insert(0xc000_0102, 0xbbbb);

    // Ring 0 entry @ 0x1_0000: test CR8, then RETFQ to Ring 3 (0x23:0x1_0100, SS:RSP=0x1b:0x1_9000)
    let r0 = assemble(64, 0x1_0000, |a| {
        a.mov(rax, 5u64)?;
        a.mov(cr8, rax)?;
        a.mov(r8, cr8)?;
        a.push(0x1bi32)?; // user SS
        a.push(0x1_9000i32)?; // user RSP
        a.push(0x23i32)?; // user CS
        a.push(0x1_0100i32)?; // user RIP
        a.retf()?;
        Ok(())
    });
    env.ram[0x1_0000..0x1_0000 + r0.len()].copy_from_slice(&r0);

    // Ring 3 code @ 0x1_0100: invoke SYSCALL, then AMD64 rex.W call far [rsp] via call gate 0x38
    let r3 = assemble(64, 0x1_0100, |a| {
        a.mov(eax, 0x42)?;
        a.syscall()?;
        a.mov(edx, 0x38)?;
        a.shl(rdx, 32)?;
        a.push(rdx)?;
        a.call(tword_ptr(rsp))?;
        Ok(())
    });
    env.ram[0x1_0100..0x1_0100 + r3.len()].copy_from_slice(&r3);

    // SYSCALL handler @ 0x1_1000: SWAPGS, bump RAX, SWAPGS, SYSRETQ
    let sc = assemble(64, 0x1_1000, |a| {
        a.swapgs()?;
        a.add(rax, 1)?;
        a.swapgs()?;
        a.sysretq()?;
        Ok(())
    });
    env.ram[0x1_1000..0x1_1000 + sc.len()].copy_from_slice(&sc);

    // Call Gate target @ 0x1_2000 (CPL 0 on TSS.RSP0): verify CPL 0, then IRETQ to 0x08:0x1_3000
    let cg = assemble(64, 0x1_2000, |a| {
        a.mov(r9, rsp)?;
        a.push(0x10i32)?; // SS
        a.push(0x1_7000i32)?; // RSP
        a.push(0x202i32)?; // RFLAGS
        a.push(0x08i32)?; // CS
        a.push(0x1_3000i32)?; // RIP
        a.iretq()?;
        Ok(())
    });
    env.ram[0x1_2000..0x1_2000 + cg.len()].copy_from_slice(&cg);
    let done = assemble(64, 0x1_3000, |a| a.hlt());
    env.ram[0x1_3000..0x1_3000 + done.len()].copy_from_slice(&done);

    let mut cpu = Cpu::reset(0);
    cpu.vendor = femu_x86::CpuVendor::Amd;
    cpu.smm_format = femu_x86::SmmFormat::Amd64;
    cpu.cr0 = 0x8000_0001; // PE | PG
    cpu.cr3 = 0x1000;
    cpu.cr4 = 0x20; // PAE
    cpu.efer = 0x501; // SCE | LME | LMA
    cpu.gdtr = femu_x86::Table {
        base: 0x4000,
        limit: 0x4f,
    };
    cpu.tr = femu_x86::Segment {
        selector: 0x28,
        base: 0x5000,
        limit: 0x67,
        big: false,
        long: false,
    };
    cpu.seg[seg::CS] = femu_x86::Segment {
        selector: 0x08,
        base: 0,
        limit: u32::MAX,
        big: false,
        long: true,
    };
    cpu.seg[seg::SS] = femu_x86::Segment {
        selector: 0x10,
        base: 0,
        limit: u32::MAX,
        big: true,
        long: false,
    };
    cpu.star = (0x0010u64 << 48) | (0x0008u64 << 32);
    cpu.lstar = 0x1_1000;
    cpu.fmask = 0x0200;
    cpu.seg[seg::GS].base = 0xaaaa;
    cpu.kernel_gs_base = 0xbbbb;
    cpu.gpr[gpr::SP] = 0x1_6000;
    cpu.ip = 0x1_0000;

    for _ in 0..100 {
        if matches!(step(&mut cpu, &mut env).unwrap(), Outcome::Halted) {
            break;
        }
    }
    assert_eq!(cpu.ip, 0x1_3001, "reached HLT after IRETQ");
    assert_eq!(cpu.seg[seg::CS].selector, 0x08);
    assert_eq!(cpu.gpr[gpr::SP], 0x1_7000);
    assert_eq!(cpu.gpr[gpr::AX], 0x43, "SYSCALL incremented RAX");
    assert_eq!(cpu.gpr[8], 5, "CR8 round-trip");
    // TSS.RSP0 (0x1_8000) minus 4 pushed qwords (SS, RSP, CS, RIP) = 0x1_7fe0
    assert_eq!(cpu.gpr[9], 0x1_7fe0, "Call Gate switched to TSS.RSP0");
}

#[test]
fn amd64_smm_preserves_tr_and_ldtr() {
    let mut env = Flat {
        ram: vec![0; 0x10_0000],
        port_writes: Vec::new(),
    };
    let handler = assemble(16, 0x8000, |a| a.rsm());
    env.ram[0x3_8000..0x3_8000 + handler.len()].copy_from_slice(&handler);

    for format in [femu_x86::SmmFormat::Amd64, femu_x86::SmmFormat::Intel] {
        let mut cpu = Cpu::reset(0);
        cpu.smm_format = format;
        cpu.tr = femu_x86::Segment {
            selector: 0x40,
            base: 0xffff_fe00_0000_3000,
            limit: 0x2087,
            big: false,
            long: false,
        };
        cpu.ldtr = femu_x86::Segment {
            selector: 0x48,
            base: 0xffff_8880_0010_0000,
            limit: 0x0fff,
            big: false,
            long: false,
        };
        let saved_tr = cpu.tr;
        let saved_ldtr = cpu.ldtr;

        cpu.enter_smm(&mut env);
        // Simulate SMM handler loading its own TSS/LDT before RSM.
        cpu.tr = femu_x86::Segment {
            selector: 0x20,
            base: 0x0000_0000_7f00_1000,
            limit: 0x67,
            big: false,
            long: false,
        };
        cpu.ldtr = femu_x86::Segment::default();

        step(&mut cpu, &mut env).unwrap(); // RSM
        assert!(!cpu.smm);
        assert_eq!(cpu.tr, saved_tr);
        assert_eq!(cpu.ldtr, saved_ldtr);
    }
}

#[test]
fn intel_smm_preserves_64bit_bases_without_touching_reserved_slots() {
    let mut env = Flat {
        ram: vec![0; 0x10_0000],
        port_writes: Vec::new(),
    };
    let handler = assemble(16, 0x8000, |a| a.rsm());
    env.ram[0x3_8000..0x3_8000 + handler.len()].copy_from_slice(&handler);

    let mut cpu = Cpu::reset(0);
    cpu.smm_format = femu_x86::SmmFormat::IntelEm64t101;
    cpu.efer = 0x500; // LME | LMA
    cpu.cr0 = 0x8000_0011;
    cpu.cr3 = 0x0000_0002_0000_1000;
    cpu.gdtr.base = 0xffff_8880_0001_0000;
    cpu.idtr.base = 0xffff_fe00_0002_0000;
    cpu.seg[seg::GS].base = 0xffff_8880_0003_0000;
    let expected = cpu.clone();

    cpu.enter_smm(&mut env);
    // Reserved region previously used by invented *_HI slots must stay untouched.
    assert!(env.ram[0x3_fe60..0x3_fe84].iter().all(|&b| b == 0));

    step(&mut cpu, &mut env).unwrap(); // RSM
    assert_eq!(cpu, expected);
}

#[test]
fn intel_em64t_smm_uses_sdm_save_map_and_preserves_high_bases() {
    let mut env = Flat {
        ram: vec![0; 0x5_0000],
        port_writes: Vec::new(),
    };
    env.ram[0x3_8000..0x3_8002].copy_from_slice(&[0x0f, 0xaa]); // RSM

    let mut cpu = Cpu::reset(0);
    cpu.smm_format = femu_x86::SmmFormat::Intel;
    cpu.efer = (1 << 8) | (1 << 10); // LME | LMA
    cpu.cr0 = 0x8005_0033;
    cpu.cr3 = 0x0000_0001_040b_1801;
    cpu.ip = 0xffff_ffff_a680_1934;
    cpu.gpr[gpr::AX] = 0x1122_3344_5566_7788;
    cpu.gdtr = femu_x86::Table {
        base: 0xffff_fe67_9ec4_2000,
        limit: 0x7f,
    };

    cpu.enter_smm(&mut env);
    let qword = |off: usize| u64::from_le_bytes(env.ram[off..off + 8].try_into().unwrap());
    let dword = |off: usize| u32::from_le_bytes(env.ram[off..off + 4].try_into().unwrap());
    assert_eq!(dword(0x3_fefc), 0x0003_0100);
    assert_eq!(qword(0x3_ff5c), 0x1122_3344_5566_7788); // RAX
    assert_eq!(qword(0x3_ffd8), 0xffff_ffff_a680_1934); // RIP
    assert_eq!(qword(0x3_fff0), 0x0000_0001_040b_1801); // CR3
    assert_eq!(qword(0x3_fff8), 0x8005_0033); // CR0
    assert_eq!(qword(0x3_ffe0), (1 << 8) | (1 << 10)); // IA32_EFER
    assert_eq!(dword(0x3_fe40), 0); // CR4
    assert_eq!(dword(0x3_ffa8), 0); // ES selector
    assert_eq!(dword(0x3_fe8c), 0x9ec4_2000); // GDTR base low
    assert_eq!(dword(0x3_fdd0), 0xffff_fe67); // GDTR base high

    // Simulate a 32-bit compatibility update to the low half of GDTR.base; upper 32 bits must survive.
    env.ram[0x3_fe8c..0x3_fe90].copy_from_slice(&0x9ec4_3000u32.to_le_bytes());

    step(&mut cpu, &mut env).unwrap(); // RSM
    assert_eq!(cpu.gdtr.base, 0xffff_fe67_9ec4_3000);
    assert_eq!(cpu.cr3, 0x0000_0001_040b_1801);
    assert_eq!(cpu.ip, 0xffff_ffff_a680_1934);
}

/// An SMI handler that sets the I/O instruction restart field runs the last
/// iteration again, at its full 64-bit address.
#[test]
fn em64t_io_restart_repeats_the_last_iteration() {
    const RIP: u64 = 0xffff_ffff_8000_1000;
    const DATA: u64 = 0xffff_ffff_8000_2000;
    let mut env = Flat {
        ram: vec![0; 0x10_0000],
        port_writes: Vec::new(),
    };
    let handler = assemble(16, 0x8000, |a| {
        a.mov(word_ptr(0xff00).cs(), 0xffu32)?; // I/O instruction restart
        a.rsm()
    });
    env.ram[0x3_8000..0x3_8000 + handler.len()].copy_from_slice(&handler);
    let code = assemble(64, RIP, |a| a.rep().outsb());
    env.ram[0x1000..0x1000 + code.len()].copy_from_slice(&code);
    env.ram[0x2000..0x2003].copy_from_slice(b"abc");
    // PML4[511] and PDPT[510]: a 1 GiB page from RIP's high half to address 0.
    env.ram[0x1_0ff8..0x1_1000].copy_from_slice(&0x1_1003u64.to_le_bytes());
    env.ram[0x1_1ff0..0x1_1ff8].copy_from_slice(&0x83u64.to_le_bytes());

    let mut cpu = Cpu::reset(0);
    cpu.smm_format = femu_x86::SmmFormat::IntelEm64t101;
    cpu.cr3 = 0x1_0000;
    cpu.cr4 = 1 << 5; // PAE
    cpu.efer = 0x500; // LME | LMA
    cpu.cr0 = 0x8000_0011; // PG | PE
    cpu.seg[seg::CS].base = 0;
    cpu.seg[seg::CS].long = true;
    cpu.seg[seg::CS].big = false;
    cpu.gpr[gpr::CX] = 3;
    cpu.gpr[gpr::SI] = DATA;
    cpu.ip = RIP;

    step(&mut cpu, &mut env).unwrap();
    let after = cpu.clone();
    cpu.enter_smm(&mut env);
    step(&mut cpu, &mut env).unwrap();
    step(&mut cpu, &mut env).unwrap();
    assert_eq!(
        (cpu.ip, cpu.gpr[gpr::CX], cpu.gpr[gpr::SI]),
        (RIP, 1, DATA + 2)
    );
    step(&mut cpu, &mut env).unwrap();
    assert_eq!((cpu.ip, cpu.gpr), (after.ip, after.gpr));
    let written: Vec<u8> = env
        .port_writes
        .iter()
        .map(|&(_, value)| value as u8)
        .collect();
    assert_eq!(written, b"abcc");
}
