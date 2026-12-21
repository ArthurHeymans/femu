//! Small assembled programs that exercise what arithmetic alone does not:
//! operand decoding, the stack, string instructions, mode switches,
//! interrupts and faults.

use femu_x86::{CF, Cpu, Env, Fault, IF, Outcome, Trap, Width, ZF, gpr, seg};
use iced_x86::IcedError;
use iced_x86::code_asm::*;

/// Real-mode segment the programs are loaded and run at.
const CODE_SEGMENT: u16 = 0x1000;
const CODE_BASE: usize = 0x1_0000;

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

/// Runs until HLT and returns the number of steps taken.
#[track_caller]
fn run_to_halt(cpu: &mut Cpu, env: &mut Flat) -> usize {
    for steps in 1..100_000 {
        match cpu.step(env) {
            Ok(Outcome::Retired) => {}
            Ok(Outcome::Halted) => return steps,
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
    assert_eq!(cpu.mm[7], 0x1122_3344_5566_7788);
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
    assert_eq!(cpu.step(&mut env), Err(Trap::Fault(Fault::InvalidOpcode)));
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
        cpu.step(&mut env).unwrap();
    }
    let copy = cpu.ip;
    cpu.step(&mut env).unwrap();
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

/// Real mode to 32-bit protected mode and back, the way firmware does it.
#[test]
fn protected_mode_round_trip() {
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
        // jmp far 0x08:FLAT_CODE with a 32-bit offset
        a.db(&[0x66, 0xea, 0x00, 0x10, 0x01, 0x00, 0x08, 0x00])?;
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
        // jmp far 0x18:0x0040
        a.db(&[0xea, 0x40, 0x00, 0x00, 0x00, 0x18, 0x00])?;
        Ok(())
    });
    env.ram[FLAT_CODE..FLAT_CODE + flat.len()].copy_from_slice(&flat);

    let leave = assemble(16, 0x40, |a| {
        a.mov(eax, cr0)?;
        a.and(al, 0xfeu32)?;
        a.mov(cr0, eax)?;
        // jmp far CODE_SEGMENT:0x0060
        a.db(&[0xea, 0x60, 0x00, 0x00, 0x10])?;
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
        cpu.step(&mut env).unwrap();
    }
    let before = cpu.clone();
    assert_eq!(cpu.step(&mut env), Err(Trap::Fault(Fault::DivideError)));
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
    cpu.step(&mut env).unwrap();
    cpu.step(&mut env).unwrap();
    assert_eq!(
        (reg32(&cpu, gpr::DX), reg32(&cpu, gpr::AX)),
        (0x1122_3344, 0x5566_7788)
    );
    assert_eq!(
        cpu.step(&mut env),
        Err(Trap::Fault(Fault::GeneralProtection(0)))
    );

    let (mut cpu, mut env) = machine(|a| a.fsin());
    let before = cpu.clone();
    assert!(matches!(cpu.step(&mut env), Err(Trap::Unimplemented(what)) if what.contains("fsin")));
    assert_eq!(cpu, before);
}

#[test]
fn long_mode_page_fault_swapgs_and_syscall_sysret() {
    use femu_x86::{Segment, Table};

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

    // Code at 0x4000 (64-bit):
    //   0x4000: swapgs                  (0f 01 f8)
    //   0x4003: sysretq                 (48 0f 07)
    //   0x4010: mov rax, [0x200000]     (48 8b 04 25 00 00 20 00) -> #PF!
    //   0x4018: syscall                 (0f 05)
    //   0x4020: hlt                     (f4)
    env.ram[0x4000..0x4006].copy_from_slice(&[0x0f, 0x01, 0xf8, 0x48, 0x0f, 0x07]);
    env.ram[0x4010..0x401a]
        .copy_from_slice(&[0x48, 0x8b, 0x04, 0x25, 0x00, 0x00, 0x20, 0x00, 0x0f, 0x05]);
    env.ram[0x4020] = 0xf4;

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
    cpu.lstar = 0x4020;
    cpu.fmask = 0x200;
    cpu.seg[seg::GS].base = 0x1111_2222;
    cpu.kernel_gs_base = 0xaaaa_bbbb;
    cpu.gpr[gpr::CX] = 0x4010; // SYSRET RIP
    cpu.gpr[11] = 0x202; // SYSRET RFLAGS (IF=1)
    cpu.ip = 0x4000;

    // SWAPGS exchanges GS.base and KERNEL_GS_BASE.
    cpu.step(&mut env).unwrap();
    assert_eq!(cpu.seg[seg::GS].base, 0xaaaa_bbbb);
    assert_eq!(cpu.kernel_gs_base, 0x1111_2222);

    // SYSRETQ transitions to ring 3 at RCX (0x4010) with CS=0x2b, SS=0x23.
    cpu.step(&mut env).unwrap();
    assert_eq!(cpu.cpl(), 3);
    assert_eq!(cpu.ip, 0x4010);
    assert_eq!(cpu.seg[seg::CS].selector, 0x2b);
    assert_eq!(cpu.seg[seg::SS].selector, 0x23);

    // Accessing unmapped 0x20_0000 in ring 3 raises #PF with error=4 (user read, not present).
    assert_eq!(
        cpu.step(&mut env),
        Err(Trap::Fault(Fault::PageFault {
            addr: 0x20_0000,
            error: 4,
        }))
    );

    // SYSCALL returns to ring 0 at LSTAR (0x4020) and masks IF via FMASK.
    cpu.ip = 0x4018;
    cpu.step(&mut env).unwrap();
    assert_eq!(cpu.cpl(), 0);
    assert_eq!(cpu.ip, 0x4020);
    assert_eq!(cpu.gpr[gpr::CX], 0x401a);
    assert_eq!(cpu.flags & 0x200, 0);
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
        cpu.step(&mut env).unwrap();
    }
    assert_eq!(
        (cpu.ip, cpu.cpl(), cpu.gpr[gpr::SP]),
        (0x7000, 0, 0x9000 - 20)
    );
    assert_eq!(env.mem_read(0x9000 - 8, Width::B4), 0x1_8000);
    cpu.step(&mut env).unwrap();
    assert_eq!(
        (cpu.ip, cpu.cpl(), cpu.gpr[gpr::SP]),
        (0x1_1002, 3, 0x1_8000)
    );
}

#[test]
fn long_mode_ring3_retfq_syscall_call_gate_cr8_and_iretq() {
    use std::collections::BTreeMap;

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
    // TSS descriptor at 0x28: base=0x5000, limit=0x67, type=9 (available 64-bit TSS)
    env.mem_write(0x4028, Width::B8, 0x0000_8900_5000_0067);
    env.mem_write(0x4030, Width::B8, 0);
    env.mem_write(0x5004, Width::B8, 0x1_8000); // TSS.RSP0
    // 64-bit Call Gate at 0x38: target 0x08:0x1_2000, P=1, DPL=3, type=0xc
    let gate_target = 0x1_2000u64;
    let gate_lo = (gate_target & 0xffff)
        | (0x0008u64 << 16)
        | (0xec00u64 << 32)
        | ((gate_target & 0xffff_0000) << 32);
    env.mem_write(0x4038, Width::B8, gate_lo);
    env.mem_write(0x4040, Width::B8, gate_target >> 32);

    // SYSCALL MSRs: STAR(0xc000_0081) -> kernel CS=0x08, user base=0x10 (SS=0x1b, CS=0x23)
    env.msrs
        .insert(0xc000_0081, (0x0010u64 << 48) | (0x0008u64 << 32));
    env.msrs.insert(0xc000_0082, 0x1_1000); // LSTAR = syscall handler
    env.msrs.insert(0xc000_0084, 0x0200); // SFMASK
    env.msrs.insert(0xc000_0101, 0xaaaa); // GS_BASE
    env.msrs.insert(0xc000_0102, 0xbbbb); // KERNEL_GS_BASE

    // Ring 0 entry @ 0x1_0000: test CR8, then RETFQ to Ring 3 (0x23:0x1_0100, SS:RSP=0x1b:0x1_9000)
    let mut r0 = assemble(64, 0x1_0000, |a| {
        a.mov(rax, 5u64)?;
        a.mov(cr8, rax)?;
        a.mov(r8, cr8)?;
        a.push(0x1bi32)?; // user SS
        a.push(0x1_9000i32)?; // user RSP
        a.push(0x23i32)?; // user CS
        a.push(0x1_0100i32)?; // user RIP
        Ok(())
    });
    r0.extend_from_slice(&[0x48, 0xcb]); // retfq
    env.ram[0x1_0000..0x1_0000 + r0.len()].copy_from_slice(&r0);

    // Ring 3 code @ 0x1_0100: invoke SYSCALL, then AMD64 rex.W call far [rsp] via call gate 0x38
    let mut r3 = assemble(64, 0x1_0100, |a| {
        a.mov(eax, 0x42)?;
        a.syscall()?;
        a.mov(edx, 0x38)?;
        a.shl(rdx, 32)?;
        a.push(rdx)?;
        Ok(())
    });
    // `48 ff 1c 24` = rex.W call far [rsp] (AMD64 m16:32 pointer: selector 0x38 at [rsp+4])
    r3.extend_from_slice(&[0x48, 0xff, 0x1c, 0x24]);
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
    env.ram[0x1_3000] = 0xf4; // hlt

    let mut cpu = Cpu::reset(0);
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
        if matches!(cpu.step(&mut env).unwrap(), Outcome::Halted) {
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
    // SMM handler at SMBASE (0x3_0000) + 0x8000: just RSM (0f aa).
    env.ram[0x3_8000..0x3_8002].copy_from_slice(&[0x0f, 0xaa]);

    let mut cpu = Cpu::reset(0);
    cpu.smm_format = femu_x86::SmmFormat::Amd64;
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

    cpu.step(&mut env).unwrap(); // RSM
    assert!(!cpu.smm);
    assert_eq!(cpu.tr, saved_tr);
    assert_eq!(cpu.ldtr, saved_ldtr);
}
#[test]
fn sse_conversions_rounding_and_palignr() {
    let mut env = Flat {
        ram: vec![0; 0x10000],
        port_writes: Vec::new(),
    };
    // 64-bit mode test sequence at 0x1000:
    //   f2 0f 2a c0          cvtsi2sd xmm0, eax     (eax = -1 => -1.0, not 4294967295.0)
    //   66 0f 3a 0b c9 04    roundsd  xmm1, xmm1, 4 (MXCSR.RC = ceil: 2.25 => 3.0)
    //   f2 48 0f 2c c2       cvttsd2si rax, xmm2    (NaN => i64::MIN)
    //   f2 0f 2c da          cvttsd2si ebx, xmm2    (NaN => i32::MIN as u32)
    //   66 0f 3a 0f dc 04    palignr  xmm3, xmm4, 4
    let code: &[u8] = &[
        0xf2, 0x0f, 0x2a, 0xc0, // cvtsi2sd xmm0, eax
        0x66, 0x0f, 0x3a, 0x0b, 0xc9, 0x04, // roundsd xmm1, xmm1, 4
        0xf2, 0x48, 0x0f, 0x2c, 0xc2, // cvttsd2si rax, xmm2
        0xf2, 0x0f, 0x2c, 0xda, // cvttsd2si ebx, xmm2
        0x66, 0x0f, 0x3a, 0x0f, 0xdc, 0x04, // palignr xmm3, xmm4, 4
    ];
    env.ram[0x1000..0x1000 + code.len()].copy_from_slice(code);
    // Identity-map the first 2 MiB (PML4 @ 0x2000, PDPT @ 0x3000, PD @ 0x4000).
    env.ram[0x2000..0x2008].copy_from_slice(&0x3003u64.to_le_bytes());
    env.ram[0x3000..0x3008].copy_from_slice(&0x4003u64.to_le_bytes());
    env.ram[0x4000..0x4008].copy_from_slice(&0x0083u64.to_le_bytes());

    let mut cpu = Cpu::reset(0);
    cpu.cr0 = 0x8000_0001;
    cpu.cr3 = 0x2000;
    cpu.cr4 = 0x0220; // PAE | OSFXSR
    cpu.efer = 0x500;
    cpu.seg[seg::CS] = femu_x86::Segment {
        selector: 0x08,
        base: 0,
        limit: 0xffff_ffff,
        big: false,
        long: true,
    };
    cpu.ip = 0x1000;
    cpu.gpr[gpr::AX] = 0xffff_ffff;
    cpu.mxcsr = 0x1f80 | (2 << 13); // round toward +inf
    cpu.xmm[1] = u128::from(2.25_f64.to_bits());
    cpu.xmm[2] = u128::from(f64::NAN.to_bits());
    cpu.xmm[3] = 0x1f1e_1d1c_1b1a_1918_1716_1514_1312_1110;
    cpu.xmm[4] = 0x0f0e_0d0c_0b0a_0908_0706_0504_0302_0100;

    for _ in 0..5 {
        cpu.step(&mut env).unwrap();
    }

    assert_eq!(f64::from_bits(cpu.xmm[0] as u64), -1.0);
    assert_eq!(f64::from_bits(cpu.xmm[1] as u64), 3.0);
    assert_eq!(cpu.gpr[gpr::AX], i64::MIN as u64);
    assert_eq!(cpu.gpr[gpr::BX], u64::from(i32::MIN as u32));
    assert_eq!(cpu.xmm[3], 0x1312_1110_0f0e_0d0c_0b0a_0908_0706_0504);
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
        if matches!(cpu.step(&mut env).unwrap(), Outcome::Halted) {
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
        if matches!(cpu.step(&mut env).unwrap(), Outcome::Halted) {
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
        if matches!(cpu.step(&mut env).unwrap(), Outcome::Halted) {
            break;
        }
    }
    assert!(cpu.halted);
    let pde = u64::from_le_bytes(env.ram[0x3000..0x3008].try_into().unwrap());
    assert_eq!(pde & !0x60, 0x6003);
}
