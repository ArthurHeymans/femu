//! Tests for CPUID-backed ISA feature gating, runtime CR0/CR4/XCR0/EFER/CPL/IOPL
//! checks, paging/fault behavior, and x87 conversion fixes.

use femu_bus::Width;
use femu_x86::isa::PerfCounters;
use femu_x86::{Cpu, CpuVendor, Env, Fault, FeatureSet, IF, Segment, Trap, gpr, seg};
use iced_x86::code_asm::*;

struct Flat {
    ram: Vec<u8>,
}

impl Flat {
    fn new(size: usize) -> Self {
        Self { ram: vec![0; size] }
    }

    fn load(&mut self, addr: u64, bytes: &[u8]) {
        let off = addr as usize;
        self.ram[off..off + bytes.len()].copy_from_slice(bytes);
    }
}

impl Env for Flat {
    fn mem_read(&mut self, addr: u64, width: Width) -> u64 {
        let mut buf = [0u8; 8];
        let n = width.bytes() as usize;
        let off = addr as usize;
        buf[..n].copy_from_slice(&self.ram[off..off + n]);
        u64::from_le_bytes(buf)
    }

    fn mem_write(&mut self, addr: u64, width: Width, value: u64) {
        let n = width.bytes() as usize;
        let off = addr as usize;
        self.ram[off..off + n].copy_from_slice(&value.to_le_bytes()[..n]);
    }

    fn io_read(&mut self, _port: u16, _width: Width) -> u64 {
        0x5a
    }

    fn io_write(&mut self, _port: u16, _width: Width, _value: u64) {}

    fn cpuid(&mut self, _leaf: u32, _subleaf: u32) -> [u32; 4] {
        [0; 4]
    }

    fn rdmsr(&mut self, _index: u32) -> Option<u64> {
        Some(0)
    }

    fn wrmsr(&mut self, _index: u32, _value: u64) -> Option<()> {
        Some(())
    }

    fn rdtsc(&mut self) -> u64 {
        0
    }
}

fn protected32_cpu(features: FeatureSet) -> Cpu {
    let mut cpu = Cpu::reset(0);
    cpu.features = features;
    cpu.cr0 = 0x11; // PE | ET
    cpu.cr4 = 1 << 9; // OSFXSR
    let flat = Segment {
        selector: 0x08,
        base: 0,
        limit: 0xffff_ffff,
        big: true,
        long: false,
    };
    cpu.seg = [flat; 6];
    cpu.seg[seg::DS].selector = 0x10;
    cpu.seg[seg::SS].selector = 0x10;
    cpu.ip = 0x1000;
    cpu
}

fn long64_cpu(features: FeatureSet, env: &mut Flat) -> Cpu {
    // Identity-map 0..2 MiB with PML4@0x2000 -> PDPT@0x3000 -> PD@0x4000.
    env.load(0x2000, &0x3003u64.to_le_bytes());
    env.load(0x3000, &0x4003u64.to_le_bytes());
    env.load(0x4000, &0x0083u64.to_le_bytes());
    let mut cpu = Cpu::reset(0);
    cpu.features = features;
    cpu.cr0 = 0x8000_0011; // PG | ET | PE
    cpu.cr3 = 0x2000;
    cpu.cr4 = (1 << 5) | (1 << 9); // PAE | OSFXSR
    cpu.efer = (1 << 8) | (1 << 10); // LME | LMA
    let flat64 = Segment {
        selector: 0x08,
        base: 0,
        limit: 0xffff_ffff,
        big: false,
        long: true,
    };
    cpu.seg = [flat64; 6];
    cpu.seg[seg::DS].selector = 0x10;
    cpu.seg[seg::SS].selector = 0x10;
    cpu.ip = 0x1000;
    cpu
}

#[test]
fn minimal_cpu_rejects_unfeatured_but_keeps_no_row_unimplemented() {
    // Only base CPUID leaf 0/1 with SSE2 (no AVX/AVX2/BMI1/BMI2/POPCNT/LZCNT/XSAVE).
    let base_features = FeatureSet::from_cpuid(|leaf, _sub| match leaf {
        0 => [1, 0, 0, 0],
        1 => [
            0,
            0,
            0,
            (1 << 0) | (1 << 23) | (1 << 24) | (1 << 25) | (1 << 26),
        ],
        _ => [0; 4],
    });
    let mut a = CodeAssembler::new(32).unwrap();
    a.vpaddd(ymm0, ymm1, ymm2).unwrap();
    a.vzeroupper().unwrap();
    a.andn(eax, ecx, edx).unwrap();
    a.popcnt(eax, ebx).unwrap();
    a.rdpmc().unwrap();
    a.tzcnt(eax, ebx).unwrap();
    a.lzcnt(ecx, edx).unwrap();
    let code = a.assemble(0x1000).unwrap();

    let mut env = Flat::new(0x10000);
    env.load(0x1000, &code);
    let mut cpu = protected32_cpu(base_features);
    cpu.cr4 |= 1 << 18;
    cpu.xcr0 = 0b111;
    cpu.gpr[gpr::AX] = 0xdead_beef;
    cpu.gpr[gpr::BX] = 0;
    cpu.gpr[gpr::CX] = 0xcafe_babe;
    cpu.gpr[gpr::DX] = 0;

    for name in ["vpaddd", "vzeroupper", "andn", "popcnt"] {
        let next = cpu.ip;
        assert_eq!(
            cpu.step(&mut env),
            Err(Trap::Fault(Fault::InvalidOpcode)),
            "{name} must raise #UD when absent"
        );
        // Advance past the faulting instruction using iced-x86.
        let instr = iced_x86::Decoder::with_ip(
            32,
            &env.ram[next as usize..],
            next,
            iced_x86::DecoderOptions::NONE,
        )
        .decode();
        cpu.ip = next + instr.len() as u64;
    }

    // RDPMC exists on every processor: a counter that does not is #GP, not #UD.
    cpu.counters = PerfCounters::from_cpuid(CpuVendor::Intel, |leaf, _| match leaf {
        0 => [0xa, 0, 0, 0],
        _ => [2 << 8 | 1, 0, 0, 0], // version 1 with two counters
    });
    let rdpmc = cpu.ip;
    let selector = std::mem::replace(&mut cpu.gpr[gpr::CX], 2);
    assert_eq!(
        cpu.step(&mut env),
        Err(Trap::Fault(Fault::GeneralProtection(0)))
    );
    (cpu.ip, cpu.gpr[gpr::CX]) = (rdpmc, 1);
    cpu.step(&mut env).unwrap();
    assert_eq!((cpu.ip, cpu.gpr[gpr::AX]), (rdpmc + 2, 0));
    (cpu.gpr[gpr::AX], cpu.gpr[gpr::CX]) = (0xdead_beef, selector);

    // TZCNT/LZCNT fall back to BSF/BSR (destination unchanged on zero source).
    cpu.step(&mut env).unwrap();
    cpu.step(&mut env).unwrap();
    assert_eq!(cpu.gpr[gpr::AX], 0xdead_beef);
    assert_eq!(cpu.gpr[gpr::CX], 0xcafe_babe);
    assert_ne!(cpu.flags & femu_x86::ZF, 0);
}

#[test]
fn runtime_cr4_xcr0_efer_and_osfxsr_gates() {
    let mut env = Flat::new(0x10000);
    let mut cpu = long64_cpu(FeatureSet::all(), &mut env);

    let mut a = CodeAssembler::new(64).unwrap();
    a.vpaddd(ymm0, ymm1, ymm2).unwrap();
    let vpaddd = a.assemble(0x1000).unwrap();
    env.load(0x1000, &vpaddd);
    assert_eq!(cpu.step(&mut env), Err(Trap::Fault(Fault::InvalidOpcode)));
    cpu.cr4 |= 1 << 18;
    cpu.xcr0 = 0b011;
    assert_eq!(cpu.step(&mut env), Err(Trap::Fault(Fault::InvalidOpcode)));
    cpu.xcr0 = 0b111;
    cpu.step(&mut env).unwrap();

    // BMI1 works with CR4.OSXSAVE=0 and XCR0=1.
    cpu.cr4 &= !(1 << 18);
    cpu.xcr0 = 1;
    cpu.ip = 0x1000;
    let mut a = CodeAssembler::new(64).unwrap();
    a.andn(eax, ecx, edx).unwrap();
    env.load(0x1000, &a.assemble(0x1000).unwrap());
    cpu.step(&mut env).unwrap();

    // RDFSBASE requires CR4.FSGSBASE.
    cpu.ip = 0x1000;
    let mut a = CodeAssembler::new(64).unwrap();
    a.rdfsbase(rax).unwrap();
    env.load(0x1000, &a.assemble(0x1000).unwrap());
    assert_eq!(cpu.step(&mut env), Err(Trap::Fault(Fault::InvalidOpcode)));
    cpu.cr4 |= 1 << 16;
    cpu.step(&mut env).unwrap();

    // STAC requires CR4.SMAP.
    cpu.ip = 0x1000;
    let mut a = CodeAssembler::new(64).unwrap();
    a.stac().unwrap();
    env.load(0x1000, &a.assemble(0x1000).unwrap());
    assert_eq!(cpu.step(&mut env), Err(Trap::Fault(Fault::InvalidOpcode)));
    cpu.cr4 |= 1 << 21;
    cpu.step(&mut env).unwrap();

    // SYSCALL requires EFER.SCE; SYSRET in legacy mode is #UD on Intel, Unimplemented on AMD.
    cpu.ip = 0x1000;
    let mut a = CodeAssembler::new(64).unwrap();
    a.syscall().unwrap();
    env.load(0x1000, &a.assemble(0x1000).unwrap());
    assert_eq!(cpu.step(&mut env), Err(Trap::Fault(Fault::InvalidOpcode)));
    cpu.efer |= 1;
    cpu.lstar = 0x2000;
    cpu.step(&mut env).unwrap();
    assert_eq!(cpu.ip, 0x2000);

    let mut legacy = protected32_cpu(FeatureSet::all());
    legacy.efer = 1; // SCE enabled, LMA=0
    let mut a = CodeAssembler::new(32).unwrap();
    a.sysret().unwrap();
    env.load(0x1000, &a.assemble(0x1000).unwrap());
    legacy.vendor = CpuVendor::Intel;
    assert_eq!(
        legacy.step(&mut env),
        Err(Trap::Fault(Fault::InvalidOpcode))
    );
    legacy.vendor = CpuVendor::Amd;
    assert!(matches!(legacy.step(&mut env), Err(Trap::Unimplemented(_))));

    // With CR4.OSFXSR=0: MFENCE, CRC32, and MMX-only SSE (PSHUFW/PAVGB) still work;
    // XMM PXOR raises #UD.
    cpu.cr4 &= !(1 << 9);
    cpu.ip = 0x1000;
    let mut a = CodeAssembler::new(64).unwrap();
    a.mfence().unwrap();
    a.crc32(eax, ebx).unwrap();
    a.pshufw(mm0, mm1, 0x1b).unwrap();
    a.pxor(xmm0, xmm0).unwrap();
    env.load(0x1000, &a.assemble(0x1000).unwrap());
    cpu.step(&mut env).unwrap(); // mfence
    cpu.step(&mut env).unwrap(); // crc32
    cpu.step(&mut env).unwrap(); // pshufw mm0, mm1
    assert_eq!(cpu.step(&mut env), Err(Trap::Fault(Fault::InvalidOpcode))); // pxor xmm

    // XSAVE requires 64-byte alignment (#GP(0)).
    cpu.cr4 |= 1 << 18;
    cpu.ip = 0x1000;
    let mut a = CodeAssembler::new(64).unwrap();
    a.xsave(ptr(0x8020u64)).unwrap();
    env.load(0x1000, &a.assemble(0x1000).unwrap());
    assert_eq!(
        cpu.step(&mut env),
        Err(Trap::Fault(Fault::GeneralProtection(0)))
    );
}

#[test]
fn non_pae_32bit_paging_and_xlatb_translation() {
    let mut env = Flat::new(0x20000);
    env.load(0x4000, &0x5003u32.to_le_bytes());
    env.load(0x4004, &0x0083u32.to_le_bytes());
    env.load(0x5004, &0x1003u32.to_le_bytes());
    env.load(0x5020, &0x9003u32.to_le_bytes());
    env.ram[0x9002] = 0x5a;
    env.ram[0x8002] = 0xee;

    let mut a = CodeAssembler::new(32).unwrap();
    a.xlatb().unwrap();
    a.mov(eax, dword_ptr(0x0040_9002u64)).unwrap();
    env.load(0x1000, &a.assemble(0x1000).unwrap());

    let mut cpu = protected32_cpu(FeatureSet::all());
    cpu.cr3 = 0x4000;
    cpu.cr4 |= 1 << 4; // PSE
    cpu.cr0 |= 1 << 31; // PG
    cpu.gpr[gpr::BX] = 0x8000;
    cpu.gpr[gpr::AX] = 2;
    cpu.step(&mut env).unwrap();
    assert_eq!(cpu.gpr[gpr::AX] & 0xff, 0x5a);

    cpu.ip = 0x1000;
    cpu.gpr[gpr::BX] = 0xa000;
    cpu.gpr[gpr::AX] = 2;
    assert_eq!(
        cpu.step(&mut env),
        Err(Trap::Fault(Fault::PageFault {
            addr: 0xa002,
            error: 0
        }))
    );

    cpu.ip = 0x1001;
    env.ram[0x9002] = 0x42;
    cpu.step(&mut env).unwrap();
    assert_eq!(cpu.gpr[gpr::AX] & 0xff, 0x42);
}

#[test]
fn nx_smep_smap_and_canonical_checks() {
    let mut env = Flat::new(0x10000);
    env.load(0x2000, &0x3007u64.to_le_bytes());
    env.load(0x3000, &0x4007u64.to_le_bytes());
    env.load(0x4000, &0x5007u64.to_le_bytes());
    env.load(0x5008, &0x1003u64.to_le_bytes()); // 0x1000: supervisor RW, exec
    env.load(0x5030, &0x6007u64.to_le_bytes()); // 0x6000: user RW, exec
    env.load(0x5038, &((1u64 << 63) | 0x7003).to_le_bytes()); // 0x7000: supervisor RW, NX

    let mut cpu = Cpu::reset(0);
    cpu.cr0 = 0x8000_0011;
    cpu.cr3 = 0x2000;
    cpu.cr4 = (1 << 5) | (1 << 20) | (1 << 21); // PAE | SMEP | SMAP
    cpu.efer = (1 << 8) | (1 << 10) | (1 << 11); // LME | LMA | NXE
    cpu.seg = [Segment {
        selector: 0x08,
        base: 0,
        limit: 0xffff_ffff,
        big: false,
        long: true,
    }; 6];

    let mut nop = CodeAssembler::new(64).unwrap();
    nop.nop().unwrap();
    let nop_bytes = nop.assemble(0).unwrap();
    env.load(0x6000, &nop_bytes);
    env.load(0x7000, &nop_bytes);

    cpu.ip = 0x6000;
    assert_eq!(
        cpu.step(&mut env),
        Err(Trap::Fault(Fault::PageFault {
            addr: 0x6000,
            error: 0x11
        }))
    );

    cpu.ip = 0x7000;
    assert_eq!(
        cpu.step(&mut env),
        Err(Trap::Fault(Fault::PageFault {
            addr: 0x7000,
            error: 0x11
        }))
    );

    let mut a = CodeAssembler::new(64).unwrap();
    a.mov(eax, dword_ptr(0x6000u64)).unwrap();
    env.load(0x1000, &a.assemble(0x1000).unwrap());
    cpu.ip = 0x1000;
    assert_eq!(
        cpu.step(&mut env),
        Err(Trap::Fault(Fault::PageFault {
            addr: 0x6000,
            error: 0x01
        }))
    );
    cpu.flags |= 1 << 18; // AC
    cpu.step(&mut env).unwrap();

    cpu.ip = 0x0001_0000_0000_0000;
    assert_eq!(
        cpu.step(&mut env),
        Err(Trap::Fault(Fault::GeneralProtection(0)))
    );
}

#[test]
fn rep_movsb_fault_commits_completed_iterations_and_preserves_shadow() {
    let mut env = Flat::new(0x10000);
    env.load(0x4000, &0x5003u32.to_le_bytes());
    env.load(0x5004, &0x1003u32.to_le_bytes());
    env.load(0x5020, &0x8003u32.to_le_bytes());
    env.load(0x5024, &0x9003u32.to_le_bytes());
    env.load(0x8ff0, b"0123456789abcdef");

    let mut a = CodeAssembler::new(32).unwrap();
    a.rep().movsb().unwrap();
    env.load(0x1000, &a.assemble(0x1000).unwrap());

    let mut cpu = protected32_cpu(FeatureSet::all());
    cpu.cr3 = 0x4000;
    cpu.cr0 |= 1 << 31;
    cpu.gpr[gpr::SI] = 0x8ff8;
    cpu.gpr[gpr::DI] = 0x9ff8;
    cpu.gpr[gpr::CX] = 12;
    cpu.interrupt_shadow = true;

    assert_eq!(
        cpu.step(&mut env),
        Err(Trap::Fault(Fault::PageFault {
            addr: 0xa000,
            error: 0x02
        }))
    );
    assert_eq!(&env.ram[0x9ff8..0xa000], b"89abcdef");
    assert_eq!(cpu.gpr[gpr::SI], 0x9000);
    assert_eq!(cpu.gpr[gpr::DI], 0xa000);
    assert_eq!(cpu.gpr[gpr::CX], 4);
    assert_eq!(cpu.ip, 0x1000);
    assert!(
        cpu.interrupt_shadow,
        "fault must restore non-string CPU state"
    );
}

#[test]
fn ring3_privilege_io_bitmap_popf_and_tss_busy() {
    let mut env = Flat::new(0x10000);
    // GDT at 0x3000 with an available 32-bit TSS descriptor at selector 0x18.
    // Base = 0x5000, limit = 0x68 (1 byte of I/O permission bitmap at 0x5068).
    let tss_lo = (0x5000u32 << 16) | 0x0068;
    let tss_hi = 0x0000_8900u32; // Present, type 9 (available 32-bit TSS)
    env.load(0x3018, &tss_lo.to_le_bytes());
    env.load(0x301c, &tss_hi.to_le_bytes());
    env.load(0x5066, &0x68u16.to_le_bytes()); // I/O map base offset
    // Port 0x01 allowed (bit 1 = 0), port 0x02 blocked (bit 2 = 1).
    env.ram[0x5068] = !0b0010;

    let mut cpu = protected32_cpu(FeatureSet::all());
    cpu.gdtr = femu_x86::Table {
        base: 0x3000,
        limit: 0x20,
    };
    let mut a = CodeAssembler::new(32).unwrap();
    a.ltr(ax).unwrap();
    env.load(0x1000, &a.assemble(0x1000).unwrap());
    cpu.gpr[gpr::AX] = 0x18;
    cpu.step(&mut env).unwrap();
    let busy_hi = u32::from_le_bytes(env.ram[0x301c..0x3020].try_into().unwrap());
    assert_eq!(
        (busy_hi >> 8) & 0xf,
        0x0b,
        "LTR must mark TSS descriptor busy"
    );

    // Drop to ring 3 with IOPL=0.
    cpu.seg[seg::CS].selector = 0x1b;
    cpu.flags = 0x202;
    cpu.gpr[gpr::SP] = 0x8000;

    let mut a = CodeAssembler::new(32).unwrap();
    a.hlt().unwrap();
    let hlt = a.assemble(0x1000).unwrap();
    let mut a = CodeAssembler::new(32).unwrap();
    a.cli().unwrap();
    let cli = a.assemble(0x1000).unwrap();
    let mut a = CodeAssembler::new(32).unwrap();
    a.rdmsr().unwrap();
    let rdmsr = a.assemble(0x1000).unwrap();
    for (name, bytes) in [("hlt", hlt), ("cli", cli), ("rdmsr", rdmsr)] {
        env.load(0x1000, &bytes);
        cpu.ip = 0x1000;
        assert_eq!(
            cpu.step(&mut env),
            Err(Trap::Fault(Fault::GeneralProtection(0))),
            "{name} must raise #GP(0) in ring 3"
        );
    }

    // I/O bitmap: IN AL, DX succeeds for port 1, faults for port 2.
    let mut a = CodeAssembler::new(32).unwrap();
    a.in_(al, dx).unwrap();
    env.load(0x1000, &a.assemble(0x1000).unwrap());
    cpu.ip = 0x1000;
    cpu.gpr[gpr::DX] = 1;
    cpu.step(&mut env).unwrap();
    assert_eq!(cpu.gpr[gpr::AX] & 0xff, 0x5a);
    cpu.ip = 0x1000;
    cpu.gpr[gpr::DX] = 2;
    assert_eq!(
        cpu.step(&mut env),
        Err(Trap::Fault(Fault::GeneralProtection(0)))
    );

    // POPFD in ring 3 with IOPL=0 must not alter IF or IOPL.
    env.load(0x8000, &0x0000_3002u32.to_le_bytes());
    let mut a = CodeAssembler::new(32).unwrap();
    a.popfd().unwrap();
    env.load(0x1000, &a.assemble(0x1000).unwrap());
    cpu.ip = 0x1000;
    cpu.step(&mut env).unwrap();
    assert_eq!(cpu.flags & (3 << 12), 0);
    assert_ne!(cpu.flags & IF, 0);
}

#[test]
fn fistp_sets_ie_and_f80_to_f64_preserves_small_exponents() {
    let mut env = Flat::new(0x10000);
    let mut cpu = protected32_cpu(FeatureSet::all());
    let mut a = CodeAssembler::new(32).unwrap();
    a.fld(qword_ptr(0x8020u64)).unwrap();
    a.fistp(dword_ptr(0x8000u64)).unwrap();
    env.load(0x1000, &a.assemble(0x1000).unwrap());
    env.load(0x8020, &f64::NAN.to_le_bytes());
    cpu.step(&mut env).unwrap();
    cpu.step(&mut env).unwrap();
    assert_eq!(
        u32::from_le_bytes(env.ram[0x8000..0x8004].try_into().unwrap()),
        i32::MIN as u32
    );
    assert_ne!(cpu.fpu.status & 1, 0, "FISTP on NaN must set FSW.IE");

    cpu.ip = 0x1000;
    cpu.fpu.control = 0x037f | (2 << 10); // round up (+inf)
    cpu.fpu.status = 0;
    env.load(0x8020, &2.25f64.to_le_bytes());
    cpu.step(&mut env).unwrap();
    cpu.step(&mut env).unwrap();
    assert_eq!(
        i32::from_le_bytes(env.ram[0x8000..0x8004].try_into().unwrap()),
        3
    );
    assert_eq!(cpu.fpu.status & 1, 0);

    // 80-bit representation of 2^-1020: mant = 1 << 63, exp = 16383 - 1020.
    env.load(0x8010, &(1u64 << 63).to_le_bytes());
    env.load(0x8018, &((16383 - 1020) as u16).to_le_bytes());
    let mut a = CodeAssembler::new(32).unwrap();
    a.fld(tword_ptr(0x8010u64)).unwrap();
    a.fstp(qword_ptr(0x8020u64)).unwrap();
    env.load(0x1000, &a.assemble(0x1000).unwrap());
    cpu.ip = 0x1000;
    cpu.fpu.status = 0;
    cpu.step(&mut env).unwrap();
    cpu.step(&mut env).unwrap();
    let got = f64::from_bits(u64::from_le_bytes(
        env.ram[0x8020..0x8028].try_into().unwrap(),
    ));
    assert_eq!(got, 2.0f64.powi(-1020));
}

#[test]
fn endbr_executes_as_nop_without_cet_ibt() {
    let base_features = FeatureSet::from_cpuid(|leaf, _sub| match leaf {
        0 => [1, 0, 0, 0],
        1 => [0, 0, 0, 1 << 0],
        _ => [0; 4],
    });
    let mut env = Flat::new(0x1_0000);
    // ENDBR32 (F3 0F 1E FB) in 32-bit mode and ENDBR64 (F3 0F 1E FA) in 64-bit mode.
    env.load(0x1000, &[0xf3, 0x0f, 0x1e, 0xfb]);
    let mut cpu32 = protected32_cpu(base_features);
    cpu32.step(&mut env).unwrap();
    assert_eq!(cpu32.ip, 0x1004);

    let mut cpu64 = long64_cpu(base_features, &mut env);
    env.load(0x1000, &[0xf3, 0x0f, 0x1e, 0xfa]);
    cpu64.step(&mut env).unwrap();
    assert_eq!(cpu64.ip, 0x1004);
}

#[test]
fn rdssp_executes_as_nop_without_cet_ss() {
    let base_features = FeatureSet::from_cpuid(|leaf, _sub| match leaf {
        0 => [1, 0, 0, 0],
        1 => [0, 0, 0, 1 << 0],
        _ => [0; 4],
    });
    let mut env = Flat::new(0x1_0000);
    let mut cpu64 = long64_cpu(base_features, &mut env);
    // glibc setjmp: XOR EAX,EAX; RDSSPQ RAX (F3 48 0F 1E C8). RAX stays 0.
    env.load(0x1000, &[0x31, 0xc0, 0xf3, 0x48, 0x0f, 0x1e, 0xc8]);
    cpu64.step(&mut env).unwrap();
    cpu64.step(&mut env).unwrap();
    assert_eq!(cpu64.ip, 0x1007);
    assert_eq!(cpu64.gpr[0], 0);

    // RDSSPD ECX (F3 0F 1E C9) in 32-bit mode leaves ECX alone.
    env.load(0x1000, &[0xf3, 0x0f, 0x1e, 0xc9]);
    let mut cpu32 = protected32_cpu(base_features);
    cpu32.gpr[1] = 0x1234_5678;
    cpu32.step(&mut env).unwrap();
    assert_eq!(cpu32.ip, 0x1004);
    assert_eq!(cpu32.gpr[1], 0x1234_5678);
}

#[test]
fn sse2_packed_min_max() {
    // SSE and SSE2 (CPUID.1:EDX bits 25 and 26), as glibc's string functions use them.
    let features = FeatureSet::from_cpuid(|leaf, _sub| match leaf {
        0 => [1, 0, 0, 0],
        1 => [0, 0, 0, 1 << 0 | 1 << 23 | 1 << 25 | 1 << 26],
        _ => [0; 4],
    });
    let mut env = Flat::new(0x1_0000);
    let mut cpu = long64_cpu(features, &mut env);
    let a = u128::from_le_bytes([1, 0xff, 0x80, 0x7f, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x10]);
    let b = u128::from_le_bytes([2, 0x00, 0x7f, 0x80, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x20]);
    // PMINUB xmm0,[rax+50h] (66 0F DA 40 50), the instruction init stopped on.
    env.load(0x5050, &b.to_le_bytes());
    cpu.gpr[0] = 0x5000;
    cpu.xmm[0] = a;
    // PMAXSW xmm1,xmm2 (66 0F EE CA); PMAXUB mm3,mm4 (0F DE DC).
    cpu.xmm[1] = a;
    cpu.xmm[2] = b;
    cpu.fpu.registers[3].significand = a as u64;
    cpu.fpu.registers[4].significand = b as u64;
    env.load(
        0x1000,
        &[
            0x66, 0x0f, 0xda, 0x40, 0x50, 0x66, 0x0f, 0xee, 0xca, 0x0f, 0xde, 0xdc,
        ],
    );
    for _ in 0..3 {
        cpu.step(&mut env).unwrap();
    }
    assert_eq!(cpu.ip, 0x100c);
    let pminub = cpu.xmm[0].to_le_bytes();
    assert_eq!(pminub[..4], [1, 0, 0x7f, 0x7f]);
    assert_eq!(pminub[15], 0x10);
    // Words: a = ff01 (-255), 7f80; b = 0002, 807f (-32641).
    assert_eq!(cpu.xmm[1] as u32, 0x7f80_0002);
    assert_eq!(
        cpu.fpu.registers[3].significand.to_le_bytes()[..4],
        [2, 0xff, 0x80, 0x80]
    );
}
