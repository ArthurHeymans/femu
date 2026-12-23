//! Bounded Kani proofs for x86 ALU/flag arithmetic, PCMPxSTRx, descriptor
//! decoding, crypto helpers, integer SIMD, and paging/TLB translation.

use femu_bus::Width;

use crate::alu::{self, AF, CF, DoubleShiftWidth, OF, PF, SF, STATUS, Shift, ZF};
use crate::cpu::{Abort, CR0_PG, Cpu, EFER_LMA, Env, Fault, Trap};
use crate::crypto;
use crate::pcmpstr::{self, Lengths};
use crate::simd;

fn any_width() -> Width {
    match kani::any::<u8>() & 3 {
        0 => Width::B1,
        1 => Width::B2,
        2 => Width::B4,
        _ => Width::B8,
    }
}

fn any_shift() -> Shift {
    match kani::any::<u8>() % 7 {
        0 => Shift::Rol,
        1 => Shift::Ror,
        2 => Shift::Rcl,
        3 => Shift::Rcr,
        4 => Shift::Shl,
        5 => Shift::Shr,
        _ => Shift::Sar,
    }
}

#[kani::proof]
#[kani::solver(cadical)]
fn alu_add_sub_flags_and_laws() {
    let w = any_width();
    let a: u64 = kani::any();
    let b: u64 = kani::any();
    let c: bool = kani::any();

    let (sum, sf) = alu::add(w, a, b, c);
    let ma = a & w.mask();
    let mb = b & w.mask();
    let wide_add = u128::from(ma) + u128::from(mb) + u128::from(c);
    assert_eq!(sum, (wide_add as u64) & w.mask());
    assert_eq!(sf & CF != 0, wide_add >> w.bits() != 0);
    assert_eq!(sf & ZF != 0, sum == 0);
    assert_eq!(sf & SF != 0, sum & w.sign_bit() != 0);
    assert_eq!(sf & PF != 0, (sum as u8).count_ones() % 2 == 0);
    assert_eq!(sf & !STATUS, 0);

    let (diff, df) = alu::sub(w, a, b, c);
    assert_eq!(
        diff,
        ma.wrapping_sub(mb).wrapping_sub(u64::from(c)) & w.mask()
    );
    assert_eq!(
        df & CF != 0,
        u128::from(ma) < u128::from(mb) + u128::from(c)
    );
    assert_eq!(df & ZF != 0, diff == 0);
    assert_eq!(df & SF != 0, diff & w.sign_bit() != 0);
    assert_eq!(df & !STATUS, 0);

    // Two's complement subtraction identity: a - b == a + !b + 1.
    assert_eq!(alu::sub(w, a, b, false).0, alu::add(w, a, !b, true).0);

    // INC/DEC preserve CF and all non-status flags.
    let flags: u32 = kani::any();
    let (_, inc_f) = alu::inc(w, a, flags);
    let (_, dec_f) = alu::dec(w, a, flags);
    assert_eq!(inc_f & (!STATUS | CF), flags & (!STATUS | CF));
    assert_eq!(dec_f & (!STATUS | CF), flags & (!STATUS | CF));
    assert_eq!(alu::inc(w, a, flags).0, alu::add(w, a, 1, false).0);
    assert_eq!(alu::dec(w, a, flags).0, alu::sub(w, a, 1, false).0);
}

fn any_double_shift_width() -> DoubleShiftWidth {
    match kani::any::<u8>() % 3 {
        0 => DoubleShiftWidth::B2,
        1 => DoubleShiftWidth::B4,
        _ => DoubleShiftWidth::B8,
    }
}

#[kani::proof]
#[kani::solver(cadical)]
fn alu_shift_never_panics_and_zero_count_noop() {
    let op = any_shift();
    let w = any_width();
    let a: u64 = kani::any();
    let count: u64 = kani::any();
    let flags: u32 = kani::any();

    let (res, out_flags) = alu::shift(op, w, a, count, flags);
    let ma = a & w.mask();
    let bits = u64::from(w.bits());
    assert_eq!(res & !w.mask(), 0);
    assert_eq!(out_flags & !STATUS, flags & !STATUS);

    let masked = count & if w == Width::B8 { 0x3f } else { 0x1f };
    if masked == 0 {
        assert_eq!(res, ma);
        assert_eq!(out_flags, flags);
    } else {
        match op {
            Shift::Shl => {
                let wide = u128::from(ma) << masked;
                assert_eq!(res, (wide as u64) & w.mask());
                assert_eq!(out_flags & CF != 0, (wide >> bits) & 1 != 0);
            }
            Shift::Shr => {
                let wide = u128::from(ma) << 1;
                let shifted = if masked >= 65 { 0 } else { wide >> masked };
                assert_eq!(res, (shifted >> 1) as u64);
                assert_eq!(out_flags & CF != 0, shifted & 1 != 0);
            }
            Shift::Sar => {
                let wide = (w.sign_extend(ma) as i64 as i128) << 1;
                let shifted = wide >> masked;
                assert_eq!(res, ((shifted >> 1) as u64) & w.mask());
                assert_eq!(out_flags & CF != 0, shifted & 1 != 0);
            }
            Shift::Rol | Shift::Ror => {
                let kept = !(CF | OF);
                assert_eq!(out_flags & kept, flags & kept);
                let n = masked % bits;
                if n == 0 {
                    assert_eq!(res, ma);
                } else {
                    let doubled = u128::from(ma) | (u128::from(ma) << bits);
                    let expected = if op == Shift::Rol {
                        ((doubled >> (bits - n)) as u64) & w.mask()
                    } else {
                        ((doubled >> n) as u64) & w.mask()
                    };
                    assert_eq!(res, expected);
                }
                let expected_cf = if op == Shift::Rol {
                    res & 1 != 0
                } else {
                    res & w.sign_bit() != 0
                };
                assert_eq!(out_flags & CF != 0, expected_cf);
            }
            Shift::Rcl | Shift::Rcr => {
                let kept = !(CF | OF);
                assert_eq!(out_flags & kept, flags & kept);
                let n = masked % (bits + 1);
                if n == 0 {
                    assert_eq!(res, ma);
                    assert_eq!(out_flags, flags);
                }
            }
        }
    }
}

#[kani::proof]
#[kani::solver(cadical)]
fn alu_shift_double_never_panics_and_zero_count_noop() {
    let left: bool = kani::any();
    let dw = any_double_shift_width();
    let w = dw.width();
    let a: u64 = kani::any();
    let fill: u64 = kani::any();
    let count: u64 = kani::any();
    let flags: u32 = kani::any();

    let (res, out_flags) = alu::shift_double(left, dw, a, fill, count, flags);
    let ma = a & w.mask();
    let mfill = fill & w.mask();
    let bits = u64::from(w.bits());
    assert_eq!(res & !w.mask(), 0);
    assert_eq!(out_flags & !STATUS, flags & !STATUS);

    let masked = count & if w == Width::B8 { 0x3f } else { 0x1f };
    if masked == 0 {
        assert_eq!(res, ma);
        assert_eq!(out_flags, flags);
    } else if masked <= bits {
        if left {
            let wide = ((u128::from(ma) << bits) | u128::from(mfill)) << (masked - 1);
            let cf_bit = (wide >> (2 * bits - 1)) & 1 != 0;
            let shifted = wide << 1;
            assert_eq!(res, ((shifted >> bits) as u64) & w.mask());
            assert_eq!(out_flags & CF != 0, cf_bit);
        } else {
            let wide = ((u128::from(mfill) << bits) | u128::from(ma)) << 1;
            let shifted = wide >> masked;
            assert_eq!(res, ((shifted >> 1) as u64) & w.mask());
            assert_eq!(out_flags & CF != 0, shifted & 1 != 0);
        }
    }
}

#[kani::proof]
#[kani::solver(cadical)]
fn alu_mul_safe_and_flags() {
    let w = any_width();
    let a: u64 = kani::any();
    let b: u64 = kani::any();
    let ma = a & w.mask();
    let mb = b & w.mask();

    let (lo, hi, mf) = alu::mul(w, a, b);
    if w != Width::B8 {
        let expected = ma * mb;
        assert_eq!((hi << w.bits()) | lo, expected);
    }
    assert_eq!(lo & !w.mask(), 0);
    assert_eq!(hi & !w.mask(), 0);
    assert_eq!(mf & CF != 0, mf & OF != 0);
    assert_eq!(mf & CF != 0, hi != 0);
    assert_eq!(mf & !(CF | OF), 0);
}

#[kani::proof]
#[kani::solver(cadical)]
fn alu_imul_safe_and_flags() {
    let w = any_width();
    let a: u64 = kani::any();
    let b: u64 = kani::any();
    let ma = a & w.mask();
    let mb = b & w.mask();

    let (ilo, ihi, imf) = alu::imul(w, a, b);
    if w != Width::B8 {
        let sa = w.sign_extend(ma) as i64;
        let sb = w.sign_extend(mb) as i64;
        let expected = sa * sb;
        let shift = 64 - 2 * w.bits();
        let combined = (ihi << w.bits()) | ilo;
        let got = ((combined << shift) as i64) >> shift;
        assert_eq!(got, expected);
        let fits = expected == w.sign_extend(ilo) as i64;
        assert_eq!(imf & CF != 0, !fits);
        assert_eq!(imf & OF != 0, !fits);
    }
    assert_eq!(ilo & !w.mask(), 0);
    assert_eq!(ihi & !w.mask(), 0);
    assert_eq!(imf & CF != 0, imf & OF != 0);
    assert_eq!(imf & !(CF | OF), 0);
}

#[kani::proof]
#[kani::solver(cadical)]
fn alu_mul_imul_b8_edge_cases() {
    // Full B8 product/flag sanity without doubling CBMC's 128-bit multiplier.
    let (lo, hi, mf) = alu::mul(Width::B8, u64::MAX, u64::MAX);
    assert_eq!((lo, hi, mf), (1, u64::MAX - 1, CF | OF));

    let (ilo, ihi, imf) = alu::imul(Width::B8, i64::MIN as u64, u64::MAX);
    assert_eq!((ilo, ihi, imf), (i64::MIN as u64, 0, CF | OF));

    let (ilo2, ihi2, imf2) = alu::imul(Width::B8, i64::MIN as u64, 1);
    assert_eq!((ilo2, ihi2, imf2), (i64::MIN as u64, u64::MAX, 0));
}

#[kani::proof]
#[kani::solver(cadical)]
fn alu_div_safe_and_bounds() {
    // Restricted to B1/B2 to avoid CBMC 128-bit restoring-divider timeouts; Verus proves panic/overflow safety for all widths.
    let w = if kani::any() { Width::B1 } else { Width::B2 };
    let lo: u64 = kani::any();
    let hi: u64 = kani::any();
    let divisor: u64 = kani::any();

    let d = (divisor & w.mask()) as u32;
    let dividend = (((hi & w.mask()) << w.bits()) | (lo & w.mask())) as u32;
    match alu::div(w, lo, hi, divisor) {
        None => {
            // Either division by zero or quotient overflow.
        }
        Some((q, r)) => {
            assert!(d != 0);
            assert!((r as u32) < d);
            if w == Width::B1 {
                assert_eq!((q as u16) * (d as u16) + (r as u16), dividend as u16);
            }
            assert_eq!(q & !w.mask(), 0);
            assert_eq!(r & !w.mask(), 0);
        }
    }
}

#[kani::proof]
#[kani::solver(cadical)]
fn alu_idiv_safe_and_edge_cases() {
    // Restricted to B1/B2 to keep CBMC division fast; B8 MIN / -1 is checked below and Verus proves panic/overflow safety for all widths.
    let w = if kani::any() { Width::B1 } else { Width::B2 };
    let lo: u64 = kani::any();
    let hi: u64 = kani::any();
    let divisor: u64 = kani::any();

    if let Some((q, r)) = alu::idiv(w, lo, hi, divisor) {
        let d = w.sign_extend(divisor) as i64 as i32;
        let bits = w.bits();
        let raw = (((hi & w.mask()) << bits) | (lo & w.mask())) as u32;
        let shift = 32 - 2 * bits;
        let dividend = ((raw << shift) as i32) >> shift;
        assert_ne!(d, 0);
        if w == Width::B1 {
            let qs = w.sign_extend(q) as i64 as i16;
            let rs = w.sign_extend(r) as i64 as i16;
            assert_eq!(qs * (d as i16) + rs, dividend as i16);
        }
        assert_eq!(q & !w.mask(), 0);
        assert_eq!(r & !w.mask(), 0);
    }
}

#[kani::proof]
fn alu_idiv_b8_min_div_neg_one_returns_none() {
    // Regression proof for i128::MIN / -1: must return None (#DE), never panic.
    assert!(alu::idiv(Width::B8, 0, 1u64 << 63, u64::MAX).is_none());
}

#[kani::proof]
fn alu_decimal_and_ascii_adjust_safe() {
    let subtract: bool = kani::any();
    let ax: u16 = kani::any();
    let flags: u32 = kani::any();

    let (_, df) = alu::decimal_adjust(subtract, ax as u8, flags);
    assert_eq!(df & !STATUS, flags & !STATUS);

    let (ar, af) = alu::ascii_adjust(subtract, ax, flags);
    assert_eq!(ar & 0x00f0, 0);
    assert_eq!(af & !(CF | AF), flags & !(CF | AF));

    let mf = alu::ascii_mul_div(ax as u8, flags);
    assert_eq!(mf & !STATUS, flags & !STATUS);
}

fn check_pcmpstr(imm8: u8, lengths: Lengths) {
    let a: u128 = kani::any();
    let b: u128 = kani::any();
    let cmp = pcmpstr::compare(a, b, lengths, imm8);
    assert!(cmp.elements == 8 || cmp.elements == 16);
    assert_eq!(cmp.bits >> cmp.elements, 0);
    assert_eq!(cmp.carry, cmp.bits != 0);
    assert_eq!(cmp.overflow, cmp.bits & 1 != 0);

    let idx = cmp.index(imm8);
    if cmp.bits == 0 {
        assert_eq!(idx, cmp.elements as u32);
    } else {
        assert!(idx < cmp.elements as u32);
        assert_ne!(cmp.bits & (1 << idx), 0);
    }

    let mask = cmp.mask(imm8);
    if imm8 & 0x40 == 0 {
        assert_eq!(mask, u128::from(cmp.bits));
    }
}

#[kani::proof]
#[kani::unwind(9)]
#[kani::solver(cadical)]
fn pcmpstr_explicit_words_equal_each_safe() {
    // Unsigned words (bit 0), EqualEach (bits 3:2 = 2), explicit lengths.
    check_pcmpstr(0x09, Lengths::Explicit(kani::any(), kani::any()));
}

#[kani::proof]
#[kani::unwind(17)]
#[kani::solver(cadical)]
fn pcmpstr_explicit_bytes_equal_each_safe() {
    // Unsigned bytes (bit 0 = 0), EqualEach (bits 3:2 = 2), explicit lengths.
    check_pcmpstr(0x08, Lengths::Explicit(kani::any(), kani::any()));
}

#[kani::proof]
#[kani::unwind(9)]
#[kani::solver(cadical)]
fn pcmpstr_explicit_words_ranges_safe() {
    // Unsigned words, Ranges (bits 3:2 = 1), explicit lengths.
    check_pcmpstr(0x05, Lengths::Explicit(kani::any(), kani::any()));
}

#[kani::proof]
#[kani::unwind(65)]
#[kani::solver(cadical)]
fn crypto_pclmulqdq_identities() {
    let a: u128 = kani::any();
    let imm8: u8 = kani::any();
    assert_eq!(crypto::pclmulqdq(a, 0, imm8), 0);
    assert_eq!(crypto::pclmulqdq(0, a, imm8), 0);
    assert_eq!(crypto::pclmulqdq(a, 1, 0x00), u128::from(a as u64));
}

#[kani::proof]
#[kani::unwind(9)]
#[kani::solver(cadical)]
fn crypto_crc32c_streaming_identity() {
    let crc: u32 = kani::any();
    let b0: u8 = kani::any();
    let b1: u8 = kani::any();
    assert_eq!(crypto::crc32c(crc, &[]), crc);
    assert_eq!(
        crypto::crc32c(crc, &[b0, b1]),
        crypto::crc32c(crypto::crc32c(crc, &[b0]), &[b1])
    );
}

#[kani::proof]
#[kani::unwind(9)]
#[kani::solver(cadical)]
fn simd_palignr_64_safe() {
    let dst: u64 = kani::any();
    let src: u64 = kani::any();
    let imm8: u8 = kani::any();
    let res = simd::palignr_64(dst, src, imm8);
    if imm8 >= 16 {
        assert_eq!(res, 0);
    } else {
        let wide = (u128::from(dst) << 64) | u128::from(src);
        assert_eq!(res, (wide >> (u32::from(imm8) * 8)) as u64);
    }
}

fn check_packed_cmp<const LANE_BYTES: usize>() {
    let a: u128 = kani::any();
    let b: u128 = kani::any();
    let greater: bool = kani::any();
    let cmp = simd::packed_cmp_128(a, b, LANE_BYTES, greater);
    let ab = a.to_le_bytes();
    let bb = b.to_le_bytes();
    let bytes = cmp.to_le_bytes();
    let lane_bits = (LANE_BYTES * 8) as u32;
    let sign = 1u64 << (lane_bits - 1);
    for off in (0..16).step_by(LANE_BYTES) {
        let mut x = 0u64;
        let mut y = 0u64;
        for i in 0..LANE_BYTES {
            x |= u64::from(ab[off + i]) << (i * 8);
            y |= u64::from(bb[off + i]) << (i * 8);
        }
        let hit = if greater {
            // Order-preserving signed compare via sign-bit flip.
            (x ^ sign) > (y ^ sign)
        } else {
            x == y
        };
        let fill = if hit { 0xff } else { 0x00 };
        for i in 0..LANE_BYTES {
            assert_eq!(bytes[off + i], fill);
        }
    }
}

#[kani::proof]
#[kani::unwind(17)]
#[kani::solver(cadical)]
fn simd_packed_cmp_128_qword() {
    check_packed_cmp::<8>();
}

#[kani::proof]
#[kani::unwind(17)]
#[kani::solver(cadical)]
fn simd_packed_cmp_128_dword() {
    check_packed_cmp::<4>();
}

#[kani::proof]
#[kani::unwind(17)]
#[kani::solver(cadical)]
fn simd_packed_cmp_128_word() {
    check_packed_cmp::<2>();
}

#[kani::proof]
#[kani::unwind(17)]
#[kani::solver(cadical)]
fn simd_packed_cmp_128_byte() {
    check_packed_cmp::<1>();
}

struct PageTableEnv {
    pml4_addr: u64,
    pdpt_addr: u64,
    pd_addr: u64,
    pt_addr: u64,
    pml4e: u64,
    pdpte: u64,
    pde: u64,
    pte: u64,
}

impl Env for PageTableEnv {
    fn mem_read(&mut self, addr: u64, _width: Width) -> u64 {
        if addr == self.pml4_addr {
            self.pml4e
        } else if addr == self.pdpt_addr {
            self.pdpte
        } else if addr == self.pd_addr {
            self.pde
        } else if addr == self.pt_addr {
            self.pte
        } else {
            0
        }
    }

    fn mem_write(&mut self, _addr: u64, _width: Width, _value: u64) {}
    fn io_read(&mut self, _port: u16, _width: Width) -> u64 {
        0
    }
    fn io_write(&mut self, _port: u16, _width: Width, _value: u64) {}
    fn cpuid(&mut self, _leaf: u32, _subleaf: u32) -> [u32; 4] {
        [0; 4]
    }
    fn rdmsr(&mut self, _index: u32) -> Option<u64> {
        None
    }
    fn wrmsr(&mut self, _index: u32, _value: u64) -> Option<()> {
        None
    }
    fn rdtsc(&mut self) -> u64 {
        0
    }
}

#[kani::proof]
#[kani::solver(cadical)]
fn translate_as_paging_off_returns_vaddr() {
    let mut cpu = Cpu::reset(0);
    cpu.cr0 = kani::any::<u64>() & !CR0_PG;
    cpu.efer = kani::any::<u64>() & !EFER_LMA;
    let vaddr: u64 = kani::any();
    let mut env = PageTableEnv {
        pml4_addr: 0,
        pdpt_addr: 0,
        pd_addr: 0,
        pt_addr: 0,
        pml4e: 0,
        pdpte: 0,
        pde: 0,
        pte: 0,
    };
    assert_eq!(
        cpu.translate_as(&mut env, vaddr, kani::any(), kani::any(), kani::any()),
        Ok(vaddr)
    );
}

#[kani::proof]
#[kani::solver(cadical)]
fn translate_as_non_canonical_gp_fault() {
    let mut cpu = Cpu::reset(0);
    // Real hardware always has CR0.PG=1 when EFER.LMA=1.
    cpu.cr0 = CR0_PG;
    cpu.efer = EFER_LMA;
    let vaddr = 0x0001_0000_0000_0000u64 | (kani::any::<u64>() & 0x0000_ffff_ffff_ffff);
    let mut env = PageTableEnv {
        pml4_addr: 0,
        pdpt_addr: 0,
        pd_addr: 0,
        pt_addr: 0,
        pml4e: 0,
        pdpte: 0,
        pde: 0,
        pte: 0,
    };
    let res = cpu.translate_as(&mut env, vaddr, kani::any(), kani::any(), kani::any());
    assert!(matches!(
        res,
        Err(Abort::Trap(Trap::Fault(Fault::GeneralProtection(0))))
    ));
}

#[kani::proof]
#[kani::solver(cadical)]
fn translate_as_legacy32_tlb_refines_walk() {
    let mut cpu = Cpu::reset(0);
    cpu.cr0 = CR0_PG | if kani::any() { 1 << 16 } else { 0 }; // CR0.WP
    cpu.cr3 = 0x1000;
    cpu.cr4 = if kani::any() { 1 << 20 } else { 0 } | if kani::any() { 1 << 21 } else { 0 }; // SMEP/SMAP
    cpu.efer = 0;
    cpu.flags = if kani::any() { 1 << 18 } else { 0 }; // EFLAGS.AC

    // Fixed virtual page keeps table addresses concrete; all flags, PFN, and access mode are symbolic.
    let offset: u64 = kani::any::<u64>() & 0xfff;
    let vaddr = 0x0040_1000u64 | offset;
    let pde_flags: u64 = kani::any::<u64>() & 0x7; // P, RW, US
    let pte_flags: u64 = kani::any::<u64>() & 0x7; // P, RW, US
    let pte_pfn: u64 = (kani::any::<u64>() & 0x000f_f000) | 0x60; // A|D set so non-mutating env stays coherent
    let pde = 0x2000u64 | 0x60 | pde_flags; // 4 KiB page directory entry, A|D set
    let pte = pte_pfn | pte_flags;

    let mut env = PageTableEnv {
        pml4_addr: u64::MAX,
        pdpt_addr: u64::MAX,
        pd_addr: 0x1000 + ((vaddr >> 22) & 0x3ff) * 4,
        pt_addr: 0x2000 + ((vaddr >> 12) & 0x3ff) * 4,
        pml4e: 0,
        pdpte: 0,
        pde,
        pte,
    };

    // Populate the TLB with an initial symbolic access, then compare a warm hit against a cold walk.
    let _ = cpu.translate_as(&mut env, vaddr, kani::any(), kani::any(), kani::any());
    let w2: bool = kani::any();
    let f2: bool = kani::any();
    let u2: bool = kani::any();
    let warm = cpu.translate_as(&mut env, vaddr, w2, f2, u2);
    cpu.flush_tlb();
    let cold = cpu.translate_as(&mut env, vaddr, w2, f2, u2);
    match (warm, cold) {
        (Ok(a), Ok(b)) => assert_eq!(a, b),
        (Err(Abort::Trap(Trap::Fault(a))), Err(Abort::Trap(Trap::Fault(b)))) => assert_eq!(a, b),
        _ => panic!("warm TLB result disagreed with cold page-table walk"),
    }
}

#[kani::proof]
#[kani::solver(cadical)]
fn translate_as_ia32e_tlb_refines_walk() {
    let mut cpu = Cpu::reset(0);
    cpu.cr0 = CR0_PG | if kani::any() { 1 << 16 } else { 0 }; // CR0.WP
    cpu.cr3 = 0x1000;
    cpu.cr4 = if kani::any() { 1 << 20 } else { 0 } | if kani::any() { 1 << 21 } else { 0 }; // SMEP/SMAP
    cpu.efer = EFER_LMA | if kani::any() { 1 << 11 } else { 0 }; // EFER.NXE
    cpu.flags = if kani::any() { 1 << 18 } else { 0 }; // EFLAGS.AC

    let offset: u64 = kani::any::<u64>() & 0xfff;
    let vaddr = 0xffff_8000_0020_1000u64 | offset;
    let nx_bit = |s: bool| if s { 1u64 << 63 } else { 0 };
    let pml4e = 0x2000u64 | 0x60 | (kani::any::<u64>() & 0x7) | nx_bit(kani::any());
    let pdpte = 0x3000u64 | 0x60 | (kani::any::<u64>() & 0x7) | nx_bit(kani::any());
    let pde = 0x4000u64 | 0x60 | (kani::any::<u64>() & 0x7) | nx_bit(kani::any());
    let pte_pfn: u64 = (kani::any::<u64>() & 0x000f_f000) | 0x60;
    let pte = pte_pfn | (kani::any::<u64>() & 0x7) | nx_bit(kani::any());

    let mut env = PageTableEnv {
        pml4_addr: 0x1000 + ((vaddr >> 39) & 0x1ff) * 8,
        pdpt_addr: 0x2000 + ((vaddr >> 30) & 0x1ff) * 8,
        pd_addr: 0x3000 + ((vaddr >> 21) & 0x1ff) * 8,
        pt_addr: 0x4000 + ((vaddr >> 12) & 0x1ff) * 8,
        pml4e,
        pdpte,
        pde,
        pte,
    };

    let _ = cpu.translate_as(&mut env, vaddr, kani::any(), kani::any(), kani::any());
    let w2: bool = kani::any();
    let f2: bool = kani::any();
    let u2: bool = kani::any();
    let warm = cpu.translate_as(&mut env, vaddr, w2, f2, u2);
    cpu.flush_tlb();
    let cold = cpu.translate_as(&mut env, vaddr, w2, f2, u2);
    match (warm, cold) {
        (Ok(a), Ok(b)) => assert_eq!(a, b),
        (Err(Abort::Trap(Trap::Fault(a))), Err(Abort::Trap(Trap::Fault(b)))) => assert_eq!(a, b),
        _ => panic!("warm TLB result disagreed with cold IA-32e page-table walk"),
    }
}
