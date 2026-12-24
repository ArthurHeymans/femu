//! The cryptographic extension: AES, SHA-1 and SHA-256.

use crate::cpu::Cpu;
use crate::decode::Word;

/// Multiplication by `x` in the field of AES.
const fn xtime(a: u8) -> u8 {
    a << 1 ^ if a >> 7 != 0 { 0x1b } else { 0 }
}

const fn multiply(mut a: u8, mut b: u8) -> u8 {
    let mut product = 0;
    while b != 0 {
        if b & 1 != 0 {
            product ^= a;
        }
        a = xtime(a);
        b >>= 1;
    }
    product
}

/// The AES substitution box and its inverse, from their definition.
const BOXES: ([u8; 256], [u8; 256]) = {
    let mut forward = [0; 256];
    let mut inverse = [0; 256];
    // 3 generates the field, and 0xf6 is its inverse.
    let (mut p, mut q) = (1u8, 1u8);
    loop {
        p = multiply(p, 3);
        q = multiply(q, 0xf6);
        let s = q ^ q.rotate_left(1) ^ q.rotate_left(2) ^ q.rotate_left(3) ^ q.rotate_left(4);
        forward[p as usize] = s ^ 0x63;
        inverse[(s ^ 0x63) as usize] = p;
        if p == 1 {
            break;
        }
    }
    forward[0] = 0x63;
    inverse[0x63] = 0;
    (forward, inverse)
};

fn mix(state: u128, factors: [u8; 4]) -> u128 {
    let bytes = state.to_le_bytes();
    let mixed = std::array::from_fn(|i| {
        let column = i & !3;
        (0..4).fold(0, |sum, k| {
            sum ^ multiply(bytes[column + k], factors[(k + 4 - i % 4) % 4])
        })
    });
    u128::from_le_bytes(mixed)
}

pub(crate) fn aes(cpu: &mut Cpu, word: u32) -> bool {
    let w = Word(word);
    let (d, n) = (usize::from(w.rd()), usize::from(w.rn()));
    let source = cpu.v[n];
    cpu.v[d] = match w.field(16, 12) {
        // AESE, AESD: add the key, shift the rows and substitute.
        op @ (0b00100 | 0b00101) => {
            let bytes = (cpu.v[d] ^ source).to_le_bytes();
            let encrypt = op & 1 == 0;
            let step = if encrypt { 5 } else { 13 };
            let table = if encrypt { &BOXES.0 } else { &BOXES.1 };
            let shifted = std::array::from_fn(|i| table[usize::from(bytes[(i * step) % 16])]);
            u128::from_le_bytes(shifted)
        }
        0b00110 => mix(source, [2, 3, 1, 1]),
        0b00111 => mix(source, [14, 11, 13, 9]),
        _ => return false,
    };
    true
}

fn words(value: u128) -> [u32; 4] {
    std::array::from_fn(|i| (value >> (32 * i)) as u32)
}

fn vector(words: [u32; 4]) -> u128 {
    words
        .into_iter()
        .rev()
        .fold(0, |value, word| value << 32 | u128::from(word))
}

/// Carry-less multiplication.
pub(crate) fn polynomial_multiply(a: u64, b: u64) -> u128 {
    (0..64)
        .filter(|bit| b >> bit & 1 != 0)
        .fold(0, |product, bit| product ^ u128::from(a) << bit)
}

pub(crate) fn sha_three(cpu: &mut Cpu, word: u32) -> bool {
    let w = Word(word);
    let [d, n, m] = [w.rd(), w.rn(), w.rm()].map(usize::from);
    let (qd, vn, vm) = (cpu.v[d], cpu.v[n], cpu.v[m]);
    cpu.v[d] = match w.field(14, 12) {
        op @ 0..=2 => {
            let choose: fn(u32, u32, u32) -> u32 = match op {
                0 => |b, c, d| (c ^ d) & b ^ d,
                1 => |b, c, d| b ^ c ^ d,
                _ => |b, c, d| b & c | (b | c) & d,
            };
            sha1_rounds(qd, vn as u32, vm, choose)
        }
        // SHA1SU0
        3 => (qd >> 64 | vn << 64) ^ qd ^ vm,
        // SHA256H, SHA256H2
        4 => sha256_rounds(qd, vn, vm).0,
        5 => sha256_rounds(vn, qd, vm).1,
        // SHA256SU1
        6 => {
            let (old, w9, w14) = (words(qd), words(vn), words(vm));
            let sigma = |x: u32| x.rotate_right(17) ^ x.rotate_right(19) ^ x >> 10;
            let middle = [w9[1], w9[2], w9[3], w14[0]];
            let mut result = [0u32; 4];
            for i in 0..4 {
                let earlier = if i < 2 { w14[i + 2] } else { result[i - 2] };
                result[i] = sigma(earlier).wrapping_add(old[i]).wrapping_add(middle[i]);
            }
            vector(result)
        }
        _ => return false,
    };
    true
}

pub(crate) fn sha_two(cpu: &mut Cpu, word: u32) -> bool {
    let w = Word(word);
    let (d, n) = (usize::from(w.rd()), usize::from(w.rn()));
    let (vd, vn) = (cpu.v[d], cpu.v[n]);
    cpu.v[d] = match w.field(16, 12) {
        // SHA1H
        0 => u128::from((vn as u32).rotate_left(30)),
        // SHA1SU1
        1 => {
            let t = words(vd ^ vn >> 32).map(|word| word.rotate_left(1));
            vector([t[0], t[1], t[2], t[3] ^ t[0].rotate_left(1)])
        }
        // SHA256SU0
        2 => {
            let (a, b) = (words(vd), words(vn));
            let sigma = |x: u32| x.rotate_right(7) ^ x.rotate_right(18) ^ x >> 3;
            let next = [a[1], a[2], a[3], b[0]];
            vector(std::array::from_fn(|i| a[i].wrapping_add(sigma(next[i]))))
        }
        _ => return false,
    };
    true
}

fn sha1_rounds(state: u128, mut e: u32, schedule: u128, choose: fn(u32, u32, u32) -> u32) -> u128 {
    let [mut a, mut b, mut c, mut d] = words(state);
    for word in words(schedule) {
        let next = a
            .rotate_left(5)
            .wrapping_add(choose(b, c, d))
            .wrapping_add(e)
            .wrapping_add(word);
        (e, d, c, b, a) = (d, c, b.rotate_left(30), a, next);
    }
    vector([a, b, c, d])
}

/// Four rounds on `abcd` and `efgh`, which it returns in that order.
fn sha256_rounds(abcd: u128, efgh: u128, schedule: u128) -> (u128, u128) {
    let [mut a, mut b, mut c, mut d] = words(abcd);
    let [mut e, mut f, mut g, mut h] = words(efgh);
    for word in words(schedule) {
        let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
        let choice = (f ^ g) & e ^ g;
        let t1 = h.wrapping_add(s1).wrapping_add(choice).wrapping_add(word);
        let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
        let majority = a & b | (a | b) & c;
        let t2 = s0.wrapping_add(majority);
        (h, g, f, e) = (g, f, e, d.wrapping_add(t1));
        (d, c, b, a) = (c, b, a, t1.wrapping_add(t2));
    }
    (vector([a, b, c, d]), vector([e, f, g, h]))
}
