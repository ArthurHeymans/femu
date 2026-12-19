//! ARMv6 (VMSAv6) short-descriptor MMU translation and software TLB.

use femu_bus::Width;

use crate::Env;
use crate::cp15::Cp15;

/// Fault status codes (FS[3:0] in DFSR/IFSR).
const FAULT_TRANSLATION_SECTION: u32 = 0x5;
const FAULT_TRANSLATION_PAGE: u32 = 0x7;
const FAULT_DOMAIN_SECTION: u32 = 0x9;
const FAULT_DOMAIN_PAGE: u32 = 0xb;
const FAULT_PERMISSION_SECTION: u32 = 0xd;
const FAULT_PERMISSION_PAGE: u32 = 0xf;

/// Access type for MMU translation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AccessKind {
    Read,
    Write,
    Fetch,
}

/// Fault returned on an MMU translation or permission failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MmuFault {
    pub fsr: u32,
    pub far: u32,
}

#[derive(Clone, Copy, Default)]
struct TlbEntry {
    /// Virtual 4 KiB page number (`va >> 12`), or `u32::MAX` if invalid.
    vpn: u32,
    /// Physical base (`pa & !0xfff`).
    pfn: u32,
    /// Page-table permissions (independent of DACR Manager override):
    /// bit 0 = priv R, bit 1 = priv W, bit 2 = user R, bit 3 = user W, bit 4 = XN.
    perms: u8,
    /// ARMv6 domain number (0..15), checked against live `CP15.DACR` on TLB hit.
    domain: u8,
}

const TLB_SIZE: usize = 1024;

pub struct Tlb {
    entries: [TlbEntry; TLB_SIZE],
}

impl Default for Tlb {
    fn default() -> Self {
        Self {
            entries: [TlbEntry {
                vpn: u32::MAX,
                pfn: 0,
                perms: 0,
                domain: 0,
            }; TLB_SIZE],
        }
    }
}

impl Tlb {
    pub fn flush(&mut self) {
        for e in &mut self.entries {
            e.vpn = u32::MAX;
        }
    }

    /// Translates `va` to a physical address, consulting the TLB first and walking
    /// ARMv6 page tables on miss.
    pub fn translate(
        &mut self,
        cp15: &Cp15,
        env: &mut impl Env,
        va: u32,
        kind: AccessKind,
        privileged: bool,
    ) -> Result<u32, MmuFault> {
        if !cp15.mmu_enabled() {
            return Ok(va);
        }
        // FCSE translation for addresses < 32 MiB.
        let mva = if va < 0x0200_0000 {
            va | cp15.fcseidr
        } else {
            va
        };

        let vpn = mva >> 12;
        let idx = (vpn as usize) & (TLB_SIZE - 1);
        let entry = self.entries[idx];
        if entry.vpn == vpn {
            let dom_ctrl = (cp15.dacr >> (u32::from(entry.domain) * 2)) & 0x3;
            if dom_ctrl == 3 || (dom_ctrl == 1 && check_perms(entry.perms, kind, privileged)) {
                return Ok(entry.pfn | (mva & 0xfff));
            }
        }

        let is_write = kind == AccessKind::Write;
        let (pfn, perms, domain, is_page, cacheable) = walk(cp15, env, mva, is_write)?;
        let dom_ctrl = (cp15.dacr >> (domain * 2)) & 0x3;
        if dom_ctrl != 3 && !check_perms(perms, kind, privileged) {
            let status = if is_page {
                FAULT_PERMISSION_PAGE
            } else {
                FAULT_PERMISSION_SECTION
            };
            return Err(MmuFault {
                fsr: make_fsr(status, domain, is_write),
                far: mva,
            });
        }
        if cacheable {
            self.entries[idx] = TlbEntry {
                vpn,
                pfn,
                perms,
                domain: domain as u8,
            };
        }
        Ok(pfn | (mva & 0xfff))
    }
}

fn make_fsr(status: u32, domain: u32, write: bool) -> u32 {
    status | (domain << 4) | if write { 1 << 11 } else { 0 }
}

fn check_perms(perms: u8, kind: AccessKind, privileged: bool) -> bool {
    match kind {
        AccessKind::Read => {
            if privileged {
                perms & 0x01 != 0
            } else {
                perms & 0x04 != 0
            }
        }
        AccessKind::Write => {
            if privileged {
                perms & 0x02 != 0
            } else {
                perms & 0x08 != 0
            }
        }
        AccessKind::Fetch => {
            if perms & 0x10 != 0 {
                return false;
            }
            if privileged {
                perms & 0x01 != 0
            } else {
                perms & 0x04 != 0
            }
        }
    }
}

fn ap_to_perms(ap: u32, apx: u32, xn: bool) -> u8 {
    let mut p = match (apx & 1, ap & 3) {
        (0, 0) => 0x00,          // No access
        (0, 1) => 0x03,          // Priv RW, User none
        (0, 2) => 0x07,          // Priv RW, User R
        (0, 3) => 0x0f,          // Priv RW, User RW
        (1, 1) => 0x01,          // Priv R, User none
        (1, 2) | (1, 3) => 0x05, // Priv R, User R
        _ => 0x00,
    };
    if xn {
        p |= 0x10;
    }
    p
}

/// Walks the ARMv6 1st/2nd-level short-descriptor tables and returns
/// `(pfn, perms, domain, is_page, cacheable)`.
///
/// Small-page entries under `XP=0` with differing 1 KiB subpage AP fields
/// are marked uncacheable because the TLB stores one permission byte per
/// 4 KiB page. Large pages (16 KiB subpages) and uniform small pages are
/// always cached.
fn walk(
    cp15: &Cp15,
    env: &mut impl Env,
    mva: u32,
    write: bool,
) -> Result<(u32, u8, u32, bool, bool), MmuFault> {
    let n = cp15.ttbcr & 0x7;
    let use_ttbr0 = n == 0 || (mva >> (32 - n)) == 0;
    let l1_base = if use_ttbr0 {
        cp15.ttbr0 & (0xffff_ffffu32 << (14 - n))
    } else {
        cp15.ttbr1 & 0xffff_c000
    };
    let l1_index = (mva >> 20) & 0xfff;
    let l1_addr = l1_base | (l1_index << 2);
    let l1 = env.read_phys(l1_addr, Width::B4);
    let is_super = (l1 & 0x3) == 0x2 && (l1 & (1 << 18)) != 0;
    // On ARMv6 supersections, bits [8:5] carry extended PA bits; domain is 0.
    let domain = if is_super { 0 } else { (l1 >> 5) & 0xf };
    let dom_ctrl = (cp15.dacr >> (domain * 2)) & 0x3;

    match l1 & 0x3 {
        // Section or Supersection
        0x2 => {
            if dom_ctrl == 0 || dom_ctrl == 2 {
                return Err(MmuFault {
                    fsr: make_fsr(FAULT_DOMAIN_SECTION, domain, write),
                    far: mva,
                });
            }
            let pa = if is_super {
                (l1 & 0xff00_0000) | (mva & 0x00ff_ffff)
            } else {
                (l1 & 0xfff0_0000) | (mva & 0x000f_ffff)
            };
            let ap = (l1 >> 10) & 0x3;
            let apx = if cp15.xp_enabled() { (l1 >> 15) & 1 } else { 0 };
            let xn = cp15.xp_enabled() && (l1 & (1 << 4) != 0);
            let perms = ap_to_perms(ap, apx, xn);
            Ok((pa & !0xfff, perms, domain, false, true))
        }
        // Coarse page table
        0x1 => {
            if dom_ctrl == 0 || dom_ctrl == 2 {
                return Err(MmuFault {
                    fsr: make_fsr(FAULT_DOMAIN_PAGE, domain, write),
                    far: mva,
                });
            }
            let l2_base = l1 & 0xffff_fc00;
            let l2_index = (mva >> 12) & 0xff;
            let l2_addr = l2_base | (l2_index << 2);
            let l2 = env.read_phys(l2_addr, Width::B4);
            let xp = cp15.xp_enabled();
            match l2 & 0x3 {
                // Fault
                0x0 => Err(MmuFault {
                    fsr: make_fsr(FAULT_TRANSLATION_PAGE, domain, write),
                    far: mva,
                }),
                // Large page (64 KiB)
                0x1 => {
                    let pa = (l2 & 0xffff_0000) | (mva & 0xffff);
                    let perms = if xp {
                        let ap = (l2 >> 4) & 0x3;
                        let apx = (l2 >> 9) & 1;
                        let xn = l2 & (1 << 15) != 0;
                        ap_to_perms(ap, apx, xn)
                    } else {
                        let sub = (mva >> 14) & 0x3;
                        let ap = (l2 >> (4 + sub * 2)) & 0x3;
                        ap_to_perms(ap, 0, false)
                    };
                    Ok((pa & !0xfff, perms, domain, true, true))
                }
                // Small page (4 KiB): 0x2 or 0x3 (XN bit in bit 0 when XP=1)
                0x2 | 0x3 => {
                    let pa = (l2 & 0xffff_f000) | (mva & 0xfff);
                    let (perms, cacheable) = if xp {
                        let ap = (l2 >> 4) & 0x3;
                        let apx = (l2 >> 9) & 1;
                        let xn = l2 & 1 != 0;
                        (ap_to_perms(ap, apx, xn), true)
                    } else {
                        let aps = (l2 >> 4) & 0xff;
                        let uniform = aps == (aps & 3) * 0x55;
                        let sub = (mva >> 10) & 0x3;
                        let ap = (aps >> (sub * 2)) & 0x3;
                        (ap_to_perms(ap, 0, false), uniform)
                    };
                    Ok((pa & !0xfff, perms, domain, true, cacheable))
                }
                _ => unreachable!(),
            }
        }
        // Fault or Fine page table (unused on ARMv6 Linux)
        _ => Err(MmuFault {
            fsr: make_fsr(FAULT_TRANSLATION_SECTION, domain, write),
            far: mva,
        }),
    }
}
