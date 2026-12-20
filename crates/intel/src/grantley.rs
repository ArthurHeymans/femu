//! Intel Grantley platform: Haswell-EP IIO/uncore with Wellsburg (C610) PCH.
//!
//! Reuses [`IchSouthbridge`] (`IchGeneration::Pch6`), [`Mei`]/[`MeiMmio`],
//! [`Hpet`], and [`ResetControl`], adding Haswell-EP's `MMCFG_RULE`,
//! `CPUBUSNO`, uncore PCI functions, and `TOLM`/`TOHM`/`TSEG` memory decoding.

use std::collections::BTreeMap;
use std::ops::{Deref, DerefMut};

use femu_bus::{Clock, Device, Hit, Latch, Width};
use femu_pc::{Access, Chipset, ResetKind};
use femu_pci::{Bdf, ConfigAddress, Header, Identity};

use crate::bd82x6x::{Hpet, MEI, Mei, MeiMmio};
use crate::grantley_dram::{
    CTL_BASE, DDRIO_BASE, DDRIO_EXT_BASE, DP_BASE, GrantleyDram, TEST_BASE,
};
use crate::ich::{GIB4, IchGeneration, IchSouthbridge, within};
use crate::sandybridge::ResetControl;

const RESET_CONTROL: u16 = 0xcf9;

/// Wellsburg MEI #2 / SPS HECI-2 (`00:16.1`).
const MEI2: Bdf = Bdf::new(0, 0x16, 1);
/// IIO address-map function (`00:05.0`).
pub const IIO_MAP: Bdf = Bdf::new(0, 0x05, 0);
/// Default Haswell-EP uncore bus before `CPUBUSNO` is changed (socket 0 resets to `0x01`).
pub const DEFAULT_UNCORE_BUS: u8 = 0x01;
/// SAD / Broadcast device (`uncore:15.5`) holding `MMCFG_RULE` and `SAD_CONTROL`.
pub const SAD_DEV: u8 = 0x0f;
pub const SAD_FN: u8 = 0x05;
/// UBOX misc/BIST function (`uncore:16.6`).
pub const UBOX_MISC_FN: u8 = 6;
/// UBOX scratchpad/bus-number device (`uncore:16.7`) holding `CPUBUSNO`.
pub const UBOX_DEV: u8 = 0x10;
pub const UBOX_BUSNO_FN: u8 = 7;

/// iMC0 main/SMBus function (`uncore:19.0`, E5 v3 vol. 2 §3).
pub const IMC0_DEV: u8 = 0x13;
pub const IMC0_MAIN_FN: u8 = 0;
/// iMC0 RAS/CPGC test engine function (`uncore:19.1`, E5 v3 vol. 2 §3.2).
pub const IMC0_TEST_FN: u8 = 1;
/// iMC0 Ch0 control (`20.0`), data path (`20.2`), and DDRIO (`20.4`/`20.5`).
pub const CH0_DEV: u8 = 0x14;
pub const CH0_CTL_FN: u8 = 0;
pub const CH0_DP_FN: u8 = 2;
pub const CH0_DDRIO_FN: u8 = 4;
pub const CH0_DDRIO_EXT_FN: u8 = 5;
/// PCU mailbox/reset function (`uncore:30.1`, E5 v3 vol. 2 §5.2).
pub const PCU_MB_FN: u8 = 1;
/// PCU capability/fuse function (`uncore:30.3`, E5 v3 vol. 2 §5.4).
pub const PCU_DEV: u8 = 0x1e;
pub const PCU_CAP_FN: u8 = 3;

/// `MMCFG_RULE` low half (SAD `uncore:15.5:0xc0`, E5 v3 vol. 2 §5.1).
const MMCFG_RULE_OFF: u64 = 0xc0;
/// `SAD_CONTROL` (SAD `uncore:15.5:0xf4`).
const SAD_CONTROL_OFF: u64 = 0xf4;
/// `CPUBUSNO` (UBOX `uncore:16.7:0xd0`, mirrored in MSR `0x300`).
const CPUBUSNO_OFF: u64 = 0xd0;
/// `TOLM` (IIO `00:05.0:0xd0`), `TOHM` (`0xd4..0xdc`), `TSEG` (`0xa8..0xb0`).
const TSEG_BASE_OFF: u64 = 0xa8;
const TSEG_LIMIT_OFF: u64 = 0xac;
const TOLM_OFF: u64 = 0xd0;
const TOHM_OFF: u64 = 0xd4;

/// Haswell-EP IIO / uncore PCI function configuration space (full 4 KiB PCIe config).
#[derive(Device)]
pub struct UncoreFn {
    #[block(0x00, len = 0x40)]
    pub header: Header,
    #[block(0x40, len = 0xfc0)]
    pub regs: Latch<0xfc0>,
}

impl UncoreFn {
    pub fn new(identity: Identity) -> Self {
        Self {
            header: Header::new(identity),
            regs: Latch::default(),
        }
    }

    pub fn write_u32(&mut self, offset: u64, value: u32) {
        self.regs.write(offset - 0x40, Width::B4, u64::from(value));
    }

    pub fn read_u32(&mut self, offset: u64) -> u32 {
        self.regs.read(offset - 0x40, Width::B4) as u32
    }
}

/// IOBP sideband access bridge at `RCBA + 0x2330..0x233c` (C610/LynxPoint).
#[derive(Default)]
pub struct Iobp {
    addr: u32,
    data: u32,
    status: u16,
    be_route: u16,
    regs: BTreeMap<(u8, u32), u32>,
}

impl Iobp {
    pub const RCBA_OFFSET: u64 = 0x2330;
    pub const LEN: u64 = 0x0c;

    fn execute(&mut self) {
        let opcode = (self.status >> 8) & 0xff;
        let route = (self.be_route & 0xff) as u8;
        let key = (route, self.addr);
        match opcode {
            // Read / PciCfgRead
            0x06 | 0x04 => {
                self.data = self.regs.get(&key).copied().unwrap_or(0);
            }
            // Write / PciCfgWrite
            0x07 | 0x05 => {
                let be = (self.be_route >> 12) & 0xf;
                let mut mask = 0u32;
                for byte in 0..4 {
                    if be & (1 << byte) != 0 {
                        mask |= 0xff << (byte * 8);
                    }
                }
                let prev = self.regs.get(&key).copied().unwrap_or(0);
                self.regs.insert(key, (prev & !mask) | (self.data & mask));
            }
            _ => {}
        }
        // Clear BUSY (bit 0) and report success (RESPONSE bits 2:1 = 0).
        self.status &= !0x0007;
    }

    fn read_bytes(&self) -> [u8; 12] {
        let mut out = [0u8; 12];
        out[0..4].copy_from_slice(&self.addr.to_le_bytes());
        out[4..8].copy_from_slice(&self.data.to_le_bytes());
        out[8..10].copy_from_slice(&self.status.to_le_bytes());
        out[10..12].copy_from_slice(&self.be_route.to_le_bytes());
        out
    }

    fn write_bytes(&mut self, bytes: &[u8; 12]) {
        self.addr = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
        self.data = u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]);
        self.status = u16::from_le_bytes([bytes[8], bytes[9]]);
        self.be_route = u16::from_le_bytes([bytes[10], bytes[11]]);
    }
}

impl Device for Iobp {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let bytes = self.read_bytes();
        let off = offset as usize;
        let n = width.bytes() as usize;
        let mut val = 0u64;
        for i in 0..n {
            if let Some(&b) = bytes.get(off + i) {
                val |= u64::from(b) << (i * 8);
            }
        }
        val
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let mut bytes = self.read_bytes();
        let off = offset as usize;
        let n = width.bytes() as usize;
        for i in 0..n {
            if let Some(slot) = bytes.get_mut(off + i) {
                *slot = (value >> (i * 8)) as u8;
            }
        }
        let prev_busy = self.status & 1;
        self.write_bytes(&bytes);
        if prev_busy == 0 && self.status & 1 != 0 {
            self.execute();
        }
    }

    fn reset(&mut self) {
        self.addr = 0;
        self.data = 0;
        self.status = 0;
        self.be_route = 0;
        self.regs.clear();
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset {
            0..4 => "iobpiri".into(),
            4..8 => "iobpd".into(),
            8..10 => "iobps".into(),
            10..12 => "iobpu".into(),
            _ => return None,
        })
    }
}

/// Haswell-EP PCU1 (`uncore:30.1`): BIOS-to-pCode mailbox, `BIOS_RESET_CPL`,
/// and `MC_BIOS_REQ` memory-PLL request.
pub struct Pcu1 {
    pub inner: UncoreFn,
    trace_events: Vec<String>,
}

impl Pcu1 {
    pub fn new(identity: Identity) -> Self {
        Self {
            inner: UncoreFn::new(identity),
            trace_events: Vec::new(),
        }
    }

    fn handle_write32(&mut self, offset: u64, value: u32) {
        match offset {
            // BIOS_MAILBOX_INTERFACE: bit 31 RUN_BUSY triggers pCode command.
            0x90 if value & 0x8000_0000 != 0 => {
                let cmd = (value & 0xff) as u8;
                let addr = (value >> 8) & 0x7f_ffff;
                let data = self.inner.read_u32(0x8c);
                self.trace_events.push(format!(
                    "PCU1 mailbox cmd={cmd:#04x} addr={addr:#x} data={data:#010x}"
                ));
                // Clear RUN_BUSY and report completion code 0 (success).
                self.inner.write_u32(0x90, 0);
            }
            // BIOS_RESET_CPL: mirror RST_CPL1 (bit 1) -> PCODE_INIT_DONE1 (bit 9).
            0x94 => {
                let mut next = value;
                if value & (1 << 1) != 0 {
                    next |= 1 << 9;
                }
                self.inner.write_u32(0x94, next);
            }
            // MC_BIOS_REQ: clear RUN_BUSY (bit 31) and mirror QCLK ratio to MC_BIOS_DATA (0x9c).
            0x98 if value & 0x8000_0000 != 0 => {
                self.inner.write_u32(0x98, value & 0x7fff_ffff);
                self.inner.write_u32(0x9c, value & 0x3f);
            }
            _ => {}
        }
    }

    /// Warm reset: `BIOS_MAILBOX_*` and `BIOS_RESET_CPL` clear, while sticky
    /// `MC_BIOS_REQ` (`0x98`) survives and pCode applies its QCLK ratio into `MC_BIOS_DATA` (`0x9c`).
    pub fn warm_reset(&mut self) {
        let mc_bios_req = self.inner.read_u32(0x98);
        let mc_bios_data = if mc_bios_req & 0x3f != 0 {
            mc_bios_req & 0x3f
        } else {
            self.inner.read_u32(0x9c)
        };
        self.inner.reset();
        self.inner.write_u32(0x98, mc_bios_req & 0x7fff_ffff);
        self.inner.write_u32(0x9c, mc_bios_data);
        self.trace_events.clear();
    }

    pub fn take_trace_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.trace_events)
    }
}

impl Device for Pcu1 {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.inner.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.inner.write(offset, width, value);
        if (0x90..0x9c).contains(&offset) {
            let aligned = offset & !3;
            let dword = self.inner.read_u32(aligned);
            self.handle_write32(aligned, dword);
        }
    }

    fn reset(&mut self) {
        self.inner.reset();
        self.trace_events.clear();
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset {
            0x8c => "bios_mailbox_data".into(),
            0x90 => "bios_mailbox_interface".into(),
            0x94 => "bios_reset_cpl".into(),
            0x98 => "mc_bios_req".into(),
            0x9c => "mc_bios_data".into(),
            _ => return self.inner.name(offset),
        })
    }
}

/// Haswell-EP iMC0 (`uncore:19.0`): hosts the two processor SMBus engines
/// (`0x180/0x184/0x188` for channels 0–1, `0x190/0x194/0x198` for channels 2–3).
pub struct Imc0 {
    pub inner: UncoreFn,
    /// Attached 7-bit SPD EEPROMs per engine (`0x50..=0x57`).
    spds: [BTreeMap<u8, Vec<u8>>; 2],
    /// Active EE1004 256-byte page (0 or 1) per engine.
    spd_page: [u8; 2],
    trace_events: Vec<String>,
}

impl Imc0 {
    pub fn new(identity: Identity) -> Self {
        Self {
            inner: UncoreFn::new(identity),
            spds: [BTreeMap::new(), BTreeMap::new()],
            spd_page: [0, 0],
            trace_events: Vec::new(),
        }
    }

    pub fn attach_spd(&mut self, addr: u8, bytes: Vec<u8>) {
        if !(0x50..=0x57).contains(&addr) {
            return;
        }
        let seg = usize::from(addr >= 0x54);
        self.spds[seg].insert(addr, bytes);
    }

    fn execute_smb(&mut self, seg: usize) {
        let base = 0x180 + (seg as u64) * 0x10;
        let cmd = self.inner.read_u32(base + 4);
        let cntl = self.inner.read_u32(base + 8);
        let dti = (cntl >> 28) & 0xf;
        let sa = ((cmd >> 24) & 0x7) as u8;
        let ba = ((cmd >> 16) & 0xff) as usize;
        let is_write = cmd & (1 << 27) != 0;
        let is_word = cmd & (1 << 29) != 0;
        let is_pntr = cmd & (1 << 30) != 0;
        let dis_wrt = cntl & (1 << 26) != 0;

        // SMB_STAT bits: 31 RDO, 30 WOD, 29 SBE, 28 BUSY.
        let status = match dti {
            // EE1004 DDR4 SPD page select / RPA (0x36 = SPA0/RPA, 0x37 = SPA1).
            0x6 => {
                let has_512b = self.spds[seg].values().any(|s| s.len() > 256);
                let addr7 = (dti << 3) | u32::from(sa);
                match (addr7, is_write && !dis_wrt, is_pntr) {
                    (0x36, true, _) if has_512b => {
                        self.spd_page[seg] = 0;
                        1 << 30 // SMB_WOD
                    }
                    (0x37, true, _) if has_512b => {
                        self.spd_page[seg] = 1;
                        1 << 30 // SMB_WOD
                    }
                    (0x36, false, true) if has_512b && self.spd_page[seg] == 0 => {
                        1 << 31 // SMB_RDO (ACK on page 0)
                    }
                    _ => 1 << 29, // SMB_SBE
                }
            }
            // SPD EEPROM read (0x50..=0x57).
            0xa if !is_write || dis_wrt => {
                let addr = 0x50 | sa;
                if let Some(spd) = self.spds[seg].get(&addr) {
                    let off = usize::from(self.spd_page[seg]) * 256 + ba;
                    if let Some(&b0) = spd.get(off) {
                        let data = if is_word {
                            let b1 = spd.get(off + 1).copied().unwrap_or(0xff);
                            u32::from(u16::from_le_bytes([b0, b1]))
                        } else {
                            u32::from(b0)
                        };
                        (1 << 31) | data // SMB_RDO | SMB_RDATA
                    } else {
                        1 << 29 // SMB_SBE
                    }
                } else {
                    1 << 29 // SMB_SBE (empty slot)
                }
            }
            _ => 1 << 29, // SMB_SBE (no TSOD/other device)
        };
        if status & (1 << 29) == 0 || (dti == 0xa && ba == 0) {
            self.trace_events.push(format!(
                "iMC0 SMB[{seg}] dti={dti:#x} sa={sa} ba={ba:#04x} w={} => stat={status:#010x}",
                u8::from(is_write && !dis_wrt),
            ));
        }
        self.inner.write_u32(base, status);
        // Clear trigger bit so the command does not re-fire.
        self.inner.write_u32(base + 4, cmd & 0x7fff_ffff);
    }

    pub fn take_trace_events(&mut self) -> Vec<String> {
        std::mem::take(&mut self.trace_events)
    }
}

impl Device for Imc0 {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        self.inner.read(offset, width)
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        self.inner.write(offset, width, value);
        for seg in 0..2 {
            let cmd_off = 0x184 + (seg as u64) * 0x10;
            if (cmd_off..cmd_off + 4).contains(&offset) {
                let cmd = self.inner.read_u32(cmd_off);
                if cmd & 0x8000_0000 != 0 {
                    self.execute_smb(seg);
                }
            }
        }
        // RCOMP_TIMER (19.0:0xc0): setting bit 30 (RCOMP) triggers impedance calibration;
        // completion sets bit 16 (FIRST_RCOMP_DONE) and clears bit 31 (RCOMP_IN_PROGRESS).
        if (0xc0..0xc4).contains(&offset) {
            let val = self.inner.read_u32(0xc0);
            if val & (1 << 30) != 0 {
                self.inner.write_u32(0xc0, (val & !(1 << 31)) | (1 << 16));
            }
        }
    }

    fn reset(&mut self) {
        self.inner.reset();
        self.spd_page = [0, 0];
        self.trace_events.clear();
    }

    fn name(&self, offset: u64) -> Option<String> {
        Some(match offset {
            0xc0 => "rcomp_timer".into(),
            0x180 => "smb_stat_0".into(),
            0x184 => "smb_cmd_0".into(),
            0x188 => "smb_cntl_0".into(),
            0x190 => "smb_stat_1".into(),
            0x194 => "smb_cmd_1".into(),
            0x198 => "smb_cntl_1".into(),
            _ => return self.inner.name(offset),
        })
    }
}

const HIGH_PAGE_SIZE: usize = 64 * 1024;

/// Sparse 64 KiB-paged backing store for DRAM mapped above 4 GiB (`4 GiB..TOHM`).
#[derive(Default)]
pub struct HighRam {
    pages: BTreeMap<u64, Box<[u8; HIGH_PAGE_SIZE]>>,
}

impl HighRam {
    fn peek(&self, offset: u64, buf: &mut [u8]) -> usize {
        let mut done = 0;
        while done < buf.len() {
            let cur = offset + done as u64;
            let page_idx = cur / HIGH_PAGE_SIZE as u64;
            let page_off = (cur % HIGH_PAGE_SIZE as u64) as usize;
            let take = (HIGH_PAGE_SIZE - page_off).min(buf.len() - done);
            match self.pages.get(&page_idx) {
                Some(page) => {
                    buf[done..done + take].copy_from_slice(&page[page_off..page_off + take])
                }
                None => buf[done..done + take].fill(0),
            }
            done += take;
        }
        done
    }
}

impl Device for HighRam {
    fn read(&mut self, offset: u64, width: Width) -> u64 {
        let n = width.bytes() as usize;
        let mut buf = [0u8; 8];
        let page_off = (offset % HIGH_PAGE_SIZE as u64) as usize;
        if page_off + n <= HIGH_PAGE_SIZE {
            if let Some(page) = self.pages.get(&(offset / HIGH_PAGE_SIZE as u64)) {
                buf[..n].copy_from_slice(&page[page_off..page_off + n]);
            }
        } else {
            self.peek(offset, &mut buf[..n]);
        }
        u64::from_le_bytes(buf) & width.mask()
    }

    fn write(&mut self, offset: u64, width: Width, value: u64) {
        let n = width.bytes() as usize;
        let bytes = value.to_le_bytes();
        let page_off = (offset % HIGH_PAGE_SIZE as u64) as usize;
        if page_off + n <= HIGH_PAGE_SIZE {
            let page_idx = offset / HIGH_PAGE_SIZE as u64;
            if value == 0 && !self.pages.contains_key(&page_idx) {
                return;
            }
            let page = self
                .pages
                .entry(page_idx)
                .or_insert_with(|| Box::new([0u8; HIGH_PAGE_SIZE]));
            page[page_off..page_off + n].copy_from_slice(&bytes[..n]);
        } else {
            for (i, &byte) in bytes[..n].iter().enumerate() {
                let cur = offset + i as u64;
                let page_idx = cur / HIGH_PAGE_SIZE as u64;
                let off = (cur % HIGH_PAGE_SIZE as u64) as usize;
                if byte == 0 && !self.pages.contains_key(&page_idx) {
                    continue;
                }
                let page = self
                    .pages
                    .entry(page_idx)
                    .or_insert_with(|| Box::new([0u8; HIGH_PAGE_SIZE]));
                page[off] = byte;
            }
        }
    }

    fn name(&self, _offset: u64) -> Option<String> {
        Some("high_ram".into())
    }
}

/// Haswell-EP uncore + Wellsburg (C610) PCH chipset.
pub struct Grantley {
    pub iio_functions: BTreeMap<Bdf, UncoreFn>,
    pub uncore_functions: BTreeMap<(u8, u8), UncoreFn>,
    pub imc0: Imc0,
    pub dram: GrantleyDram,
    pub pcu1: Pcu1,
    pub mei: Mei,
    pub mei_mmio: MeiMmio,
    pub mei2: Option<Mei>,
    pub mei2_mmio: MeiMmio,
    pub hpet: Hpet,
    pub iobp: Iobp,
    pub reset_control: ResetControl,
    pub ich: IchSouthbridge,
    high_ram: HighRam,
    /// Active uncore bus number (reset default `0xff` on socket 0).
    pub uncore_bus: u8,
    /// Pre-populated direct RAM in MiB when running without firmware raminit.
    direct_ram_mb: Option<u32>,
}

impl Deref for Grantley {
    type Target = IchSouthbridge;
    fn deref(&self) -> &Self::Target {
        &self.ich
    }
}

impl DerefMut for Grantley {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.ich
    }
}

impl Grantley {
    pub fn new(
        flash: Vec<u8>,
        lpc: Identity,
        mei: Identity,
        pch_functions: impl IntoIterator<Item = (Bdf, Identity)>,
        iio_functions: impl IntoIterator<Item = (Bdf, Identity)>,
        uncore_functions: impl IntoIterator<Item = ((u8, u8), Identity)>,
        clock: Clock,
    ) -> Self {
        let mut iio_map: BTreeMap<Bdf, UncoreFn> = iio_functions
            .into_iter()
            .map(|(bdf, id)| (bdf, UncoreFn::new(id)))
            .collect();
        let mut uncore_map: BTreeMap<(u8, u8), UncoreFn> = uncore_functions
            .into_iter()
            .map(|(df, id)| (df, UncoreFn::new(id)))
            .collect();

        // Reset defaults: uncore bus = 0x01 (CPUBUSNO valid), node ID = 0, MMCFG disabled.
        let reset_busno = 0x8000_0000 | (u32::from(DEFAULT_UNCORE_BUS) << 8);
        if let Some(ubox6) = uncore_map.get_mut(&(UBOX_DEV, UBOX_MISC_FN)) {
            // BIST_RESULTS (16.6:0xb4): 1 = core passed BIST (all 6 cores healthy).
            ubox6.write_u32(0xb4, 0x0000_003f);
        }
        if let Some(ubox) = uncore_map.get_mut(&(UBOX_DEV, UBOX_BUSNO_FN)) {
            ubox.write_u32(CPUBUSNO_OFF, reset_busno);
            // BIOSNONSTICKYSCRATCHPAD0 (16.7:0x60): pCode LLC BIST complete (progress = 2).
            ubox.write_u32(0x60, 0x0000_0200);
        }
        if let Some(sad) = uncore_map.get_mut(&(SAD_DEV, SAD_FN)) {
            sad.write_u32(SAD_CONTROL_OFF, 0);
        }
        // Xeon E5-2620 v3 (Haswell-EP LCC, 6C, 1 HA, DDR4-1866) SKU fuses (E5 v3 vol. 2 §5.4).
        if let Some(pcu3) = uncore_map.get_mut(&(PCU_DEV, PCU_CAP_FN)) {
            pcu3.write_u32(0x84, 0x0000_0010); // CAPID0: EP segment (bit 4), LCC chop (bits 3:2 = 0)
            pcu3.write_u32(0x88, 0x1000_0000); // CAPID1: DMFC = 0b100 (DDR4-1866 max)
            pcu3.write_u32(0x8c, 0x0000_0000); // CAPID2: all PCIe/DMI/QPI links enabled
            pcu3.write_u32(0x90, 0x0000_0000); // CAPID3: all 4 memory channels enabled
            pcu3.write_u32(0x94, 0x0000_0000); // CAPID4
            pcu3.write_u32(0x98, 0x0000_003f); // CAPID5: 6 LLC/Cbo slices enabled (bits 17:0)
            pcu3.write_u32(0x9c, 0x0000_003f); // CAPID6: 6 LLC slices/cores, single HA (bit 29 = 0)
            pcu3.write_u32(0xb0, 0x0000_0100); // SMT_CONTROL: THREAD_MASK = 1 (1 thread/core)
            pcu3.write_u32(0xb4, 0x0000_003f); // RESOLVED_CORES: 6 cores
        }
        let imc0_id = uncore_map
            .remove(&(IMC0_DEV, IMC0_MAIN_FN))
            .map(|f| Identity {
                vendor: f.header.vendor.get(),
                device: f.header.device.get(),
                revision: f.header.revision_class.get() as u8,
                class: f.header.revision_class.get() >> 8,
                header_type: f.header.header_type.get(),
            })
            .unwrap_or(Identity {
                vendor: 0x8086,
                device: 0x2fa8,
                revision: 0x02,
                class: 0x08_80_00,
                header_type: 0x80,
            });
        let take_id = |map: &mut BTreeMap<(u8, u8), UncoreFn>, key: (u8, u8), default_did: u16| {
            map.remove(&key)
                .map(|f| Identity {
                    vendor: f.header.vendor.get(),
                    device: f.header.device.get(),
                    revision: f.header.revision_class.get() as u8,
                    class: f.header.revision_class.get() >> 8,
                    header_type: f.header.header_type.get(),
                })
                .unwrap_or(Identity {
                    vendor: 0x8086,
                    device: default_did,
                    revision: 0x02,
                    class: 0x08_80_00,
                    header_type: 0x80,
                })
        };
        let imc0_test_id = take_id(&mut uncore_map, (IMC0_DEV, IMC0_TEST_FN), 0x2f71);
        let ch0_ctl_id = take_id(&mut uncore_map, (CH0_DEV, CH0_CTL_FN), 0x2fb0);
        let ch0_dp_id = take_id(&mut uncore_map, (CH0_DEV, CH0_DP_FN), 0x2fb2);
        let ch0_ddrio_id = take_id(&mut uncore_map, (CH0_DEV, CH0_DDRIO_FN), 0x2fbc);
        let ch0_ddrio_ext_id = take_id(&mut uncore_map, (CH0_DEV, CH0_DDRIO_EXT_FN), 0x2fbd);
        let pcu1_id = uncore_map
            .remove(&(PCU_DEV, PCU_MB_FN))
            .map(|f| Identity {
                vendor: f.header.vendor.get(),
                device: f.header.device.get(),
                revision: f.header.revision_class.get() as u8,
                class: f.header.revision_class.get() >> 8,
                header_type: f.header.header_type.get(),
            })
            .unwrap_or(Identity {
                vendor: 0x8086,
                device: 0x2f99,
                revision: 0x02,
                class: 0x08_80_00,
                header_type: 0x80,
            });
        if let Some(map) = iio_map.get_mut(&IIO_MAP) {
            map.write_u32(TOLM_OFF, 0x0000_0000);
        }

        let mut ich = IchSouthbridge::new(
            flash,
            lpc,
            pch_functions,
            IchGeneration::Pch6,
            clock.clone(),
        );
        // Wellsburg sSATA at 00:11.4 shares the AHCI BAR layout.
        if let Some(ssata) = ich.functions.get_mut(&Bdf::new(0, 0x11, 4)) {
            ssata.header.set_io_bar(0, 8);
            ssata.header.set_io_bar(1, 4);
            ssata.header.set_io_bar(2, 8);
            ssata.header.set_io_bar(3, 4);
            ssata.header.set_io_bar(4, 16);
            ssata.header.set_mmio_bar(5, 2048);
            ssata.header.interrupt_pin.set(1);
        }

        let mut mei_dev = Mei::new(mei);
        // Wellsburg SPS/ME10 firmware status defaults (let firmware observe normal SPS).
        mei_dev.hfs.set(0x0000_0245);

        let mei2_dev = ich.functions.remove(&MEI2).map(|f| {
            let mut m = Mei::new(Identity {
                vendor: f.header.vendor.get(),
                device: f.header.device.get(),
                revision: f.header.revision_class.get() as u8,
                class: f.header.revision_class.get() >> 8,
                header_type: f.header.header_type.get(),
            });
            m.hfs.set(0x0000_0245);
            m
        });

        Self {
            iio_functions: iio_map,
            uncore_functions: uncore_map,
            imc0: Imc0::new(imc0_id),
            dram: GrantleyDram::new(
                imc0_test_id,
                ch0_ctl_id,
                ch0_dp_id,
                ch0_ddrio_id,
                ch0_ddrio_ext_id,
            ),
            pcu1: Pcu1::new(pcu1_id),
            mei: mei_dev,
            mei_mmio: MeiMmio::new(),
            mei2: mei2_dev,
            mei2_mmio: MeiMmio::new(),
            hpet: Hpet::new(clock),
            iobp: Iobp::default(),
            reset_control: ResetControl::default(),
            ich,
            high_ram: HighRam::default(),
            uncore_bus: DEFAULT_UNCORE_BUS,
            direct_ram_mb: None,
        }
    }

    pub fn attach_spd(&mut self, addr: u8, bytes: Vec<u8>) {
        self.imc0.attach_spd(addr, bytes);
    }

    pub fn enable_direct_ram(&mut self, ram_mb: u32) {
        self.direct_ram_mb = Some(ram_mb);
        self.ich.ram.grow((ram_mb as usize) << 20);
    }

    fn mmcfg_window(&mut self) -> Option<(u64, u64)> {
        let sad = self.uncore_functions.get_mut(&(SAD_DEV, SAD_FN))?;
        let rule = sad.read_u32(MMCFG_RULE_OFF);
        if rule & 1 == 0 {
            return None;
        }
        let size = match (rule >> 1) & 3 {
            0 => 256 << 20,
            1 => 128 << 20,
            2 => 64 << 20,
            _ => return None,
        };
        let base = u64::from(rule & 0xfc00_0000);
        Some((base, size))
    }

    fn sync_uncore_bus(&mut self) {
        if let Some(ubox) = self.uncore_functions.get_mut(&(UBOX_DEV, UBOX_BUSNO_FN)) {
            let busno = ubox.read_u32(CPUBUSNO_OFF);
            if busno & 0x8000_0000 != 0 {
                let bus = (busno >> 8) as u8;
                if bus != 0 && bus != self.uncore_bus {
                    self.uncore_bus = bus;
                }
            }
        }
    }

    fn config(&mut self, bdf: Bdf, register: u64) -> Hit<'_> {
        self.sync_uncore_bus();
        let label = format!("pci {bdf}");
        if bdf == MEI {
            return if register < 0x100 {
                Hit::new(&mut self.mei, register, label)
            } else {
                Hit::new(
                    &mut self.ich.absent,
                    register,
                    format!("{label} (extended)"),
                )
            };
        }
        if bdf == MEI2
            && let Some(mei2) = &mut self.mei2
        {
            return if register < 0x100 {
                Hit::new(mei2, register, label)
            } else {
                Hit::new(
                    &mut self.ich.absent,
                    register,
                    format!("{label} (extended)"),
                )
            };
        }
        if bdf.bus == self.uncore_bus && (bdf.device, bdf.function) == (IMC0_DEV, IMC0_MAIN_FN) {
            return if register < 0x1000 {
                Hit::new(&mut self.imc0, register, format!("uncore {bdf}"))
            } else {
                Hit::new(&mut self.ich.absent, register, format!("uncore {bdf} (hi)"))
            };
        }
        if bdf.bus == self.uncore_bus && (bdf.device, bdf.function) == (IMC0_DEV, IMC0_TEST_FN) {
            return if register < 0x1000 {
                Hit::new(
                    &mut self.dram,
                    TEST_BASE + register,
                    format!("uncore {bdf}"),
                )
            } else {
                Hit::new(&mut self.ich.absent, register, format!("uncore {bdf} (hi)"))
            };
        }
        if bdf.bus == self.uncore_bus && (bdf.device, bdf.function) == (CH0_DEV, CH0_CTL_FN) {
            return if register < 0x1000 {
                Hit::new(&mut self.dram, CTL_BASE + register, format!("uncore {bdf}"))
            } else {
                Hit::new(&mut self.ich.absent, register, format!("uncore {bdf} (hi)"))
            };
        }
        if bdf.bus == self.uncore_bus && (bdf.device, bdf.function) == (CH0_DEV, CH0_DP_FN) {
            return if register < 0x1000 {
                Hit::new(&mut self.dram, DP_BASE + register, format!("uncore {bdf}"))
            } else {
                Hit::new(&mut self.ich.absent, register, format!("uncore {bdf} (hi)"))
            };
        }
        if bdf.bus == self.uncore_bus && (bdf.device, bdf.function) == (CH0_DEV, CH0_DDRIO_FN) {
            return if register < 0x1000 {
                Hit::new(
                    &mut self.dram,
                    DDRIO_BASE + register,
                    format!("uncore {bdf}"),
                )
            } else {
                Hit::new(&mut self.ich.absent, register, format!("uncore {bdf} (hi)"))
            };
        }
        if bdf.bus == self.uncore_bus && (bdf.device, bdf.function) == (CH0_DEV, CH0_DDRIO_EXT_FN) {
            return if register < 0x1000 {
                Hit::new(
                    &mut self.dram,
                    DDRIO_EXT_BASE + register,
                    format!("uncore {bdf}"),
                )
            } else {
                Hit::new(&mut self.ich.absent, register, format!("uncore {bdf} (hi)"))
            };
        }
        if bdf.bus == self.uncore_bus && (bdf.device, bdf.function) == (PCU_DEV, PCU_MB_FN) {
            return if register < 0x1000 {
                Hit::new(&mut self.pcu1, register, format!("uncore {bdf}"))
            } else {
                Hit::new(&mut self.ich.absent, register, format!("uncore {bdf} (hi)"))
            };
        }
        if bdf.bus == self.uncore_bus
            && let Some(func) = self.uncore_functions.get_mut(&(bdf.device, bdf.function))
        {
            return if register < 0x1000 {
                Hit::new(func, register, format!("uncore {bdf}"))
            } else {
                Hit::new(&mut self.ich.absent, register, format!("uncore {bdf} (hi)"))
            };
        }
        if let Some(func) = self.iio_functions.get_mut(&bdf) {
            return if register < 0x1000 {
                Hit::new(func, register, format!("iio {bdf}"))
            } else {
                Hit::new(&mut self.ich.absent, register, format!("iio {bdf} (hi)"))
            };
        }
        if register >= 0x100 {
            return Hit::new(
                &mut self.ich.absent,
                register,
                format!("{label} (extended)"),
            );
        }
        self.ich.config_southbridge(bdf, register)
    }

    fn mei_mmio_base(mei: &Mei) -> Option<u64> {
        if mei.header.command.get() & 2 == 0 {
            return None;
        }
        let low = u64::from(mei.header.bar[0].get() & !0xf);
        let high = u64::from(mei.header.bar[1].get());
        let base = high << 32 | low;
        (base != 0).then_some(base)
    }

    fn ram_offset(&mut self, addr: u64, _access: Access) -> Option<u64> {
        let ram_bytes = if let Some(mb) = self.direct_ram_mb {
            u64::from(mb) << 20
        } else {
            let map = self.iio_functions.get_mut(&IIO_MAP)?;
            let tolm = map.read_u32(TOLM_OFF);
            if tolm == 0 {
                return None;
            }
            // IIO TOLM bits 31:26 encode the inclusive 64 MiB top-of-low-memory granule.
            let tolm_end = (u64::from(tolm >> 26) + 1) << 26;
            if addr >= tolm_end && addr < GIB4 {
                return None;
            }
            let _ = (TSEG_BASE_OFF, TSEG_LIMIT_OFF);
            let low_top = tolm_end.min(3 << 30);
            if addr >= GIB4 {
                return None;
            }
            self.ich.ram.grow(low_top as usize);
            low_top
        };
        (addr < ram_bytes).then_some(addr)
    }

    fn high_ram_offset(&mut self, addr: u64) -> Option<u64> {
        if self.direct_ram_mb.is_some() || addr < GIB4 {
            return None;
        }
        let map = self.iio_functions.get_mut(&IIO_MAP)?;
        let tohm_lo = map.read_u32(TOHM_OFF);
        let tohm_hi = map.read_u32(TOHM_OFF + 4);
        let tohm_raw = (u64::from(tohm_hi) << 32) | u64::from(tohm_lo);
        if tohm_raw == 0 {
            return None;
        }
        // IIO TOHM (5.0:0xd4/0xd8) bits 63:26 encode the last 64 MiB block of high DRAM.
        let tohm_end = ((tohm_raw >> 26) + 1) << 26;
        (addr < tohm_end).then_some(addr - GIB4)
    }
}

impl Chipset for Grantley {
    fn peek(&mut self, addr: u64, access: Access, buf: &mut [u8]) -> usize {
        if let Some(offset) = self.ram_offset(addr, access)
            && let Some(bytes) = self.ich.ram.bytes()
            && (offset as usize) < bytes.len()
        {
            let source = &bytes[offset as usize..];
            let len = source.len().min(buf.len());
            buf[..len].copy_from_slice(&source[..len]);
            return len;
        }
        if let Some(offset) = self.high_ram_offset(addr) {
            return self.high_ram.peek(offset, buf);
        }
        if let Some(offset) = self.ich.flash_offset(addr) {
            return self.ich.flash.peek_bios(offset, buf);
        }
        0
    }

    fn tick(&mut self) {
        self.ich.tick_with_hpet(self.hpet.legacy_irq0());
    }

    fn interrupt_pending(&mut self) -> bool {
        self.ich.interrupt_pending()
    }

    fn take_smi(&mut self) -> bool {
        self.ich.take_smi()
    }

    fn take_reset(&mut self) -> Option<ResetKind> {
        if let Some(kind) = self.reset_control.take_reset() {
            return Some(kind);
        }
        self.ich.take_reset()
    }

    fn take_trace_events(&mut self) -> Vec<String> {
        let mut events = self.imc0.take_trace_events();
        events.extend(self.dram.take_trace_events());
        events.extend(self.pcu1.take_trace_events());
        events
    }

    fn warm_reset(&mut self) {
        // Preserve sticky BIOSSCRATCHPAD0..7 (16.7:0x40..=0x5c) and SKU fuses / BIST results.
        let sticky_ubox: [u32; 8] = std::array::from_fn(|i| {
            self.uncore_functions
                .get_mut(&(UBOX_DEV, UBOX_BUSNO_FN))
                .map(|u| u.read_u32(0x40 + (i as u64) * 4))
                .unwrap_or(0)
        });
        let pcu3_fuses: Vec<(u64, u32)> = [0x84, 0x88, 0x8c, 0x90, 0x94, 0x98, 0x9c, 0xb0, 0xb4]
            .into_iter()
            .filter_map(|off| {
                let v = self
                    .uncore_functions
                    .get_mut(&(PCU_DEV, PCU_CAP_FN))?
                    .read_u32(off);
                Some((off, v))
            })
            .collect();
        let bist_results = self
            .uncore_functions
            .get_mut(&(UBOX_DEV, UBOX_MISC_FN))
            .map(|u| u.read_u32(0xb4))
            .unwrap_or(0x3f);

        for func in self.iio_functions.values_mut() {
            func.reset();
        }
        for func in self.uncore_functions.values_mut() {
            func.reset();
        }

        // Restore warm-reset-persistent state and pCode reset defaults.
        self.uncore_bus = DEFAULT_UNCORE_BUS;
        let reset_busno = 0x8000_0000 | (u32::from(DEFAULT_UNCORE_BUS) << 8);
        if let Some(ubox6) = self.uncore_functions.get_mut(&(UBOX_DEV, UBOX_MISC_FN)) {
            ubox6.write_u32(0xb4, bist_results);
        }
        if let Some(ubox) = self.uncore_functions.get_mut(&(UBOX_DEV, UBOX_BUSNO_FN)) {
            for (i, val) in sticky_ubox.into_iter().enumerate() {
                ubox.write_u32(0x40 + (i as u64) * 4, val);
            }
            ubox.write_u32(CPUBUSNO_OFF, reset_busno);
            ubox.write_u32(0x60, 0x0000_0200);
        }
        if let Some(pcu3) = self.uncore_functions.get_mut(&(PCU_DEV, PCU_CAP_FN)) {
            for (off, val) in pcu3_fuses {
                pcu3.write_u32(off, val);
            }
        }

        self.imc0.reset();
        self.dram.reset();
        self.pcu1.warm_reset();
        self.mei.reset();
        self.mei_mmio.reset();
        if let Some(mei2) = &mut self.mei2 {
            mei2.reset();
            mei2.hfs.set(0x0000_0245);
        }
        self.mei2_mmio.reset();
        self.hpet.reset();
        self.iobp.reset();
        self.reset_control.reset();
        self.ich.warm_reset();
    }

    fn msr_read(&mut self, index: u32) -> Option<u64> {
        if index == 0x300 {
            let ubox = self.uncore_functions.get_mut(&(UBOX_DEV, UBOX_BUSNO_FN))?;
            return Some(u64::from(ubox.read_u32(CPUBUSNO_OFF)));
        }
        None
    }

    fn eoi(&mut self, vector: u8) {
        self.ich.ioapic.eoi(vector);
    }

    fn acknowledge_interrupt(&mut self) -> u8 {
        self.ich.acknowledge_interrupt()
    }

    fn memory(&mut self, addr: u64, access: Access) -> Option<Hit<'_>> {
        if let Some(offset) = self.ram_offset(addr, access) {
            return Some(Hit::new(&mut self.ich.ram, offset, "ram").quiet());
        }
        if let Some(offset) = self.high_ram_offset(addr) {
            return Some(Hit::new(&mut self.high_ram, offset, "high_ram").quiet());
        }
        if let Some((base, size)) = self.mmcfg_window()
            && let Some(offset) = within(addr, base, size)
        {
            let bdf = Bdf::new(
                (offset >> 20) as u8,
                (offset >> 15 & 0x1f) as u8,
                (offset >> 12 & 7) as u8,
            );
            return Some(self.config(bdf, offset & 0xfff));
        }
        if let Some(base) = Self::mei_mmio_base(&self.mei)
            && let Some(offset) = within(addr, base, 16)
        {
            return Some(Hit::new(&mut self.mei_mmio, offset, "mei mmio"));
        }
        if let Some(mei2) = &self.mei2
            && let Some(base) = Self::mei_mmio_base(mei2)
            && let Some(offset) = within(addr, base, 16)
        {
            return Some(Hit::new(&mut self.mei2_mmio, offset, "mei2 mmio"));
        }
        let hptc = self.ich.rcba.read(0x3404, Width::B1);
        if hptc & 0x80 != 0
            && let Some(offset) = within(addr, Hpet::BASE + ((hptc & 3) << 12), Hpet::LEN)
        {
            return Some(Hit::new(&mut self.hpet, offset, "hpet"));
        }
        let rcba = self.ich.lpc.rcba.get();
        if rcba & 1 != 0
            && let Some(offset) = within(
                addr,
                u64::from(rcba & 0xffff_c000) + Iobp::RCBA_OFFSET,
                Iobp::LEN,
            )
        {
            return Some(Hit::new(&mut self.iobp, offset, "iobp"));
        }
        self.ich.decode_mmio(addr)
    }

    fn port(&mut self, port: u16, width: Width) -> Option<Hit<'_>> {
        if port == ConfigAddress::PORT && width == Width::B4 {
            return Some(Hit::new(&mut self.ich.config_address, 0, "pci address").quiet());
        }
        if (ConfigAddress::DATA..ConfigAddress::DATA + 4).contains(&port) {
            let (bdf, register) = self.ich.config_address.target(port)?;
            return Some(self.config(bdf, register));
        }
        if port == RESET_CONTROL && width == Width::B1 {
            return Some(Hit::new(&mut self.reset_control, 0, "rst_cnt"));
        }
        self.ich.decode_port(port)
    }
}
