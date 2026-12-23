//! Intel Grantley: a Haswell-EP processor (Xeon E5 v3) with a C610 PCH
//! (Wellsburg).

mod dram;
mod iio;
mod imc;
mod uncore;

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::ops::{Deref, DerefMut};
use std::rc::Rc;

use femu_bus::{Clock, Device, Hit, Ram, Width};
use femu_pc::hpet::Hpet;
use femu_pc::{Access, Chipset, ResetKind};
use femu_pci::{Bdf, ConfigAddress, Identity};
use femu_smbus::Ee1004;
use tock_registers::register_bitfields;

use crate::bd82x6x::{Heci, MEI, MeFirmware};
use crate::ich::{GIB4, IchGeneration, IchSouthbridge, IchSpi, within};
use crate::iobp::Iobp;
use crate::sandybridge::ResetControl;
use crate::wellsburg::{self, MEI2};
use imc::ddr4_capacity;
use uncore::{PciFunction, Uncore};

register_bitfields![u64,
    SMRR_PHYSMASK [
        VALID OFFSET(11) NUMBITS(1) [],
        MASK OFFSET(12) NUMBITS(20) []
    ]
];

const RESET_CONTROL: u16 = 0xcf9;
const MSR_SMRR_PHYSBASE: u32 = 0x1f2;
const MSR_SMRR_PHYSMASK: u32 = 0x1f3;
const MSR_CPUBUSNO: u32 = 0x300;

/// Cores of the E5-2620 v3, whose fuses the uncore reports.
pub const CORES: usize = 6;

/// The range that IA32_SMRR hides from everything but SMM. It lies below
/// 4 GiB (SDM vol. 3 §12.11.8). IIO's TSEG only stops DMA (E5 v3 vol. 2
/// §6.6.21).
#[derive(Default)]
struct Smrr {
    base: u64,
    mask: u64,
}

impl Smrr {
    fn hides(&self, addr: u64, access: Access) -> bool {
        let mask = self.mask & SMRR_PHYSMASK::MASK::SET.value;
        !access.smm
            && addr < GIB4
            && SMRR_PHYSMASK::VALID.is_set(self.mask)
            && addr & mask == self.base & mask
    }
}

/// The installed DDR4 modules, by the SMBus segment and address of their SPD.
#[derive(Default)]
pub struct Memory {
    /// Channels 0 and 1, then channels 2 and 3.
    segments: [BTreeMap<u8, Vec<u8>>; 2],
    bytes: u64,
}

impl Memory {
    /// Fills the sockets in order: a socket is a segment and an SPD address.
    /// `modules` name only the address, so a second one with the same address
    /// goes to the next segment that has it.
    pub fn new(
        sockets: &[(usize, u8)],
        modules: impl IntoIterator<Item = (u8, Vec<u8>)>,
    ) -> Result<Self, String> {
        let mut memory = Self::default();
        for (address, spd) in modules {
            let capacity = ddr4_capacity(&spd)
                .ok_or_else(|| format!("SPD {address:#x}: expected a DDR4 module"))?;
            let free = sockets.iter().find(|&&(segment, socket)| {
                socket == address && !memory.segments[segment].contains_key(&address)
            });
            let &(segment, _) =
                free.ok_or_else(|| format!("SPD {address:#x}: no free memory socket"))?;
            memory.segments[segment].insert(address, spd);
            memory.bytes += capacity;
        }
        Ok(memory)
    }
}

pub struct Grantley {
    uncore: Uncore,
    address_map: PciFunction<iio::AddressMap>,
    iio: BTreeMap<Bdf, PciFunction>,
    hpet: Hpet,
    iobp: Iobp,
    reset_control: ResetControl,
    smrr: Smrr,
    /// Bytes on the installed modules.
    dram_bytes: u64,
    /// Decoded events of devices the board added.
    pub board_events: Rc<RefCell<Vec<String>>>,
    pub ich: IchSouthbridge,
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
    /// `root_ports` are the PCH root ports the board uses, from
    /// [`wellsburg::root_port`].
    ///
    /// # Panics
    ///
    /// Unless `cores` is between 1 and [`CORES`].
    pub fn new(
        flash: Vec<u8>,
        memory: Memory,
        root_ports: impl IntoIterator<Item = (Bdf, Identity)>,
        cores: usize,
        clock: Clock,
    ) -> Self {
        assert!((1..=CORES).contains(&cores), "{cores} cores");
        let mut uncore = Uncore::new((1 << cores) - 1);
        for (engine, modules) in uncore.imc.smbus.iter_mut().zip(memory.segments) {
            Ee1004::attach_all(&mut engine.bus, modules);
        }
        let mut ich = IchSouthbridge::new(
            flash,
            wellsburg::LPC_ID,
            wellsburg::STUBS.into_iter().chain(root_ports),
            IchGeneration::Pch6,
            clock.clone(),
        );
        for (bdf, label, id) in [
            (MEI, "mei mmio", wellsburg::MEI_ID),
            (MEI2, "mei2 mmio", wellsburg::MEI2_ID),
        ] {
            let heci = Heci::new(label, id, MeFirmware::Sps);
            ich.attach_pci_endpoint(bdf, Box::new(heci));
        }
        Self {
            uncore,
            address_map: PciFunction::new(iio::ADDRESS_MAP_ID),
            iio: iio::FUNCTIONS
                .map(|(bdf, id)| (bdf, PciFunction::new(id)))
                .into(),
            hpet: Hpet::intel_pch(clock),
            iobp: Iobp::default(),
            reset_control: ResetControl::default(),
            smrr: Smrr::default(),
            dram_bytes: memory.bytes,
            board_events: Rc::default(),
            ich,
        }
    }

    fn config(&mut self, bdf: Bdf, register: u64) -> Hit<'_> {
        if self.uncore.select(bdf) {
            return Hit::new(&mut self.uncore, register, format!("uncore {bdf}"));
        }
        if bdf == iio::ADDRESS_MAP {
            return Hit::new(&mut self.address_map, register, format!("iio {bdf}"));
        }
        if let Some(function) = self.iio.get_mut(&bdf) {
            return Hit::new(function, register, format!("iio {bdf}"));
        }
        let label = format!("pci {bdf}");
        if register >= 0x100 {
            let label = format!("{label} (extended)");
            return Hit::new(&mut self.ich.absent, register, label);
        }
        self.ich.config_southbridge(bdf, register)
    }

    fn ram_offset(&mut self, addr: u64, access: Access) -> Option<u64> {
        let tolm = self.address_map.low_top()?;
        let low_top = tolm.min(self.dram_bytes);
        // What does not fit below TOLM continues at 4 GiB.
        let remapped = self.dram_bytes - low_top;
        let high_top = self.address_map.high_top().min(GIB4 + remapped);
        let populated = addr < low_top || (GIB4..high_top).contains(&addr);
        if !populated
            || self.smrr.hides(addr, access)
            || !self.uncore.routes_to_memory(addr, access.write)
        {
            return None;
        }
        // Size the backing store once for the whole map, which device DMA
        // reaches directly.
        let end = if remapped > 0 { high_top } else { low_top };
        self.ich.ram.grow(end as usize);
        Some(addr)
    }

    /// Tells the devices that check it whether the processor is in SMM.
    fn set_in_smm(&mut self, in_smm: bool) {
        if let IchSpi::Pch(spi) = &self.ich.spi {
            spi.set_in_smm(in_smm);
        }
        self.uncore.imc.set_in_smm(in_smm);
    }
}

impl Chipset for Grantley {
    const TICK_REMAPS_DEVICES: bool = false;

    fn ram(&mut self) -> &mut Ram {
        &mut self.ich.ram
    }

    fn rom_revision(&self) -> u64 {
        self.ich.flash.revision()
    }
    fn peek(&mut self, addr: u64, access: Access, buf: &mut [u8]) -> usize {
        if let Some(offset) = self.ram_offset(addr, access) {
            let source = &self.ich.ram.bytes().expect("RAM has bytes")[offset as usize..];
            let len = source.len().min(buf.len());
            buf[..len].copy_from_slice(&source[..len]);
            return len;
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
        self.reset_control
            .take_reset()
            .or_else(|| self.ich.take_reset())
    }

    fn take_trace_events(&mut self) -> Vec<String> {
        let mut events = self.uncore.take_events();
        events.append(&mut self.board_events.borrow_mut());
        events
    }

    fn warm_reset(&mut self) {
        self.uncore.warm_reset();
        self.address_map.reset();
        self.iio.values_mut().for_each(Device::reset);
        self.hpet.reset();
        self.iobp.reset();
        self.reset_control.reset();
        self.smrr = Smrr::default();
        self.ich.warm_reset();
    }

    fn msr_read(&mut self, index: u32) -> Option<u64> {
        (index == MSR_CPUBUSNO).then(|| self.uncore.cpubusno().into())
    }

    fn msr_written(&mut self, index: u32, value: u64) {
        match index {
            MSR_SMRR_PHYSBASE => self.smrr.base = value,
            MSR_SMRR_PHYSMASK => self.smrr.mask = value,
            _ => {}
        }
    }

    fn eoi(&mut self, vector: u8) {
        self.ich.ioapic.eoi(vector);
    }

    fn acknowledge_interrupt(&mut self) -> u8 {
        self.ich.acknowledge_interrupt()
    }

    fn memory(&mut self, addr: u64, access: Access) -> Option<Hit<'_>> {
        self.set_in_smm(access.smm);
        if let Some((bdf, register)) = self.uncore.decode_mmcfg(addr) {
            return Some(self.config(bdf, register));
        }
        if let Some(offset) = self.ich.hpet_offset(addr) {
            return Some(Hit::new(&mut self.hpet, offset, "hpet"));
        }
        let rcba = self.ich.lpc.rcba.get();
        let iobp = u64::from(rcba & 0xffff_c000) + Iobp::RCBA_OFFSET;
        if rcba & 1 != 0
            && let Some(offset) = within(addr, iobp, Iobp::LEN)
        {
            return Some(Hit::new(&mut self.iobp, offset, "iobp"));
        }
        if let Some(offset) = self.ram_offset(addr, access) {
            let iobp = (rcba & 1 != 0).then_some(iobp);
            let windows = [self.ich.hpet_base(), iobp];
            return Some(self.ich.ram_hit(addr, offset, windows));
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn smrr_hides_a_range_below_4g_from_everything_but_smm() {
        let smm = Access {
            smm: true,
            ..Access::default()
        };
        let mut smrr = Smrr {
            base: 0x7f00_0000,
            mask: 0xff00_0000,
        };
        assert!(!smrr.hides(0x7f00_0000, Access::default()));
        smrr.mask |= SMRR_PHYSMASK::VALID::SET.value;
        assert!(smrr.hides(0x7f00_0000, Access::default()));
        assert!(!smrr.hides(0x7f00_0000, smm));
        assert!(!smrr.hides(0x7e00_0000, Access::default()));
        // The same offset above 4 GiB is ordinary memory.
        assert!(!smrr.hides(0x4_7f00_0000, Access::default()));
    }
}
