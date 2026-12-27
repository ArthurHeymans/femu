//! What `#[derive(Device)]` promises about accesses to a register block.

use femu_bus::{Device, Latch, Reg, Width};
use tock_registers::register_bitfields;

register_bitfields![u16,
    CONTROL [
        ENABLE OFFSET(0) NUMBITS(1) [],
        MODE OFFSET(4) NUMBITS(3) []
    ]
];

#[derive(Device, Default)]
#[device(fill = 0xff, reset = Self::after_reset)]
struct Timer {
    #[reg(0x00, reset = 0x1234_5678)]
    id: Reg<u32>,
    #[reg(0x04, mask = 0x0071, write = Self::control_written)]
    control: Reg<u16, CONTROL::Register>,
    #[reg(0x06, w1c = 0x00ff)]
    status: Reg<u16>,
    #[reg(0x08, ro, read = Self::read_count, name = Self::count_name)]
    count: Reg<u32>,
    #[reg(0x10, reset = 0x11)]
    compare: [Reg<u8>; 4],
    /// Bit 0 of `lock` freezes `guarded` and the lock itself until reset.
    #[reg(0x18, lock = self.lock.get() & 1 != 0)]
    guarded: Reg<u8>,
    #[reg(0x19, lock = self.lock.get() & 1 != 0)]
    lock: Reg<u8>,
    #[block(0x20, len = 0x10)]
    scratch: Latch<0x10>,

    // Not registers.
    reads: u32,
    last_control: Option<(u16, u16)>,
    resets: u32,
}

impl Timer {
    fn new() -> Self {
        let mut timer = Self::default();
        timer.reset();
        timer
    }

    fn read_count(&mut self) -> u32 {
        self.reads += 1;
        0xc0de_0000 | self.reads
    }

    fn count_name(&self) -> String {
        format!("count[{}]", self.reads)
    }

    fn control_written(&mut self, old: u16) {
        self.last_control = Some((old, self.control.get()));
    }

    fn after_reset(&mut self) {
        self.resets += 1;
    }
}

#[test]
fn reset_values_and_the_reset_hook() {
    let mut timer = Timer::new();
    assert_eq!(timer.id.get(), 0x1234_5678);
    assert_eq!(timer.read(0x10, Width::B4), 0x1111_1111);
    timer.write(0x12, Width::B1, 0x99);
    timer.write(0x20, Width::B2, 0xbeef);
    timer.reset();
    assert_eq!(timer.read(0x10, Width::B4), 0x1111_1111);
    assert_eq!(timer.read(0x20, Width::B2), 0);
    assert_eq!(timer.resets, 2);
}

#[test]
fn an_access_may_cover_part_of_a_register_or_several() {
    let mut timer = Timer::new();
    // One byte out of the middle of a register.
    assert_eq!(timer.read(0x02, Width::B1), 0x34);
    timer.write(0x01, Width::B2, 0xaabb);
    assert_eq!(timer.id.get(), 0x12aa_bb78);
    // Control and status in one access.
    timer.status.set(0x0f0f);
    timer.write(0x04, Width::B4, 0x0a01_0031);
    assert_eq!(timer.control.get(), 0x0031);
    assert_eq!(timer.status.get(), 0x0a0e);
    assert_eq!(timer.read(0x04, Width::B4), 0x0a0e_0031);
    // Bytes nothing claims read as the fill value and ignore writes.
    assert_eq!(timer.read(0x0c, Width::B4), 0xffff_ffff);
    // Half a register, a hole and half an array in one access.
    assert_eq!(timer.read(0x0a, Width::B8), 0x1111_ffff_ffff_c0de);
    timer.write(0x0c, Width::B4, 0);
}

#[test]
fn write_policies() {
    let mut timer = Timer::new();
    // Only the masked bits of control are writable.
    timer.write(0x04, Width::B2, 0xffff);
    assert_eq!(timer.control.get(), 0x0071);
    assert!(timer.control.is_set(CONTROL::ENABLE));
    assert_eq!(timer.control.read(CONTROL::MODE), 7);
    // Status: the low byte clears on a one, the high byte is plain storage.
    timer.status.set(0x00f0);
    timer.write(0x06, Width::B2, 0xab30);
    assert_eq!(timer.status.get(), 0xabc0);
    // Writing only the high byte leaves the write-one-to-clear bits alone.
    timer.write(0x07, Width::B1, 0x00);
    assert_eq!(timer.status.get(), 0x00c0);
    // A read-only register ignores writes.
    timer.write(0x08, Width::B4, 0xffff_ffff);
    assert_eq!(timer.count.get(), 0);
}

#[test]
fn hooks_run_once_per_access() {
    let mut timer = Timer::new();
    timer.write(0x04, Width::B2, 0x0011);
    // A one-byte write still reports the whole register, before and after.
    timer.write(0x04, Width::B1, 0x20);
    assert_eq!(timer.last_control, Some((0x0011, 0x0020)));
    // The read hook supplies the value, also for a partial read.
    assert_eq!(timer.read(0x08, Width::B4), 0xc0de_0001);
    assert_eq!(timer.read(0x0a, Width::B2), 0xc0de);
    assert_eq!(timer.reads, 2);
    // An access that misses the register does not run its hooks.
    timer.read(0x00, Width::B4);
    timer.write(0x06, Width::B2, 0);
    assert_eq!(timer.reads, 2);
    assert_eq!(timer.last_control, Some((0x0011, 0x0020)));
}

#[test]
fn arrays_and_nested_blocks() {
    let mut timer = Timer::new();
    timer.write(0x11, Width::B2, 0xa2a1);
    let compare: Vec<u8> = timer.compare.iter().map(|r| r.get()).collect();
    assert_eq!(compare, [0x11, 0xa1, 0xa2, 0x11]);
    // The nested block sees offsets relative to itself.
    timer.write(0x2e, Width::B2, 0xbeef);
    assert_eq!(timer.scratch.read(0xe, Width::B2), 0xbeef);
    // An access across the edge of the block reaches both sides.
    timer.write(0x1e, Width::B4, 0x4433_2211);
    assert_eq!(timer.scratch.read(0, Width::B2), 0x4433);
    assert_eq!(timer.read(0x1e, Width::B4), 0x4433_ffff);
}

#[test]
fn register_names() {
    let mut timer = Timer::new();
    assert_eq!(timer.name(0x00).as_deref(), Some("id"));
    assert_eq!(timer.name(0x07).as_deref(), Some("status"));
    timer.read(0x08, Width::B4);
    assert_eq!(timer.name(0x08).as_deref(), Some("count[1]"));
    assert_eq!(timer.name(0x12).as_deref(), Some("compare[2]"));
    // The nested latch names nothing, so neither does the block.
    assert_eq!(timer.name(0x24), None);
    assert_eq!(timer.name(0x0c), None);
}

#[test]
fn a_lock_freezes_registers_until_reset() {
    let mut timer = Timer::new();
    timer.write(0x18, Width::B1, 0x55);
    timer.write(0x19, Width::B1, 0x01);
    // Neither the guarded register nor the lock bit can be changed now.
    timer.write(0x18, Width::B2, 0x00aa);
    assert_eq!(timer.read(0x18, Width::B2), 0x0155);
    timer.reset();
    timer.write(0x18, Width::B1, 0xaa);
    assert_eq!(timer.guarded.get(), 0xaa);
}

#[derive(Device, Default)]
struct Lane {
    #[reg(0x04)]
    delay: Reg<u16>,
    #[rest]
    rest: Latch<0x10>,
}

#[derive(Device, Default)]
struct Phy {
    #[reg(0x02, ro, reset = 0x77)]
    revision: Reg<u8>,
    #[block(0x20, len = 0x10)]
    lanes: [Lane; 3],
    #[rest]
    rest: Latch<0x100>,
}

#[test]
fn rest_stores_what_no_register_claims() {
    let mut phy = Phy::default();
    phy.reset();
    // The access covers the read-only register and three plain bytes.
    phy.write(0x00, Width::B4, 0x4433_2211);
    assert_eq!(phy.read(0x00, Width::B4), 0x4477_2211);
    assert_eq!(phy.name(0x02).as_deref(), Some("revision"));
    assert_eq!(phy.name(0x00), None);
    assert!(!phy.storage_only(0x02));
    assert!(phy.storage_only(0x00));
    phy.reset();
    assert_eq!(phy.read(0x00, Width::B4), 0x0077_0000);
}

#[test]
fn arrays_of_blocks_are_laid_out_back_to_back() {
    let mut phy = Phy::default();
    phy.write(0x44, Width::B4, 0xbbbb_aaaa);
    assert_eq!(phy.lanes[2].delay.get(), 0xaaaa);
    assert_eq!(phy.read(0x44, Width::B4), 0xbbbb_aaaa);
    assert_eq!(phy.lanes[0].delay.get(), 0);
    assert_eq!(phy.name(0x44).as_deref(), Some("lanes[2].delay"));
    assert!(!phy.storage_only(0x44));
    assert!(phy.storage_only(0x46));
}
