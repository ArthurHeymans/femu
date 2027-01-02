use femu_arm::{Machine, Soc};
use femu_aspeed::{Ast2500, snapshot, vic::IRQ_LPC};
use femu_bus::{Clock, Device, Width};
use femu_core::{KcsChannel, Trace};

#[test]
fn ast2500_snapshot_preserves_a_pending_kcs2_command() {
    let machine = || {
        let clock = Clock::new();
        let mut soc = Ast2500::s8030(
            Vec::new(),
            None,
            clock.clone(),
            Box::new(std::io::sink()),
            None,
            None,
        );
        let kcs2 = KcsChannel::new(soc.kcs_irq_line(2));
        soc.lpc.attach_kcs2(kcs2.bmc_side());
        (Machine::new(soc, clock, Trace::discard()), kcs2)
    };
    let (mut original, kcs2) = machine();
    original.soc.lpc.write(0x08, Width::B4, 1 << 2); // HICR2: KCS2 IBF interrupt
    original.soc.vic.write(0xa0, Width::B4, 1 << IRQ_LPC);
    kcs2.host_side_spaced(4).write(4, Width::B1, 0x61); // KCS WR_START
    assert!(original.soc.irq_pending());

    let path = std::env::temp_dir().join(format!("femu-ast2500-kcs2-{}.snap", std::process::id()));
    snapshot::save(&original, &path).unwrap();
    drop(original);

    let (mut restored, _) = machine();
    let result = snapshot::load(&mut restored, &path);
    std::fs::remove_file(&path).unwrap();
    result.unwrap();

    assert!(restored.soc.irq_pending(), "lost pending KCS2 interrupt");
    assert_eq!(restored.soc.lpc.read(0x28, Width::B4), 0x61); // IDR2
    assert!(!restored.soc.irq_pending());
}
