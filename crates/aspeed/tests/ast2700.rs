use femu_aspeed::ast2700::{Ast2700, Config, Consoles, scu::Revision};
use femu_bus::{Clock, Width};

#[test]
fn emmc_software_reset_completes_without_a_card() {
    const SOFTWARE_RESET: u64 = 0x1209_012f;
    const RESET_DELAY_NS: u64 = 50_000;

    let clock = Clock::new();
    let mut config = Config::dcscm(Revision::A2);
    config.dram_size = 1 << 20;
    let mut soc = Ast2700::new(
        config,
        Vec::new(),
        clock.clone(),
        Consoles {
            main: Box::new(std::io::sink()),
            ssp: Box::new(std::io::sink()),
            tsp: Box::new(std::io::sink()),
        },
    );
    let reset = soc.device(SOFTWARE_RESET).unwrap();
    reset.device.write(reset.offset, Width::B1, 1);
    let deadline = soc.next_event_ns();

    let read_reset = |soc: &mut Ast2700| {
        let reset = soc.device(SOFTWARE_RESET).unwrap();
        reset.device.read(reset.offset, Width::B1)
    };
    clock.advance(RESET_DELAY_NS - 1);
    soc.tick();
    assert_eq!(read_reset(&mut soc), 1);

    clock.advance(1);
    soc.tick();
    assert_eq!((deadline, read_reset(&mut soc)), (Some(RESET_DELAY_NS), 0));
    assert_eq!(soc.next_event_ns(), None);
}
