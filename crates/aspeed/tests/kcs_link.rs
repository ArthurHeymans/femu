//! End-to-end test of a live host-BMC KCS transaction over [`KcsChannel`],
//! AST2500 [`Lpc`], and AST2500 [`Vic`] (`IRQ_LPC`).

use femu_aspeed::Ast2500;
use femu_aspeed::vic::IRQ_LPC;
use femu_bus::{Clock, Device, Width};
use femu_core::KcsChannel;

#[test]
fn host_kcs_write_raises_ast2500_vic_irq_and_bmc_reply_reaches_host() {
    let clock = Clock::new();
    let mut soc = Ast2500::mj11(
        vec![0xff; 64 * 1024],
        None,
        clock,
        Box::new(std::io::sink()),
        None,
        None,
    );
    let kcs = KcsChannel::new(soc.lpc_irq_line());
    soc.lpc.attach_kcs3(kcs.bmc_side());
    let mut host = kcs.host_side();

    // BMC enables KCS3 IBF interrupt in LPC HICR2 (bit 3) and VIC IRQ_LPC (level-triggered by default).
    soc.lpc.write(0x08, Width::B4, 1 << 3);
    soc.vic.write(0xa0, Width::B4, 1 << IRQ_LPC); // enable IRQ 8
    assert!(!soc.vic.irq_pending());

    // Host writes KCS WR_START (0x61) to command port (offset 1 = 0xca3).
    host.write(1, Width::B1, 0x61);
    assert!(
        soc.vic.irq_pending(),
        "host KCS cmd must assert VIC IRQ_LPC"
    );
    assert_eq!(
        soc.lpc.read(0x44, Width::B4) as u8 & 0x0a,
        0x0a,
        "IBF + C/D set"
    );

    // BMC reads IDR3 (+0x2c): receives 0x61, clears IBF and deasserts VIC IRQ.
    assert_eq!(soc.lpc.read(0x2c, Width::B4) as u8, 0x61);
    assert!(
        !soc.vic.irq_pending(),
        "reading IDR3 must clear IBF and IRQ_LPC"
    );

    // BMC sets WRITE_STATE (S1:S0 = 0b10 -> 0x80) in STR3 (+0x44) and writes ODR3 (+0x38).
    soc.lpc.write(0x44, Width::B4, 0x80);
    soc.lpc.write(0x38, Width::B4, 0x00);

    // Host observes WRITE_STATE (0x80) + C/D=1 (0x08, last write was cmd) + OBF=1 (0x01) = 0x89.
    assert_eq!(host.read(1, Width::B1) as u8, 0x89);
    assert_eq!(host.read(0, Width::B1) as u8, 0x00);
    assert_eq!(
        host.read(1, Width::B1) as u8,
        0x88,
        "reading ODR clears OBF"
    );
}
