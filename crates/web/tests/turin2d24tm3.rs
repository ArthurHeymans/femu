use femu_web::Emulator;

#[test]
fn turin2d24tm3_firmware_sees_low_ecam_and_can_start_the_second_socket() {
    // amdfwtool emits the occupied fragment starting at the EFS offset.
    let mut flash = vec![0xff; 0x20_000];
    flash.extend_from_slice(include_bytes!("fixtures/turin-reset.bin"));
    flash.resize(16 << 20, 0xff);

    let mut host = Emulator::for_board("turin2d24tm3", flash).unwrap();
    host.run(2000);
    let serial = host.take_output();
    let (registers, ap) = serial.split_at_checked(32).unwrap_or_else(|| {
        panic!(
            "BSP did not report its MSRs: {serial:x?}; {:?}",
            host.stop_reason()
        )
    });
    let msrs: Vec<_> = registers
        .as_chunks::<8>()
        .0
        .iter()
        .copied()
        .map(u64::from_le_bytes)
        .collect();
    println!("BSP MMIO_CONF_BASE, SYS_CFG, TOP_MEM, TOP_MEM2: {msrs:#x?}; AP: {ap:?}");
    assert_eq!(
        (msrs.as_slice(), ap),
        (
            &[0xe000_0021, 0x001c_0000, 0x8000_0000, 0][..],
            b"A".as_slice()
        )
    );
}
