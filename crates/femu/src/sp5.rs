//! AMD SP5 / SP6 server board CLI runners.

use std::error::Error;
use std::io::Write;

use femu::sp5_board::Sp5BoardOptions;
use femu_amd::phoenix::Phoenix;
use femu_amd::smn::AmdSoc;
use femu_bus::{Clock, Ram};
use femu_core::KcsHostSide;
use femu_pc::Trace;
use femu_spi::NorFlash;

use crate::cli::Options;
use crate::phoenix;
use crate::setup::SpdEntry;

pub use femu::sp5_board::{
    GENOA, S8047, SIENA, TURIN, TURIN2D24TM3, asrock_turin2d24tm3, msi_s4056, tyan_s8040,
    tyan_s8047,
};

type Board = fn(
    NorFlash,
    Option<Ram>,
    Clock,
    &dyn Fn() -> Box<dyn Write>,
    Sp5BoardOptions,
    Option<Vec<(u16, u16, KcsHostSide)>>,
) -> Result<Phoenix, Box<dyn Error>>;

/// Runs [`tyan_s8040`], [`tyan_s8047`], [`msi_s4056`], or [`asrock_turin2d24tm3`] with `soc` in every socket.
pub fn run(
    options: &Options,
    flash: Vec<u8>,
    trace: Trace,
    spds: &[SpdEntry],
    soc: AmdSoc,
    board: Board,
) -> Result<(), Box<dyn Error>> {
    phoenix::run(options, flash, trace, spds, soc, |flash, clock, cores| {
        board(
            Phoenix::flash_part(flash),
            None,
            clock,
            &|| options.console.writer(),
            Sp5BoardOptions {
                dram: options.dram,
                soc,
                sockets: options.sockets,
                cores,
                slot: options.boot_slot,
                spi_lock: options.spi_lock,
                spi_protected_ranges: options.spi_protect.clone(),
                mmconf_base: options.mmconf_base,
            },
            None,
        )
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use femu_amd::fabric::{CoreCount, SocketCount};

    #[test]
    fn s4056_turin_rejects_low_ecam_with_two_sockets() {
        let err = msi_s4056(
            Phoenix::flash_part(Vec::new()),
            None,
            Clock::new(),
            &|| Box::new(std::io::sink()),
            Sp5BoardOptions {
                dram: Default::default(),
                soc: AmdSoc::Turin,
                sockets: SocketCount::Two,
                cores: CoreCount::new(1).unwrap(),
                slot: None,
                spi_lock: false,
                spi_protected_ranges: Vec::new(),
                mmconf_base: Some(0xe000_0000),
            },
            None,
        );
        let msg = err.err().expect("expected low-ECAM 2P error").to_string();
        assert!(
            msg.contains("does not support low 32-bit"),
            "unexpected error: {msg}"
        );
    }

    #[test]
    fn cli_defaults_turin2d24tm3_to_two_sockets() {
        let action = crate::cli::parse(
            ["--machine", "turin2d24tm3", "dummy.rom"]
                .into_iter()
                .map(String::from),
        )
        .unwrap();
        let crate::cli::CliAction::Run(opts) = action else {
            panic!("expected CliAction::Run");
        };
        assert_eq!(opts.sockets, SocketCount::Two);
    }
}
