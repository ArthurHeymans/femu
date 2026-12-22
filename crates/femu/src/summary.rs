//! End-of-run device summaries on stderr.

use std::cell::RefCell;
use std::rc::Rc;

use femu_pci::cxl::CxlType3State;
use femu_spi::AmdSpi100Controller;

pub fn print_violations<V: std::fmt::Display>(
    label: &str,
    violations: impl IntoIterator<Item = V>,
) {
    for v in violations {
        eprintln!("{label}: {v}");
    }
}

pub fn print_spi100(prefix: &str, spi: &AmdSpi100Controller, show_rom_page: bool) {
    let stats = spi.stats();
    let page = if show_rom_page {
        format!("rom_page={}, ", spi.rom_page())
    } else {
        String::new()
    };
    eprintln!(
        "{prefix}spi100: {} cmds ({} reads, {} progs, {} 4k-erases, {} 64k-erases, {} illegal, {page}locked={})",
        stats.commands,
        stats.reads,
        stats.programs,
        stats.erases_4k,
        stats.erases_64k,
        stats.illegal_accesses,
        spi.is_write_protected(),
    );
}

pub fn print_nvme(
    prefix: &str,
    reads: u64,
    writes: u64,
    dma_violations: usize,
    slot: Option<&str>,
) {
    match slot {
        Some(slot) => eprintln!(
            "{prefix}nvme: {reads} reads, {writes} writes ({dma_violations} dma violations) slot={slot}"
        ),
        None => eprintln!(
            "{prefix}nvme: {reads} reads, {writes} writes ({dma_violations} dma violations)"
        ),
    }
}

pub fn print_cxl(prefix: &str, cxl: &Rc<RefCell<CxlType3State>>) {
    let cxl = cxl.borrow();
    eprintln!(
        "{prefix}cxl(T3): dvsec_ctrl={:#06x} hdm0(base={:#x},size={:#x},committed={}) hdm1(base={:#x},size={:#x},committed={})",
        cxl.dvsec_ctrl,
        cxl.decoders[0].base,
        cxl.decoders[0].size,
        cxl.decoders[0].committed(),
        cxl.decoders[1].base,
        cxl.decoders[1].size,
        cxl.decoders[1].committed(),
    );
}
