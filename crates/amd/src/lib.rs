//! AMD Zen / Phoenix (Family 19h) platform models: PSP pre-x86 boot image
//! loading (BIOS directory entry 0x62), synthetic APOB, SMN register fabric,
//! PSP/SMU mailboxes, and the Phoenix SoC chipset.

#![forbid(unsafe_code)]

pub mod am4;
pub mod apob;
pub mod apob_v2;
pub mod bmc;
pub mod fabric;
pub mod fch;
pub mod gpio;
pub mod iommu;
pub mod phoenix;
pub mod promontory;
pub mod psp_boot;
pub mod smn;
pub mod sp3;
pub mod venice;
pub mod venice_smn;
pub mod zeppelin;

/// Count successful mailbox acknowledgements that did not implement the
/// requested operation. The command space is bounded by the mailbox decoder.
#[derive(Default)]
struct Assumptions(std::collections::BTreeMap<(&'static str, u32), u64>);

impl Assumptions {
    fn record(&mut self, mailbox: &'static str, command: u32) {
        *self.0.entry((mailbox, command)).or_default() += 1;
    }

    fn report(&self, audit: &mut femu_pc::Audit) {
        for ((mailbox, command), count) in &self.0 {
            *audit
                .gaps
                .entry(format!("AssumedSuccess {mailbox} {command:#04x}"))
                .or_default() += count;
        }
    }
}
