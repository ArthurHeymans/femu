//! AMD Zen / Phoenix (Family 19h) platform models: PSP pre-x86 boot image
//! loading (BIOS directory entry 0x62), synthetic APOB, SMN register fabric,
//! PSP/SMU mailboxes, and the Phoenix SoC chipset.

#![forbid(unsafe_code)]

pub mod apob;
pub mod apob_v2;
pub mod bmc;
pub mod fch;
pub mod gpio;
pub mod iommu;
pub mod phoenix;
pub mod psp_boot;
pub mod smn;
pub mod sp3;
pub mod venice;
pub mod venice_smn;
pub mod zeppelin;
