//! Strict Intel GbE Ethernet controller models (82573/82574 and ICH8–SPT integrated LAN),
//! and the configuration space of a Broadcom BCM57502.

#![forbid(unsafe_code)]

pub mod bcm57502;
pub mod channel;
pub mod frame;
pub mod mac;
pub mod model;
pub mod ncsi;
pub mod nvm;
pub mod phy;
pub mod pxe;
pub mod regs;
pub mod ring;
pub mod user;
pub mod violation;
pub mod wire;

pub use bcm57502::Bcm57502;
pub use channel::Connector;
pub use mac::IntelGbE;
pub use model::{
    IntelGbEConfig, LinkMode, MacFamily, MacSpec, MeMode, NvmBank, NvmKind, PhyGen, UlpBoot,
};
pub use ncsi::{NcsiConfig, NcsiNic, NcsiStats, PassthroughStats};
pub use pxe::{PxeConfig, PxeWire};
pub use user::{HostForward, UserWire};
pub use violation::NetViolation;
pub use wire::{LoopbackWire, QueueWire, WireBackend, WireQueues};
