//! Server board assembly and lockstep host+BMC co-simulation for programs
//! other than the command line (such as `femu-web`).
#![forbid(unsafe_code)]

pub mod ast2600_sensors;
pub mod board;
pub mod dual;
pub mod mj11;
pub mod mj11_sensors;
pub mod s4056;
pub mod s8030_board;
pub mod s8030_sensors;
pub mod sp5_board;
