#![no_std]

pub mod health;
pub mod icm42670;
pub mod model;
#[cfg(not(target_arch = "arm"))]
pub mod protocol;
pub mod qualification;
pub mod sync;
pub mod timing;
