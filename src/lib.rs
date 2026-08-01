#![no_std]

pub mod model;
#[cfg(not(target_arch = "arm"))]
pub mod protocol;
pub mod timing;
