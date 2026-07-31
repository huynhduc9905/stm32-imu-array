#![no_std]
#![no_main]

mod fusion;
mod icm42670;
mod protocol;
mod soft_spi;

use defmt::*;
use defmt_rtt as _;
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: embassy_executor::Spawner) {
    let _p = embassy_stm32::init(Default::default());
    info!("STM32F405 9-IMU Array initialized!");
}
