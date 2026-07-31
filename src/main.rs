#![no_std]
#![no_main]

mod fusion;
mod icm42670;
mod protocol;
mod soft_spi;

use defmt::*;
use defmt_rtt as _;
use panic_probe as _;

use embassy_executor::Spawner;
use embassy_stm32::gpio::{Flex, Level, Output, Speed};
use embassy_stm32::usart::{Config, UartTx};
use embassy_time::{Duration, Ticker};

use crate::fusion::ArrayFusionEngine;
use crate::icm42670::{init_imu, read_imu_raw, RawImuSample};
use crate::protocol::serialize_packet;
use crate::soft_spi::SoftSpiArray;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_stm32::init(Default::default());
    info!("Initializing STM32F405 9-IMU Array Firmware...");

    // Power enable IMU Array
    let _en_imu = Output::new(p.PC4, Level::High, Speed::High);

    // Setup SPI Pins
    let sclk = Output::new(p.PA6, Level::Low, Speed::VeryHigh);
    let mosi = Output::new(p.PA4, Level::Low, Speed::VeryHigh);
    let miso = Flex::new(p.PA5);

    let cs = [
        Output::new(p.PB12, Level::High, Speed::VeryHigh).degrade(),
        Output::new(p.PB11, Level::High, Speed::VeryHigh).degrade(),
        Output::new(p.PB10, Level::High, Speed::VeryHigh).degrade(),
        Output::new(p.PB15, Level::High, Speed::VeryHigh).degrade(),
        Output::new(p.PB13, Level::High, Speed::VeryHigh).degrade(),
        Output::new(p.PB14, Level::High, Speed::VeryHigh).degrade(),
        Output::new(p.PC8, Level::High, Speed::VeryHigh).degrade(),
        Output::new(p.PC9, Level::High, Speed::VeryHigh).degrade(),
        Output::new(p.PC7, Level::High, Speed::VeryHigh).degrade(),
    ];

    let mut spi = SoftSpiArray::new(sclk.degrade(), mosi.degrade(), miso.degrade(), cs);

    // Init all IMUs
    for i in 0..9 {
        let ok = init_imu(&mut spi, i);
        info!("IMU #{}: init = {}", i, ok);
    }

    // Configure USART1 TX DMA at 921,600 baud
    let mut config = Config::default();
    config.baudrate = 921_600;
    let mut usart_tx = UartTx::new(p.USART1, p.PA9, p.DMA2_CH7, config).unwrap();

    let fusion_engine = ArrayFusionEngine::new();
    let mut ticker = Ticker::every(Duration::from_hz(500));
    let mut seq = 0u32;
    let mut samples = [RawImuSample::default(); 9];
    let mut tx_buf = [0u8; 40];

    info!("Starting 500Hz Telemetry Stream...");

    loop {
        ticker.next().await;
        let ts = embassy_time::Instant::now().as_micros();

        for i in 0..9 {
            samples[i] = read_imu_raw(&mut spi, i);
        }

        let fused = fusion_engine.fuse(&samples);
        serialize_packet(seq, ts, &fused, &mut tx_buf);
        let _ = usart_tx.write(&tx_buf).await;

        seq = seq.wrapping_add(1);
    }
}

