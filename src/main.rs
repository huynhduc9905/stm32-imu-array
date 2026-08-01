#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]

#[cfg(target_arch = "arm")]
mod fusion;
#[cfg(target_arch = "arm")]
#[allow(dead_code)]
mod icm42670;
#[cfg(target_arch = "arm")]
mod protocol;
#[cfg(target_arch = "arm")]
mod soft_spi;

#[cfg(target_arch = "arm")]
use defmt::*;
#[cfg(target_arch = "arm")]
use defmt_rtt as _;
#[cfg(target_arch = "arm")]
use panic_probe as _;

#[cfg(target_arch = "arm")]
use embassy_executor::Spawner;
#[cfg(target_arch = "arm")]
use embassy_stm32::gpio::{Flex, Level, Output, Speed};
#[cfg(target_arch = "arm")]
use embassy_stm32::rcc::*;
#[cfg(target_arch = "arm")]
use embassy_stm32::time::Hertz;
#[cfg(target_arch = "arm")]
use embassy_stm32::usart::{Config as UartConfig, UartTx};
#[cfg(target_arch = "arm")]
use embassy_stm32::Config;
#[cfg(target_arch = "arm")]
use embassy_time::{Duration, Ticker};

#[cfg(target_arch = "arm")]
use crate::fusion::ArrayFusionEngine;
#[cfg(target_arch = "arm")]
use crate::icm42670::{configure_imu, read_imu_raw, RawImuSample};
#[cfg(target_arch = "arm")]
use crate::protocol::serialize_packet;
#[cfg(target_arch = "arm")]
use crate::soft_spi::SoftSpiArray;

#[cfg(target_arch = "arm")]
#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = Config::default();
    config.rcc.hse = Some(Hse {
        freq: Hertz(8_000_000),
        mode: HseMode::Oscillator,
    });
    config.rcc.pll_src = PllSource::HSE;
    config.rcc.pll = Some(Pll {
        prediv: PllPreDiv::DIV4,
        mul: PllMul::MUL168,
        divp: Some(PllPDiv::DIV2),
        divq: Some(PllQDiv::DIV7),
        divr: None,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV1;
    config.rcc.apb1_pre = APBPrescaler::DIV4;
    config.rcc.apb2_pre = APBPrescaler::DIV2;

    let p = embassy_stm32::init(config);
    info!("Initializing STM32F405 9-IMU Array Firmware at 168 MHz SYSCLK...");

    // Power enable IMU Array and wait for internal regulators to stabilize
    let _en_imu = Output::new(p.PC4, Level::High, Speed::High);
    embassy_time::Timer::after(Duration::from_millis(50)).await;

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

    // Init all IMUs with hardened configuration and readback verification
    for i in 0..9u8 {
        match configure_imu(&mut spi, i) {
            Ok(report) => {
                info!(
                    "IMU #{}: configured OK (WHO_AM_I=0x{:02x})",
                    i, report.who_am_i
                );
            }
            Err(e) => {
                error!("IMU #{}: configuration FAILED: {:?}", i, e);
                core::panic!("IMU Initialization Failed");
            }
        }
    }

    // Configure USART1 TX DMA at 921,600 baud
    let mut uart_config = UartConfig::default();
    uart_config.baudrate = 921_600;
    let mut usart_tx = UartTx::new(p.USART1, p.PA9, p.DMA2_CH7, uart_config).unwrap();

    let fusion_engine = ArrayFusionEngine::new();
    let mut ticker = Ticker::every(Duration::from_hz(800));
    let mut seq = 0u32;
    let mut samples = [RawImuSample::default(); 9];
    let mut tx_buf = [0u8; 40];

    info!("Starting 800Hz Telemetry Stream at 168 MHz CPU...");

    loop {
        ticker.next().await;
        let ts = embassy_time::Instant::now().as_micros();

        #[allow(clippy::needless_range_loop)]
        for i in 0..9u8 {
            match read_imu_raw(&mut spi, i) {
                Ok(sample) => samples[i as usize] = sample,
                Err(_) => {
                    // On read failure, use previous sample (fail-safe)
                }
            }
        }

        let fused = fusion_engine.fuse(&samples);
        serialize_packet(seq, ts, &fused, &mut tx_buf);
        let _ = usart_tx.write(&tx_buf).await;

        seq = seq.wrapping_add(1);
    }
}

#[cfg(not(target_arch = "arm"))]
fn main() {}
