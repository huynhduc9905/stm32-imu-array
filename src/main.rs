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
use stm32f4_imu_array::qualification::{FsyncObservation, QualificationAccumulator};
#[cfg(target_arch = "arm")]
use stm32f4_imu_array::sync::{
    evaluate_accumulator, streaming_allowed, sync_state_after_qualification,
    QualificationController, QualificationOutcome, SyncGenerator, MAX_SKEW_US,
    QUALIFICATION_EVENTS,
};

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
use crate::icm42670::{
    configure_fsync_timestamping, configure_imu, read_fsync_observation, read_imu_raw, RawImuSample,
};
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
                // Configuration failure → Fault, never stream
                loop {
                    // Fault state: halt here. Task 8 hardware evidence.
                    embassy_time::Timer::after(Duration::from_secs(1)).await;
                }
            }
        }
    }

    // ─── Phase 1: Start TIM14/PA7 FSYNC at 800 Hz ─────────────────────────────
    let _sync_gen = SyncGenerator::start_800hz_pa7(p.TIM14, p.PA7);
    info!("TIM14/PA7 FSYNC started at 800 Hz");

    // ─── Phase 2: Configure FSYNC timestamping on all nine sensors ─────────────
    for i in 0..9u8 {
        if let Err(e) = configure_fsync_timestamping(&mut spi, i) {
            error!("IMU #{}: FSYNC config FAILED: {:?}", i, e);
            // FSYNC configuration failure → Fault, never stream
            loop {
                embassy_time::Timer::after(Duration::from_secs(1)).await;
            }
        }
    }
    info!("FSYNC timestamping configured on all 9 sensors");

    // ─── Phase 3: Qualification — collect QUALIFICATION_EVENTS observations ────
    let mut qual_ctrl = QualificationController::new(QUALIFICATION_EVENTS);
    let mut qual_ticker = Ticker::every(Duration::from_hz(800));
    let mut previous_tags: [Option<u16>; 9] = [None; 9];
    // Accumulate per-sensor last-observed raw_tag values from real FSYNC reads.
    // These are the actual hardware-observed timestamps used for skew evaluation.
    let mut last_observed_tags: [u16; 9] = [0u16; 9];

    info!(
        "Starting sync qualification: {} events",
        QUALIFICATION_EVENTS
    );

    while !qual_ctrl.is_complete() {
        qual_ticker.next().await;

        let mut tick_ok = true;
        for i in 0..9u8 {
            match read_fsync_observation(&mut spi, i, previous_tags[i as usize]) {
                Ok(obs) => {
                    previous_tags[i as usize] = Some(obs.raw_tag);
                    // Retain the most recent real tag for final skew evaluation
                    last_observed_tags[i as usize] = obs.raw_tag;
                }
                Err(_) => {
                    // Sensor read error during qualification (stale/absent/SPI fault)
                    qual_ctrl.tick_sensor_error(i);
                    tick_ok = false;
                    break;
                }
            }
        }
        if tick_ok {
            qual_ctrl.tick_success();
        }
    }

    // ─── Phase 4: Evaluate qualification ───────────────────────────────────────
    let outcome = if qual_ctrl.has_sensor_error() {
        QualificationOutcome::Failed {
            fault: stm32f4_imu_array::model::FaultCode::Sync,
            reason: stm32f4_imu_array::sync::QualificationFailReason::SensorReadError {
                sensor: qual_ctrl.sensor_read_error.unwrap_or(0),
            },
        }
    } else {
        // Populate accumulator with real per-sensor observed tags (converted to µs).
        // The ICM-42670-P FSYNC timestamp register counts at 1µs resolution,
        // so raw_tag directly represents microseconds.
        let mut acc = QualificationAccumulator::new(MAX_SKEW_US);
        for i in 0..9u8 {
            acc.record(
                i,
                FsyncObservation {
                    event_count: qual_ctrl.events_observed,
                    tag_us: last_observed_tags[i as usize] as u64,
                },
            )
            .unwrap();
        }
        evaluate_accumulator(&acc, QUALIFICATION_EVENTS)
    };

    let sync_state = sync_state_after_qualification(&outcome);
    info!("Qualification complete: sync_state={}", sync_state as u8);

    // ─── Phase 5: Gate streaming on qualification result ───────────────────────
    if !streaming_allowed(&outcome) {
        error!("Qualification FAILED — entering Fault state, no streaming");
        // Fault: loop forever, never start valid sample streaming
        loop {
            embassy_time::Timer::after(Duration::from_secs(1)).await;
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
