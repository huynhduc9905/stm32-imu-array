#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]

#[cfg(target_arch = "arm")]
mod fusion;
#[cfg(target_arch = "arm")]
#[allow(dead_code)]
mod icm42670;
#[cfg(target_arch = "arm")]
#[allow(dead_code)]
mod protocol_v1;
#[cfg(target_arch = "arm")]
mod soft_spi;

#[cfg(target_arch = "arm")]
use stm32f4_imu_array::early_fault::build_early_fault_frame;
#[cfg(target_arch = "arm")]
use stm32f4_imu_array::health::{HealthMachine, UartFaultFlag};
#[cfg(target_arch = "arm")]
use stm32f4_imu_array::model::{
    CalibrationState, FaultCode, FrameType, StreamState, SyncState, TelemetryFrame, TimingMetrics,
};
#[cfg(target_arch = "arm")]
use stm32f4_imu_array::protocol::{serialize_v2, FRAME_LEN};
#[cfg(target_arch = "arm")]
use stm32f4_imu_array::qualification::QualificationAccumulator;
#[cfg(target_arch = "arm")]
use stm32f4_imu_array::sync::{
    evaluate_accumulator, streaming_allowed, sync_state_after_qualification,
    QualificationController, QualificationOutcome, SyncGenerator, MAX_FSYNC_DELTA_US,
    ODR_PERIOD_US, QUALIFICATION_EVENTS,
};
#[cfg(target_arch = "arm")]
use stm32f4_imu_array::timing::{elapsed_cycles, PeriodMonitor, TimingBudget};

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
#[cfg(all(target_arch = "arm", feature = "uart-telemetry"))]
use embassy_stm32::usart::{Config as UartConfig, UartTx};
#[cfg(target_arch = "arm")]
use embassy_stm32::Config;
#[cfg(target_arch = "arm")]
use embassy_time::{Duration, Ticker};

// ─── USB CDC imports (default transport) ────────────────────────────────────────
#[cfg(all(target_arch = "arm", not(feature = "uart-telemetry")))]
use embassy_stm32::usb_otg::{
    Config as OtgConfig, Driver as OtgDriver, InterruptHandler as OtgIrq,
};
#[cfg(target_arch = "arm")]
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
#[cfg(target_arch = "arm")]
use embassy_sync::channel::Channel;
#[cfg(all(target_arch = "arm", not(feature = "uart-telemetry")))]
use embassy_usb::class::cdc_acm::{CdcAcmClass, State as CdcState};
#[cfg(all(target_arch = "arm", not(feature = "uart-telemetry")))]
use embassy_usb::{Builder, Config as UsbConfig, UsbDevice};

#[cfg(target_arch = "arm")]
use crate::fusion::ArrayFusionEngine;
#[cfg(target_arch = "arm")]
use crate::icm42670::{
    configure_fsync_timestamping, configure_imu, read_fsync_observation, read_imu_raw, RawImuSample,
};
#[cfg(target_arch = "arm")]
use crate::soft_spi::SoftSpiArray;

// ─── USB OTG FS driver type alias and interrupt binding ─────────────────────────

#[cfg(all(target_arch = "arm", not(feature = "uart-telemetry")))]
type UsbDriver = OtgDriver<'static, embassy_stm32::peripherals::USB_OTG_FS>;

#[cfg(all(target_arch = "arm", not(feature = "uart-telemetry")))]
embassy_stm32::bind_interrupts!(struct Irqs {
    OTG_FS => OtgIrq<embassy_stm32::peripherals::USB_OTG_FS>;
});

// ─── Static SPSC Channel: acquisition → telemetry ───────────────────────────────

#[cfg(target_arch = "arm")]
static TELEMETRY_CHANNEL: Channel<CriticalSectionRawMutex, TelemetryFrame, 4> = Channel::new();

// ─── Static UART Fault Flag: telemetry → acquisition (C1) ──────────────────────
//
// Lock-free atomic flag. Telemetry task signals on UART write failure;
// acquisition task checks and converts to FaultCode::Uart each loop iteration.

#[cfg(target_arch = "arm")]
static UART_FAULT_FLAG: UartFaultFlag = UartFaultFlag::new();

// ─── DWT Cycle Counter Helpers ──────────────────────────────────────────────────

/// CPU frequency: 168 MHz → 168 cycles per microsecond.
#[cfg(target_arch = "arm")]
const CYCLES_PER_US: u32 = 168;

/// Read the DWT CYCCNT register (cycle counter).
#[cfg(target_arch = "arm")]
#[inline(always)]
fn dwt_cyccnt() -> u32 {
    // SAFETY: DWT CYCCNT at 0xE000_1004 is a read-only counter after enable; no side effects.
    unsafe { core::ptr::read_volatile(0xE000_1004 as *const u32) }
}

// ─── Watchdog Type Alias ─────────────────────────────────────────────────────────

#[cfg(target_arch = "arm")]
type Iwdg = embassy_stm32::wdg::IndependentWatchdog<'static, embassy_stm32::peripherals::IWDG>;

// ─── Main Entry Point ────────────────────────────────────────────────────────────

#[cfg(target_arch = "arm")]
#[embassy_executor::main]
async fn main(spawner: Spawner) {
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

    // ─── Phase 0: Read and clear RCC IWDG reset flag ───────────────────────────
    // RCC base: 0x4002_3800, CSR offset: 0x74
    // Bit 29 = IWDGRSTF (independent watchdog reset flag)
    // Bit 24 = RMVF (writing 1 clears all reset flags)
    let iwdg_reset_detected = unsafe {
        let rcc_csr = 0x4002_3874 as *const u32;
        (core::ptr::read_volatile(rcc_csr) & (1 << 29)) != 0
    };
    if iwdg_reset_detected {
        // Clear all reset flags by setting RMVF (bit 24)
        unsafe {
            let rcc_csr = 0x4002_3874 as *mut u32;
            let val = core::ptr::read_volatile(rcc_csr);
            core::ptr::write_volatile(rcc_csr, val | (1 << 24));
        }
        info!("IWDG reset flag detected and cleared — will emit Watchdog fault frame");
    }

    // ─── Enable DWT cycle counter ──────────────────────────────────────────────
    // SAFETY: We are in the main task before spawning others; exclusive access.
    unsafe {
        // DCB DEMCR register at 0xE000_EDFC — set TRCENA (bit 24) to unlock DWT
        let demcr = 0xE000_EDFC as *mut u32;
        core::ptr::write_volatile(demcr, core::ptr::read_volatile(demcr) | (1 << 24));
        // DWT CYCCNT at 0xE000_1004 — reset to 0
        let cyccnt = 0xE000_1004 as *mut u32;
        core::ptr::write_volatile(cyccnt, 0);
        // DWT CTRL at 0xE000_1000 — set CYCCNTENA (bit 0)
        let dwt_ctrl = 0xE000_1000 as *mut u32;
        core::ptr::write_volatile(dwt_ctrl, core::ptr::read_volatile(dwt_ctrl) | 1);
    }

    // ─── Early USART1 Init (uart-telemetry feature only) ──────────────────────
    // USART1 must be available BEFORE IMU init so that any early failure
    // (configuration, FSYNC, qualification) can emit a V2 Fault frame to the
    // host before entering the fail-closed halt loop.
    #[cfg(feature = "uart-telemetry")]
    let mut uart_config = UartConfig::default();
    #[cfg(feature = "uart-telemetry")]
    {
        uart_config.baudrate = 921_600;
    }
    #[cfg(feature = "uart-telemetry")]
    let mut usart_tx = UartTx::new(p.USART1, p.PA9, p.DMA2_CH7, uart_config).unwrap();

    // ─── Early USB CDC Init (default transport) ─────────────────────────────────
    // USB must be available BEFORE IMU init so that any early failure can emit
    // a V2 Fault frame to the host before entering the fail-closed halt loop.
    //
    // Static mut byte arrays are used instead of StaticCell because a watchdog
    // reset preserves RAM, and StaticCell::init() panics if called a second
    // time (it tracks initialization with an AtomicBool that survives the
    // reset). Plain [u8] buffers are always valid to re-hand to the USB stack.
    // CdcState is wrapped in MaybeUninit and written fresh each boot.
    //
    // Force a USB disconnect/reconnect by briefly driving PA12 (DP) low.
    // probe-rs `--reset` only resets the CPU core; the USB peripheral hardware
    // keeps its D+ pull-up active, so the host never sees a disconnect.
    // Without this, `wait_connection()` never fires because the host never
    // re-sends SET_CONFIGURATION to the new firmware's USB stack.
    #[cfg(not(feature = "uart-telemetry"))]
    {
        unsafe {
            // GPIOA: base = 0x4002_0000
            // MODER [25:24] for PA12: set to output (01)
            // ODR bit 12: drive low
            // BSRR bit 28 (= 16+12): drive high to release
            let gpioa_moder = 0x4002_0000u32 as *mut u32;
            let gpioa_bsrr = 0x4002_0018u32 as *mut u32;
            // Enable GPIOA clock just in case (RCC_AHB1ENR, bit 0)
            let rcc_ahb1enr = 0x4002_3830u32 as *mut u32;
            core::ptr::write_volatile(rcc_ahb1enr, core::ptr::read_volatile(rcc_ahb1enr) | 1);
            // Set PA12 to output
            let moder = core::ptr::read_volatile(gpioa_moder);
            core::ptr::write_volatile(gpioa_moder, (moder & !(3 << 24)) | (1 << 24));
            // Drive PA12 low (BRR bit 12 = BSRR bit 28)
            core::ptr::write_volatile(gpioa_bsrr, 1 << 28);
        }
        embassy_time::Timer::after(embassy_time::Duration::from_millis(200)).await;
        unsafe {
            // Restore PA12 to input/AF mode (00) so the USB OTG driver can
            // reconfigure it as USB_OTG_FS_DP
            let gpioa_moder = 0x4002_0000u32 as *mut u32;
            let moder = core::ptr::read_volatile(gpioa_moder);
            core::ptr::write_volatile(gpioa_moder, moder & !(3 << 24));
        }
        embassy_time::Timer::after(embassy_time::Duration::from_millis(50)).await;
    }
    #[cfg(not(feature = "uart-telemetry"))]
    static mut USB_EP_OUT_BUF: [u8; 256] = [0u8; 256];
    #[cfg(not(feature = "uart-telemetry"))]
    static mut USB_DEVICE_DESC: [u8; 256] = [0u8; 256];
    #[cfg(not(feature = "uart-telemetry"))]
    static mut USB_CONFIG_DESC: [u8; 256] = [0u8; 256];
    #[cfg(not(feature = "uart-telemetry"))]
    static mut USB_BOS_DESC: [u8; 256] = [0u8; 256];
    #[cfg(not(feature = "uart-telemetry"))]
    static mut USB_MSOS_DESC: [u8; 256] = [0u8; 256];
    #[cfg(not(feature = "uart-telemetry"))]
    static mut USB_CONTROL_BUF: [u8; 64] = [0u8; 64];
    #[cfg(not(feature = "uart-telemetry"))]
    static mut USB_CDC_STATE: core::mem::MaybeUninit<CdcState> = core::mem::MaybeUninit::uninit();

    #[cfg(not(feature = "uart-telemetry"))]
    let (mut class, usb_device) = {
        let mut otg_config = OtgConfig::default();
        otg_config.vbus_detection = false;

        // SAFETY: single-core; called once per boot before any tasks are spawned.
        // All mutable references are handed to the embassy-usb stack which holds
        // them for the program lifetime. No other code accesses these statics.
        #[allow(static_mut_refs)]
        unsafe {
            let driver = OtgDriver::new_fs(
                p.USB_OTG_FS,
                Irqs,
                p.PA12,
                p.PA11,
                &mut USB_EP_OUT_BUF,
                otg_config,
            );
            let mut usb_config = UsbConfig::new(0x0483, 0x5740);
            usb_config.manufacturer = Some("Tastevn");
            usb_config.product = Some("9-IMU Array Telemetry");
            usb_config.serial_number = Some(embassy_stm32::uid::uid_hex());
            usb_config.max_packet_size_0 = 64;
            usb_config.max_power = 100;

            let mut builder = Builder::new(
                driver,
                usb_config,
                &mut USB_DEVICE_DESC,
                &mut USB_CONFIG_DESC,
                &mut USB_BOS_DESC,
                &mut USB_MSOS_DESC,
                &mut USB_CONTROL_BUF,
            );
            // Write a fresh CdcState into the MaybeUninit slot each boot.
            USB_CDC_STATE.write(CdcState::new());
            let class = CdcAcmClass::new(&mut builder, USB_CDC_STATE.assume_init_mut(), 64);
            let usb_device = builder.build();
            (class, usb_device)
        }
    };

    #[cfg(not(feature = "uart-telemetry"))]
    spawner
        .spawn(usb_device_task(usb_device))
        .expect("usb_device_task spawn failed");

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
                // Configuration failure → emit V2 Fault frame, then fail-closed halt
                let fault_frame = build_early_fault_frame(FaultCode::Init);
                let mut tx_buf = [0u8; FRAME_LEN];
                serialize_v2(&fault_frame, &mut tx_buf);
                #[cfg(feature = "uart-telemetry")]
                let _ = usart_tx.write(&tx_buf).await;
                #[cfg(not(feature = "uart-telemetry"))]
                cdc_write_best_effort(&mut class, &tx_buf).await;
                loop {
                    // Fault state: halt here. Watchdog not fed → MCU resets.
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
            // FSYNC configuration failure → emit V2 Fault frame, then fail-closed halt
            let fault_frame = build_early_fault_frame(FaultCode::Sync);
            let mut tx_buf = [0u8; FRAME_LEN];
            serialize_v2(&fault_frame, &mut tx_buf);
            #[cfg(feature = "uart-telemetry")]
            let _ = usart_tx.write(&tx_buf).await;
            #[cfg(not(feature = "uart-telemetry"))]
            cdc_write_best_effort(&mut class, &tx_buf).await;
            loop {
                embassy_time::Timer::after(Duration::from_secs(1)).await;
            }
        }
    }
    info!("FSYNC timestamping configured on all 9 sensors");

    // ─── Phase 3: Qualification — collect QUALIFICATION_EVENTS observations ────
    let mut qual_ctrl = QualificationController::new(QUALIFICATION_EVENTS);
    let mut qual_ticker = Ticker::every(Duration::from_hz(800));
    let mut acc = QualificationAccumulator::new(MAX_FSYNC_DELTA_US);

    info!(
        "Starting sync qualification: {} events",
        QUALIFICATION_EVENTS
    );

    while !qual_ctrl.is_complete() {
        qual_ticker.next().await;

        let mut tick_ok = true;
        for i in 0..9u8 {
            match read_fsync_observation(&mut spi, i) {
                Ok(obs) => {
                    let _ = acc.record(i, obs.raw_tag);
                }
                Err(e) => {
                    error!("IMU #{}: FSYNC read FAILED: {:?}", i, e);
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
            fault: FaultCode::Sync,
            reason: stm32f4_imu_array::sync::QualificationFailReason::SensorReadError {
                sensor: qual_ctrl.sensor_read_error.unwrap_or(0),
            },
        }
    } else {
        evaluate_accumulator(&acc, QUALIFICATION_EVENTS)
    };

    let sync_state = sync_state_after_qualification(&outcome);
    info!("Qualification complete: sync_state={}", sync_state as u8);
    match &outcome {
        QualificationOutcome::Passed { phase_spread_us } => info!(
            "Qualification PASSED — all 9 sensors live; phase spread {} us (informational)",
            phase_spread_us
        ),
        QualificationOutcome::Failed { reason, .. } => {
            use stm32f4_imu_array::sync::QualificationFailReason as R;
            match reason {
                R::MissingSensor(s) => error!("Qual FAIL — sensor #{} never reported", s),
                R::SampleCountMismatch { sensor } => {
                    error!("Qual FAIL — sample count mismatch on #{}", sensor)
                }
                R::FsyncNotObserved { sensor } => error!(
                    "Qual FAIL — sensor #{} never captured FSYNC (line not reaching it)",
                    sensor
                ),
                R::DeltaOutOfRange {
                    sensor,
                    observed_us,
                } => error!(
                    "Qual FAIL — sensor #{} delta {} us >= one ODR period",
                    sensor, observed_us
                ),
                R::DeltaNotVarying {
                    sensor,
                    stuck_at_us,
                } => error!(
                    "Qual FAIL — sensor #{} delta frozen at {} us (register not refreshing)",
                    sensor, stuck_at_us
                ),
                R::SensorReadError { sensor } => {
                    error!("Qual FAIL — sensor read error on #{}", sensor)
                }
            }
        }
    }

    // ─── Phase 5: Gate streaming on qualification result ───────────────────────
    if !streaming_allowed(&outcome) {
        error!("Entering Fault state, no streaming");
        // Qualification failure → emit V2 Fault frame, then fail-closed halt
        let fault_frame = build_early_fault_frame(FaultCode::Sync);
        let mut tx_buf = [0u8; FRAME_LEN];
        serialize_v2(&fault_frame, &mut tx_buf);
        #[cfg(feature = "uart-telemetry")]
        let _ = usart_tx.write(&tx_buf).await;
        #[cfg(not(feature = "uart-telemetry"))]
        cdc_write_best_effort(&mut class, &tx_buf).await;
        loop {
            embassy_time::Timer::after(Duration::from_secs(1)).await;
        }
    }

    // ─── Phase 6: Configure IWDG, spawn tasks ───────────────────────────────────

    // Configure Independent Watchdog: 100ms timeout (~80 missed 800Hz ticks)
    // The watchdog is NOT started here — it is unleashed inside the acquisition
    // task after the first successful handoff, eliminating the boot→first-feed race.
    let iwdg = Iwdg::new(p.IWDG, 100_000); // 100ms timeout in microseconds

    // Spawn the telemetry (consumer) task
    #[cfg(feature = "uart-telemetry")]
    spawner
        .spawn(telemetry_task(usart_tx))
        .expect("telemetry_task spawn failed");
    #[cfg(not(feature = "uart-telemetry"))]
    spawner
        .spawn(usb_telemetry_task(class))
        .expect("usb_telemetry_task spawn failed");

    // Run the acquisition (producer) task inline in main
    acquisition_task(spi, sync_state, iwdg_reset_detected, iwdg).await;
}

// ─── Acquisition Task (Producer) ────────────────────────────────────────────────
//
// Owns: SPI bus, fusion engine, health machine, timing budget, watchdog.
// Produces: TelemetryFrame into the static channel.
// Feeds the watchdog ONLY after a successful queue handoff in Streaming state.
// Checks UART_FAULT_FLAG each iteration and converts to TELEMETRY_FAULT (C1).
// The fault code is build-selected: FaultCode::Uart (UART) or FaultCode::Usb (USB CDC).

#[cfg(all(target_arch = "arm", not(feature = "uart-telemetry")))]
const TELEMETRY_FAULT: FaultCode = FaultCode::Usb;
#[cfg(all(target_arch = "arm", feature = "uart-telemetry"))]
const TELEMETRY_FAULT: FaultCode = FaultCode::Uart;

#[cfg(target_arch = "arm")]
async fn acquisition_task(
    mut spi: SoftSpiArray<'static>,
    sync_state: SyncState,
    iwdg_reset_at_boot: bool,
    mut iwdg: Iwdg,
) {
    let fusion_engine = ArrayFusionEngine::new();
    let mut health = HealthMachine::new(0); // Zero recovery budget: any fault is permanent

    // Advance health through the init path (already passed at this point)
    health.on_init_ok(); // Boot → SensorInit
    health.on_init_ok(); // SensorInit → SyncQualification
    health.on_sync_ok(); // SyncQualification → Streaming

    let budget = TimingBudget::phase1();
    let sender = TELEMETRY_CHANNEL.sender();
    let mut seq = 0u32;
    let mut samples = [RawImuSample::default(); 9];
    let mut ticker = Ticker::every(Duration::from_hz(800));
    let mut watchdog_started = false;
    let mut period_monitor = PeriodMonitor::new(ODR_PERIOD_US as u64);

    // If a watchdog reset was detected at boot, emit a Fault frame immediately
    if iwdg_reset_at_boot {
        health.on_fault(FaultCode::Watchdog);
        let snap = health.snapshot();
        let fault_frame = TelemetryFrame {
            frame_type: FrameType::Fault,
            sequence: seq,
            event_timestamp_us: embassy_time::Instant::now().as_micros(),
            stream_state: snap.state,
            sync_state,
            calibration_state: CalibrationState::UncalibratedTimingRelease,
            fault: FaultCode::Watchdog,
            timing: TimingMetrics::default(),
            counters: snap.counters,
            accel_mps2: [0.0; 3],
            gyro_rps: [0.0; 3],
        };
        // Best-effort enqueue of watchdog fault frame
        let _ = sender.try_send(fault_frame);
        // Watchdog fault is permanent — loop without feeding IWDG
        loop {
            ticker.next().await;
        }
    }

    info!("Starting 800Hz acquisition task at 168 MHz CPU...");

    loop {
        ticker.next().await;

        // ─── C1: Check UART fault flag from telemetry task ─────────────────────
        if UART_FAULT_FLAG.take() {
            health.on_fault(TELEMETRY_FAULT);
            let snap = health.snapshot();
            let fault_frame = TelemetryFrame {
                frame_type: FrameType::Fault,
                sequence: seq,
                event_timestamp_us: embassy_time::Instant::now().as_micros(),
                stream_state: snap.state,
                sync_state,
                calibration_state: CalibrationState::UncalibratedTimingRelease,
                fault: snap.latched_fault,
                timing: TimingMetrics::default(),
                counters: snap.counters,
                accel_mps2: [0.0; 3],
                gyro_rps: [0.0; 3],
            };
            let _ = sender.try_send(fault_frame);
            seq = seq.wrapping_add(1);
            // No watchdog feed — will reset
            continue;
        }

        // If already in fault, do not feed watchdog, do not produce valid samples
        if health.snapshot().state == StreamState::Fault {
            // Fault is permanent (0 recovery budget) — just tick forever.
            // Watchdog will fire and reset the MCU.
            continue;
        }

        let event_start = dwt_cyccnt();
        let event_ts = embassy_time::Instant::now().as_micros();

        // ─── Skipped-period detection ──────────────────────────────────────────
        // The Ticker absorbs a missed deadline by firing back-to-back, so a
        // scheduling stall would otherwise drop periods silently while every
        // per-sample budget still passed. Dropping periods is fail-closed.
        if let Err(gap_us) = period_monitor.observe(event_ts) {
            error!("Acquisition period skipped: {} us gap", gap_us);
            health.on_fault(FaultCode::Deadline);
            let snap = health.snapshot();
            let fault_frame = TelemetryFrame {
                frame_type: FrameType::Fault,
                sequence: seq,
                event_timestamp_us: event_ts,
                stream_state: snap.state,
                sync_state,
                calibration_state: CalibrationState::UncalibratedTimingRelease,
                fault: snap.latched_fault,
                timing: TimingMetrics::default(),
                counters: snap.counters,
                accel_mps2: [0.0; 3],
                gyro_rps: [0.0; 3],
            };
            let _ = sender.try_send(fault_frame);
            seq = seq.wrapping_add(1);
            // No watchdog feed — will reset.
            continue;
        }

        // ─── Batch-read all 9 IMUs ─────────────────────────────────────────────
        let sweep_start = dwt_cyccnt();
        let mut imu_fault = false;
        #[allow(clippy::needless_range_loop)]
        for i in 0..9u8 {
            match read_imu_raw(&mut spi, i) {
                Ok(sample) => samples[i as usize] = sample,
                Err(_) => {
                    imu_fault = true;
                    break;
                }
            }
        }
        let sweep_end = dwt_cyccnt();
        let sweep_cycles = elapsed_cycles(sweep_start, sweep_end);

        // ─── IMU read fault → fail-closed ──────────────────────────────────────
        if imu_fault {
            health.on_fault(FaultCode::Spi);
            let snap = health.snapshot();
            let fault_frame = TelemetryFrame {
                frame_type: FrameType::Fault,
                sequence: seq,
                event_timestamp_us: event_ts,
                stream_state: snap.state,
                sync_state,
                calibration_state: CalibrationState::UncalibratedTimingRelease,
                fault: snap.latched_fault,
                timing: TimingMetrics {
                    sweep_cycles,
                    event_to_queue_cycles: 0,
                },
                counters: snap.counters,
                accel_mps2: [0.0; 3],
                gyro_rps: [0.0; 3],
            };
            // Enqueue fault frame only if slot available; don't block
            let _ = sender.try_send(fault_frame);
            seq = seq.wrapping_add(1);
            // No watchdog feed — will reset
            continue;
        }

        // ─── Fuse samples ──────────────────────────────────────────────────────
        let fused = fusion_engine.fuse(&samples);

        // ─── Timing budget evaluation ──────────────────────────────────────────
        let handoff_point = dwt_cyccnt();
        let event_to_queue_cycles = elapsed_cycles(event_start, handoff_point);
        let sweep_us = sweep_cycles / CYCLES_PER_US;
        let handoff_us = event_to_queue_cycles / CYCLES_PER_US;

        if !budget.accepts(sweep_us, handoff_us) {
            health.on_fault(FaultCode::Deadline);
            let snap = health.snapshot();
            let fault_frame = TelemetryFrame {
                frame_type: FrameType::Fault,
                sequence: seq,
                event_timestamp_us: event_ts,
                stream_state: snap.state,
                sync_state,
                calibration_state: CalibrationState::UncalibratedTimingRelease,
                fault: snap.latched_fault,
                timing: TimingMetrics {
                    sweep_cycles,
                    event_to_queue_cycles,
                },
                counters: snap.counters,
                accel_mps2: [0.0; 3],
                gyro_rps: [0.0; 3],
            };
            let _ = sender.try_send(fault_frame);
            seq = seq.wrapping_add(1);
            // No watchdog feed — will reset
            continue;
        }

        // ─── Build valid sample frame ──────────────────────────────────────────
        let snap = health.snapshot();
        let frame = TelemetryFrame {
            frame_type: FrameType::Sample,
            sequence: seq,
            event_timestamp_us: event_ts,
            stream_state: snap.state,
            sync_state,
            calibration_state: CalibrationState::UncalibratedTimingRelease,
            fault: snap.latched_fault,
            timing: TimingMetrics {
                sweep_cycles,
                event_to_queue_cycles,
            },
            counters: snap.counters,
            accel_mps2: fused.accel_fused,
            gyro_rps: fused.gyro_fused,
        };

        // ─── Enqueue frame — full channel is fail-closed ───────────────────────
        if sender.try_send(frame).is_err() {
            health.on_fault(FaultCode::QueueOverflow);
            let snap = health.snapshot();
            let fault_frame = TelemetryFrame {
                frame_type: FrameType::Fault,
                sequence: seq,
                event_timestamp_us: event_ts,
                stream_state: snap.state,
                sync_state,
                calibration_state: CalibrationState::UncalibratedTimingRelease,
                fault: snap.latched_fault,
                timing: TimingMetrics {
                    sweep_cycles,
                    event_to_queue_cycles,
                },
                counters: snap.counters,
                accel_mps2: [0.0; 3],
                gyro_rps: [0.0; 3],
            };
            // Try to enqueue fault frame; if still full, that's fine — we're in fault
            let _ = sender.try_send(fault_frame);
            seq = seq.wrapping_add(1);
            // No watchdog feed — will reset
            continue;
        }

        // ─── Healthy handoff complete → feed watchdog ──────────────────────────
        // Start IWDG on first successful handoff (eliminates boot→first-feed race)
        if !watchdog_started {
            iwdg.unleash();
            watchdog_started = true;
            info!("IWDG started with 100ms timeout after first successful handoff");
        }
        health.on_sample_ok();
        iwdg.pet();
        seq = seq.wrapping_add(1);
    }
}

// ─── Telemetry Task (Consumer — UART) ───────────────────────────────────────────
//
// Owns: UART TX DMA handle, frame serialization buffer.
// Receives frames from the channel and serializes them over UART using V2 protocol.
// UART write failure signals UART_FAULT_FLAG → acquisition converts to FaultCode::Uart (C1).

#[cfg(all(target_arch = "arm", feature = "uart-telemetry"))]
#[embassy_executor::task]
async fn telemetry_task(
    mut usart_tx: UartTx<
        'static,
        embassy_stm32::peripherals::USART1,
        embassy_stm32::peripherals::DMA2_CH7,
    >,
) {
    let receiver = TELEMETRY_CHANNEL.receiver();
    // V2 wire format buffer (70 bytes) — production protocol with full metadata (I1)
    let mut tx_buf = [0u8; FRAME_LEN];

    loop {
        let frame = receiver.receive().await;

        // Serialize using V2 protocol: full TelemetryFrame with Status/Fault/timing/counters
        serialize_v2(&frame, &mut tx_buf);

        // UART write — never ignore the result
        if usart_tx.write(&tx_buf).await.is_err() {
            // C1: Signal UART fault to acquisition task via atomic flag.
            // Acquisition will convert this to FaultCode::Uart, increment uart_errors,
            // stop valid samples, and starve watchdog.
            UART_FAULT_FLAG.signal();
            defmt::error!("UART write failed — fault signaled to acquisition");
        }
    }
}

// ─── USB Device Task ────────────────────────────────────────────────────────────

#[cfg(all(target_arch = "arm", not(feature = "uart-telemetry")))]
#[embassy_executor::task]
async fn usb_device_task(mut device: UsbDevice<'static, UsbDriver>) {
    device.run().await;
}

// ─── CDC Write Best-Effort ──────────────────────────────────────────────────────
//
// Writes a frame in ≤64-byte USB bulk packets with a 50ms timeout per chunk.
// Best-effort: gives up on stall/disconnect without signaling a fault.

#[cfg(all(target_arch = "arm", not(feature = "uart-telemetry")))]
async fn cdc_write_best_effort(class: &mut CdcAcmClass<'static, UsbDriver>, buf: &[u8]) {
    use embassy_time::{with_timeout, Duration};
    use stm32f4_imu_array::telemetry_link::frame_chunks;
    for chunk in frame_chunks(buf) {
        if with_timeout(Duration::from_millis(50), class.write_packet(chunk))
            .await
            .is_err()
        {
            break; // best-effort: give up on stall/disconnect
        }
    }
}

// ─── Telemetry Task (Consumer — USB CDC) ────────────────────────────────────────
//
// Owns: CDC ACM class, frame serialization buffer, link policy.
// Receives frames from the channel, checks DTR via the link policy, and
// serializes them over USB CDC using V2 protocol in ≤64-byte chunks.
// On policy-latched fault (stall timeout) → signals UART_FAULT_FLAG;
// acquisition maps the flag to TELEMETRY_FAULT (= FaultCode::Usb).

#[cfg(all(target_arch = "arm", not(feature = "uart-telemetry")))]
#[embassy_executor::task]
async fn usb_telemetry_task(mut class: CdcAcmClass<'static, UsbDriver>) {
    use embassy_time::{with_timeout, Duration};
    use stm32f4_imu_array::telemetry_link::{
        frame_chunks, FrameAction, UsbLinkPolicy, WriteOutcome,
    };

    let receiver = TELEMETRY_CHANNEL.receiver();
    let mut tx_buf = [0u8; FRAME_LEN];
    let mut policy = UsbLinkPolicy::new();

    loop {
        // Wait for the host to open the port (assert DTR via SET_CONTROL_LINE_STATE).
        // This is more reliable than polling class.dtr() which requires the
        // usb_device_task to have already processed the control request.
        class.wait_connection().await;
        // Host connected — transition policy to Streaming.
        let _ = policy.next_action(true);

        loop {
            let frame = receiver.receive().await;
            serialize_v2(&frame, &mut tx_buf);

            // Re-check DTR every frame (handles mid-stream disconnect).
            if let FrameAction::Discard = policy.next_action(class.dtr()) {
                break; // Host disconnected — go back to wait_connection()
            }

            let mut outcome = WriteOutcome::Ok;
            for chunk in frame_chunks(&tx_buf) {
                match with_timeout(Duration::from_millis(50), class.write_packet(chunk)).await {
                    Ok(Ok(())) => {}
                    Ok(Err(_)) => {
                        outcome = WriteOutcome::Disconnected;
                        break;
                    }
                    Err(_) => {
                        outcome = WriteOutcome::Timeout;
                        break;
                    }
                }
            }

            if policy.on_write(outcome).is_some() {
                UART_FAULT_FLAG.signal(); // acquisition maps to TELEMETRY_FAULT (= Usb)
                defmt::error!("USB telemetry stall — fault signaled to acquisition");
                break; // Exit the inner stream loop; outer loop will wait_connection() again
            }
        } // end inner streaming loop
    } // end outer connection loop
}

#[cfg(not(target_arch = "arm"))]
fn main() {}
