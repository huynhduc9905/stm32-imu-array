//! Early fault frame construction for pre-streaming failures.
//!
//! When IMU initialization, FSYNC configuration, or sync qualification fails,
//! USART1 must already be initialized so that at least one V2 Fault frame can
//! be emitted before the MCU enters a fail-closed halt loop (or resets via
//! watchdog timeout).
//!
//! This module provides a pure, no_std, host-testable function to build the
//! fault frame. The actual UART write and halt behavior live in main.rs.

use crate::model::{
    CalibrationState, Counters, FaultCode, FrameType, StreamState, SyncState, TelemetryFrame,
    TimingMetrics,
};

/// Build a V2-compatible Fault frame for an early initialization failure.
///
/// The frame captures:
/// - `FrameType::Fault`
/// - The specific `FaultCode` that triggered the halt
/// - `StreamState::Fault` (the MCU will not stream)
/// - `SyncState::Unproven` (qualification never completed or failed)
/// - Zero timing/counters/sensor data (no valid acquisition occurred)
/// - `sequence = 0` (first and only frame before halt)
/// - `event_timestamp_us = 0` (no meaningful timestamp available)
///
/// The caller is responsible for serializing this frame via `serialize_v2()`
/// and writing the resulting 70 bytes over USART1 before entering the halt loop.
pub fn build_early_fault_frame(fault: FaultCode) -> TelemetryFrame {
    TelemetryFrame {
        frame_type: FrameType::Fault,
        sequence: 0,
        event_timestamp_us: 0,
        stream_state: StreamState::Fault,
        sync_state: SyncState::Unproven,
        calibration_state: CalibrationState::UncalibratedTimingRelease,
        fault,
        timing: TimingMetrics {
            sweep_cycles: 0,
            event_to_queue_cycles: 0,
        },
        counters: Counters {
            deadline_overruns: 0,
            spi_errors: 0,
            queue_overflows: 0,
            uart_errors: 0,
        },
        accel_mps2: [0.0; 3],
        gyro_rps: [0.0; 3],
    }
}
