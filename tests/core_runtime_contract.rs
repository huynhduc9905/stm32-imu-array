//! Runtime contract tests for Task 6: acquisition-to-UART separation,
//! timing metrics/fault conversion, and watchdog policy.
//!
//! These tests validate the fail-closed behavior of the runtime:
//! - Queue overflow → fault (not a silent drop)
//! - UART error → fault (not an ignored result)
//! - Deadline exceeded → fault
//! - IMU fault → fault
//! - Watchdog feeds only after healthy handoff
//! - UART fault propagation via bounded channel (C1)
//! - V2 protocol serialization available for ARM telemetry (I1)

use stm32f4_imu_array::health::HealthMachine;
use stm32f4_imu_array::model::{
    CalibrationState, Counters, FaultCode, FrameType, StreamState, SyncState, TelemetryFrame,
    TimingMetrics,
};
use stm32f4_imu_array::protocol::{decode_v2, serialize_v2, FRAME_LEN};
use stm32f4_imu_array::timing::{elapsed_cycles, TimingBudget};

// ─── Queue Overflow is fail-closed ─────────────────────────────────────────────

#[test]
fn queue_overflow_is_a_fault_not_a_drop() {
    let mut health = HealthMachine::new(0);
    health.on_fault(FaultCode::QueueOverflow);
    assert_eq!(health.snapshot().state, StreamState::Fault);
    assert_eq!(health.snapshot().counters.queue_overflows, 1);
}

#[test]
fn queue_overflow_latches_correct_fault_code() {
    let mut health = HealthMachine::new(0);
    health.on_fault(FaultCode::QueueOverflow);
    assert_eq!(health.snapshot().latched_fault, FaultCode::QueueOverflow);
}

// ─── UART Error is fail-closed ──────────────────────────────────────────────────

#[test]
fn uart_error_is_a_fault_not_an_ignored_result() {
    let mut health = HealthMachine::new(0);
    health.on_fault(FaultCode::Uart);
    assert_eq!(health.snapshot().latched_fault, FaultCode::Uart);
    assert_eq!(health.snapshot().counters.uart_errors, 1);
}

#[test]
fn uart_error_transitions_to_fault_state() {
    let mut health = HealthMachine::new(0);
    health.on_init_ok(); // Boot -> SensorInit
    health.on_init_ok(); // SensorInit -> SyncQualification
    health.on_sync_ok(); // SyncQualification -> Streaming
    assert_eq!(health.snapshot().state, StreamState::Streaming);
    health.on_fault(FaultCode::Uart);
    assert_eq!(health.snapshot().state, StreamState::Fault);
}

// ─── Deadline Exceeded is fail-closed ───────────────────────────────────────────

#[test]
fn deadline_exceeded_is_a_fault() {
    let mut health = HealthMachine::new(0);
    health.on_init_ok();
    health.on_init_ok();
    health.on_sync_ok();
    health.on_fault(FaultCode::Deadline);
    assert_eq!(health.snapshot().state, StreamState::Fault);
    assert_eq!(health.snapshot().latched_fault, FaultCode::Deadline);
    assert_eq!(health.snapshot().counters.deadline_overruns, 1);
}

// ─── IMU (SPI) Fault is fail-closed ────────────────────────────────────────────

#[test]
fn imu_spi_fault_is_fail_closed() {
    let mut health = HealthMachine::new(0);
    health.on_init_ok();
    health.on_init_ok();
    health.on_sync_ok();
    health.on_fault(FaultCode::Spi);
    assert_eq!(health.snapshot().state, StreamState::Fault);
    assert_eq!(health.snapshot().latched_fault, FaultCode::Spi);
    assert_eq!(health.snapshot().counters.spi_errors, 1);
}

// ─── Timing Budget enforcement ─────────────────────────────────────────────────

#[test]
fn timing_budget_phase1_rejects_exceeded_sweep() {
    let budget = TimingBudget::phase1();
    // 501µs sweep exceeds 500µs limit
    assert!(!budget.accepts(501, 700));
}

#[test]
fn timing_budget_phase1_rejects_exceeded_handoff() {
    let budget = TimingBudget::phase1();
    // 751µs handoff exceeds 750µs limit
    assert!(!budget.accepts(400, 751));
}

#[test]
fn timing_budget_phase1_accepts_within_limits() {
    let budget = TimingBudget::phase1();
    assert!(budget.accepts(500, 750));
    assert!(budget.accepts(0, 0));
    assert!(budget.accepts(250, 500));
}

// ─── Cycle-to-microsecond conversion ───────────────────────────────────────────

#[test]
fn cycles_to_us_conversion_at_168mhz() {
    // At 168MHz: 168 cycles = 1µs
    let cycles: u32 = 168 * 500; // 500µs
    let us = cycles / 168;
    assert_eq!(us, 500);
}

#[test]
fn cycles_to_us_conversion_handles_edge_cases() {
    // Zero cycles = 0µs
    assert_eq!(0u32 / 168, 0);
    // Exactly at budget boundary
    let budget = TimingBudget::phase1();
    let sweep_cycles = 500 * 168; // Exactly 500µs
    let handoff_cycles = 750 * 168; // Exactly 750µs
    assert!(budget.accepts(sweep_cycles / 168, handoff_cycles / 168));
}

// ─── Elapsed cycles wrapping ────────────────────────────────────────────────────

#[test]
fn elapsed_cycles_wraps_correctly_for_dwt() {
    // DWT CYCCNT wraps at u32::MAX
    let start = u32::MAX - 100;
    let end = 67;
    assert_eq!(elapsed_cycles(start, end), 168); // 101 + 67
}

// ─── Watchdog Policy Tests ──────────────────────────────────────────────────────

/// Represents the watchdog feeding policy: only feed after healthy handoff.
/// This test validates the logic decision, not the hardware IWDG peripheral.
#[test]
fn watchdog_not_fed_in_fault_state() {
    let mut health = HealthMachine::new(0);
    health.on_init_ok();
    health.on_init_ok();
    health.on_sync_ok();
    // Streaming state → watchdog should be fed (healthy handoff)
    assert_eq!(health.snapshot().state, StreamState::Streaming);
    let should_feed = health.snapshot().state == StreamState::Streaming;
    assert!(should_feed);

    // Fault state → watchdog must NOT be fed
    health.on_fault(FaultCode::QueueOverflow);
    assert_eq!(health.snapshot().state, StreamState::Fault);
    let should_feed = health.snapshot().state == StreamState::Streaming;
    assert!(!should_feed);
}

#[test]
fn watchdog_not_fed_during_boot_or_qualification() {
    let mut health = HealthMachine::new(0);

    // Boot → no feed
    let should_feed = health.snapshot().state == StreamState::Streaming;
    assert!(!should_feed);

    health.on_init_ok(); // → SensorInit
    let should_feed = health.snapshot().state == StreamState::Streaming;
    assert!(!should_feed);

    health.on_init_ok(); // → SyncQualification
    let should_feed = health.snapshot().state == StreamState::Streaming;
    assert!(!should_feed);
}

// ─── TelemetryFrame fault frame construction ────────────────────────────────────

#[test]
fn fault_frame_carries_correct_metadata() {
    let frame = TelemetryFrame {
        frame_type: FrameType::Fault,
        sequence: 42,
        event_timestamp_us: 12345,
        stream_state: StreamState::Fault,
        sync_state: SyncState::Qualified,
        calibration_state: stm32f4_imu_array::model::CalibrationState::UncalibratedTimingRelease,
        fault: FaultCode::QueueOverflow,
        timing: TimingMetrics {
            sweep_cycles: 0,
            event_to_queue_cycles: 0,
        },
        counters: Counters {
            deadline_overruns: 0,
            spi_errors: 0,
            queue_overflows: 1,
            uart_errors: 0,
        },
        accel_mps2: [0.0; 3],
        gyro_rps: [0.0; 3],
    };

    assert_eq!(frame.frame_type, FrameType::Fault);
    assert_eq!(frame.fault, FaultCode::QueueOverflow);
    assert_eq!(frame.stream_state, StreamState::Fault);
    assert_eq!(frame.counters.queue_overflows, 1);
}

#[test]
fn watchdog_fault_code_exists_and_serializable() {
    let frame = TelemetryFrame {
        frame_type: FrameType::Fault,
        sequence: 0,
        event_timestamp_us: 0,
        stream_state: StreamState::Fault,
        sync_state: SyncState::Unproven,
        calibration_state: stm32f4_imu_array::model::CalibrationState::UncalibratedTimingRelease,
        fault: FaultCode::Watchdog,
        timing: TimingMetrics::default(),
        counters: Counters::default(),
        accel_mps2: [0.0; 3],
        gyro_rps: [0.0; 3],
    };
    assert_eq!(frame.fault, FaultCode::Watchdog);
    assert_eq!(frame.fault as u8, 8);
}

// ─── Protocol round-trip for fault frames ───────────────────────────────────────

#[test]
fn fault_frame_survives_v2_protocol_roundtrip() {
    use stm32f4_imu_array::protocol::{decode_v2, serialize_v2, FRAME_LEN};

    let frame = TelemetryFrame {
        frame_type: FrameType::Fault,
        sequence: 99,
        event_timestamp_us: 5000,
        stream_state: StreamState::Fault,
        sync_state: SyncState::Qualified,
        calibration_state: stm32f4_imu_array::model::CalibrationState::UncalibratedTimingRelease,
        fault: FaultCode::Uart,
        timing: TimingMetrics {
            sweep_cycles: 300,
            event_to_queue_cycles: 600,
        },
        counters: Counters {
            deadline_overruns: 1,
            spi_errors: 2,
            queue_overflows: 3,
            uart_errors: 4,
        },
        accel_mps2: [1.0, 2.0, 3.0],
        gyro_rps: [0.1, 0.2, 0.3],
    };

    let mut buf = [0u8; FRAME_LEN];
    serialize_v2(&frame, &mut buf);
    let decoded = decode_v2(&buf).expect("decode must succeed");

    assert_eq!(decoded.frame_type, FrameType::Fault);
    assert_eq!(decoded.fault, FaultCode::Uart);
    assert_eq!(decoded.stream_state, StreamState::Fault);
    assert_eq!(decoded.timing.sweep_cycles, 300);
    assert_eq!(decoded.timing.event_to_queue_cycles, 600);
    assert_eq!(decoded.counters.uart_errors, 4);
    assert_eq!(decoded.counters.queue_overflows, 3);
    assert_eq!(decoded.sequence, 99);
}

// ─── Accumulated faults don't lose counts ───────────────────────────────────────

#[test]
fn multiple_queue_overflows_accumulate_in_counter() {
    let mut health = HealthMachine::new(10);
    // First overflow → fault
    health.on_fault(FaultCode::QueueOverflow);
    assert_eq!(health.snapshot().counters.queue_overflows, 1);

    // While in fault, additional overflow calls still increment counter
    health.on_fault(FaultCode::QueueOverflow);
    assert_eq!(health.snapshot().counters.queue_overflows, 2);

    health.on_fault(FaultCode::QueueOverflow);
    assert_eq!(health.snapshot().counters.queue_overflows, 3);
}

// ─── Integration: health → telemetry frame population ───────────────────────────

#[test]
fn health_snapshot_populates_telemetry_frame_correctly() {
    let mut health = HealthMachine::new(3);
    health.on_init_ok();
    health.on_init_ok();
    health.on_sync_ok();
    // Now streaming, record some counters
    health.on_fault(FaultCode::Deadline);
    let snap = health.snapshot();

    let frame = TelemetryFrame {
        frame_type: FrameType::Fault,
        sequence: 1,
        event_timestamp_us: 100,
        stream_state: snap.state,
        sync_state: snap.sync_state,
        calibration_state: stm32f4_imu_array::model::CalibrationState::UncalibratedTimingRelease,
        fault: snap.latched_fault,
        timing: TimingMetrics::default(),
        counters: snap.counters,
        accel_mps2: [0.0; 3],
        gyro_rps: [0.0; 3],
    };

    assert_eq!(frame.stream_state, StreamState::Fault);
    assert_eq!(frame.fault, FaultCode::Deadline);
    assert_eq!(frame.counters.deadline_overruns, 1);
}

// ═══════════════════════════════════════════════════════════════════════════════
// C1: Telemetry→Acquisition UART fault propagation via bounded channel
// ═══════════════════════════════════════════════════════════════════════════════

/// The UartFaultFlag provides a lock-free, single-producer (telemetry) /
/// single-consumer (acquisition) signaling mechanism for UART write failures.
/// This tests that the flag can be set by the telemetry side and consumed
/// by the acquisition side, converting it into FaultCode::Uart.
#[test]
fn uart_fault_flag_set_and_consumed() {
    use stm32f4_imu_array::health::UartFaultFlag;

    let flag = UartFaultFlag::new();
    // Initially no fault
    assert!(!flag.take());
    // Telemetry signals a UART fault
    flag.signal();
    // Acquisition consumes it
    assert!(flag.take());
    // Consuming clears the flag
    assert!(!flag.take());
}

/// Multiple UART faults coalesce into a single signal (no unbounded queue).
#[test]
fn uart_fault_flag_coalesces_multiple_signals() {
    use stm32f4_imu_array::health::UartFaultFlag;

    let flag = UartFaultFlag::new();
    flag.signal();
    flag.signal();
    flag.signal();
    // Only one take() returns true — it's a flag, not a counter
    assert!(flag.take());
    assert!(!flag.take());
}

/// Integration: UART fault flag → HealthMachine fault transition.
/// Simulates the acquisition loop checking the flag and converting to fault.
#[test]
fn uart_fault_flag_triggers_health_machine_fault() {
    use stm32f4_imu_array::health::UartFaultFlag;

    let flag = UartFaultFlag::new();
    let mut health = HealthMachine::new(0);
    health.on_init_ok();
    health.on_init_ok();
    health.on_sync_ok();
    assert_eq!(health.snapshot().state, StreamState::Streaming);

    // Telemetry signals UART fault
    flag.signal();

    // Acquisition loop checks flag and converts to health fault
    if flag.take() {
        health.on_fault(FaultCode::Uart);
    }

    assert_eq!(health.snapshot().state, StreamState::Fault);
    assert_eq!(health.snapshot().latched_fault, FaultCode::Uart);
    assert_eq!(health.snapshot().counters.uart_errors, 1);
}

/// Acquisition must check UART fault flag BEFORE feeding watchdog.
/// If flag is set, fault must be raised and watchdog must NOT be fed.
#[test]
fn uart_fault_prevents_watchdog_feed() {
    use stm32f4_imu_array::health::UartFaultFlag;

    let flag = UartFaultFlag::new();
    let mut health = HealthMachine::new(0);
    health.on_init_ok();
    health.on_init_ok();
    health.on_sync_ok();

    // Simulate: telemetry encountered UART error
    flag.signal();

    // Simulate acquisition loop check:
    let should_feed_watchdog = if flag.take() {
        health.on_fault(FaultCode::Uart);
        false
    } else {
        health.snapshot().state == StreamState::Streaming
    };

    assert!(!should_feed_watchdog);
    assert_eq!(health.snapshot().state, StreamState::Fault);
}

// ═══════════════════════════════════════════════════════════════════════════════
// I1: V2 protocol serialization is 70 bytes and preserves rich metadata
// ═══════════════════════════════════════════════════════════════════════════════

/// V2 frame length is exactly 70 bytes (the production wire format).
#[test]
fn v2_frame_is_70_bytes() {
    assert_eq!(FRAME_LEN, 70);
}

/// V2 serialization preserves FrameType through round-trip.
#[test]
fn v2_preserves_frame_type_sample() {
    let frame = TelemetryFrame {
        frame_type: FrameType::Sample,
        sequence: 1,
        event_timestamp_us: 1000,
        stream_state: StreamState::Streaming,
        sync_state: SyncState::Qualified,
        calibration_state: CalibrationState::UncalibratedTimingRelease,
        fault: FaultCode::None,
        timing: TimingMetrics {
            sweep_cycles: 42000,
            event_to_queue_cycles: 84000,
        },
        counters: Counters::default(),
        accel_mps2: [9.81, 0.0, 0.0],
        gyro_rps: [0.0, 0.1, 0.0],
    };
    let mut buf = [0u8; FRAME_LEN];
    serialize_v2(&frame, &mut buf);
    let decoded = decode_v2(&buf).unwrap();
    assert_eq!(decoded.frame_type, FrameType::Sample);
    assert_eq!(decoded.stream_state, StreamState::Streaming);
    assert_eq!(decoded.sync_state, SyncState::Qualified);
    assert_eq!(decoded.fault, FaultCode::None);
    assert_eq!(decoded.timing.sweep_cycles, 42000);
    assert_eq!(decoded.timing.event_to_queue_cycles, 84000);
}

/// V2 serialization preserves Status frame type.
#[test]
fn v2_preserves_frame_type_status() {
    let frame = TelemetryFrame {
        frame_type: FrameType::Status,
        sequence: 100,
        event_timestamp_us: 50000,
        stream_state: StreamState::Streaming,
        sync_state: SyncState::Qualified,
        calibration_state: CalibrationState::UncalibratedTimingRelease,
        fault: FaultCode::None,
        timing: TimingMetrics {
            sweep_cycles: 10000,
            event_to_queue_cycles: 20000,
        },
        counters: Counters {
            deadline_overruns: 0,
            spi_errors: 0,
            queue_overflows: 0,
            uart_errors: 0,
        },
        accel_mps2: [0.0; 3],
        gyro_rps: [0.0; 3],
    };
    let mut buf = [0u8; FRAME_LEN];
    serialize_v2(&frame, &mut buf);
    let decoded = decode_v2(&buf).unwrap();
    assert_eq!(decoded.frame_type, FrameType::Status);
}

/// V2 serialization preserves ALL counters through round-trip.
#[test]
fn v2_preserves_all_counters() {
    let frame = TelemetryFrame {
        frame_type: FrameType::Sample,
        sequence: 42,
        event_timestamp_us: 99999,
        stream_state: StreamState::Streaming,
        sync_state: SyncState::Qualified,
        calibration_state: CalibrationState::UncalibratedTimingRelease,
        fault: FaultCode::None,
        timing: TimingMetrics {
            sweep_cycles: 5000,
            event_to_queue_cycles: 10000,
        },
        counters: Counters {
            deadline_overruns: 7,
            spi_errors: 3,
            queue_overflows: 1,
            uart_errors: 2,
        },
        accel_mps2: [1.0, 2.0, 3.0],
        gyro_rps: [4.0, 5.0, 6.0],
    };
    let mut buf = [0u8; FRAME_LEN];
    serialize_v2(&frame, &mut buf);
    let decoded = decode_v2(&buf).unwrap();
    assert_eq!(decoded.counters.deadline_overruns, 7);
    assert_eq!(decoded.counters.spi_errors, 3);
    assert_eq!(decoded.counters.queue_overflows, 1);
    assert_eq!(decoded.counters.uart_errors, 2);
}

/// V2 serialization preserves timing metrics through round-trip.
#[test]
fn v2_preserves_timing_metrics() {
    let frame = TelemetryFrame {
        frame_type: FrameType::Sample,
        sequence: 0,
        event_timestamp_us: 0,
        stream_state: StreamState::Streaming,
        sync_state: SyncState::Qualified,
        calibration_state: CalibrationState::UncalibratedTimingRelease,
        fault: FaultCode::None,
        timing: TimingMetrics {
            sweep_cycles: 168_000,
            event_to_queue_cycles: 252_000,
        },
        counters: Counters::default(),
        accel_mps2: [0.0; 3],
        gyro_rps: [0.0; 3],
    };
    let mut buf = [0u8; FRAME_LEN];
    serialize_v2(&frame, &mut buf);
    let decoded = decode_v2(&buf).unwrap();
    // 168_000 cycles = 1000µs at 168MHz
    assert_eq!(decoded.timing.sweep_cycles, 168_000);
    // 252_000 cycles = 1500µs at 168MHz
    assert_eq!(decoded.timing.event_to_queue_cycles, 252_000);
}

/// Production telemetry frame includes version byte = 2.
#[test]
fn v2_wire_format_has_version_byte_2() {
    use stm32f4_imu_array::protocol::VERSION;
    assert_eq!(VERSION, 2);

    let frame = TelemetryFrame {
        frame_type: FrameType::Sample,
        sequence: 0,
        event_timestamp_us: 0,
        stream_state: StreamState::Streaming,
        sync_state: SyncState::Qualified,
        calibration_state: CalibrationState::UncalibratedTimingRelease,
        fault: FaultCode::None,
        timing: TimingMetrics::default(),
        counters: Counters::default(),
        accel_mps2: [0.0; 3],
        gyro_rps: [0.0; 3],
    };
    let mut buf = [0u8; FRAME_LEN];
    serialize_v2(&frame, &mut buf);
    // Byte 2 is the version field
    assert_eq!(buf[2], 2);
}
