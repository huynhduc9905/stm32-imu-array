//! Contract tests for Task 8: Early fault telemetry.
//!
//! Validates that early initialization/configuration/qualification failures
//! produce a valid V2 Fault frame that can be emitted over USART1 before
//! entering the fail-closed halt state.
//!
//! The defect: main.rs previously initialized USART1 only AFTER IMU init and
//! FSYNC qualification. Any failure in those phases looped silently — no host
//! visibility. The fix: USART1 is initialized early, and a V2 Fault frame is
//! emitted before entering the halt loop.

use stm32f4_imu_array::early_fault::build_early_fault_frame;
use stm32f4_imu_array::model::{CalibrationState, FaultCode, FrameType, StreamState, SyncState};
use stm32f4_imu_array::protocol::{decode_v2, serialize_v2, FRAME_LEN};

// ═══════════════════════════════════════════════════════════════════════════════
// Contract: build_early_fault_frame produces a valid V2 Fault frame
// ═══════════════════════════════════════════════════════════════════════════════

#[test]
fn early_fault_frame_has_fault_frame_type() {
    let frame = build_early_fault_frame(FaultCode::Init);
    assert_eq!(frame.frame_type, FrameType::Fault);
}

#[test]
fn early_fault_frame_carries_init_fault_code() {
    let frame = build_early_fault_frame(FaultCode::Init);
    assert_eq!(frame.fault, FaultCode::Init);
}

#[test]
fn early_fault_frame_carries_register_readback_fault_code() {
    let frame = build_early_fault_frame(FaultCode::RegisterReadback);
    assert_eq!(frame.fault, FaultCode::RegisterReadback);
}

#[test]
fn early_fault_frame_carries_sync_fault_code() {
    let frame = build_early_fault_frame(FaultCode::Sync);
    assert_eq!(frame.fault, FaultCode::Sync);
}

#[test]
fn early_fault_frame_carries_spi_fault_code() {
    let frame = build_early_fault_frame(FaultCode::Spi);
    assert_eq!(frame.fault, FaultCode::Spi);
}

#[test]
fn early_fault_frame_stream_state_is_fault() {
    let frame = build_early_fault_frame(FaultCode::Init);
    assert_eq!(frame.stream_state, StreamState::Fault);
}

#[test]
fn early_fault_frame_sync_state_is_unproven() {
    // Early faults happen before qualification completes
    let frame = build_early_fault_frame(FaultCode::Init);
    assert_eq!(frame.sync_state, SyncState::Unproven);
}

#[test]
fn early_fault_frame_sequence_is_zero() {
    // No frames have been emitted before the early fault
    let frame = build_early_fault_frame(FaultCode::Init);
    assert_eq!(frame.sequence, 0);
}

#[test]
fn early_fault_frame_accel_gyro_are_zeroed() {
    let frame = build_early_fault_frame(FaultCode::Init);
    assert_eq!(frame.accel_mps2, [0.0; 3]);
    assert_eq!(frame.gyro_rps, [0.0; 3]);
}

#[test]
fn early_fault_frame_timing_is_zeroed() {
    let frame = build_early_fault_frame(FaultCode::Init);
    assert_eq!(frame.timing.sweep_cycles, 0);
    assert_eq!(frame.timing.event_to_queue_cycles, 0);
}

#[test]
fn early_fault_frame_counters_are_zeroed() {
    // Early faults have no accumulated counters
    let frame = build_early_fault_frame(FaultCode::Init);
    assert_eq!(frame.counters.deadline_overruns, 0);
    assert_eq!(frame.counters.spi_errors, 0);
    assert_eq!(frame.counters.queue_overflows, 0);
    assert_eq!(frame.counters.uart_errors, 0);
}

// ═══════════════════════════════════════════════════════════════════════════════
// Contract: Early fault frame survives V2 protocol round-trip
// ═══════════════════════════════════════════════════════════════════════════════

#[test]
fn early_fault_frame_survives_v2_roundtrip_init() {
    let frame = build_early_fault_frame(FaultCode::Init);
    let mut buf = [0u8; FRAME_LEN];
    serialize_v2(&frame, &mut buf);
    let decoded = decode_v2(&buf).expect("V2 decode must succeed for early fault frame");
    assert_eq!(decoded.frame_type, FrameType::Fault);
    assert_eq!(decoded.fault, FaultCode::Init);
    assert_eq!(decoded.stream_state, StreamState::Fault);
    assert_eq!(decoded.sync_state, SyncState::Unproven);
}

#[test]
fn early_fault_frame_survives_v2_roundtrip_register_readback() {
    let frame = build_early_fault_frame(FaultCode::RegisterReadback);
    let mut buf = [0u8; FRAME_LEN];
    serialize_v2(&frame, &mut buf);
    let decoded = decode_v2(&buf).expect("V2 decode must succeed");
    assert_eq!(decoded.fault, FaultCode::RegisterReadback);
}

#[test]
fn early_fault_frame_survives_v2_roundtrip_sync() {
    let frame = build_early_fault_frame(FaultCode::Sync);
    let mut buf = [0u8; FRAME_LEN];
    serialize_v2(&frame, &mut buf);
    let decoded = decode_v2(&buf).expect("V2 decode must succeed");
    assert_eq!(decoded.fault, FaultCode::Sync);
}

#[test]
fn early_fault_frame_survives_v2_roundtrip_spi() {
    let frame = build_early_fault_frame(FaultCode::Spi);
    let mut buf = [0u8; FRAME_LEN];
    serialize_v2(&frame, &mut buf);
    let decoded = decode_v2(&buf).expect("V2 decode must succeed");
    assert_eq!(decoded.fault, FaultCode::Spi);
}

// ═══════════════════════════════════════════════════════════════════════════════
// Contract: V2 wire bytes are valid — host parser can decode
// ═══════════════════════════════════════════════════════════════════════════════

#[test]
fn early_fault_frame_wire_has_correct_sync_word() {
    let frame = build_early_fault_frame(FaultCode::Init);
    let mut buf = [0u8; FRAME_LEN];
    serialize_v2(&frame, &mut buf);
    assert_eq!(buf[0], 0xAA);
    assert_eq!(buf[1], 0x55);
}

#[test]
fn early_fault_frame_wire_has_version_2() {
    let frame = build_early_fault_frame(FaultCode::Init);
    let mut buf = [0u8; FRAME_LEN];
    serialize_v2(&frame, &mut buf);
    assert_eq!(buf[2], 2);
}

#[test]
fn early_fault_frame_wire_has_fault_frame_type_byte() {
    let frame = build_early_fault_frame(FaultCode::Init);
    let mut buf = [0u8; FRAME_LEN];
    serialize_v2(&frame, &mut buf);
    // FrameType::Fault = 2
    assert_eq!(buf[3], 2);
}

#[test]
fn early_fault_frame_wire_has_correct_fault_code_byte() {
    let frame = build_early_fault_frame(FaultCode::Init);
    let mut buf = [0u8; FRAME_LEN];
    serialize_v2(&frame, &mut buf);
    // FaultCode::Init = 1, at offset 19
    assert_eq!(buf[19], 1);
}

// ═══════════════════════════════════════════════════════════════════════════════
// Contract: All early-possible fault codes are representable
// ═══════════════════════════════════════════════════════════════════════════════

#[test]
fn all_early_fault_codes_produce_distinct_wire_bytes() {
    let codes = [
        FaultCode::Init,
        FaultCode::RegisterReadback,
        FaultCode::Sync,
        FaultCode::Spi,
    ];

    let mut wire_fault_bytes = Vec::new();
    for code in &codes {
        let frame = build_early_fault_frame(*code);
        let mut buf = [0u8; FRAME_LEN];
        serialize_v2(&frame, &mut buf);
        wire_fault_bytes.push(buf[19]);
    }

    // Each code must produce a distinct byte
    wire_fault_bytes.sort();
    wire_fault_bytes.dedup();
    assert_eq!(wire_fault_bytes.len(), codes.len());
}

// ═══════════════════════════════════════════════════════════════════════════════
// Contract: Calibration state is UncalibratedTimingRelease (Phase 1 invariant)
// ═══════════════════════════════════════════════════════════════════════════════

#[test]
fn early_fault_frame_calibration_state_is_uncalibrated() {
    let frame = build_early_fault_frame(FaultCode::Init);
    assert_eq!(
        frame.calibration_state,
        CalibrationState::UncalibratedTimingRelease
    );
}
