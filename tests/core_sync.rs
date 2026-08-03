use stm32f4_imu_array::model::{FaultCode, SyncState};
use stm32f4_imu_array::qualification::{QualificationAccumulator, QualificationError};
use stm32f4_imu_array::sync::{
    evaluate_accumulator, streaming_allowed, sync_state_after_qualification,
    QualificationController, QualificationFailReason, QualificationOutcome, APB1_TIMER_CLK_HZ,
    FSYNC_FREQ_HZ, ODR_PERIOD_US, QUALIFICATION_EVENTS, TIM14_PERIOD_TICKS, TIM14_PULSE_TICKS,
};

// ──────────────────────────────────────────────────────────────────────────────
// Timing constant verification
// ──────────────────────────────────────────────────────────────────────────────

#[test]
fn tim14_period_is_exact_for_800hz() {
    assert_eq!(APB1_TIMER_CLK_HZ, 84_000_000);
    assert_eq!(FSYNC_FREQ_HZ, 800);
    assert_eq!(TIM14_PERIOD_TICKS, 105_000);
    assert_eq!(APB1_TIMER_CLK_HZ / FSYNC_FREQ_HZ, 105_000);
}

#[test]
fn tim14_pulse_is_one_percent_of_period() {
    assert_eq!(TIM14_PULSE_TICKS, 1_050);
    assert_eq!(TIM14_PERIOD_TICKS / 100, 1_050);
}

#[test]
fn qualification_events_is_ten_minutes_at_800hz() {
    assert_eq!(QUALIFICATION_EVENTS, 480_000);
    assert_eq!(10 * 60 * 800, 480_000u64 as u32);
}

#[test]
fn odr_period_is_1250_microseconds() {
    assert_eq!(ODR_PERIOD_US, 1_250);
    assert_eq!(1_000_000u32 / FSYNC_FREQ_HZ, 1_250);
}

// ──────────────────────────────────────────────────────────────────────────────
// evaluate_accumulator tests — new contract
// ──────────────────────────────────────────────────────────────────────────────

/// Helper: record a healthy, varying, in-range series for all 9 sensors.
fn record_healthy(acc: &mut QualificationAccumulator, samples: u64) {
    for tick in 0..samples {
        for sensor in 0..9u8 {
            // Distinct per-sensor phase + per-tick variation proves both
            // observation and refresh.
            let delta = 100 + (sensor as u16) * 100 + (tick % 7) as u16;
            acc.record(sensor, delta).unwrap();
        }
    }
}

#[test]
fn evaluate_accumulator_passes_healthy_sensors() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    record_healthy(&mut acc, 100);
    let outcome = evaluate_accumulator(&acc, 100);
    match outcome {
        QualificationOutcome::Passed { phase_spread_us } => {
            // Spread is informational; just confirm it was computed.
            assert!(phase_spread_us > 0);
        }
        other => panic!("expected Passed, got {:?}", other),
    }
}

#[test]
fn evaluate_accumulator_fails_missing_sensor() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    for sensor in 0..8u8 {
        acc.record(sensor, 500).unwrap();
        acc.record(sensor, 501).unwrap();
    }
    // Sensor 8 never recorded.
    let outcome = evaluate_accumulator(&acc, 2);
    assert_eq!(
        outcome,
        QualificationOutcome::Failed {
            fault: FaultCode::Sync,
            reason: QualificationFailReason::MissingSensor(8),
        }
    );
}

#[test]
fn evaluate_accumulator_fails_sample_count_mismatch() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    record_healthy(&mut acc, 5);
    // Ask for 10 samples — sensor 0 only has 5.
    let outcome = evaluate_accumulator(&acc, 10);
    assert_eq!(
        outcome,
        QualificationOutcome::Failed {
            fault: FaultCode::Sync,
            reason: QualificationFailReason::SampleCountMismatch { sensor: 0 },
        }
    );
}

#[test]
fn evaluate_accumulator_fails_fsync_not_observed() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    for tick in 0..5u64 {
        for sensor in 0..9u8 {
            let delta = if sensor == 3 {
                0 // sensor 3 never sees FSYNC
            } else {
                200 + tick as u16
            };
            acc.record(sensor, delta).unwrap();
        }
    }
    let outcome = evaluate_accumulator(&acc, 5);
    assert_eq!(
        outcome,
        QualificationOutcome::Failed {
            fault: FaultCode::Sync,
            reason: QualificationFailReason::FsyncNotObserved { sensor: 3 },
        }
    );
}

#[test]
fn evaluate_accumulator_fails_delta_out_of_range() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    for tick in 0..3u64 {
        for sensor in 0..9u8 {
            let delta = if sensor == 5 && tick == 2 {
                ODR_PERIOD_US // at or beyond period → invalid
            } else {
                300 + tick as u16
            };
            acc.record(sensor, delta).unwrap();
        }
    }
    let outcome = evaluate_accumulator(&acc, 3);
    assert_eq!(
        outcome,
        QualificationOutcome::Failed {
            fault: FaultCode::Sync,
            reason: QualificationFailReason::DeltaOutOfRange {
                sensor: 5,
                observed_us: ODR_PERIOD_US,
            },
        }
    );
}

#[test]
fn evaluate_accumulator_fails_delta_not_varying() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    for _ in 0..10u64 {
        for sensor in 0..9u8 {
            let delta = if sensor == 7 {
                730 // frozen at the same value every tick
            } else {
                400 + (sensor as u16) // also constant for sensors 0-6,8
            };
            acc.record(sensor, delta).unwrap();
        }
    }
    // Sensor 0 is checked first and it also doesn't vary.
    let outcome = evaluate_accumulator(&acc, 10);
    match &outcome {
        QualificationOutcome::Failed {
            fault,
            reason: QualificationFailReason::DeltaNotVarying { sensor, .. },
        } => {
            assert_eq!(*fault, FaultCode::Sync);
            assert_eq!(*sensor, 0); // first non-varying sensor in order
        }
        other => panic!("expected DeltaNotVarying, got {:?}", other),
    }
}

/// ICM-42670-P has no CLKIN pin; each sensor's ODR runs on its own oscillator
/// (±1% tolerance). The FSYNC→ODR phases are uncorrelated and drift
/// continuously. A large phase spread (~900µs) is the physical reality and
/// must NOT gate qualification.
#[test]
fn large_phase_spread_still_passes() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    for tick in 0..10u64 {
        for sensor in 0..9u8 {
            // Spread ~1000 µs across sensors, still varying per tick.
            let delta = 100 + (sensor as u16) * 125 + (tick % 3) as u16;
            acc.record(sensor, delta).unwrap();
        }
    }
    let outcome = evaluate_accumulator(&acc, 10);
    match outcome {
        QualificationOutcome::Passed { phase_spread_us } => {
            assert!(
                phase_spread_us > 900,
                "expected large spread, got {}",
                phase_spread_us
            );
        }
        other => panic!("expected Passed with large spread, got {:?}", other),
    }
}

// ──────────────────────────────────────────────────────────────────────────────
// State transition tests
// ──────────────────────────────────────────────────────────────────────────────

#[test]
fn sync_state_qualified_on_pass() {
    let outcome = QualificationOutcome::Passed {
        phase_spread_us: 500,
    };
    assert_eq!(
        sync_state_after_qualification(&outcome),
        SyncState::Qualified
    );
}

#[test]
fn sync_state_failed_on_failure_without_diagnostic_feature() {
    let outcome = QualificationOutcome::Failed {
        fault: FaultCode::Sync,
        reason: QualificationFailReason::MissingSensor(0),
    };
    let state = sync_state_after_qualification(&outcome);
    if cfg!(feature = "diagnostic-unsynced") {
        assert_eq!(state, SyncState::Unproven);
    } else {
        assert_eq!(state, SyncState::Failed);
    }
}

#[test]
fn streaming_allowed_on_pass() {
    let outcome = QualificationOutcome::Passed {
        phase_spread_us: 200,
    };
    assert!(streaming_allowed(&outcome));
}

#[test]
fn streaming_blocked_on_failure_without_diagnostic_feature() {
    let outcome = QualificationOutcome::Failed {
        fault: FaultCode::Sync,
        reason: QualificationFailReason::DeltaNotVarying {
            sensor: 1,
            stuck_at_us: 500,
        },
    };
    if cfg!(feature = "diagnostic-unsynced") {
        assert!(streaming_allowed(&outcome));
    } else {
        assert!(!streaming_allowed(&outcome));
    }
}

// ──────────────────────────────────────────────────────────────────────────────
// Integration: full qualification flow (480000 events, all pass)
// ──────────────────────────────────────────────────────────────────────────────

#[test]
fn full_480000_event_qualification_passes() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    // Record QUALIFICATION_EVENTS observations per sensor, varying per tick.
    for tick in 0..QUALIFICATION_EVENTS {
        for sensor in 0..9u8 {
            let delta = 200 + (sensor as u16) * 50 + (tick % 11) as u16;
            acc.record(sensor, delta).unwrap();
        }
    }
    let outcome = evaluate_accumulator(&acc, QUALIFICATION_EVENTS);
    match &outcome {
        QualificationOutcome::Passed { .. } => {}
        other => panic!("expected Passed, got {:?}", other),
    }
    assert_eq!(
        sync_state_after_qualification(&outcome),
        SyncState::Qualified
    );
    assert!(streaming_allowed(&outcome));
}

#[test]
fn full_480000_event_qualification_fails_frozen_register() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    for tick in 0..QUALIFICATION_EVENTS {
        for sensor in 0..9u8 {
            let delta = if sensor == 2 {
                730 // frozen — regression from FSYNC_UI_FLAG_CLEAR_SEL=1
            } else {
                200 + (sensor as u16) * 50 + (tick % 11) as u16
            };
            acc.record(sensor, delta).unwrap();
        }
    }
    let outcome = evaluate_accumulator(&acc, QUALIFICATION_EVENTS);
    match &outcome {
        QualificationOutcome::Failed { fault, reason } => {
            assert_eq!(*fault, FaultCode::Sync);
            assert_eq!(
                *reason,
                QualificationFailReason::DeltaNotVarying {
                    sensor: 2,
                    stuck_at_us: 730,
                }
            );
        }
        _ => panic!("Expected failure"),
    }
    if !cfg!(feature = "diagnostic-unsynced") {
        assert!(!streaming_allowed(&outcome));
        assert_eq!(sync_state_after_qualification(&outcome), SyncState::Failed);
    }
}

// ──────────────────────────────────────────────────────────────────────────────
// QualificationController tests
// ──────────────────────────────────────────────────────────────────────────────

#[test]
fn qualification_controller_completes_at_expected_events() {
    let mut ctrl = QualificationController::new(10);
    for _ in 0..9 {
        assert!(!ctrl.is_complete());
        ctrl.tick_success();
    }
    assert!(!ctrl.is_complete());
    ctrl.tick_success(); // 10th event
    assert!(ctrl.is_complete());
    assert!(!ctrl.has_sensor_error());
    assert_eq!(ctrl.events_observed, 10);
}

#[test]
fn qualification_controller_aborts_on_sensor_error() {
    let mut ctrl = QualificationController::new(480_000);
    ctrl.tick_success();
    ctrl.tick_success();
    ctrl.tick_sensor_error(3);
    assert!(ctrl.is_complete());
    assert!(ctrl.has_sensor_error());
    assert_eq!(ctrl.sensor_read_error, Some(3));
}

#[test]
fn qualification_controller_records_first_error_only() {
    let mut ctrl = QualificationController::new(480_000);
    ctrl.tick_sensor_error(5);
    ctrl.tick_sensor_error(7); // Should not overwrite
    assert_eq!(ctrl.sensor_read_error, Some(5));
}

#[test]
fn qualification_controller_zero_events_not_complete() {
    let ctrl = QualificationController::new(1);
    assert!(!ctrl.is_complete());
}

// ──────────────────────────────────────────────────────────────────────────────
// SensorReadError variant in QualificationOutcome
// ──────────────────────────────────────────────────────────────────────────────

#[test]
fn sensor_read_error_produces_fault_sync() {
    let outcome = QualificationOutcome::Failed {
        fault: FaultCode::Sync,
        reason: QualificationFailReason::SensorReadError { sensor: 3 },
    };
    assert_eq!(sync_state_after_qualification(&outcome), SyncState::Failed);
    assert!(!streaming_allowed(&outcome));
}

#[test]
fn sensor_read_error_variant_captures_sensor_index() {
    let reason = QualificationFailReason::SensorReadError { sensor: 7 };
    match reason {
        QualificationFailReason::SensorReadError { sensor } => assert_eq!(sensor, 7),
        _ => panic!("wrong variant"),
    }
}

// ──────────────────────────────────────────────────────────────────────────────
// Stale-tag fault path test (QualificationController aborts)
// ──────────────────────────────────────────────────────────────────────────────

#[test]
fn stale_tag_during_qualification_faults_sensor() {
    let mut ctrl = QualificationController::new(QUALIFICATION_EVENTS);

    ctrl.tick_success();
    ctrl.tick_success();
    ctrl.tick_success();

    // Sensor 4 returns stale tag → caller invokes tick_sensor_error
    ctrl.tick_sensor_error(4);

    assert!(ctrl.is_complete());
    assert!(ctrl.has_sensor_error());
    assert_eq!(ctrl.sensor_read_error, Some(4));

    // Build the outcome as main.rs does when sensor error occurs
    let outcome = QualificationOutcome::Failed {
        fault: FaultCode::Sync,
        reason: QualificationFailReason::SensorReadError { sensor: 4 },
    };
    assert_eq!(sync_state_after_qualification(&outcome), SyncState::Failed);
    assert!(!streaming_allowed(&outcome));
}

// ──────────────────────────────────────────────────────────────────────────────
// Full flow: controller + accumulator with 480000 events
// ──────────────────────────────────────────────────────────────────────────────

#[test]
fn full_flow_controller_with_accumulator_480000_events() {
    let mut ctrl = QualificationController::new(QUALIFICATION_EVENTS);

    // Simulate 480000 successful FSYNC ticks
    for _ in 0..QUALIFICATION_EVENTS {
        ctrl.tick_success();
    }
    assert!(ctrl.is_complete());
    assert!(!ctrl.has_sensor_error());
    assert_eq!(ctrl.events_observed, QUALIFICATION_EVENTS);

    // Build the accumulator with varying, in-range data.
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    for tick in 0..QUALIFICATION_EVENTS {
        for sensor in 0..9u8 {
            let delta = 200 + (sensor as u16) * 50 + (tick % 11) as u16;
            acc.record(sensor, delta).unwrap();
        }
    }
    let outcome = evaluate_accumulator(&acc, QUALIFICATION_EVENTS);

    match &outcome {
        QualificationOutcome::Passed { phase_spread_us } => {
            // Spread is informational, large expected since phases are offset.
            assert!(*phase_spread_us > 0);
        }
        other => panic!("expected Passed, got {:?}", other),
    }
    assert_eq!(
        sync_state_after_qualification(&outcome),
        SyncState::Qualified
    );
    assert!(streaming_allowed(&outcome));
}

// ──────────────────────────────────────────────────────────────────────────────
// diagnostic-unsynced feature behavior
// ──────────────────────────────────────────────────────────────────────────────

#[test]
fn diagnostic_unsynced_allows_streaming_on_failure() {
    let outcome = QualificationOutcome::Failed {
        fault: FaultCode::Sync,
        reason: QualificationFailReason::FsyncNotObserved { sensor: 0 },
    };
    if cfg!(feature = "diagnostic-unsynced") {
        assert!(streaming_allowed(&outcome));
        assert_eq!(
            sync_state_after_qualification(&outcome),
            SyncState::Unproven
        );
    } else {
        assert!(!streaming_allowed(&outcome));
        assert_eq!(sync_state_after_qualification(&outcome), SyncState::Failed);
    }
}
