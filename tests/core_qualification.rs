//! Corrected FSYNC qualification contract.
//!
//! Physical basis (TDK DS-000451, ICM-42670-P):
//! - `TMST_FSYNC` (0x17/0x18) reports "the time delta from the rising edge of
//!   FSYNC to the latest ODR", at 1 µs resolution (`TMST_RES`=0).
//! - The part has **no CLKIN pin**, so each sensor's ODR is generated from its
//!   own internal oscillator with ±1% initial tolerance (gyro active).
//!
//! Consequence: the FSYNC→ODR phase of each sensor is uncorrelated with the
//! others and drifts continuously, so a cross-sensor "simultaneity" bound of a
//! few µs is physically unachievable.  What IS verifiable, and what Phase 1
//! actually needs, is that the shared FSYNC line reaches every sensor and that
//! each sensor reports a sane, live delta the host can use to place samples on
//! a common timeline.

use stm32f4_imu_array::qualification::{QualificationAccumulator, QualificationError};

/// 800 Hz ODR → 1250 µs period.
const ODR_PERIOD_US: u16 = 1250;

/// Record a varying, in-range delta series for every sensor.
fn record_healthy(acc: &mut QualificationAccumulator, samples: u64) {
    for tick in 0..samples {
        for sensor in 0..9u8 {
            // Distinct per-sensor phase, and varying per tick (proves refresh).
            let delta = 100 + (sensor as u16) * 100 + (tick % 7) as u16;
            acc.record(sensor, delta).unwrap();
        }
    }
}

#[test]
fn healthy_live_fsync_qualifies() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    record_healthy(&mut acc, 10);
    let report = acc.finish(10).unwrap();
    assert_eq!(report.event_count, 10);
    // Every sensor observed FSYNC.
    for s in 0..9usize {
        assert!(report.stats[s].min_delta_us > 0);
        assert!(report.stats[s].max_delta_us < ODR_PERIOD_US);
        assert!(report.stats[s].max_delta_us > report.stats[s].min_delta_us);
    }
}

#[test]
fn missing_sensor_blocks_qualification() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    for sensor in 0..8u8 {
        acc.record(sensor, 500).unwrap();
        acc.record(sensor, 501).unwrap();
    }
    assert_eq!(
        acc.finish(2),
        Err(QualificationError::MissingSensor(8)),
        "a sensor that never reported must fail qualification"
    );
}

#[test]
fn sample_count_mismatch_blocks_qualification() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    record_healthy(&mut acc, 5);
    match acc.finish(10) {
        Err(QualificationError::SampleCountMismatch {
            sensor,
            expected,
            actual,
        }) => {
            assert_eq!(sensor, 0);
            assert_eq!(expected, 10);
            assert_eq!(actual, 5);
        }
        other => panic!("expected SampleCountMismatch, got {other:?}"),
    }
}

/// A sensor whose FSYNC pin is not connected never captures a delta, so the
/// register stays at its 0x0000 reset value.  This is the concrete evidence
/// that PA7 is not routed to that sensor.
#[test]
fn all_zero_delta_means_fsync_not_observed() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    for tick in 0..4u64 {
        for sensor in 0..9u8 {
            let delta = if sensor == 6 {
                0 // sensor 6 never sees FSYNC
            } else {
                200 + tick as u16
            };
            acc.record(sensor, delta).unwrap();
        }
    }
    assert_eq!(
        acc.finish(4),
        Err(QualificationError::FsyncNotObserved { sensor: 6 })
    );
}

/// A delta at or beyond one ODR period cannot be a FSYNC→next-ODR interval.
#[test]
fn delta_at_or_beyond_one_odr_period_is_out_of_range() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    for tick in 0..3u64 {
        for sensor in 0..9u8 {
            let delta = if sensor == 2 && tick == 1 {
                ODR_PERIOD_US // exactly one period is already invalid
            } else {
                300 + tick as u16
            };
            acc.record(sensor, delta).unwrap();
        }
    }
    match acc.finish(3) {
        Err(QualificationError::DeltaOutOfRange {
            sensor,
            observed_us,
            limit_us,
        }) => {
            assert_eq!(sensor, 2);
            assert_eq!(observed_us, ODR_PERIOD_US);
            assert_eq!(limit_us, ODR_PERIOD_US);
        }
        other => panic!("expected DeltaOutOfRange, got {other:?}"),
    }
}

/// This is the regression guard for the bug found on hardware: with
/// `FSYNC_UI_FLAG_CLEAR_SEL`=1 and the tagged axis never read, `TMST_FSYNC`
/// freezes at its first capture.  A perfectly constant delta across an entire
/// 10-minute run therefore means the register is stale, not that timing is
/// perfect, and it must not be reported as a pass.
#[test]
fn frozen_delta_is_rejected_as_not_varying() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    for _ in 0..50u64 {
        for sensor in 0..9u8 {
            let delta = if sensor == 4 {
                730 // frozen — exactly the value seen on real hardware
            } else {
                400 + (sensor as u16)
            };
            acc.record(sensor, delta).unwrap();
        }
    }
    // Sensor 0 is also constant here, so the first frozen sensor reported is 0.
    match acc.finish(50) {
        Err(QualificationError::DeltaNotVarying {
            sensor,
            stuck_at_us,
        }) => {
            assert_eq!(sensor, 0);
            assert_eq!(stuck_at_us, 400);
        }
        other => panic!("expected DeltaNotVarying, got {other:?}"),
    }
}

#[test]
fn single_sample_cannot_prove_variation() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    for sensor in 0..9u8 {
        acc.record(sensor, 600).unwrap();
    }
    // One sample per sensor can never demonstrate a refreshing register.
    assert!(matches!(
        acc.finish(1),
        Err(QualificationError::DeltaNotVarying { .. })
    ));
}

#[test]
fn invalid_sensor_index_rejected() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    assert_eq!(
        acc.record(9, 100),
        Err(QualificationError::InvalidSensor(9))
    );
}

/// Phase spread is retained as *informational* output only.  It is expected to
/// be large (hundreds of µs) because the sensors have no shared clock; it must
/// never gate the release.
#[test]
fn large_phase_spread_is_reported_but_does_not_fail() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    for tick in 0..4u64 {
        for sensor in 0..9u8 {
            // Spread ~1000 µs across sensors, still varying per tick.
            let delta = 100 + (sensor as u16) * 125 + (tick % 3) as u16;
            acc.record(sensor, delta).unwrap();
        }
    }
    let report = acc.finish(4).expect("large spread must still qualify");
    assert!(
        report.phase_spread_us > 900,
        "expected a large informational spread, got {}",
        report.phase_spread_us
    );
}

#[test]
fn report_exposes_per_sensor_bounds_for_host_alignment() {
    let mut acc = QualificationAccumulator::new(ODR_PERIOD_US);
    for tick in 0..3u64 {
        for sensor in 0..9u8 {
            acc.record(sensor, 700 + tick as u16).unwrap();
        }
    }
    let report = acc.finish(3).unwrap();
    for s in 0..9usize {
        assert_eq!(report.stats[s].samples, 3);
        assert_eq!(report.stats[s].min_delta_us, 700);
        assert_eq!(report.stats[s].max_delta_us, 702);
    }
}

/// Regression guard from hardware: sensor #0 reported 1252 µs, a sensor running
/// only ~0.2% slow. Bounding at the nominal 1250 µs ODR period wrongly rejected
/// it. The bound must be the maximum ODR period allowed by the oscillator
/// tolerance in DS-000451, not the nominal FSYNC period.
#[test]
fn real_hardware_delta_just_over_nominal_period_qualifies() {
    use stm32f4_imu_array::sync::{MAX_FSYNC_DELTA_US, ODR_PERIOD_US};
    assert!(
        MAX_FSYNC_DELTA_US > ODR_PERIOD_US,
        "the valid-delta bound must exceed the nominal ODR period"
    );

    let mut acc = QualificationAccumulator::new(MAX_FSYNC_DELTA_US);
    for tick in 0..4u64 {
        for sensor in 0..9u8 {
            // Sensor 0 sits just above the nominal period, as observed on hardware.
            let delta = if sensor == 0 {
                1250 + tick as u16 // 1250..1253, includes the real 1252
            } else {
                300 + tick as u16
            };
            acc.record(sensor, delta).unwrap();
        }
    }
    let report = acc
        .finish(4)
        .expect("a sensor ~0.2% slow must still qualify");
    assert_eq!(report.stats[0].max_delta_us, 1253);
}

/// A delta beyond the oscillator-tolerance envelope is still rejected, so the
/// relaxed bound does not disable the sanity check.
#[test]
fn delta_beyond_oscillator_tolerance_is_still_rejected() {
    use stm32f4_imu_array::sync::MAX_FSYNC_DELTA_US;
    let mut acc = QualificationAccumulator::new(MAX_FSYNC_DELTA_US);
    for tick in 0..3u64 {
        for sensor in 0..9u8 {
            let delta = if sensor == 5 && tick == 2 {
                1400 // far beyond any legitimate ODR period
            } else {
                400 + tick as u16
            };
            acc.record(sensor, delta).unwrap();
        }
    }
    match acc.finish(3) {
        Err(QualificationError::DeltaOutOfRange {
            sensor,
            observed_us,
            limit_us,
        }) => {
            assert_eq!(sensor, 5);
            assert_eq!(observed_us, 1400);
            assert_eq!(limit_us, MAX_FSYNC_DELTA_US);
        }
        other => panic!("expected DeltaOutOfRange, got {other:?}"),
    }
}
