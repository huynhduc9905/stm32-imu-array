use stm32f4_imu_array::qualification::{
    FsyncObservation, QualificationAccumulator, QualificationError,
};

#[test]
fn all_nine_observations_within_ten_us_qualify() {
    let mut q = QualificationAccumulator::new(10);
    for sensor in 0..9u8 {
        q.record(
            sensor,
            FsyncObservation {
                event_count: 4_800_000,
                tag_us: 1_250_000 + sensor as u64,
            },
        )
        .unwrap();
    }
    let report = q.finish(4_800_000).unwrap();
    assert_eq!(report.event_count, 4_800_000);
    assert_eq!(report.min_tag_us, 1_250_000);
    assert_eq!(report.max_tag_us, 1_250_008);
    assert_eq!(report.skew_us, 8);
    assert_eq!(report.tags.len(), 9);
}

#[test]
fn missing_sensor_blocks_qualification() {
    let mut q = QualificationAccumulator::new(10);
    for sensor in 0..8u8 {
        q.record(
            sensor,
            FsyncObservation {
                event_count: 100,
                tag_us: 1_000,
            },
        )
        .unwrap();
    }
    assert_eq!(q.finish(100), Err(QualificationError::MissingSensor(8)));
}

#[test]
fn event_count_mismatch_blocks_qualification() {
    let mut q = QualificationAccumulator::new(10);
    for sensor in 0..9u8 {
        let count = if sensor == 5 { 99 } else { 100 };
        q.record(
            sensor,
            FsyncObservation {
                event_count: count,
                tag_us: 1_000,
            },
        )
        .unwrap();
    }
    assert_eq!(
        q.finish(100),
        Err(QualificationError::EventCountMismatch {
            sensor: 5,
            expected: 100,
            actual: 99,
        })
    );
}

#[test]
fn skew_exceeded_blocks_qualification() {
    let mut q = QualificationAccumulator::new(10);
    for sensor in 0..9u8 {
        let tag = if sensor == 8 { 1_011 } else { 1_000 };
        q.record(
            sensor,
            FsyncObservation {
                event_count: 100,
                tag_us: tag,
            },
        )
        .unwrap();
    }
    assert_eq!(
        q.finish(100),
        Err(QualificationError::SkewExceeded {
            observed_us: 11,
            limit_us: 10,
        })
    );
}

#[test]
fn invalid_sensor_index_rejected() {
    let mut q = QualificationAccumulator::new(10);
    let result = q.record(
        9,
        FsyncObservation {
            event_count: 100,
            tag_us: 1_000,
        },
    );
    assert_eq!(result, Err(QualificationError::InvalidSensor(9)));
}

#[test]
fn exact_skew_at_limit_passes() {
    let mut q = QualificationAccumulator::new(10);
    for sensor in 0..9u8 {
        let tag = 1_000 + sensor as u64; // max skew = 8, under the limit of 10
        q.record(
            sensor,
            FsyncObservation {
                event_count: 100,
                tag_us: tag,
            },
        )
        .unwrap();
    }
    assert!(q.finish(100).is_ok());
}

#[test]
fn exact_skew_equals_limit_passes() {
    let mut q = QualificationAccumulator::new(10);
    for sensor in 0..9u8 {
        // Skew will be exactly 10 — at the limit, should pass (<=)
        let tag = if sensor == 0 {
            1_000
        } else if sensor == 8 {
            1_010
        } else {
            1_005
        };
        q.record(
            sensor,
            FsyncObservation {
                event_count: 100,
                tag_us: tag,
            },
        )
        .unwrap();
    }
    assert!(q.finish(100).is_ok());
}
