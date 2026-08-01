//! Pure FSYNC qualification logic.
//!
//! Accumulates one observation per sensor (9 total), then validates:
//! - All sensors reported
//! - Event counts match the expected value
//! - Timestamp skew is within the configured limit

/// A single FSYNC timestamp observation from one sensor.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct FsyncObservation {
    /// Number of FSYNC events the sensor has counted.
    pub event_count: u64,
    /// Timestamp tag in microseconds (monotonically comparable).
    pub tag_us: u64,
}

/// Errors from the qualification process.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum QualificationError {
    /// A sensor slot was never populated.
    MissingSensor(u8),
    /// A sensor's event count does not match the expected value.
    EventCountMismatch {
        sensor: u8,
        expected: u64,
        actual: u64,
    },
    /// The max-min timestamp skew exceeded the configured limit.
    SkewExceeded { observed_us: u64, limit_us: u64 },
    /// An invalid sensor index was provided (must be 0..=8).
    InvalidSensor(u8),
}

/// Successful qualification result.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct QualificationReport {
    /// The validated event count (same across all sensors).
    pub event_count: u64,
    /// Minimum tag across all nine sensors.
    pub min_tag_us: u64,
    /// Maximum tag across all nine sensors.
    pub max_tag_us: u64,
    /// Observed skew (max - min).
    pub skew_us: u64,
    /// All nine tag values, indexed by sensor.
    pub tags: [u64; 9],
}

/// Accumulates FSYNC observations from all nine sensors.
pub struct QualificationAccumulator {
    observations: [Option<FsyncObservation>; 9],
    skew_limit_us: u64,
}

impl QualificationAccumulator {
    /// Create a new accumulator with the given skew limit in microseconds.
    pub fn new(skew_limit_us: u64) -> Self {
        Self {
            observations: [None; 9],
            skew_limit_us,
        }
    }

    /// Record an observation from a specific sensor index (0..=8).
    pub fn record(&mut self, sensor: u8, obs: FsyncObservation) -> Result<(), QualificationError> {
        if sensor > 8 {
            return Err(QualificationError::InvalidSensor(sensor));
        }
        self.observations[sensor as usize] = Some(obs);
        Ok(())
    }

    /// Finalize and validate all observations against the expected event count.
    ///
    /// Returns a `QualificationReport` on success, or the first error encountered.
    /// Error priority: MissingSensor > EventCountMismatch > SkewExceeded.
    pub fn finish(&self, expected_events: u64) -> Result<QualificationReport, QualificationError> {
        let mut tags = [0u64; 9];

        // Check all sensors are present and event counts match
        for i in 0..9u8 {
            match self.observations[i as usize] {
                None => return Err(QualificationError::MissingSensor(i)),
                Some(obs) => {
                    if obs.event_count != expected_events {
                        return Err(QualificationError::EventCountMismatch {
                            sensor: i,
                            expected: expected_events,
                            actual: obs.event_count,
                        });
                    }
                    tags[i as usize] = obs.tag_us;
                }
            }
        }

        // Compute skew
        let min_tag = tags.iter().copied().min().unwrap_or(0);
        let max_tag = tags.iter().copied().max().unwrap_or(0);
        let skew = max_tag - min_tag;

        if skew > self.skew_limit_us {
            return Err(QualificationError::SkewExceeded {
                observed_us: skew,
                limit_us: self.skew_limit_us,
            });
        }

        Ok(QualificationReport {
            event_count: expected_events,
            min_tag_us: min_tag,
            max_tag_us: max_tag,
            skew_us: skew,
            tags,
        })
    }
}
