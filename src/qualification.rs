//! Pure FSYNC qualification logic.
//!
//! # Physical basis
//!
//! Per TDK DS-000451 (ICM-42670-P):
//! - `TMST_FSYNCH`/`TMST_FSYNCL` (0x17/0x18) store "the time delta from the
//!   rising edge of FSYNC to the latest ODR", at 1 µs resolution when
//!   `TMST_CONFIG1.TMST_RES` = 0.
//! - The part has **no CLKIN pin**. Each sensor's ODR is therefore derived from
//!   its own internal oscillator, whose initial tolerance is ±1% with the gyro
//!   active (±3% otherwise).
//!
//! Two consequences drive this module's design:
//!
//! 1. The FSYNC→ODR phase of each sensor is uncorrelated with every other
//!    sensor and drifts continuously. At 800 Hz a 1% frequency difference
//!    slides relative phase by ~12.5 µs per sample, traversing the whole
//!    1250 µs ODR window in ~0.13 s. A tight cross-sensor skew bound is
//!    therefore physically unachievable and is *not* used as a gate.
//!
//! 2. What is both verifiable and actually required for Phase 1 is that the
//!    shared FSYNC line reaches all nine sensors, and that each sensor reports
//!    a live, in-range delta. The host can then place every sample on a common
//!    timeline as `sample_time = fsync_edge_time + delta`, at 1 µs resolution.
//!
//! Accordingly `finish` validates, per sensor:
//! - the sensor reported at all, and reported the expected number of samples;
//! - at least one delta was non-zero (FSYNC physically observed);
//! - every delta was strictly less than one ODR period (value is sane);
//! - the delta changed at least once (the register is refreshing, not frozen).
//!
//! The cross-sensor phase spread is still computed, but only as informational
//! output.

/// Per-sensor FSYNC delta statistics accumulated over a qualification run.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct FsyncSensorStats {
    /// Number of observations recorded for this sensor.
    pub samples: u64,
    /// Smallest delta observed, in microseconds.
    pub min_delta_us: u16,
    /// Largest delta observed, in microseconds.
    pub max_delta_us: u16,
}

/// Errors from the qualification process.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum QualificationError {
    /// A sensor slot was never populated.
    MissingSensor(u8),
    /// A sensor's observation count does not match the expected value.
    SampleCountMismatch {
        sensor: u8,
        expected: u64,
        actual: u64,
    },
    /// Every delta from this sensor was zero, so it never captured a FSYNC
    /// edge. On this board that means the shared FSYNC line does not reach it.
    FsyncNotObserved { sensor: u8 },
    /// A delta was at or beyond one ODR period, so it cannot be a valid
    /// FSYNC→next-ODR interval.
    DeltaOutOfRange {
        sensor: u8,
        observed_us: u16,
        limit_us: u16,
    },
    /// The delta never changed across the whole run. The register is frozen
    /// (for example because the FSYNC tag is never cleared), so the value
    /// carries no timing information and must not be accepted as a pass.
    DeltaNotVarying { sensor: u8, stuck_at_us: u16 },
    /// An invalid sensor index was provided (must be 0..=8).
    InvalidSensor(u8),
}

/// Successful qualification result.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct QualificationReport {
    /// The validated per-sensor observation count.
    pub event_count: u64,
    /// Per-sensor delta statistics, indexed by sensor.
    pub stats: [FsyncSensorStats; 9],
    /// Informational only: spread of the maximum observed delta across
    /// sensors. Expected to be large because the sensors share no clock.
    pub phase_spread_us: u16,
}

/// Accumulates FSYNC delta observations from all nine sensors.
pub struct QualificationAccumulator {
    stats: [Option<FsyncSensorStats>; 9],
    max_valid_delta_us: u16,
}

impl QualificationAccumulator {
    /// Create an accumulator with the maximum valid FSYNC delta in microseconds.
    ///
    /// This is the sensor's worst-case ODR period, i.e. the nominal period
    /// widened by the oscillator tolerance (`MAX_FSYNC_DELTA_US`, 1275 µs at
    /// 800 Hz), not the nominal 1250 µs period.
    pub fn new(max_valid_delta_us: u16) -> Self {
        Self {
            stats: [None; 9],
            max_valid_delta_us,
        }
    }

    /// Record one FSYNC delta observation for a sensor index (0..=8).
    ///
    /// A delta of zero is a legitimate observation meaning "no FSYNC edge
    /// captured yet"; policy is applied in [`Self::finish`].
    pub fn record(&mut self, sensor: u8, delta_us: u16) -> Result<(), QualificationError> {
        if sensor > 8 {
            return Err(QualificationError::InvalidSensor(sensor));
        }
        let slot = &mut self.stats[sensor as usize];
        match slot {
            None => {
                *slot = Some(FsyncSensorStats {
                    samples: 1,
                    min_delta_us: delta_us,
                    max_delta_us: delta_us,
                });
            }
            Some(s) => {
                s.samples += 1;
                if delta_us < s.min_delta_us {
                    s.min_delta_us = delta_us;
                }
                if delta_us > s.max_delta_us {
                    s.max_delta_us = delta_us;
                }
            }
        }
        Ok(())
    }

    /// Finalize and validate all observations.
    ///
    /// Error priority per sensor index, lowest index first: `MissingSensor` >
    /// `SampleCountMismatch` > `FsyncNotObserved` > `DeltaOutOfRange` >
    /// `DeltaNotVarying`.
    pub fn finish(&self, expected_samples: u64) -> Result<QualificationReport, QualificationError> {
        let mut stats = [FsyncSensorStats::default(); 9];

        for i in 0..9u8 {
            let s = match self.stats[i as usize] {
                None => return Err(QualificationError::MissingSensor(i)),
                Some(s) => s,
            };

            if s.samples != expected_samples {
                return Err(QualificationError::SampleCountMismatch {
                    sensor: i,
                    expected: expected_samples,
                    actual: s.samples,
                });
            }

            // Never captured a FSYNC edge at all.
            if s.max_delta_us == 0 {
                return Err(QualificationError::FsyncNotObserved { sensor: i });
            }

            // A FSYNC→next-ODR interval is strictly inside one ODR period.
            if s.max_delta_us >= self.max_valid_delta_us {
                return Err(QualificationError::DeltaOutOfRange {
                    sensor: i,
                    observed_us: s.max_delta_us,
                    limit_us: self.max_valid_delta_us,
                });
            }

            // A register that never changes is stale, not perfectly synced.
            if s.min_delta_us == s.max_delta_us {
                return Err(QualificationError::DeltaNotVarying {
                    sensor: i,
                    stuck_at_us: s.max_delta_us,
                });
            }

            stats[i as usize] = s;
        }

        // Informational spread across sensors.
        let max_of_max = stats.iter().map(|s| s.max_delta_us).max().unwrap_or(0);
        let min_of_max = stats.iter().map(|s| s.max_delta_us).min().unwrap_or(0);

        Ok(QualificationReport {
            event_count: expected_samples,
            stats,
            phase_spread_us: max_of_max - min_of_max,
        })
    }
}
