//! PA7/TIM14 800Hz FSYNC generation and qualification orchestration.
//!
//! Timing constants (STM32F405 APB1 timer clock = 84 MHz):
//! - Period: 84_000_000 / 800 = 105_000 ticks
//! - Pulse:  1_050 ticks (1% duty → 12.5 µs pulse width)
//!
//! The `diagnostic-unsynced` feature allows streaming after qualification failure
//! (every frame carries `SyncState::Unproven`). This feature must NOT be enabled
//! for production acceptance.

use crate::model::{FaultCode, SyncState};
use crate::qualification::{QualificationAccumulator, QualificationError};

// ──────────────────────────────────────────────────────────────────────────────
// Hardware timing constants — exact for STM32F405 APB1 timer clock at 84 MHz
// ──────────────────────────────────────────────────────────────────────────────

/// APB1 timer clock frequency in Hz.
pub const APB1_TIMER_CLK_HZ: u32 = 84_000_000;

/// Target FSYNC frequency in Hz.
pub const FSYNC_FREQ_HZ: u32 = 800;

/// TIM14 auto-reload period in ticks: 84_000_000 / 800 = 105_000.
pub const TIM14_PERIOD_TICKS: u32 = APB1_TIMER_CLK_HZ / FSYNC_FREQ_HZ;

/// TIM14 CH1 pulse width in ticks: 1% of period = 1_050 ticks = 12.5 µs.
pub const TIM14_PULSE_TICKS: u32 = TIM14_PERIOD_TICKS / 100;

/// Pulse width in microseconds (for documentation/assertions).
pub const PULSE_WIDTH_US: u32 = TIM14_PULSE_TICKS * 1_000_000 / APB1_TIMER_CLK_HZ;

/// 10-minute qualification at 800 Hz: 10 * 60 * 800 = 480_000 events.
pub const QUALIFICATION_EVENTS: u64 = 480_000;

/// One nominal ODR period in microseconds at the 800 Hz sampling rate.
pub const ODR_PERIOD_US: u16 = 1_250;

/// Upper bound for a valid `TMST_FSYNC` reading, in microseconds.
///
/// The reading is the interval from the FSYNC rising edge to the sensor's
/// **next ODR sample**, so it is bounded by that sensor's own ODR period, not
/// by the FSYNC period. The STM32 generates FSYNC at an accurate 800 Hz, but
/// each ICM-42670-P derives its ODR from its own internal oscillator, and per
/// DS-000451 (A.C. characteristics, "Internal Clock Source") that oscillator
/// has ±1% initial tolerance at 25 °C plus ±1% variation over −40..+85 °C with
/// the gyro active. A sensor clocking up to 2% slow therefore has a period of
/// 1250 × 1.02 = 1275 µs, and a delta just under that is perfectly valid.
///
/// Using the nominal 1250 µs here instead rejected real hardware: sensor #0
/// reported 1252 µs, which is a sensor running only ~0.2% slow.
pub const MAX_FSYNC_DELTA_US: u16 = 1_275;

// ──────────────────────────────────────────────────────────────────────────────
// Compile-time assertions
// ──────────────────────────────────────────────────────────────────────────────

const _: () = assert!(
    TIM14_PERIOD_TICKS == 105_000,
    "Period must be exactly 105000 ticks"
);
const _: () = assert!(
    TIM14_PULSE_TICKS == 1_050,
    "Pulse must be exactly 1050 ticks"
);
const _: () = assert!(QUALIFICATION_EVENTS == 480_000, "Must be 10min × 800Hz");
const _: () = assert!(
    ODR_PERIOD_US as u32 == 1_000_000 / FSYNC_FREQ_HZ,
    "ODR period must be the exact 800 Hz period in microseconds"
);

// ──────────────────────────────────────────────────────────────────────────────
// Qualification result type (bridges QualificationAccumulator → state machine)
// ──────────────────────────────────────────────────────────────────────────────

/// Outcome of the sync qualification process.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum QualificationOutcome {
    /// Every sensor observed a live, in-range FSYNC delta.
    ///
    /// `phase_spread_us` is informational: it records how far apart the
    /// sensors' FSYNC→ODR phases were. It is expected to be large (hundreds of
    /// µs) because ICM-42670-P has no CLKIN and each sensor runs on its own
    /// oscillator, so it is never a pass/fail criterion.
    Passed { phase_spread_us: u16 },
    /// Qualification failed — maps to FaultCode::Sync.
    Failed {
        fault: FaultCode,
        reason: QualificationFailReason,
    },
}

/// Reason for qualification failure.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum QualificationFailReason {
    MissingSensor(u8),
    SampleCountMismatch {
        sensor: u8,
    },
    /// The sensor never captured a FSYNC edge — the shared FSYNC line does not
    /// reach it.
    FsyncNotObserved {
        sensor: u8,
    },
    /// A delta was at or beyond one ODR period, so it is not a valid interval.
    DeltaOutOfRange {
        sensor: u8,
        observed_us: u16,
    },
    /// The delta never changed, so the timestamp register is frozen rather
    /// than perfectly synchronized.
    DeltaNotVarying {
        sensor: u8,
        stuck_at_us: u16,
    },
    SensorReadError {
        sensor: u8,
    },
}

/// Evaluate a completed `QualificationAccumulator` against the expected sample count.
///
/// Returns a `QualificationOutcome` that the state machine can act on.
pub fn evaluate_accumulator(
    acc: &QualificationAccumulator,
    expected_events: u64,
) -> QualificationOutcome {
    match acc.finish(expected_events) {
        Ok(report) => QualificationOutcome::Passed {
            phase_spread_us: report.phase_spread_us,
        },
        Err(e) => {
            let reason = match e {
                QualificationError::MissingSensor(s) => QualificationFailReason::MissingSensor(s),
                QualificationError::SampleCountMismatch { sensor, .. } => {
                    QualificationFailReason::SampleCountMismatch { sensor }
                }
                QualificationError::FsyncNotObserved { sensor } => {
                    QualificationFailReason::FsyncNotObserved { sensor }
                }
                QualificationError::DeltaOutOfRange {
                    sensor,
                    observed_us,
                    ..
                } => QualificationFailReason::DeltaOutOfRange {
                    sensor,
                    observed_us,
                },
                QualificationError::DeltaNotVarying {
                    sensor,
                    stuck_at_us,
                } => QualificationFailReason::DeltaNotVarying {
                    sensor,
                    stuck_at_us,
                },
                QualificationError::InvalidSensor(s) => QualificationFailReason::MissingSensor(s),
            };
            QualificationOutcome::Failed {
                fault: FaultCode::Sync,
                reason,
            }
        }
    }
}

/// Determine the `SyncState` to use after qualification, respecting the
/// `diagnostic-unsynced` feature flag.
///
/// - On success: always `Qualified`.
/// - On failure without `diagnostic-unsynced`: `Failed` (firmware enters Fault).
/// - On failure with `diagnostic-unsynced`: `Unproven` (diagnostic bypass).
pub fn sync_state_after_qualification(outcome: &QualificationOutcome) -> SyncState {
    match outcome {
        QualificationOutcome::Passed { .. } => SyncState::Qualified,
        QualificationOutcome::Failed { .. } => {
            if cfg!(feature = "diagnostic-unsynced") {
                SyncState::Unproven
            } else {
                SyncState::Failed
            }
        }
    }
}

/// Returns true if streaming is allowed given the qualification outcome.
///
/// Streaming is allowed if:
/// - Qualification passed, OR
/// - `diagnostic-unsynced` feature is enabled (diagnostic bypass)
pub fn streaming_allowed(outcome: &QualificationOutcome) -> bool {
    match outcome {
        QualificationOutcome::Passed { .. } => true,
        QualificationOutcome::Failed { .. } => cfg!(feature = "diagnostic-unsynced"),
    }
}

// ──────────────────────────────────────────────────────────────────────────────
// TIM14/PA7 hardware adapter (ARM-only)
// ──────────────────────────────────────────────────────────────────────────────

/// PA7/TIM14 PWM adapter for FSYNC generation.
///
/// On real hardware this wraps embassy-stm32's SimplePwm for TIM14 CH1.
/// The adapter starts the PWM channel and holds the handle for the firmware lifetime.
#[cfg(target_arch = "arm")]
pub struct SyncGenerator {
    // Embassy SimplePwm handle — retained for firmware lifetime.
    // The exact type depends on the resolved embassy-stm32 0.1.0 API.
    // If API names differ, a compile-only spike will surface the correct form.
    _pwm: embassy_stm32::timer::simple_pwm::SimplePwm<'static, embassy_stm32::peripherals::TIM14>,
}

#[cfg(target_arch = "arm")]
impl SyncGenerator {
    /// Initialize and start the 800 Hz PWM on PA7 via TIM14 CH1.
    ///
    /// The caller must pass ownership of the TIM14 peripheral and PA7 pin.
    pub fn start_800hz_pa7(
        timer: embassy_stm32::peripherals::TIM14,
        pa7: embassy_stm32::peripherals::PA7,
    ) -> Self {
        use embassy_stm32::time::Hertz;
        use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
        use embassy_stm32::timer::Channel;

        let ch1_pin = PwmPin::new_ch1(pa7, embassy_stm32::gpio::OutputType::PushPull);
        let mut pwm = SimplePwm::new(
            timer,
            Some(ch1_pin),
            None,
            None,
            None,
            Hertz(FSYNC_FREQ_HZ),
            embassy_stm32::timer::CountingMode::EdgeAlignedUp,
        );

        // Set duty to produce the exact pulse width
        let max_duty = pwm.get_max_duty();
        let duty = max_duty / 100; // 1% duty cycle = 1050/105000
        pwm.set_duty(Channel::Ch1, duty);
        pwm.enable(Channel::Ch1);

        Self { _pwm: pwm }
    }

    /// Return the current monotonic timestamp in microseconds.
    ///
    /// This uses the embassy-time `Instant` API which is driven by TIM2 (the time-driver).
    /// The returned value is the system time at which the caller samples the FSYNC state,
    /// providing the host-comparable observation timestamp for qualification.
    #[inline]
    pub fn event_timestamp_us() -> u64 {
        embassy_time::Instant::now().as_micros()
    }
}

// ──────────────────────────────────────────────────────────────────────────────
// Qualification controller — testable decision logic extracted from main loop
// ──────────────────────────────────────────────────────────────────────────────

/// Result from a single qualification tick (reading one sensor's FSYNC observation).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TickResult {
    /// Observation recorded successfully for the given sensor.
    Recorded { sensor: u8 },
    /// A sensor read error occurred during qualification.
    SensorReadError { sensor: u8 },
}

/// Orchestrates the qualification process decisions.
///
/// This is a pure state container: it tracks how many events have been observed
/// and whether a sensor read error has occurred. The actual I/O is performed by
/// the caller (main loop), which feeds results back into this controller.
pub struct QualificationController {
    pub events_observed: u64,
    pub expected_events: u64,
    pub sensor_read_error: Option<u8>,
}

impl QualificationController {
    /// Create a new qualification controller for the given expected event count.
    pub fn new(expected_events: u64) -> Self {
        Self {
            events_observed: 0,
            expected_events,
            sensor_read_error: None,
        }
    }

    /// Record a successful tick (one FSYNC event observed from all sensors).
    pub fn tick_success(&mut self) {
        self.events_observed += 1;
    }

    /// Record a sensor read error during qualification.
    pub fn tick_sensor_error(&mut self, sensor: u8) {
        if self.sensor_read_error.is_none() {
            self.sensor_read_error = Some(sensor);
        }
    }

    /// Returns true when enough events have been collected to evaluate.
    pub fn is_complete(&self) -> bool {
        self.events_observed >= self.expected_events || self.sensor_read_error.is_some()
    }

    /// Returns true if a sensor read error aborted qualification early.
    pub fn has_sensor_error(&self) -> bool {
        self.sensor_read_error.is_some()
    }
}
