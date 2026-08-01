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

/// Maximum allowed skew between sensors in microseconds.
pub const MAX_SKEW_US: u64 = 10;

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

// ──────────────────────────────────────────────────────────────────────────────
// Qualification result type (bridges QualificationAccumulator → state machine)
// ──────────────────────────────────────────────────────────────────────────────

/// Outcome of the sync qualification process.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum QualificationOutcome {
    /// All sensors passed within skew limit.
    Passed { skew_us: u64 },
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
    EventCountMismatch { sensor: u8 },
    SkewExceeded { observed_us: u64 },
    SensorReadError { sensor: u8 },
}

/// Evaluate a completed `QualificationAccumulator` against the expected event count.
///
/// Returns a `QualificationOutcome` that the state machine can act on.
pub fn evaluate_accumulator(
    acc: &QualificationAccumulator,
    expected_events: u64,
) -> QualificationOutcome {
    match acc.finish(expected_events) {
        Ok(report) => QualificationOutcome::Passed {
            skew_us: report.skew_us,
        },
        Err(e) => {
            let reason = match e {
                QualificationError::MissingSensor(s) => QualificationFailReason::MissingSensor(s),
                QualificationError::EventCountMismatch { sensor, .. } => {
                    QualificationFailReason::EventCountMismatch { sensor }
                }
                QualificationError::SkewExceeded { observed_us, .. } => {
                    QualificationFailReason::SkewExceeded { observed_us }
                }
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
