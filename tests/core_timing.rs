use stm32f4_imu_array::timing::{elapsed_cycles, TimingBudget};

#[test]
fn elapsed_cycles_handles_u32_wrap() {
    assert_eq!(elapsed_cycles(u32::MAX - 5, 3), 9);
}

#[test]
fn budget_rejects_a_slow_sweep_or_handoff() {
    let budget = TimingBudget::phase1();
    assert!(budget.accepts(500, 750));
    assert!(!budget.accepts(501, 750));
    assert!(!budget.accepts(500, 751));
}

// --- Skipped-period detection (PeriodMonitor) ---

use stm32f4_imu_array::timing::PeriodMonitor;

const PERIOD_US: u64 = 1_250;

#[test]
fn first_observation_never_reports_a_gap() {
    let mut m = PeriodMonitor::new(PERIOD_US);
    assert_eq!(m.observe(600_090_120), Ok(()));
}

#[test]
fn nominal_cadence_is_accepted() {
    let mut m = PeriodMonitor::new(PERIOD_US);
    let mut t = 600_090_120u64;
    for _ in 0..1000 {
        assert_eq!(m.observe(t), Ok(()));
        t += PERIOD_US;
    }
}

/// The ±2 µs pairs seen on hardware (1252 then 1248) are timer quantization and
/// must not be treated as skipped periods.
#[test]
fn benign_timer_jitter_is_accepted() {
    let mut m = PeriodMonitor::new(PERIOD_US);
    let deltas = [1250u64, 1252, 1248, 1251, 1249, 1250];
    let mut t = 600_505_120u64;
    assert_eq!(m.observe(t), Ok(()));
    for d in deltas {
        t += d;
        assert_eq!(m.observe(t), Ok(()), "delta {d} must be accepted");
    }
}

/// Regression guard for the hardware observation: a 12.64 ms stall produced no
/// deadline fault at all.
#[test]
fn twelve_millisecond_stall_is_reported() {
    let mut m = PeriodMonitor::new(PERIOD_US);
    assert_eq!(m.observe(646_853_870), Ok(()));
    assert_eq!(m.observe(646_866_510), Err(12_640));
}

#[test]
fn a_single_skipped_period_is_reported() {
    let mut m = PeriodMonitor::new(PERIOD_US);
    assert_eq!(m.observe(1_000_000), Ok(()));
    // One period skipped entirely -> gap of two periods.
    assert_eq!(m.observe(1_000_000 + 2 * PERIOD_US), Err(2 * PERIOD_US));
}

#[test]
fn gap_at_the_threshold_is_accepted_and_just_beyond_is_not() {
    let m = PeriodMonitor::new(PERIOD_US);
    let limit = m.max_gap_us();
    assert_eq!(limit, 1_875);

    let mut at = PeriodMonitor::new(PERIOD_US);
    assert_eq!(at.observe(0), Ok(()));
    assert_eq!(at.observe(limit), Ok(()));

    let mut beyond = PeriodMonitor::new(PERIOD_US);
    assert_eq!(beyond.observe(0), Ok(()));
    assert_eq!(beyond.observe(limit + 1), Err(limit + 1));
}

/// The catch-up burst after a stall is closely spaced, which is not itself a
/// skipped period; only the stall gap is reported.
#[test]
fn catch_up_burst_after_stall_reports_only_the_stall() {
    let mut m = PeriodMonitor::new(PERIOD_US);
    assert_eq!(m.observe(646_853_870), Ok(()));
    assert_eq!(m.observe(646_866_510), Err(12_640));
    // Observed 162 µs spacing while the ticker caught up.
    assert_eq!(m.observe(646_866_672), Ok(()));
    assert_eq!(m.observe(646_866_834), Ok(()));
}
