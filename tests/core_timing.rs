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
