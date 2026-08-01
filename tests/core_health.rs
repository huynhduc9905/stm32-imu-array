use stm32f4_imu_array::health::HealthMachine;
use stm32f4_imu_array::model::{FaultCode, StreamState, SyncState};

#[test]
fn sync_failure_latches_fault_and_never_emits_streaming_state() {
    let mut health = HealthMachine::new(2);
    health.on_init_ok();
    health.on_fault(FaultCode::Sync);
    assert_eq!(health.snapshot().state, StreamState::Fault);
    assert_eq!(health.snapshot().sync_state, SyncState::Failed);
    assert_eq!(health.snapshot().latched_fault, FaultCode::Sync);
}

#[test]
fn recovery_is_bounded() {
    let mut health = HealthMachine::new(1);
    health.on_fault(FaultCode::Spi);
    assert!(health.begin_recovery());
    health.on_fault(FaultCode::Spi);
    assert!(!health.begin_recovery());
}

#[test]
fn boot_transitions_through_full_happy_path() {
    let mut health = HealthMachine::new(3);
    assert_eq!(health.snapshot().state, StreamState::Boot);

    health.on_init_ok(); // Boot -> SensorInit
    assert_eq!(health.snapshot().state, StreamState::SensorInit);

    health.on_init_ok(); // SensorInit -> SyncQualification
    assert_eq!(health.snapshot().state, StreamState::SyncQualification);

    health.on_sync_ok(); // SyncQualification -> Streaming
    assert_eq!(health.snapshot().state, StreamState::Streaming);
    assert_eq!(health.snapshot().sync_state, SyncState::Qualified);
}

#[test]
fn on_sample_ok_does_not_clear_latched_fault() {
    let mut health = HealthMachine::new(2);
    health.on_init_ok();
    health.on_init_ok();
    health.on_sync_ok();
    // Now streaming
    health.on_fault(FaultCode::Spi);
    assert_eq!(health.snapshot().latched_fault, FaultCode::Spi);

    // begin recovery and go back to streaming
    health.begin_recovery();
    health.on_init_ok();
    health.on_sync_ok();
    assert_eq!(health.snapshot().state, StreamState::Streaming);
    // latched fault persists
    assert_eq!(health.snapshot().latched_fault, FaultCode::Spi);

    health.on_sample_ok();
    // on_sample_ok must NOT clear latched_fault
    assert_eq!(health.snapshot().latched_fault, FaultCode::Spi);
}

#[test]
fn fault_from_any_non_fault_state_transitions_to_fault() {
    let mut health = HealthMachine::new(3);
    // From Boot
    health.on_fault(FaultCode::Init);
    assert_eq!(health.snapshot().state, StreamState::Fault);
    assert_eq!(health.snapshot().latched_fault, FaultCode::Init);
}

#[test]
fn fault_code_none_does_not_trigger_transition() {
    let mut health = HealthMachine::new(3);
    health.on_init_ok();
    health.on_fault(FaultCode::None);
    // Should remain in SensorInit, not Fault
    assert_eq!(health.snapshot().state, StreamState::SensorInit);
}

#[test]
fn counters_increment_correctly() {
    let mut health = HealthMachine::new(10);
    health.on_fault(FaultCode::QueueOverflow);
    assert_eq!(health.snapshot().counters.queue_overflows, 1);

    health.begin_recovery();
    health.on_fault(FaultCode::Spi);
    assert_eq!(health.snapshot().counters.spi_errors, 1);

    health.begin_recovery();
    health.on_fault(FaultCode::Uart);
    assert_eq!(health.snapshot().counters.uart_errors, 1);

    health.begin_recovery();
    health.on_fault(FaultCode::Deadline);
    assert_eq!(health.snapshot().counters.deadline_overruns, 1);
}

#[test]
fn recovery_resets_to_sensor_init() {
    let mut health = HealthMachine::new(3);
    health.on_init_ok();
    health.on_init_ok();
    health.on_sync_ok();
    // Now Streaming
    health.on_fault(FaultCode::Spi);
    assert_eq!(health.snapshot().state, StreamState::Fault);

    assert!(health.begin_recovery());
    assert_eq!(health.snapshot().state, StreamState::SensorInit);
    assert_eq!(health.snapshot().sync_state, SyncState::Unproven);
}

#[test]
fn on_sync_ok_only_works_in_sync_qualification() {
    let mut health = HealthMachine::new(3);
    // In Boot, on_sync_ok should be no-op
    health.on_sync_ok();
    assert_eq!(health.snapshot().state, StreamState::Boot);

    health.on_init_ok(); // -> SensorInit
    health.on_sync_ok();
    assert_eq!(health.snapshot().state, StreamState::SensorInit);
}

#[test]
fn on_init_ok_only_advances_from_boot_or_sensor_init() {
    let mut health = HealthMachine::new(3);
    health.on_init_ok(); // Boot -> SensorInit
    health.on_init_ok(); // SensorInit -> SyncQualification
    health.on_init_ok(); // SyncQualification: no-op
    assert_eq!(health.snapshot().state, StreamState::SyncQualification);
}
