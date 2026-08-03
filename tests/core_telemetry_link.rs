use stm32f4_imu_array::model::FaultCode;
use stm32f4_imu_array::telemetry_link::{frame_chunks, FrameAction, UsbLinkPolicy, WriteOutcome};

#[test]
fn discards_when_not_connected() {
    let mut p = UsbLinkPolicy::new();
    assert!(matches!(p.next_action(false), FrameAction::Discard));
}

#[test]
fn attempts_when_connected() {
    let mut p = UsbLinkPolicy::new();
    assert!(matches!(p.next_action(true), FrameAction::Attempt));
}

#[test]
fn ok_write_keeps_streaming_without_fault() {
    let mut p = UsbLinkPolicy::new();
    p.next_action(true);
    assert_eq!(p.on_write(WriteOutcome::Ok), None);
    assert!(matches!(p.next_action(true), FrameAction::Attempt));
}

#[test]
fn disconnect_returns_to_discarding_without_fault() {
    let mut p = UsbLinkPolicy::new();
    p.next_action(true);
    assert_eq!(p.on_write(WriteOutcome::Disconnected), None);
    assert!(matches!(p.next_action(false), FrameAction::Discard));
}

#[test]
fn stall_while_connected_latches_usb_fault() {
    let mut p = UsbLinkPolicy::new();
    p.next_action(true);
    assert_eq!(p.on_write(WriteOutcome::Timeout), Some(FaultCode::Usb));
}

#[test]
fn seventy_byte_frame_splits_into_64_and_6() {
    let frame = [0u8; 70];
    let sizes: heapless::Vec<usize, 4> = frame_chunks(&frame).map(|c| c.len()).collect();
    assert_eq!(&sizes[..], &[64, 6]);
}
