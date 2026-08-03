use stm32f4_imu_array::model::{
    CalibrationState, Counters, FaultCode, FrameType, StreamState, SyncState, TelemetryFrame,
    TimingMetrics,
};
use stm32f4_imu_array::protocol::{decode_v2, serialize_v2, FRAME_LEN};

fn sample() -> TelemetryFrame {
    TelemetryFrame {
        frame_type: FrameType::Sample,
        sequence: 7,
        event_timestamp_us: 1_250,
        stream_state: StreamState::Streaming,
        sync_state: SyncState::Qualified,
        calibration_state: CalibrationState::UncalibratedTimingRelease,
        fault: FaultCode::None,
        timing: TimingMetrics {
            sweep_cycles: 84_000,
            event_to_queue_cycles: 126_000,
        },
        counters: Counters::default(),
        accel_mps2: [1.0, 2.0, 3.0],
        gyro_rps: [4.0, 5.0, 6.0],
    }
}

#[test]
fn v2_round_trips_a_sample() {
    let frame = sample();
    let mut bytes = [0; 70];
    serialize_v2(&frame, &mut bytes);
    assert_eq!(decode_v2(&bytes), Ok(frame));
}

#[test]
fn v2_rejects_a_crc_corruption() {
    let mut bytes = [0; 70];
    serialize_v2(&sample(), &mut bytes);
    bytes[44] ^= 0x01;
    assert!(decode_v2(&bytes).is_err());
}

#[test]
fn v2_frame_is_70_bytes() {
    assert_eq!(FRAME_LEN, 70);
}

#[test]
fn v2_generates_deterministic_fixture() {
    let frame = sample();
    let mut bytes = [0u8; 70];
    serialize_v2(&frame, &mut bytes);
    // Verify against the checked-in fixture (read-only, no writes)
    let fixture = std::fs::read("host/tests/fixtures/v2_sample.bin")
        .expect("fixture host/tests/fixtures/v2_sample.bin must exist");
    assert_eq!(
        bytes.as_slice(),
        fixture.as_slice(),
        "serialized bytes must match checked-in fixture byte-for-byte"
    );
    // Verify exact known bytes at key offsets
    assert_eq!(&bytes[0..2], &[0xAA, 0x55]); // sync
    assert_eq!(bytes[2], 2); // version
    assert_eq!(bytes[3], 0); // frame_type = Sample
    assert_eq!(&bytes[4..8], &7u32.to_le_bytes()); // sequence
    assert_eq!(&bytes[8..16], &1250u64.to_le_bytes()); // timestamp
    assert_eq!(bytes[16], 3); // stream_state = Streaming
    assert_eq!(bytes[17], 1); // sync_state = Qualified
    assert_eq!(bytes[18], 0); // calibration_state
    assert_eq!(bytes[19], 0); // fault_code = None
}

#[test]
fn v2_rejects_bad_sync() {
    let mut bytes = [0u8; 70];
    serialize_v2(&sample(), &mut bytes);
    bytes[0] = 0x00;
    assert!(matches!(
        decode_v2(&bytes),
        Err(stm32f4_imu_array::protocol::ProtocolError::BadSync)
    ));
}

#[test]
fn v2_rejects_unsupported_version() {
    let mut bytes = [0u8; 70];
    serialize_v2(&sample(), &mut bytes);
    bytes[2] = 99;
    // Recompute CRC to isolate version check
    let crc = stm32f4_imu_array::protocol::crc16_ccitt(&bytes[0..68]);
    bytes[68..70].copy_from_slice(&crc.to_le_bytes());
    assert!(matches!(
        decode_v2(&bytes),
        Err(stm32f4_imu_array::protocol::ProtocolError::UnsupportedVersion)
    ));
}

#[test]
fn v2_rejects_bad_enum_byte() {
    let mut bytes = [0u8; 70];
    serialize_v2(&sample(), &mut bytes);
    bytes[3] = 99; // invalid frame_type
    let crc = stm32f4_imu_array::protocol::crc16_ccitt(&bytes[0..68]);
    bytes[68..70].copy_from_slice(&crc.to_le_bytes());
    assert!(matches!(
        decode_v2(&bytes),
        Err(stm32f4_imu_array::protocol::ProtocolError::BadEnumByte(..))
    ));
}

#[test]
fn fault_code_usb_round_trips() {
    let mut frame = sample();
    frame.frame_type = FrameType::Fault;
    frame.fault = FaultCode::Usb;
    let mut buf = [0u8; FRAME_LEN];
    serialize_v2(&frame, &mut buf);
    let decoded = decode_v2(&buf).expect("decode");
    assert_eq!(decoded.fault, FaultCode::Usb);
}
