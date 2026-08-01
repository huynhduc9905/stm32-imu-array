// ARM binary context: original V1 serialize_packet for firmware use.
// This code is compiled only when building the ARM binary (main.rs includes this as `mod protocol`).
#[cfg(target_arch = "arm")]
use crate::fusion::FusedImuData;

#[cfg(target_arch = "arm")]
pub const SYNC_BYTES: [u8; 2] = [0xAA, 0x55];

#[cfg(target_arch = "arm")]
#[inline(always)]
pub fn serialize_packet(seq: u32, timestamp_us: u64, fused: &FusedImuData, buf: &mut [u8; 40]) {
    buf[0..2].copy_from_slice(&SYNC_BYTES);
    buf[2..6].copy_from_slice(&seq.to_le_bytes());
    buf[6..14].copy_from_slice(&timestamp_us.to_le_bytes());

    buf[14..18].copy_from_slice(&fused.accel_fused[0].to_le_bytes());
    buf[18..22].copy_from_slice(&fused.accel_fused[1].to_le_bytes());
    buf[22..26].copy_from_slice(&fused.accel_fused[2].to_le_bytes());

    buf[26..30].copy_from_slice(&fused.gyro_fused[0].to_le_bytes());
    buf[30..34].copy_from_slice(&fused.gyro_fused[1].to_le_bytes());
    buf[34..38].copy_from_slice(&fused.gyro_fused[2].to_le_bytes());

    let crc = compute_crc16(&buf[0..38]);
    buf[38..40].copy_from_slice(&crc.to_le_bytes());
}

#[cfg(target_arch = "arm")]
#[inline(always)]
fn compute_crc16(data: &[u8]) -> u16 {
    let mut crc = 0xFFFFu16;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

// Host (non-ARM) context: V2 model-based protocol for library use and testing.
#[cfg(not(target_arch = "arm"))]
use crate::model::{
    CalibrationState, Counters, FaultCode, FrameType, StreamState, SyncState, TelemetryFrame,
    TimingMetrics,
};

#[cfg(not(target_arch = "arm"))]
pub const FRAME_LEN: usize = 70;
#[cfg(not(target_arch = "arm"))]
pub const SYNC_WORD: [u8; 2] = [0xAA, 0x55];
#[cfg(not(target_arch = "arm"))]
pub const VERSION: u8 = 2;

#[cfg(not(target_arch = "arm"))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ProtocolError {
    BadSync,
    UnsupportedVersion,
    BadEnumByte(&'static str, u8),
    CrcMismatch { expected: u16, actual: u16 },
}

#[cfg(not(target_arch = "arm"))]
pub fn serialize_v2(frame: &TelemetryFrame, buf: &mut [u8; FRAME_LEN]) {
    buf[0] = SYNC_WORD[0];
    buf[1] = SYNC_WORD[1];
    buf[2] = VERSION;
    buf[3] = frame.frame_type as u8;
    buf[4..8].copy_from_slice(&frame.sequence.to_le_bytes());
    buf[8..16].copy_from_slice(&frame.event_timestamp_us.to_le_bytes());
    buf[16] = frame.stream_state as u8;
    buf[17] = frame.sync_state as u8;
    buf[18] = frame.calibration_state as u8;
    buf[19] = frame.fault as u8;
    buf[20..24].copy_from_slice(&frame.timing.sweep_cycles.to_le_bytes());
    buf[24..28].copy_from_slice(&frame.timing.event_to_queue_cycles.to_le_bytes());
    buf[28..32].copy_from_slice(&frame.counters.deadline_overruns.to_le_bytes());
    buf[32..36].copy_from_slice(&frame.counters.spi_errors.to_le_bytes());
    buf[36..40].copy_from_slice(&frame.counters.queue_overflows.to_le_bytes());
    buf[40..44].copy_from_slice(&frame.counters.uart_errors.to_le_bytes());
    buf[44..48].copy_from_slice(&frame.accel_mps2[0].to_le_bytes());
    buf[48..52].copy_from_slice(&frame.accel_mps2[1].to_le_bytes());
    buf[52..56].copy_from_slice(&frame.accel_mps2[2].to_le_bytes());
    buf[56..60].copy_from_slice(&frame.gyro_rps[0].to_le_bytes());
    buf[60..64].copy_from_slice(&frame.gyro_rps[1].to_le_bytes());
    buf[64..68].copy_from_slice(&frame.gyro_rps[2].to_le_bytes());
    let crc = crc16_ccitt(&buf[0..68]);
    buf[68..70].copy_from_slice(&crc.to_le_bytes());
}

#[cfg(not(target_arch = "arm"))]
pub fn decode_v2(buf: &[u8; FRAME_LEN]) -> Result<TelemetryFrame, ProtocolError> {
    if buf[0] != SYNC_WORD[0] || buf[1] != SYNC_WORD[1] {
        return Err(ProtocolError::BadSync);
    }
    if buf[2] != VERSION {
        return Err(ProtocolError::UnsupportedVersion);
    }
    let expected_crc = crc16_ccitt(&buf[0..68]);
    let actual_crc = u16::from_le_bytes([buf[68], buf[69]]);
    if expected_crc != actual_crc {
        return Err(ProtocolError::CrcMismatch {
            expected: expected_crc,
            actual: actual_crc,
        });
    }

    let frame_type = match buf[3] {
        0 => FrameType::Sample,
        1 => FrameType::Status,
        2 => FrameType::Fault,
        v => return Err(ProtocolError::BadEnumByte("frame_type", v)),
    };
    let stream_state = match buf[16] {
        0 => StreamState::Boot,
        1 => StreamState::SensorInit,
        2 => StreamState::SyncQualification,
        3 => StreamState::Streaming,
        4 => StreamState::Fault,
        v => return Err(ProtocolError::BadEnumByte("stream_state", v)),
    };
    let sync_state = match buf[17] {
        0 => SyncState::Unproven,
        1 => SyncState::Qualified,
        2 => SyncState::Failed,
        v => return Err(ProtocolError::BadEnumByte("sync_state", v)),
    };
    let calibration_state = match buf[18] {
        0 => CalibrationState::UncalibratedTimingRelease,
        v => return Err(ProtocolError::BadEnumByte("calibration_state", v)),
    };
    let fault = match buf[19] {
        0 => FaultCode::None,
        1 => FaultCode::Init,
        2 => FaultCode::RegisterReadback,
        3 => FaultCode::Sync,
        4 => FaultCode::Spi,
        5 => FaultCode::Deadline,
        6 => FaultCode::QueueOverflow,
        7 => FaultCode::Uart,
        8 => FaultCode::Watchdog,
        v => return Err(ProtocolError::BadEnumByte("fault_code", v)),
    };

    let sequence = u32::from_le_bytes([buf[4], buf[5], buf[6], buf[7]]);
    let event_timestamp_us = u64::from_le_bytes([
        buf[8], buf[9], buf[10], buf[11], buf[12], buf[13], buf[14], buf[15],
    ]);
    let sweep_cycles = u32::from_le_bytes([buf[20], buf[21], buf[22], buf[23]]);
    let event_to_queue_cycles = u32::from_le_bytes([buf[24], buf[25], buf[26], buf[27]]);
    let deadline_overruns = u32::from_le_bytes([buf[28], buf[29], buf[30], buf[31]]);
    let spi_errors = u32::from_le_bytes([buf[32], buf[33], buf[34], buf[35]]);
    let queue_overflows = u32::from_le_bytes([buf[36], buf[37], buf[38], buf[39]]);
    let uart_errors = u32::from_le_bytes([buf[40], buf[41], buf[42], buf[43]]);

    let accel_mps2 = [
        f32::from_le_bytes([buf[44], buf[45], buf[46], buf[47]]),
        f32::from_le_bytes([buf[48], buf[49], buf[50], buf[51]]),
        f32::from_le_bytes([buf[52], buf[53], buf[54], buf[55]]),
    ];
    let gyro_rps = [
        f32::from_le_bytes([buf[56], buf[57], buf[58], buf[59]]),
        f32::from_le_bytes([buf[60], buf[61], buf[62], buf[63]]),
        f32::from_le_bytes([buf[64], buf[65], buf[66], buf[67]]),
    ];

    Ok(TelemetryFrame {
        frame_type,
        sequence,
        event_timestamp_us,
        stream_state,
        sync_state,
        calibration_state,
        fault,
        timing: TimingMetrics {
            sweep_cycles,
            event_to_queue_cycles,
        },
        counters: Counters {
            deadline_overruns,
            spi_errors,
            queue_overflows,
            uart_errors,
        },
        accel_mps2,
        gyro_rps,
    })
}

#[cfg(not(target_arch = "arm"))]
pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc = 0xFFFFu16;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}
