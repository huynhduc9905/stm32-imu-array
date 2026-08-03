// V1 wire protocol — legacy 40-byte format for diagnostic/compatibility use only.
// Production telemetry uses V2 (70-byte) from the library's protocol module.
// This module is only compiled into the ARM binary via `mod protocol_v1;` in main.rs.

use crate::fusion::FusedImuData;

pub const SYNC_BYTES: [u8; 2] = [0xAA, 0x55];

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
