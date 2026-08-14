use crate::icm42670::RawImuSample;

pub struct FusedImuData {
    pub accel_fused: [f32; 3],
    pub gyro_fused: [f32; 3],
}

pub struct ArrayFusionEngine {
    accel_scale_inv_n: f32,
    gyro_scale_inv_n: f32,
}

impl ArrayFusionEngine {
    pub fn new() -> Self {
        // Accel scale for 16g range: (16.0 * 9.80665) / 32768.0
        let accel_lsb = 0.0047884f32;
        // Gyro scale for 2000 dps range in rad/s: nominal 16.4 LSB/dps per TDK DS-000451 Table 2.1
        let gyro_lsb = (core::f32::consts::PI / 180.0f32) / 16.4f32;
        let inv_n = 1.0f32 / 9.0f32;

        Self {
            accel_scale_inv_n: accel_lsb * inv_n,
            gyro_scale_inv_n: gyro_lsb * inv_n,
        }
    }

    #[inline(always)]
    pub fn fuse(&self, samples: &[RawImuSample; 9]) -> FusedImuData {
        let mut ax_sum = 0i32;
        let mut ay_sum = 0i32;
        let mut az_sum = 0i32;

        let mut gx_sum = 0i32;
        let mut gy_sum = 0i32;
        let mut gz_sum = 0i32;

        for s in samples.iter() {
            ax_sum += s.accel_raw[0] as i32;
            ay_sum += s.accel_raw[1] as i32;
            az_sum += s.accel_raw[2] as i32;

            gx_sum += s.gyro_raw[0] as i32;
            gy_sum += s.gyro_raw[1] as i32;
            gz_sum += s.gyro_raw[2] as i32;
        }

        FusedImuData {
            accel_fused: [
                ax_sum as f32 * self.accel_scale_inv_n,
                ay_sum as f32 * self.accel_scale_inv_n,
                az_sum as f32 * self.accel_scale_inv_n,
            ],
            gyro_fused: [
                gx_sum as f32 * self.gyro_scale_inv_n,
                gy_sum as f32 * self.gyro_scale_inv_n,
                gz_sum as f32 * self.gyro_scale_inv_n,
            ],
        }
    }
}
