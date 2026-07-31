use crate::icm42670::RawImuSample;

pub struct FusedImuData {
    pub accel_fused: [f32; 3],
    pub gyro_fused: [f32; 3],
}

pub struct ArrayFusionEngine {
    accel_scales: [f32; 9],
    gyro_scales: [f32; 9],
}

impl Default for ArrayFusionEngine {
    fn default() -> Self {
        Self::new()
    }
}

impl ArrayFusionEngine {
    pub fn new() -> Self {
        // Accel scale for 16g range: (16.0 * 9.80665) / 32768.0
        let accel_lsb = 0.0047884f32;
        // Gyro scale for 2000 dps range in rad/s: (2000.0 * PI / 180.0) / 32768.0
        let gyro_lsb = 0.00106526f32;

        Self {
            accel_scales: [accel_lsb; 9],
            gyro_scales: [gyro_lsb; 9],
        }
    }

    pub fn fuse(&self, samples: &[RawImuSample; 9]) -> FusedImuData {
        let mut ax_sum = 0.0f32;
        let mut ay_sum = 0.0f32;
        let mut az_sum = 0.0f32;
        let mut gx_sum = 0.0f32;
        let mut gy_sum = 0.0f32;
        let mut gz_sum = 0.0f32;

        for i in 0..9 {
            let s = &samples[i];
            let scale_a = self.accel_scales[i];
            let scale_g = self.gyro_scales[i];

            ax_sum += s.accel_raw[0] as f32 * scale_a;
            ay_sum += s.accel_raw[1] as f32 * scale_a;
            az_sum += s.accel_raw[2] as f32 * scale_a;

            gx_sum += s.gyro_raw[0] as f32 * scale_g;
            gy_sum += s.gyro_raw[1] as f32 * scale_g;
            gz_sum += s.gyro_raw[2] as f32 * scale_g;
        }

        let inv_n = 1.0f32 / 9.0f32;

        FusedImuData {
            accel_fused: [ax_sum * inv_n, ay_sum * inv_n, az_sum * inv_n],
            gyro_fused: [gx_sum * inv_n, gy_sum * inv_n, gz_sum * inv_n],
        }
    }
}
