use crate::soft_spi::SoftSpiArray;

#[allow(dead_code)]
pub const REG_WHO_AM_I: u8 = 0x75;
#[allow(dead_code)]
pub const REG_PWR_MGMT0: u8 = 0x1F;
#[allow(dead_code)]
pub const REG_GYRO_CONFIG0: u8 = 0x20;
#[allow(dead_code)]
pub const REG_ACCEL_CONFIG0: u8 = 0x21;
#[allow(dead_code)]
pub const REG_ACCEL_DATA_X1: u8 = 0x0B;

pub const EXPECTED_WHO_AM_I: u8 = 0x67;

#[derive(Clone, Copy, Default)]
pub struct RawImuSample {
    pub accel_raw: [i16; 3],
    pub gyro_raw: [i16; 3],
}

pub fn init_imu(spi: &mut SoftSpiArray, dev: usize) -> bool {
    let who = spi.read_reg(dev, REG_WHO_AM_I);
    if who != EXPECTED_WHO_AM_I {
        return false;
    }
    // Set Gyro: ±2000 dps, 800 Hz ODR (0x06)
    spi.write_reg(dev, REG_GYRO_CONFIG0, 0x06);
    // Set Accel: ±16g, 800 Hz ODR (0x06)
    spi.write_reg(dev, REG_ACCEL_CONFIG0, 0x06);
    // Enable Accel & Gyro in Low-Noise Mode (0x0F)
    spi.write_reg(dev, REG_PWR_MGMT0, 0x0F);
    true
}

pub fn read_imu_raw(spi: &mut SoftSpiArray, dev: usize) -> RawImuSample {
    let mut buf = [0u8; 12];
    spi.read_burst(dev, REG_ACCEL_DATA_X1, &mut buf);
    RawImuSample {
        accel_raw: [
            i16::from_be_bytes([buf[0], buf[1]]),
            i16::from_be_bytes([buf[2], buf[3]]),
            i16::from_be_bytes([buf[4], buf[5]]),
        ],
        gyro_raw: [
            i16::from_be_bytes([buf[6], buf[7]]),
            i16::from_be_bytes([buf[8], buf[9]]),
            i16::from_be_bytes([buf[10], buf[11]]),
        ],
    }
}
