//! Hardened ICM-42670-P initialization and FSYNC timestamping primitives.
//!
//! This module provides:
//! - Typed error reporting for all SPI operations
//! - Reset/config/readback initialization sequence
//! - MREG read/write transport for FSYNC configuration
//! - FSYNC observation reading with stale-tag rejection

/// Maximum valid device index (0..=8, nine sensors).
pub const MAX_DEVICE_INDEX: u8 = 8;
/// Number of sensors in the array.
pub const SENSOR_COUNT: usize = 9;

// --- ICM-42670-P Register Addresses (direct SPI access, bank 0) ---
pub const REG_DEVICE_CONFIG: u8 = 0x01;
pub const REG_SIGNAL_PATH_RESET: u8 = 0x02;
pub const REG_ACCEL_DATA_X1: u8 = 0x0B;
pub const REG_TMST_FSYNCH: u8 = 0x17;
pub const REG_TMST_FSYNCL: u8 = 0x18;
pub const REG_PWR_MGMT0: u8 = 0x1F;
pub const REG_GYRO_CONFIG0: u8 = 0x20;
pub const REG_ACCEL_CONFIG0: u8 = 0x21;
pub const REG_WHO_AM_I: u8 = 0x75;

// MREG transport registers (direct SPI access)
pub const REG_BLK_SEL_W: u8 = 0x79;
pub const REG_MADDR_W: u8 = 0x7A;
pub const REG_M_W: u8 = 0x7B;
pub const REG_BLK_SEL_R: u8 = 0x7C;
pub const REG_MADDR_R: u8 = 0x7D;
pub const REG_M_R: u8 = 0x7E;

// --- MREG1 Register Offsets ---
pub const MREG1_TMST_CONFIG1: u8 = 0x00;
pub const MREG1_FIFO_CONFIG5: u8 = 0x01;
pub const MREG1_FSYNC_CONFIG: u8 = 0x03;

// --- Expected Values ---
pub const EXPECTED_WHO_AM_I: u8 = 0x67;
pub const GYRO_CONFIG_800HZ_2000DPS: u8 = 0x06;
pub const ACCEL_CONFIG_800HZ_16G: u8 = 0x06;
pub const PWR_MGMT0_ACCEL_GYRO_LN: u8 = 0x0F;

// --- FSYNC Configuration Bits ---
/// TMST_CONFIG1: bit 0 = TMST_EN, bit 1 = TMST_FSYNC_EN
pub const TMST_CONFIG1_FSYNC_BITS: u8 = 0x03;
/// FIFO_CONFIG5: bit 0 = FIFO_TMST_FSYNC_EN
pub const FIFO_CONFIG5_FSYNC_BIT: u8 = 0x01;
/// FSYNC_CONFIG documented bits mask: bits[6:4] = UI_SEL, bit[1] = clear_on_read, bit[0] = polarity
/// Bits 7, 3, 2 are reserved and must be preserved.
pub const FSYNC_CONFIG_MASK: u8 = 0x73; // bits 6:4, 1, 0
/// FSYNC_CONFIG desired value: fsync_ui_sel=TMST(0b100)<<4 | clear_on_read(1)<<1 | rising_edge=0
pub const FSYNC_CONFIG_BITS: u8 = (0x04 << 4) | (1 << 1);

// --- Timing Constants ---
/// Soft reset delay in microseconds (per datasheet: 1ms recommended).
pub const RESET_DELAY_US: u32 = 1_000;
/// Sensor start delay after power enable in microseconds (per datasheet: 200us gyro startup).
pub const SENSOR_START_DELAY_US: u32 = 200;
/// MREG access delay in microseconds (per vendor driver: 10us).
pub const MREG_ACCESS_DELAY_US: u32 = 10;

/// Typed errors for ICM-42670-P operations.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[cfg_attr(target_arch = "arm", derive(defmt::Format))]
pub enum ImuError {
    /// Device index out of range (must be 0..=8).
    InvalidDevice(u8),
    /// WHO_AM_I did not match expected value after reset.
    WhoAmIMismatch { expected: u8, actual: u8 },
    /// A register readback did not match the value that was written.
    Readback {
        register: u8,
        expected: u8,
        actual: u8,
    },
    /// An MREG readback did not match the expected value.
    MregReadback {
        mreg_addr: u8,
        expected: u8,
        actual: u8,
    },
    /// The device did not respond to soft reset within the expected time.
    ResetTimeout,
    /// FSYNC observation was absent (zero timestamp, no event).
    FsyncAbsent,
    /// FSYNC observation is stale — same tag as the previously observed value.
    FsyncStale { tag: u16 },
}

/// Report of a successful IMU configuration.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ImuConfigReport {
    pub device: u8,
    pub who_am_i: u8,
    pub gyro_config: u8,
    pub accel_config: u8,
    pub power_mode: u8,
}

/// A raw IMU sample from burst read.
#[derive(Clone, Copy, Default, Debug, Eq, PartialEq)]
pub struct RawImuSample {
    pub accel_raw: [i16; 3],
    pub gyro_raw: [i16; 3],
}

/// An FSYNC timestamp observation from a single sensor.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct FsyncTimestamp {
    /// 16-bit FSYNC timestamp tag (TMST_FSYNCH:TMST_FSYNCL), in sensor clock counts.
    pub raw_tag: u16,
}

/// Trait abstracting SPI register access for testability.
///
/// On real hardware this is implemented by `SoftSpiArray`.
/// In tests, a mock can be used.
pub trait SpiTransport {
    fn read_reg(&mut self, dev: u8, reg: u8) -> Result<u8, ImuError>;
    fn write_reg(&mut self, dev: u8, reg: u8, val: u8) -> Result<(), ImuError>;
    fn read_burst(&mut self, dev: u8, reg: u8, buf: &mut [u8]) -> Result<(), ImuError>;
    fn delay_us(&mut self, us: u32);
}

/// Validate a device index is in range.
#[inline]
fn validate_device(dev: u8) -> Result<(), ImuError> {
    if dev > MAX_DEVICE_INDEX {
        Err(ImuError::InvalidDevice(dev))
    } else {
        Ok(())
    }
}

/// Perform the full hardened initialization sequence for one ICM-42670-P sensor.
///
/// Sequence:
/// 1. Soft reset via SIGNAL_PATH_RESET
/// 2. Wait reset delay
/// 3. Verify WHO_AM_I
/// 4. Configure gyro, accel, power
/// 5. Wait sensor start delay
/// 6. Read back gyro, accel, power config and verify
pub fn configure_imu(spi: &mut dyn SpiTransport, dev: u8) -> Result<ImuConfigReport, ImuError> {
    validate_device(dev)?;

    // Step 1: Soft reset
    spi.write_reg(dev, REG_SIGNAL_PATH_RESET, 0x01)?;

    // Step 2: Wait for reset to complete
    spi.delay_us(RESET_DELAY_US);

    // Step 3: Verify WHO_AM_I
    let who = spi.read_reg(dev, REG_WHO_AM_I)?;
    if who != EXPECTED_WHO_AM_I {
        return Err(ImuError::WhoAmIMismatch {
            expected: EXPECTED_WHO_AM_I,
            actual: who,
        });
    }

    // Step 4: Configure sensor
    spi.write_reg(dev, REG_GYRO_CONFIG0, GYRO_CONFIG_800HZ_2000DPS)?;
    spi.write_reg(dev, REG_ACCEL_CONFIG0, ACCEL_CONFIG_800HZ_16G)?;
    spi.write_reg(dev, REG_PWR_MGMT0, PWR_MGMT0_ACCEL_GYRO_LN)?;

    // Step 5: Wait for sensor startup
    spi.delay_us(SENSOR_START_DELAY_US);

    // Step 6: Readback verification
    let gyro_rb = spi.read_reg(dev, REG_GYRO_CONFIG0)?;
    if gyro_rb != GYRO_CONFIG_800HZ_2000DPS {
        return Err(ImuError::Readback {
            register: REG_GYRO_CONFIG0,
            expected: GYRO_CONFIG_800HZ_2000DPS,
            actual: gyro_rb,
        });
    }

    let accel_rb = spi.read_reg(dev, REG_ACCEL_CONFIG0)?;
    if accel_rb != ACCEL_CONFIG_800HZ_16G {
        return Err(ImuError::Readback {
            register: REG_ACCEL_CONFIG0,
            expected: ACCEL_CONFIG_800HZ_16G,
            actual: accel_rb,
        });
    }

    let pwr_rb = spi.read_reg(dev, REG_PWR_MGMT0)?;
    if pwr_rb != PWR_MGMT0_ACCEL_GYRO_LN {
        return Err(ImuError::Readback {
            register: REG_PWR_MGMT0,
            expected: PWR_MGMT0_ACCEL_GYRO_LN,
            actual: pwr_rb,
        });
    }

    Ok(ImuConfigReport {
        device: dev,
        who_am_i: who,
        gyro_config: gyro_rb,
        accel_config: accel_rb,
        power_mode: pwr_rb,
    })
}

/// Read raw IMU sample via burst read.
pub fn read_imu_raw(spi: &mut dyn SpiTransport, dev: u8) -> Result<RawImuSample, ImuError> {
    validate_device(dev)?;
    let mut buf = [0u8; 12];
    spi.read_burst(dev, REG_ACCEL_DATA_X1, &mut buf)?;
    Ok(RawImuSample {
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
    })
}

/// Write a single byte to an MREG1 register using the ICM-42670 MREG transport.
///
/// Sequence: write BLK_SEL_W=0, write MADDR_W=addr, write M_W=value, delay, clear BLK_SEL_W.
fn write_mreg1(
    spi: &mut dyn SpiTransport,
    dev: u8,
    mreg_addr: u8,
    value: u8,
) -> Result<(), ImuError> {
    spi.write_reg(dev, REG_BLK_SEL_W, 0x00)?; // MREG1 is bank 0
    spi.write_reg(dev, REG_MADDR_W, mreg_addr)?;
    spi.write_reg(dev, REG_M_W, value)?;
    spi.delay_us(MREG_ACCESS_DELAY_US);
    spi.write_reg(dev, REG_BLK_SEL_W, 0x00)?; // Clear
    Ok(())
}

/// Read a single byte from an MREG1 register using the ICM-42670 MREG transport.
///
/// Sequence: write BLK_SEL_R=0, write MADDR_R=addr, delay, read M_R, clear BLK_SEL_R.
fn read_mreg1(spi: &mut dyn SpiTransport, dev: u8, mreg_addr: u8) -> Result<u8, ImuError> {
    spi.write_reg(dev, REG_BLK_SEL_R, 0x00)?; // MREG1 is bank 0
    spi.write_reg(dev, REG_MADDR_R, mreg_addr)?;
    spi.delay_us(MREG_ACCESS_DELAY_US);
    let value = spi.read_reg(dev, REG_M_R)?;
    spi.delay_us(MREG_ACCESS_DELAY_US);
    spi.write_reg(dev, REG_BLK_SEL_R, 0x00)?; // Clear
    Ok(value)
}

/// Read-modify-write an MREG1 register, setting only the specified bits (OR mask).
/// Reads the register, ORs the `bits_to_set` mask, writes it back, reads back and verifies.
fn rmw_mreg1_set_bits(
    spi: &mut dyn SpiTransport,
    dev: u8,
    mreg_addr: u8,
    bits_to_set: u8,
) -> Result<u8, ImuError> {
    let current = read_mreg1(spi, dev, mreg_addr)?;
    let desired = current | bits_to_set;
    write_mreg1(spi, dev, mreg_addr, desired)?;
    let readback = read_mreg1(spi, dev, mreg_addr)?;
    if readback != desired {
        return Err(ImuError::MregReadback {
            mreg_addr,
            expected: desired,
            actual: readback,
        });
    }
    Ok(readback)
}

/// Read-modify-write an MREG1 register with a field mask: preserves bits outside the mask,
/// writes the `value` into the bits covered by `mask`.
///
/// final = (current & !mask) | (value & mask)
fn rmw_mreg1_masked(
    spi: &mut dyn SpiTransport,
    dev: u8,
    mreg_addr: u8,
    mask: u8,
    value: u8,
) -> Result<u8, ImuError> {
    let current = read_mreg1(spi, dev, mreg_addr)?;
    let desired = (current & !mask) | (value & mask);
    write_mreg1(spi, dev, mreg_addr, desired)?;
    let readback = read_mreg1(spi, dev, mreg_addr)?;
    if readback != desired {
        return Err(ImuError::MregReadback {
            mreg_addr,
            expected: desired,
            actual: readback,
        });
    }
    Ok(readback)
}

/// Configure FSYNC timestamping on a single sensor.
///
/// This follows the vendor behavior:
/// 1. Read-modify-write FSYNC_CONFIG_MREG1 with UI select + polarity (preserving reserved bits)
/// 2. Read TMST_CONFIG1_MREG1, set TMST_EN | TMST_FSYNC_EN bits, write back
/// 3. Read FIFO_CONFIG5_MREG1, set FIFO_TMST_FSYNC_EN bit, write back
///
/// Each write is verified by readback.
pub fn configure_fsync_timestamping(spi: &mut dyn SpiTransport, dev: u8) -> Result<(), ImuError> {
    validate_device(dev)?;

    // 1. Read-modify-write FSYNC_CONFIG: only touch documented bits (mask 0x73),
    //    preserve reserved bits 7, 3, 2.
    rmw_mreg1_masked(
        spi,
        dev,
        MREG1_FSYNC_CONFIG,
        FSYNC_CONFIG_MASK,
        FSYNC_CONFIG_BITS,
    )?;

    // 2. Set TMST_EN and TMST_FSYNC_EN in TMST_CONFIG1
    rmw_mreg1_set_bits(spi, dev, MREG1_TMST_CONFIG1, TMST_CONFIG1_FSYNC_BITS)?;

    // 3. Set FIFO_TMST_FSYNC_EN in FIFO_CONFIG5
    rmw_mreg1_set_bits(spi, dev, MREG1_FIFO_CONFIG5, FIFO_CONFIG5_FSYNC_BIT)?;

    Ok(())
}

/// Read the current FSYNC timestamp observation from a sensor.
///
/// The `previous_tag` parameter enables stale-tag rejection:
/// - If `None`, any non-zero tag is accepted.
/// - If `Some(prev)`, the new tag must differ from `prev` or `FsyncStale` is returned.
///
/// Returns `Err(ImuError::FsyncAbsent)` if both bytes are zero (no event observed).
/// Returns `Err(ImuError::FsyncStale { tag })` if the tag equals `previous_tag`.
pub fn read_fsync_observation(
    spi: &mut dyn SpiTransport,
    dev: u8,
    previous_tag: Option<u16>,
) -> Result<FsyncTimestamp, ImuError> {
    validate_device(dev)?;
    let high = spi.read_reg(dev, REG_TMST_FSYNCH)?;
    let low = spi.read_reg(dev, REG_TMST_FSYNCL)?;
    let raw_tag = u16::from_be_bytes([high, low]);
    if raw_tag == 0 {
        return Err(ImuError::FsyncAbsent);
    }
    if let Some(prev) = previous_tag {
        if raw_tag == prev {
            return Err(ImuError::FsyncStale { tag: raw_tag });
        }
    }
    Ok(FsyncTimestamp { raw_tag })
}
