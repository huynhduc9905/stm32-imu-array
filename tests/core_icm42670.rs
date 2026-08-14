use stm32f4_imu_array::icm42670::*;

/// Mock SPI transport for testing ICM driver logic without hardware.
struct MockSpi {
    /// Register file: registers[dev][reg] = value
    registers: [[u8; 256]; 9],
    /// MREG1 file: mreg1[dev][addr] = value
    mreg1: [[u8; 256]; 9],
    /// Track write operations for verification
    writes: Vec<(u8, u8, u8)>, // (dev, reg, val)
    /// Track delays
    delays: Vec<u32>,
}

impl MockSpi {
    fn new() -> Self {
        let mut s = Self {
            registers: [[0u8; 256]; 9],
            mreg1: [[0u8; 256]; 9],
            writes: Vec::new(),
            delays: Vec::new(),
        };
        // Pre-set WHO_AM_I for all devices
        for dev in 0..9 {
            s.registers[dev][REG_WHO_AM_I as usize] = EXPECTED_WHO_AM_I;
        }
        s
    }
}

impl SpiTransport for MockSpi {
    fn read_reg(&mut self, dev: u8, reg: u8) -> Result<u8, ImuError> {
        if dev > MAX_DEVICE_INDEX {
            return Err(ImuError::InvalidDevice(dev));
        }
        // Handle MREG read transport: if reading M_R, return from mreg1 store
        if reg == REG_M_R {
            let addr = self.registers[dev as usize][REG_MADDR_R as usize];
            return Ok(self.mreg1[dev as usize][addr as usize]);
        }
        Ok(self.registers[dev as usize][reg as usize])
    }

    fn write_reg(&mut self, dev: u8, reg: u8, val: u8) -> Result<(), ImuError> {
        if dev > MAX_DEVICE_INDEX {
            return Err(ImuError::InvalidDevice(dev));
        }
        self.writes.push((dev, reg, val));

        // Handle MREG write transport: if writing M_W, store in mreg1
        if reg == REG_M_W {
            let addr = self.registers[dev as usize][REG_MADDR_W as usize];
            self.mreg1[dev as usize][addr as usize] = val;
        } else {
            self.registers[dev as usize][reg as usize] = val;
        }
        Ok(())
    }

    fn read_burst(&mut self, dev: u8, _reg: u8, buf: &mut [u8]) -> Result<(), ImuError> {
        if dev > MAX_DEVICE_INDEX {
            return Err(ImuError::InvalidDevice(dev));
        }
        // Fill with known pattern for testing
        for (i, b) in buf.iter_mut().enumerate() {
            *b = (i as u8).wrapping_add(1);
        }
        Ok(())
    }

    fn delay_us(&mut self, us: u32) {
        self.delays.push(us);
    }
}

// --- configure_imu tests ---

#[test]
fn configure_imu_succeeds_with_correct_who_am_i() {
    let mut spi = MockSpi::new();
    let report = configure_imu(&mut spi, 0).unwrap();
    assert_eq!(report.device, 0);
    assert_eq!(report.who_am_i, EXPECTED_WHO_AM_I);
    assert_eq!(report.gyro_config, GYRO_CONFIG_800HZ_2000DPS);
    assert_eq!(report.accel_config, ACCEL_CONFIG_800HZ_16G);
    assert_eq!(report.power_mode, PWR_MGMT0_ACCEL_GYRO_LN);
}

#[test]
fn configure_imu_issues_soft_reset_first() {
    let mut spi = MockSpi::new();
    configure_imu(&mut spi, 0).unwrap();
    // First write should be the soft reset
    assert_eq!(
        spi.writes[0],
        (0, REG_SIGNAL_PATH_RESET, SIGNAL_PATH_RESET_SOFT_RESET)
    );
    // Should have a reset delay
    assert!(spi.delays.contains(&RESET_DELAY_US));
}

#[test]
fn configure_imu_waits_sensor_start_delay() {
    let mut spi = MockSpi::new();
    configure_imu(&mut spi, 0).unwrap();
    assert!(spi.delays.contains(&SENSOR_START_DELAY_US));
}

#[test]
fn configure_imu_fails_on_wrong_who_am_i() {
    let mut spi = MockSpi::new();
    spi.registers[3][REG_WHO_AM_I as usize] = 0x42;
    let err = configure_imu(&mut spi, 3).unwrap_err();
    assert_eq!(
        err,
        ImuError::WhoAmIMismatch {
            expected: EXPECTED_WHO_AM_I,
            actual: 0x42,
        }
    );
}

#[test]
fn configure_imu_fails_on_gyro_readback_mismatch() {
    struct TamperedGyroSpi(MockSpi);
    impl SpiTransport for TamperedGyroSpi {
        fn read_reg(&mut self, dev: u8, reg: u8) -> Result<u8, ImuError> {
            if reg == REG_GYRO_CONFIG0 {
                return Ok(0xFF);
            }
            self.0.read_reg(dev, reg)
        }
        fn write_reg(&mut self, dev: u8, reg: u8, val: u8) -> Result<(), ImuError> {
            self.0.write_reg(dev, reg, val)
        }
        fn read_burst(&mut self, dev: u8, reg: u8, buf: &mut [u8]) -> Result<(), ImuError> {
            self.0.read_burst(dev, reg, buf)
        }
        fn delay_us(&mut self, us: u32) {
            self.0.delay_us(us);
        }
    }

    let mut spi = TamperedGyroSpi(MockSpi::new());
    let err = configure_imu(&mut spi, 0).unwrap_err();
    assert_eq!(
        err,
        ImuError::Readback {
            register: REG_GYRO_CONFIG0,
            expected: GYRO_CONFIG_800HZ_2000DPS,
            actual: 0xFF,
        }
    );
}

#[test]
fn configure_imu_fails_on_accel_readback_mismatch() {
    struct TamperedAccelSpi(MockSpi);
    impl SpiTransport for TamperedAccelSpi {
        fn read_reg(&mut self, dev: u8, reg: u8) -> Result<u8, ImuError> {
            if reg == REG_ACCEL_CONFIG0 {
                return Ok(0xAA);
            }
            self.0.read_reg(dev, reg)
        }
        fn write_reg(&mut self, dev: u8, reg: u8, val: u8) -> Result<(), ImuError> {
            self.0.write_reg(dev, reg, val)
        }
        fn read_burst(&mut self, dev: u8, reg: u8, buf: &mut [u8]) -> Result<(), ImuError> {
            self.0.read_burst(dev, reg, buf)
        }
        fn delay_us(&mut self, us: u32) {
            self.0.delay_us(us);
        }
    }

    let mut spi = TamperedAccelSpi(MockSpi::new());
    let err = configure_imu(&mut spi, 0).unwrap_err();
    assert_eq!(
        err,
        ImuError::Readback {
            register: REG_ACCEL_CONFIG0,
            expected: ACCEL_CONFIG_800HZ_16G,
            actual: 0xAA,
        }
    );
}

#[test]
fn configure_imu_fails_on_power_readback_mismatch() {
    struct TamperedPwrSpi(MockSpi);
    impl SpiTransport for TamperedPwrSpi {
        fn read_reg(&mut self, dev: u8, reg: u8) -> Result<u8, ImuError> {
            if reg == REG_PWR_MGMT0 {
                return Ok(0x00);
            }
            self.0.read_reg(dev, reg)
        }
        fn write_reg(&mut self, dev: u8, reg: u8, val: u8) -> Result<(), ImuError> {
            self.0.write_reg(dev, reg, val)
        }
        fn read_burst(&mut self, dev: u8, reg: u8, buf: &mut [u8]) -> Result<(), ImuError> {
            self.0.read_burst(dev, reg, buf)
        }
        fn delay_us(&mut self, us: u32) {
            self.0.delay_us(us);
        }
    }

    let mut spi = TamperedPwrSpi(MockSpi::new());
    let err = configure_imu(&mut spi, 0).unwrap_err();
    assert_eq!(
        err,
        ImuError::Readback {
            register: REG_PWR_MGMT0,
            expected: PWR_MGMT0_ACCEL_GYRO_LN,
            actual: 0x00,
        }
    );
}

#[test]
fn configure_imu_rejects_invalid_device() {
    let mut spi = MockSpi::new();
    assert_eq!(configure_imu(&mut spi, 9), Err(ImuError::InvalidDevice(9)));
    assert_eq!(
        configure_imu(&mut spi, 255),
        Err(ImuError::InvalidDevice(255))
    );
}

#[test]
fn configure_imu_works_for_all_valid_devices() {
    let mut spi = MockSpi::new();
    for dev in 0..=8u8 {
        let report = configure_imu(&mut spi, dev).unwrap();
        assert_eq!(report.device, dev);
    }
}

// --- read_imu_raw tests ---

#[test]
fn read_imu_raw_returns_parsed_sample() {
    let mut spi = MockSpi::new();
    let sample = read_imu_raw(&mut spi, 0).unwrap();
    // MockSpi fills burst with [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
    assert_eq!(sample.accel_raw[0], i16::from_be_bytes([1, 2]));
    assert_eq!(sample.accel_raw[1], i16::from_be_bytes([3, 4]));
    assert_eq!(sample.accel_raw[2], i16::from_be_bytes([5, 6]));
    assert_eq!(sample.gyro_raw[0], i16::from_be_bytes([7, 8]));
    assert_eq!(sample.gyro_raw[1], i16::from_be_bytes([9, 10]));
    assert_eq!(sample.gyro_raw[2], i16::from_be_bytes([11, 12]));
}

#[test]
fn read_imu_raw_rejects_invalid_device() {
    let mut spi = MockSpi::new();
    assert_eq!(read_imu_raw(&mut spi, 9), Err(ImuError::InvalidDevice(9)));
}

// --- FSYNC configuration tests ---

#[test]
fn configure_fsync_timestamping_succeeds() {
    let mut spi = MockSpi::new();
    configure_fsync_timestamping(&mut spi, 0).unwrap();

    // Verify MREG1 stores were written correctly
    // FSYNC_CONFIG should have the documented bits set, reserved bits preserved (were 0)
    let fsync_val = spi.mreg1[0][MREG1_FSYNC_CONFIG as usize];
    assert_eq!(fsync_val & FSYNC_CONFIG_MASK, FSYNC_CONFIG_BITS);
    // TMST_CONFIG1 should have FSYNC bits set
    assert_eq!(
        spi.mreg1[0][MREG1_TMST_CONFIG1 as usize] & TMST_CONFIG1_FSYNC_BITS,
        TMST_CONFIG1_FSYNC_BITS,
    );
    // FIFO_CONFIG5 should have FSYNC bit set
    assert_eq!(
        spi.mreg1[0][MREG1_FIFO_CONFIG5 as usize] & FIFO_CONFIG5_FSYNC_BIT,
        FIFO_CONFIG5_FSYNC_BIT,
    );
}

#[test]
fn configure_fsync_timestamping_rejects_invalid_device() {
    let mut spi = MockSpi::new();
    assert_eq!(
        configure_fsync_timestamping(&mut spi, 9),
        Err(ImuError::InvalidDevice(9)),
    );
}

#[test]
fn configure_fsync_preserves_existing_mreg_bits_tmst() {
    let mut spi = MockSpi::new();
    // Pre-set some bits in TMST_CONFIG1
    spi.mreg1[0][MREG1_TMST_CONFIG1 as usize] = 0x80;
    configure_fsync_timestamping(&mut spi, 0).unwrap();
    // Should have preserved bit 7 and set bits 0-1
    assert_eq!(spi.mreg1[0][MREG1_TMST_CONFIG1 as usize], 0x83);
}

/// I2: FSYNC_CONFIG must read-modify-write, preserving reserved bits (7, 3, 2).
#[test]
fn configure_fsync_config_preserves_reserved_bits() {
    let mut spi = MockSpi::new();
    // Pre-set reserved bits 7, 3, 2 in FSYNC_CONFIG_MREG1
    spi.mreg1[0][MREG1_FSYNC_CONFIG as usize] = 0x8C; // bits 7, 3, 2 set
    configure_fsync_timestamping(&mut spi, 0).unwrap();
    let result = spi.mreg1[0][MREG1_FSYNC_CONFIG as usize];
    // Reserved bits (7, 3, 2) must be preserved
    assert_eq!(result & 0x8C, 0x8C, "Reserved bits were clobbered");
    // Documented bits must be set to FSYNC_CONFIG_BITS
    assert_eq!(
        result & FSYNC_CONFIG_MASK,
        FSYNC_CONFIG_BITS,
        "Documented FSYNC bits incorrect"
    );
    // Full expected value: reserved 0x8C | documented FSYNC_CONFIG_BITS(0x42) = 0xCE
    assert_eq!(result, 0x8C | FSYNC_CONFIG_BITS);
}

#[test]
fn configure_fsync_mreg_readback_mismatch_returns_error() {
    struct MregFaultSpi(MockSpi);
    impl SpiTransport for MregFaultSpi {
        fn read_reg(&mut self, dev: u8, reg: u8) -> Result<u8, ImuError> {
            // On M_R read, if the address is MREG1_FSYNC_CONFIG, corrupt the readback
            if reg == REG_M_R {
                let addr = self.0.registers[dev as usize][REG_MADDR_R as usize];
                if addr == MREG1_FSYNC_CONFIG {
                    let val = self.0.mreg1[dev as usize][addr as usize];
                    // After write (non-zero), return corrupt value
                    if val != 0 {
                        return Ok(0xBB);
                    }
                }
            }
            self.0.read_reg(dev, reg)
        }
        fn write_reg(&mut self, dev: u8, reg: u8, val: u8) -> Result<(), ImuError> {
            self.0.write_reg(dev, reg, val)
        }
        fn read_burst(&mut self, dev: u8, reg: u8, buf: &mut [u8]) -> Result<(), ImuError> {
            self.0.read_burst(dev, reg, buf)
        }
        fn delay_us(&mut self, us: u32) {
            self.0.delay_us(us);
        }
    }

    let mut spi = MregFaultSpi(MockSpi::new());
    let err = configure_fsync_timestamping(&mut spi, 0).unwrap_err();
    // The error should be an MregReadback for FSYNC_CONFIG
    match err {
        ImuError::MregReadback {
            mreg_addr, actual, ..
        } => {
            assert_eq!(mreg_addr, MREG1_FSYNC_CONFIG);
            assert_eq!(actual, 0xBB);
        }
        _ => panic!("Expected MregReadback error, got {:?}", err),
    }
}

// --- FSYNC observation tests ---

#[test]
fn read_fsync_observation_succeeds_with_nonzero_tag() {
    let mut spi = MockSpi::new();
    spi.registers[0][REG_TMST_FSYNCH as usize] = 0x12;
    spi.registers[0][REG_TMST_FSYNCL as usize] = 0x34;
    let obs = read_fsync_observation(&mut spi, 0).unwrap();
    assert_eq!(obs.raw_tag, 0x1234);
}

/// Per the corrected contract, a zero FSYNC delta is a valid observation: it means
/// "no FSYNC edge has been captured yet". The accumulator decides whether the sensor
/// ever observed FSYNC; the read primitive reports the raw value unconditionally.
#[test]
fn read_fsync_observation_returns_zero_as_valid_observation() {
    let mut spi = MockSpi::new();
    spi.registers[0][REG_TMST_FSYNCH as usize] = 0x00;
    spi.registers[0][REG_TMST_FSYNCL as usize] = 0x00;
    let obs = read_fsync_observation(&mut spi, 0).unwrap();
    assert_eq!(obs.raw_tag, 0x0000);
}

#[test]
fn read_fsync_observation_rejects_invalid_device() {
    let mut spi = MockSpi::new();
    assert_eq!(
        read_fsync_observation(&mut spi, 10),
        Err(ImuError::InvalidDevice(10)),
    );
}

/// On ICM-42670 hardware, `TMST_FSYNC` returns the delta between the last FSYNC
/// edge and the most recent ODR sample. When FSYNC-to-ODR is locked (a healthy
/// synchronized state), repeated reads return the SAME value. Rejecting these
/// as "stale" would incorrectly fail qualification for a correctly working
/// system.  Dead-FSYNC detection requires the FSYNC interrupt-status bit; that
/// is a separate mechanism not enforced by this read primitive.
#[test]
fn read_fsync_observation_accepts_repeated_tag() {
    let mut spi = MockSpi::new();
    spi.registers[0][REG_TMST_FSYNCH as usize] = 0x02;
    spi.registers[0][REG_TMST_FSYNCL as usize] = 0xDA; // 0x02DA = 730 (real hw value seen)
    let a = read_fsync_observation(&mut spi, 0).unwrap();
    let b = read_fsync_observation(&mut spi, 0).unwrap();
    assert_eq!(a.raw_tag, 0x02DA);
    assert_eq!(a.raw_tag, b.raw_tag);
}

/// `FSYNC_UI_FLAG_CLEAR_SEL` (bit 1 of FSYNC_CONFIG register) MUST be 0.
///
/// With this bit set to 1, the FSYNC flag is only cleared by reading the LSB
/// of the tagged axis. Since the qualification read path reads TMST_FSYNC
/// directly (not the tagged axis LSB), the flag is never cleared and the
/// register freezes at its first captured value forever — reporting a constant,
/// meaningless delta. This was the root cause of the frozen-register bug found
/// on real hardware.
///
/// With bit 1 clear, the flag is cleared whenever the UI sensor register is
/// updated at the next ODR, so a fresh delta is available every ODR period.
#[test]
fn fsync_config_bits_has_clear_sel_bit_zero() {
    // Bit 1 = FSYNC_UI_FLAG_CLEAR_SEL must be 0 in FSYNC_CONFIG_BITS.
    assert_eq!(
        FSYNC_CONFIG_BITS & 0x02,
        0,
        "FSYNC_UI_FLAG_CLEAR_SEL (bit 1) must be 0; setting it froze the register on real hardware"
    );
    // The full value should be 0x40 = FSYNC_UI_SEL=0b100 (gyro Z LSB tag).
    assert_eq!(FSYNC_CONFIG_BITS, 0x40);
}
