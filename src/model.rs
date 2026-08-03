#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum StreamState {
    Boot = 0,
    SensorInit = 1,
    SyncQualification = 2,
    Streaming = 3,
    Fault = 4,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum SyncState {
    Unproven = 0,
    Qualified = 1,
    Failed = 2,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum FaultCode {
    None = 0,
    Init = 1,
    RegisterReadback = 2,
    Sync = 3,
    Spi = 4,
    Deadline = 5,
    QueueOverflow = 6,
    Uart = 7,
    Watchdog = 8,
    Usb = 9,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum FrameType {
    Sample = 0,
    Status = 1,
    Fault = 2,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum CalibrationState {
    UncalibratedTimingRelease = 0,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Counters {
    pub deadline_overruns: u32,
    pub spi_errors: u32,
    pub queue_overflows: u32,
    pub uart_errors: u32,
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct TimingMetrics {
    pub sweep_cycles: u32,
    pub event_to_queue_cycles: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TelemetryFrame {
    pub frame_type: FrameType,
    pub sequence: u32,
    pub event_timestamp_us: u64,
    pub stream_state: StreamState,
    pub sync_state: SyncState,
    pub calibration_state: CalibrationState,
    pub fault: FaultCode,
    pub timing: TimingMetrics,
    pub counters: Counters,
    pub accel_mps2: [f32; 3],
    pub gyro_rps: [f32; 3],
}
