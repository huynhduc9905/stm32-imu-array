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
