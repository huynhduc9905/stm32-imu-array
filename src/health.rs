use crate::model::{Counters, FaultCode, StreamState, SyncState};
use core::sync::atomic::{AtomicBool, Ordering};

/// Lock-free flag for telemetry→acquisition fault signaling.
///
/// The telemetry task (producer) calls `signal()` on a write failure.
/// The acquisition task (consumer) calls `take()` each loop iteration to
/// check and clear the flag, converting it to `TELEMETRY_FAULT`
/// (`FaultCode::Uart` under `uart-telemetry`, `FaultCode::Usb` otherwise).
///
/// This is a coalescing flag, not a counter — multiple errors between
/// acquisition loop checks merge into a single fault signal. The `uart_errors`
/// counter in `HealthMachine` tracks the count.
pub struct UartFaultFlag {
    flag: AtomicBool,
}

impl UartFaultFlag {
    /// Create a new flag in the cleared state.
    pub const fn new() -> Self {
        Self {
            flag: AtomicBool::new(false),
        }
    }

    /// Signal a UART fault (called by the telemetry task).
    /// Multiple calls before `take()` coalesce into one signal.
    pub fn signal(&self) {
        self.flag.store(true, Ordering::Release);
    }

    /// Check and clear the UART fault flag (called by the acquisition task).
    /// Returns `true` if a fault was signaled since the last `take()`.
    pub fn take(&self) -> bool {
        self.flag.swap(false, Ordering::AcqRel)
    }
}

impl Default for UartFaultFlag {
    fn default() -> Self {
        Self::new()
    }
}

/// Snapshot of the health state machine at a point in time.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct HealthSnapshot {
    pub state: StreamState,
    pub sync_state: SyncState,
    pub latched_fault: FaultCode,
    pub counters: Counters,
}

/// Pure fail-closed health state machine.
///
/// All transitions are explicit and deterministic.
/// The machine starts in `Boot` and can only reach `Streaming`
/// through the complete init → sync qualification path.
/// Any fault latches immediately; recovery is bounded.
pub struct HealthMachine {
    state: StreamState,
    sync_state: SyncState,
    latched_fault: FaultCode,
    counters: Counters,
    max_recoveries: u8,
    recovery_count: u8,
}

impl HealthMachine {
    /// Create a new health machine with a bounded recovery budget.
    pub fn new(max_recoveries: u8) -> Self {
        Self {
            state: StreamState::Boot,
            sync_state: SyncState::Unproven,
            latched_fault: FaultCode::None,
            counters: Counters::default(),
            max_recoveries,
            recovery_count: 0,
        }
    }

    /// Returns a snapshot of the current health state.
    pub fn snapshot(&self) -> HealthSnapshot {
        HealthSnapshot {
            state: self.state,
            sync_state: self.sync_state,
            latched_fault: self.latched_fault,
            counters: self.counters,
        }
    }

    /// Signal that initialization succeeded.
    ///
    /// Legal transitions:
    /// - `Boot` → `SensorInit`
    /// - `SensorInit` → `SyncQualification`
    pub fn on_init_ok(&mut self) {
        match self.state {
            StreamState::Boot => {
                self.state = StreamState::SensorInit;
            }
            StreamState::SensorInit => {
                self.state = StreamState::SyncQualification;
            }
            _ => {} // no-op in other states
        }
    }

    /// Signal that sync qualification succeeded.
    ///
    /// Legal transition:
    /// - `SyncQualification` → `Streaming`
    pub fn on_sync_ok(&mut self) {
        if self.state == StreamState::SyncQualification {
            self.state = StreamState::Streaming;
            self.sync_state = SyncState::Qualified;
        }
    }

    /// Signal that a sample was successfully processed.
    ///
    /// This does NOT clear `latched_fault`. Only a full
    /// recovery + init + sync cycle may clear it (which this
    /// machine intentionally does not do — latched means latched).
    pub fn on_sample_ok(&mut self) {
        // Intentional no-op for state transitions.
        // The machine does not clear latched_fault on successful samples.
    }

    /// Signal a fault. Transitions any non-Fault state to Fault
    /// if the code is not `FaultCode::None`.
    ///
    /// Increments the appropriate counter for the fault type.
    pub fn on_fault(&mut self, code: FaultCode) {
        if code == FaultCode::None {
            return;
        }

        // Increment the matching counter
        match code {
            FaultCode::QueueOverflow => self.counters.queue_overflows += 1,
            FaultCode::Spi => self.counters.spi_errors += 1,
            FaultCode::Uart => self.counters.uart_errors += 1,
            FaultCode::Deadline => self.counters.deadline_overruns += 1,
            _ => {} // Other fault codes don't have dedicated counters
        }

        // Transition to Fault from any non-Fault state
        if self.state != StreamState::Fault {
            self.state = StreamState::Fault;
            self.latched_fault = code;
            // If a sync fault, mark sync as failed
            if code == FaultCode::Sync {
                self.sync_state = SyncState::Failed;
            }
        }
    }

    /// Attempt to begin recovery from a fault state.
    ///
    /// Returns `true` if recovery was initiated (budget remaining),
    /// `false` if budget is exhausted (stays in Fault permanently).
    ///
    /// On success, transitions `Fault` → `SensorInit` and resets
    /// `sync_state` to `Unproven`.
    pub fn begin_recovery(&mut self) -> bool {
        if self.state != StreamState::Fault {
            return false;
        }

        if self.recovery_count >= self.max_recoveries {
            return false;
        }

        self.recovery_count += 1;
        self.state = StreamState::SensorInit;
        self.sync_state = SyncState::Unproven;
        true
    }
}
