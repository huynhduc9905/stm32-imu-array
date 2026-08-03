//! Transport-agnostic fail-closed policy for the USB CDC telemetry link.
//!
//! Pure logic: no async, no hardware. The async sink (embassy-usb CdcAcmClass)
//! feeds `connected` (DTR) and `WriteOutcome` into this policy, which decides
//! whether to discard, stream, or latch a fault. Host-tested.

use crate::model::FaultCode;

/// Internal state of the link policy.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LinkState {
    Discarding,
    Streaming,
}

/// Result of a write attempt reported back by the transport layer.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum WriteOutcome {
    /// Write completed successfully.
    Ok,
    /// Write timed out (host stalled or endpoint NAK'd too long).
    Timeout,
    /// USB host disconnected (DTR dropped).
    Disconnected,
}

/// What to do with the next telemetry frame.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FrameAction {
    /// Drop the frame silently (no host connected).
    Discard,
    /// Attempt to send the frame over USB.
    Attempt,
}

/// Fail-closed policy state machine for the USB CDC telemetry link.
///
/// Transitions:
/// - Not connected → Discard (no fault)
/// - Connected → Attempt
/// - Write OK → stay Streaming
/// - Write Timeout while connected → latch `FaultCode::Usb`
/// - Write Disconnected → return to Discarding (no fault)
pub struct UsbLinkPolicy {
    state: LinkState,
}

impl Default for UsbLinkPolicy {
    fn default() -> Self {
        Self::new()
    }
}

impl UsbLinkPolicy {
    /// Create a new policy starting in the Discarding state.
    pub fn new() -> Self {
        Self {
            state: LinkState::Discarding,
        }
    }

    /// Current link state (useful for diagnostics).
    pub fn state(&self) -> LinkState {
        self.state
    }

    /// Decide what to do with the next frame given current host connectivity.
    pub fn next_action(&mut self, connected: bool) -> FrameAction {
        if connected {
            self.state = LinkState::Streaming;
            FrameAction::Attempt
        } else {
            self.state = LinkState::Discarding;
            FrameAction::Discard
        }
    }

    /// Fold a completed write attempt into the policy.
    /// Returns `Some(fault)` to latch a fail-closed fault, `None` to continue.
    pub fn on_write(&mut self, outcome: WriteOutcome) -> Option<FaultCode> {
        match outcome {
            WriteOutcome::Ok => None,
            WriteOutcome::Disconnected => {
                self.state = LinkState::Discarding;
                None
            }
            WriteOutcome::Timeout => Some(FaultCode::Usb),
        }
    }
}

/// Split a frame into Full-Speed USB bulk packets (≤64 bytes each).
///
/// A 70-byte frame yields two chunks: [64, 6].
pub fn frame_chunks(frame: &[u8]) -> impl Iterator<Item = &[u8]> {
    frame.chunks(64)
}
