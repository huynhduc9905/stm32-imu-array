#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct TimingBudget {
    pub max_sweep_us: u32,
    pub max_event_to_queue_us: u32,
}

impl TimingBudget {
    pub const fn phase1() -> Self {
        Self {
            max_sweep_us: 500,
            max_event_to_queue_us: 750,
        }
    }
    pub const fn accepts(self, sweep_us: u32, handoff_us: u32) -> bool {
        sweep_us <= self.max_sweep_us && handoff_us <= self.max_event_to_queue_us
    }
}

pub const fn elapsed_cycles(start: u32, end: u32) -> u32 {
    end.wrapping_sub(start)
}

/// Detects skipped acquisition periods from successive event timestamps.
///
/// `TimingBudget` bounds how long a single sweep and handoff take, but it can
/// never notice that an entire period was *missed*. Embassy's `Ticker` absorbs a
/// missed deadline by firing back-to-back to catch up, so a scheduling stall
/// produces a burst of closely spaced samples and no budget violation at all.
///
/// This was observed on hardware: a 12.64 ms stall was followed by samples
/// ~162 µs apart (about one sweep time) while `deadline_overruns` stayed at
/// zero. Silently dropping periods is exactly the failure the original audit
/// recorded as "950 missing periods", so it must latch a fault.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PeriodMonitor {
    period_us: u64,
    last_us: Option<u64>,
}

impl PeriodMonitor {
    /// Create a monitor for the given nominal period in microseconds.
    pub const fn new(period_us: u64) -> Self {
        Self {
            period_us,
            last_us: None,
        }
    }

    /// Largest gap accepted between consecutive events.
    ///
    /// Half a period of headroom absorbs the benign ±2 µs quantization jitter of
    /// the timer while still catching any genuinely skipped period, whose gap is
    /// at least two full periods.
    pub const fn max_gap_us(&self) -> u64 {
        self.period_us + self.period_us / 2
    }

    /// Record an event timestamp.
    ///
    /// Returns `Err(gap_us)` when the gap since the previous event indicates at
    /// least one skipped period. The first observation can never fail.
    pub fn observe(&mut self, now_us: u64) -> Result<(), u64> {
        let result = match self.last_us {
            Some(prev) => {
                let gap = now_us.saturating_sub(prev);
                if gap > self.max_gap_us() {
                    Err(gap)
                } else {
                    Ok(())
                }
            }
            None => Ok(()),
        };
        self.last_us = Some(now_us);
        result
    }
}
