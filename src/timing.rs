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
