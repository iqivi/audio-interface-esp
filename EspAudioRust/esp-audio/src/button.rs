use std::time::{Duration, Instant};

use esp_idf_svc::hal::gpio::{Input, PinDriver};

use crate::audio_config::BUTTON_DEBOUNCE_MS;

const DEBOUNCE: Duration = Duration::from_millis(BUTTON_DEBOUNCE_MS as u64);

/// Time-based debounced push button. A new raw level is accepted only after it
/// has been observed continuously for `BUTTON_DEBOUNCE_MS`, independent of how
/// often `poll` is called.
pub struct Button<'d> {
    pin: PinDriver<'d, Input>,
    stable: bool,
    candidate: Option<bool>,
    candidate_since: Instant,
}

impl<'d> Button<'d> {
    pub fn new(pin: PinDriver<'d, Input>) -> Self {
        let stable = pin.is_high();
        Self {
            pin,
            stable,
            candidate: None,
            candidate_since: Instant::now(),
        }
    }

    pub fn level(&self) -> bool {
        self.stable
    }

    pub fn poll(&mut self) -> bool {
        let raw = self.pin.is_high();
        let now = Instant::now();

        if self.candidate != Some(raw) {
            self.candidate = Some(raw);
            self.candidate_since = now;
        }

        if raw != self.stable && now.duration_since(self.candidate_since) >= DEBOUNCE {
            self.stable = raw;
        }

        self.stable
    }

    /// Called after playback. The debounce was not sampled during playback, so
    /// the stored level is stale. Assume pressed until a debounced release is
    /// observed, so IDLE does not start a recording.
    pub fn invalidate(&mut self) {
        self.stable = true;
        self.candidate = None;
    }
}
