use std::time::Instant;

use esp_idf_svc::hal::delay::FreeRtos;
use esp_idf_svc::hal::gpio::{Output, PinDriver};
use esp_idf_svc::sys::{vTaskSuspend, EspError};
use log::{error, info, warn};

use crate::audio::{self, Audio, Recorder};
use crate::audio_config::*;
use crate::button::Button;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Idle,
    Recording,
    RecordingFull,
    Playback,
    Error,
}

pub struct App {
    audio: Audio,
    recorder: Recorder,
    button: Button<'static>,
    amp: PinDriver<'static, Output>,
    state: State,
}

impl App {
    pub fn new(
        audio: Audio,
        recorder: Recorder,
        button: Button<'static>,
        amp: PinDriver<'static, Output>,
    ) -> Self {
        Self {
            audio,
            recorder,
            button,
            amp,
            state: State::Idle,
        }
    }

    /// Polls the button and runs the state machine. Every wait is either a
    /// bounded blocking I2S call or a delay of at least one tick, so IDLE0
    /// always gets CPU time.
    pub fn run(mut self) -> ! {
        let mut frames = 0usize;
        let mut was_full = false;
        let mut rx_disabled = false;
        let mut wait_release = false;
        let mut rec_start = Instant::now();

        loop {
            let pressed = self.button.poll();

            self.state = match self.state {
                State::Idle => {
                    if wait_release {
                        // After playback, a still-held button must be released before a new recording can start.
                        if !pressed {
                            wait_release = false;
                        }
                        FreeRtos::delay_ms(BUTTON_POLL_MS);
                        State::Idle
                    } else if pressed {
                        self.recorder.start();
                        frames = 0;
                        was_full = false;
                        rx_disabled = false;
                        match self.audio.rx.rx_enable() {
                            Ok(()) => {
                                rec_start = Instant::now();
                                info!("recording started");
                                State::Recording
                            }
                            Err(err) => {
                                error!("failed to enable RX channel: {err}");
                                State::Error
                            }
                        }
                    } else {
                        FreeRtos::delay_ms(BUTTON_POLL_MS);
                        State::Idle
                    }
                }

                State::RecordingFull => {
                    // Buffer full: RX is disabled once on entry. Wait for release without spinning.
                    if !rx_disabled {
                        let _ = self.audio.rx.rx_disable();
                        rx_disabled = true;
                    }
                    if pressed {
                        FreeRtos::delay_ms(BUTTON_POLL_MS);
                        State::RecordingFull
                    } else {
                        frames = self.recorder.frames();
                        self.report_recording(frames, rec_start, true);
                        State::Playback
                    }
                }

                State::Recording => {
                    // Blocking read, bounded by I2S_READ_TIMEOUT_MS. If no bytes arrived, yield one tick so this path cannot spin.
                    match self.recorder.read_chunk(&mut self.audio.rx) {
                        Err(err) => {
                            error!("capture read failed: {err}");
                            State::Error
                        }
                        Ok(chunk) => {
                            if chunk.bytes_read == 0 {
                                FreeRtos::delay_ms(1);
                            }
                            if chunk.buffer_full && !was_full {
                                warn!("recording buffer full ({RECORD_MAX_SECONDS} s limit)");
                                was_full = true;
                            }
                            if chunk.buffer_full {
                                State::RecordingFull
                            } else if !pressed {
                                // Samples still in the driver queue are dropped.
                                let _ = self.audio.rx.rx_disable();
                                frames = self.recorder.frames();
                                self.report_recording(frames, rec_start, was_full);
                                State::Playback
                            } else {
                                State::Recording
                            }
                        }
                    }
                }

                State::Playback => {
                    if frames == 0 {
                        info!("no valid PCM frames recorded, skipping playback");
                        State::Idle
                    } else {
                        info!("playback started: frames={frames}");
                        match self.play_recording(frames) {
                            Ok(()) => {
                                info!("playback completed");
                                // Presses during playback are ignored; see wait_release in IDLE.
                                self.button.invalidate();
                                wait_release = true;
                                State::Idle
                            }
                            Err(err) => {
                                error!("playback failed: {err}");
                                State::Error
                            }
                        }
                    }
                }

                State::Error => {
                    let _ = self.amp.set_low();
                    error!("unrecoverable error; amplifier disabled, task suspended");
                    // SAFETY: NULL suspends the calling task; it is never resumed.
                    unsafe { vTaskSuspend(std::ptr::null_mut()) };
                    State::Error
                }
            };
        }
    }

    fn play_recording(&mut self, frames: usize) -> Result<(), EspError> {
        self.audio.tx.tx_enable()?;
        let result = self
            .amp
            .set_high()
            .and_then(|()| audio::play_recording(&mut self.audio.tx, self.recorder.pcm(), frames));
        let amp_off = self.amp.set_low();
        let tx_off = self.audio.tx.tx_disable();
        result.and(amp_off).and(tx_off)
    }

    fn report_recording(&self, frames: usize, started: Instant, buffer_full: bool) {
        let wall_ms = started.elapsed().as_millis() as u64;
        let pcm_ms = frames as u64 * 1000 / u64::from(AUDIO_SAMPLE_RATE_HZ);
        let bytes = frames * CAPTURE_BYTES_PER_FRAME;
        info!(
            "recording stopped: frames={frames} bytes={bytes} duration_ms={wall_ms} buffer_full={}",
            u8::from(buffer_full)
        );

        let avg_bytes_per_s = (self.recorder.rx_bytes * 1000)
            .checked_div(wall_ms)
            .unwrap_or(0);
        info!(
            "capture: wall_ms={wall_ms} pcm_ms={pcm_ms} rx_timeouts={} rx_bytes={} avg_bytes_per_s={avg_bytes_per_s} (steady-state expected {})",
            self.recorder.rx_timeouts,
            self.recorder.rx_bytes,
            AUDIO_SAMPLE_RATE_HZ as usize * CAPTURE_BYTES_PER_FRAME
        );

        audio::log_channel_stats(self.recorder.pcm());
    }
}
