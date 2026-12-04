//! AVConference Audio Interface - ESP32-S3 PoC v0.1
//!
//! Push-to-record / release-to-playback hardware evaluation firmware.
//! Hardware mapping and audio parameters: audio_config.rs

mod app;
mod audio;
mod audio_config;
mod button;
mod dummy_audio;

use std::ffi::CStr;

use esp_idf_svc::hal::delay::{FreeRtos, TickType, TICK_RATE_HZ};
use esp_idf_svc::hal::gpio::{AnyIOPin, Output, PinDriver, Pull};
use esp_idf_svc::hal::i2s::{I2sDriver, I2sTx};
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::sys::{
    esp_get_idf_version, heap_caps_get_total_size, EspError, MALLOC_CAP_SPIRAM,
};
use log::{error, info};

use app::App;
use audio::{Audio, Recorder};
use audio_config::*;
use button::Button;

const _: () = assert!(
    TICK_RATE_HZ >= 1000,
    "TICK_RATE_HZ must be >= 1000 Hz for BUTTON_POLL_MS"
);

fn main() {
    // Required once so that esp-idf-sys runtime patches are linked.
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    if let Err(err) = start() {
        error!("startup failed: {err}");
    }
}

/// Takes ownership of a GPIO by number. Each pin is claimed exactly once, in `start`.
fn claim_pin(num: u8) -> AnyIOPin<'static> {
    // SAFETY: every pin in audio_config.rs is claimed once during startup and handed to a single driver.
    unsafe { AnyIOPin::steal(num) }
}

fn start() -> Result<(), EspError> {
    let peripherals = Peripherals::take()?;

    // AMP_ENABLE is driven LOW before playback. GPIO21 is input-only.
    let mut amp = PinDriver::output(claim_pin(PIN_AMP_ENABLE))?;
    amp.set_low()?;
    let button_pin = PinDriver::input(claim_pin(PIN_RECORD_BUTTON), Pull::Down)?;
    let button = Button::new(button_pin);

    report_startup(button.level());

    let rx = audio::new_pdm_rx(
        peripherals.i2s0,
        claim_pin(PIN_PDM_CLK),
        claim_pin(PIN_PDM_DATA0),
    )?;
    info!("PDM RX init (I2S0): OK");

    let mut tx = audio::new_std_tx(
        peripherals.i2s1,
        claim_pin(PIN_I2S_BCLK),
        claim_pin(PIN_I2S_DOUT),
        claim_pin(PIN_I2S_LRCLK),
    )?;
    info!("standard TX init (I2S1): OK");

    // Startup speaker evaluation.
    FreeRtos::delay_ms(1000);
    if let Err(err) = play_startup_tone(&mut tx, &mut amp) {
        error!("Startup playback failed: {err}");
    }

    let Some(recorder) = Recorder::new() else {
        error!("failed to allocate {RECORD_BUFFER_BYTES}-byte recording buffer in PSRAM");
        return Ok(());
    };
    info!("recording buffer allocated in PSRAM");

    let audio = Audio { rx, tx };
    App::new(audio, recorder, button, amp).run()
}

fn play_startup_tone(
    tx: &mut I2sDriver<'static, I2sTx>,
    amp: &mut PinDriver<'static, Output>,
) -> Result<(), EspError> {
    info!(
        "Starting dummy audio playback: {} bytes",
        dummy_audio::RAW_AUDIO.len()
    );
    tx.tx_enable()?;
    let result = amp
        .set_high()
        .and_then(|()| audio::play_raw(tx, dummy_audio::RAW_AUDIO));
    let amp_off = amp.set_low();
    let tx_off = tx.tx_disable();
    let result = result.and(amp_off).and(tx_off);
    if result.is_ok() {
        info!("Dummy audio playback completed");
    }
    result
}

fn report_startup(button_level: bool) {
    // SAFETY: esp_get_idf_version returns a static NUL-terminated string.
    let idf_version = unsafe { CStr::from_ptr(esp_get_idf_version()) };
    // SAFETY: plain query of heap capability totals.
    let psram_total = unsafe { heap_caps_get_total_size(MALLOC_CAP_SPIRAM) };

    info!("ESP-IDF {}", idf_version.to_string_lossy());
    info!("PSRAM total={psram_total} bytes");
    info!(
        "recording buffer={RECORD_BUFFER_BYTES} bytes ({RECORD_MAX_FRAMES} frames, {RECORD_MAX_SECONDS} s max)"
    );
    info!("sample rate={AUDIO_SAMPLE_RATE_HZ} Hz, sample width={AUDIO_BITS_PER_SAMPLE} bit");
    info!(
        "capture channels={CAPTURE_CHANNELS} (data lines={CAPTURE_DATA_LINES}), playback channels={PLAYBACK_CHANNELS}"
    );
    info!("playback mic channel={PLAYBACK_MIC_CHANNEL}, attenuation shift={PLAYBACK_ATTENUATION_SHIFT}");
    info!(
        "GPIO map: PDM CLK={PIN_PDM_CLK} DATA0={PIN_PDM_DATA0} DATA1={PIN_PDM_DATA1} DATA2={PIN_PDM_DATA2} DATA3={PIN_PDM_DATA3}"
    );
    info!(
        "GPIO map: BCLK={PIN_I2S_BCLK} LRCLK={PIN_I2S_LRCLK} DOUT={PIN_I2S_DOUT} AMP_ENABLE={PIN_AMP_ENABLE} BUTTON={PIN_RECORD_BUTTON}"
    );
    info!(
        "initial GPIO{PIN_RECORD_BUTTON} (record button) level={}",
        u8::from(button_level)
    );
    info!(
        "configTICK_RATE_HZ={TICK_RATE_HZ} (button poll {BUTTON_POLL_MS} ms = {} ticks)",
        TickType::new_millis(BUTTON_POLL_MS as u64).ticks()
    );
}
