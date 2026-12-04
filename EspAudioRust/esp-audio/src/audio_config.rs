//! AVConference Audio Interface - ESP32-S3 PoC v0.1
//!
//! Centralised hardware pin mapping and audio parameters.
//! Hardware target: DFRobot FireBeetle 2 ESP32-S3 (DFR0975-U, ESP32-S3-WROOM-1-N16R8).

// ------------------------------------------------------------------------
// Frozen hardware pin mapping
// ------------------------------------------------------------------------

// PDM capture - I2S0
pub const PIN_PDM_CLK: u8 = 9;
pub const PIN_PDM_DATA0: u8 = 16;
pub const PIN_PDM_DATA1: u8 = 18;
pub const PIN_PDM_DATA2: u8 = 7;
pub const PIN_PDM_DATA3: u8 = 38;

// I2S playback - I2S1
pub const PIN_I2S_BCLK: u8 = 8;
pub const PIN_I2S_LRCLK: u8 = 6;
pub const PIN_I2S_DOUT: u8 = 5;
pub const PIN_AMP_ENABLE: u8 = 4;

// Record button (active-high, external pull path is internal pull-down)
pub const PIN_RECORD_BUTTON: u8 = 21;

// Reserved for future SPI use - must NOT be configured by this firmware:
// SPI_CS=10, SPI_MOSI=11, SPI_SCLK=12, SPI_MISO=13, SPI_READY=14

// ------------------------------------------------------------------------
// Audio parameters
// ------------------------------------------------------------------------

pub const AUDIO_SAMPLE_RATE_HZ: u32 = 48_000;
pub const AUDIO_BITS_PER_SAMPLE: usize = 16;
pub const AUDIO_BYTES_PER_SAMPLE: usize = AUDIO_BITS_PER_SAMPLE / 8;

// Capture: eight PCM channels from four PDM data lines (two slots per line).
pub const CAPTURE_CHANNELS: usize = 2;
pub const CAPTURE_DATA_LINES: usize = 1;
pub const CAPTURE_BYTES_PER_FRAME: usize = CAPTURE_CHANNELS * AUDIO_BYTES_PER_SAMPLE; // 4

// Playback: mono Philips I2S, mono sample written per frame.
pub const PLAYBACK_CHANNELS: usize = 1;
pub const PLAYBACK_BYTES_PER_FRAME: usize = PLAYBACK_CHANNELS * AUDIO_BYTES_PER_SAMPLE; // 2

// Microphone channel (0..CAPTURE_CHANNELS-1) duplicated to both playback channels.
pub const PLAYBACK_MIC_CHANNEL: usize = 0;

// Playback attenuation as a right shift applied to each 16-bit sample.
// 0 = unity gain (loud), larger values = quieter. Conservative default for
// initial speaker testing.
pub const PLAYBACK_ATTENUATION_SHIFT: u32 = 0;

// Maximum recording duration.
pub const RECORD_MAX_SECONDS: usize = 5;

pub const RECORD_BUFFER_BYTES: usize =
    AUDIO_SAMPLE_RATE_HZ as usize * CAPTURE_BYTES_PER_FRAME * RECORD_MAX_SECONDS;
// = 48000 * 4 * 5 = 960000 bytes

pub const RECORD_MAX_FRAMES: usize = AUDIO_SAMPLE_RATE_HZ as usize * RECORD_MAX_SECONDS;
// = 240000 PCM frames

// Processing chunk: 5 ms = 240 PCM frames at 48 kHz.
pub const CHUNK_MS: usize = 5;
pub const CHUNK_FRAMES: usize = AUDIO_SAMPLE_RATE_HZ as usize * CHUNK_MS / 1000; // 240
pub const CAPTURE_CHUNK_BYTES: usize = CHUNK_FRAMES * CAPTURE_BYTES_PER_FRAME; // 960
pub const PLAYBACK_CHUNK_BYTES: usize = CHUNK_FRAMES * PLAYBACK_BYTES_PER_FRAME; // 480

// Button debounce time: a level must be stable this long (esp_timer based).
pub const BUTTON_DEBOUNCE_MS: u32 = 20;

// Upper bound on any single blocking I2S call. Bounds how long one call can
// delay the button poll.
pub const I2S_READ_TIMEOUT_MS: u32 = 5;
pub const I2S_WRITE_TIMEOUT_MS: u32 = 20;

// Button polling interval in IDLE and RECORDING_FULL. Evaluates to at least
// one tick when CONFIG_FREERTOS_HZ is 1000 (2 ticks).
pub const BUTTON_POLL_MS: u32 = 2;
