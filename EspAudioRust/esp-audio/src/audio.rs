use std::ops::{Deref, DerefMut};
use std::ptr::NonNull;
use std::slice;

use esp_idf_svc::hal::delay::{FreeRtos, TickType};
use esp_idf_svc::hal::gpio::AnyIOPin;
use esp_idf_svc::hal::i2s::config::{
    Config, DataBitWidth, PdmRxClkConfig, PdmRxConfig, PdmRxGpioConfig, PdmRxSlotConfig, Role,
    SlotMode, StdClkConfig, StdConfig, StdGpioConfig, StdSlotConfig, StdSlotMask,
};
use esp_idf_svc::hal::i2s::{I2sDriver, I2sRx, I2sTx, I2S0, I2S1};
use esp_idf_svc::sys::{
    heap_caps_free, heap_caps_malloc, EspError, TickType_t, ESP_ERR_TIMEOUT, MALLOC_CAP_8BIT,
    MALLOC_CAP_SPIRAM,
};
use log::info;

use crate::audio_config::*;

/// DMA layout requested for both I2S channels (driver default is 6 x 240).
const DMA_DESC_NUM: u32 = 6;
const DMA_FRAME_NUM: u32 = 240;

/// Duration of one full TX DMA ring, used to wait for the last samples to play.
const RING_MS: u32 = DMA_DESC_NUM * DMA_FRAME_NUM * 1000 / AUDIO_SAMPLE_RATE_HZ;

const READ_TIMEOUT: TickType_t = TickType::new_millis(I2S_READ_TIMEOUT_MS as u64).ticks();
const WRITE_TIMEOUT: TickType_t = TickType::new_millis(I2S_WRITE_TIMEOUT_MS as u64).ticks();

static SILENCE: [u8; PLAYBACK_CHUNK_BYTES] = [0; PLAYBACK_CHUNK_BYTES];

pub struct Audio {
    pub rx: I2sDriver<'static, I2sRx>,
    pub tx: I2sDriver<'static, I2sTx>,
}

/// PDM RX on I2S0: one data line, two slots (left and right), ESP32-S3 generates the PDM clock.
pub fn new_pdm_rx(
    i2s: I2S0<'static>,
    clk: AnyIOPin<'static>,
    din: AnyIOPin<'static>,
) -> Result<I2sDriver<'static, I2sRx>, EspError> {
    let channel = Config::new()
        .role(Role::Controller)
        .dma_buffer_count(DMA_DESC_NUM)
        .frames_per_buffer(DMA_FRAME_NUM);
    let clk_cfg = PdmRxClkConfig::from_sample_rate_hz(AUDIO_SAMPLE_RATE_HZ);
    let slot_cfg =
        PdmRxSlotConfig::from_bits_per_sample_and_slot_mode(DataBitWidth::Bits16, SlotMode::Stereo);
    let cfg = PdmRxConfig::new(channel, clk_cfg, slot_cfg, PdmRxGpioConfig::new(false));

    I2sDriver::new_pdm_rx(i2s, &cfg, clk, din)
}

/// Standard Philips TX on I2S1: 48 kHz, 16-bit, mono sample written to both slots. ESP32-S3 is master; no MCLK pin.
pub fn new_std_tx(
    i2s: I2S1<'static>,
    bclk: AnyIOPin<'static>,
    dout: AnyIOPin<'static>,
    ws: AnyIOPin<'static>,
) -> Result<I2sDriver<'static, I2sTx>, EspError> {
    let channel = Config::new()
        .role(Role::Controller)
        .dma_buffer_count(DMA_DESC_NUM)
        .frames_per_buffer(DMA_FRAME_NUM)
        .auto_clear(true);
    let slot_cfg = StdSlotConfig::philips_slot_default(DataBitWidth::Bits16, SlotMode::Mono)
        .slot_mode_mask(SlotMode::Mono, StdSlotMask::Both);
    let cfg = StdConfig::new(
        channel,
        StdClkConfig::from_sample_rate_hz(AUDIO_SAMPLE_RATE_HZ),
        slot_cfg,
        StdGpioConfig::default(),
    );

    I2sDriver::new_std_tx(i2s, &cfg, bclk, dout, None::<AnyIOPin<'static>>, ws)
}

/// Recording buffer in PSRAM, freed on drop.
struct PsramBuffer {
    ptr: NonNull<u8>,
    len: usize,
}

impl PsramBuffer {
    fn alloc(len: usize) -> Option<Self> {
        // SAFETY: heap_caps_malloc has no preconditions beyond valid capability flags.
        let ptr = unsafe { heap_caps_malloc(len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) };
        let ptr = NonNull::new(ptr.cast::<u8>())?;
        Some(Self { ptr, len })
    }
}

impl Deref for PsramBuffer {
    type Target = [u8];

    fn deref(&self) -> &[u8] {
        // SAFETY: ptr points to len bytes allocated by heap_caps_malloc and owned by self.
        unsafe { slice::from_raw_parts(self.ptr.as_ptr(), self.len) }
    }
}

impl DerefMut for PsramBuffer {
    fn deref_mut(&mut self) -> &mut [u8] {
        // SAFETY: as for Deref, and &mut self guarantees exclusive access.
        unsafe { slice::from_raw_parts_mut(self.ptr.as_ptr(), self.len) }
    }
}

impl Drop for PsramBuffer {
    fn drop(&mut self) {
        // SAFETY: ptr was returned by heap_caps_malloc and is freed exactly once.
        unsafe { heap_caps_free(self.ptr.as_ptr().cast()) };
    }
}

pub struct ChunkRead {
    pub bytes_read: usize,
    pub buffer_full: bool,
}

pub struct Recorder {
    buf: PsramBuffer,
    len: usize,
    chunk: Box<[u8]>,
    carry: usize,
    pub rx_timeouts: u32,
    pub rx_bytes: u64,
}

impl Recorder {
    pub fn new() -> Option<Self> {
        Some(Self {
            buf: PsramBuffer::alloc(RECORD_BUFFER_BYTES)?,
            len: 0,
            chunk: vec![0; CAPTURE_CHUNK_BYTES].into_boxed_slice(),
            carry: 0,
            rx_timeouts: 0,
            rx_bytes: 0,
        })
    }

    pub fn start(&mut self) {
        self.len = 0;
        self.carry = 0;
        self.rx_timeouts = 0;
        self.rx_bytes = 0;
    }

    pub fn frames(&self) -> usize {
        self.len / CAPTURE_BYTES_PER_FRAME
    }

    pub fn pcm(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    /// Reads one staging chunk and appends complete frames to the recording
    /// buffer. The driver is always drained, even when the buffer is full, so
    /// the DMA queue does not overflow; bytes beyond the limit are discarded.
    /// A timeout is not an error (no data within the read timeout).
    pub fn read_chunk(&mut self, rx: &mut I2sDriver<'_, I2sRx>) -> Result<ChunkRead, EspError> {
        let offset = self.carry;
        let bytes_read = match rx.read(&mut self.chunk[offset..], READ_TIMEOUT) {
            Ok(n) => n,
            Err(err) if err.code() == ESP_ERR_TIMEOUT => {
                self.rx_timeouts += 1;
                0
            }
            Err(err) => return Err(err),
        };
        self.rx_bytes += bytes_read as u64;

        let total = offset + bytes_read;
        let usable = total - total % CAPTURE_BYTES_PER_FRAME;
        let to_copy = usable.min(RECORD_BUFFER_BYTES - self.len);
        self.buf[self.len..self.len + to_copy].copy_from_slice(&self.chunk[..to_copy]);
        self.len += to_copy;

        self.chunk.copy_within(usable..total, 0);
        self.carry = total - usable;

        Ok(ChunkRead {
            bytes_read,
            buffer_full: self.len >= RECORD_BUFFER_BYTES,
        })
    }
}

/// Writes trailing silence so the last audio frames leave the DMA ring before the caller disables TX.
fn drain(tx: &mut I2sDriver<'_, I2sTx>) -> Result<(), EspError> {
    let mut remaining = (DMA_DESC_NUM * DMA_FRAME_NUM) as usize * PLAYBACK_BYTES_PER_FRAME;
    while remaining > 0 {
        let n = remaining.min(SILENCE.len());
        tx.write_all(&SILENCE[..n], WRITE_TIMEOUT)?;
        remaining -= n;
    }
    FreeRtos::delay_ms(RING_MS + 2);
    Ok(())
}

/// Writes raw little-endian mono 16-bit PCM, then drains the DMA ring.
pub fn play_raw(tx: &mut I2sDriver<'_, I2sTx>, pcm: &[u8]) -> Result<(), EspError> {
    for block in pcm.chunks(PLAYBACK_CHUNK_BYTES) {
        tx.write_all(block, WRITE_TIMEOUT)?;
    }
    drain(tx)
}

/// Converts recorded frames to mono output (the selected microphone channel,
/// attenuated) and writes them in 5 ms chunks, then drains the DMA ring.
pub fn play_recording(
    tx: &mut I2sDriver<'_, I2sTx>,
    recording: &[u8],
    frames: usize,
) -> Result<(), EspError> {
    let mut chunk = [0u8; PLAYBACK_CHUNK_BYTES];

    for start in (0..frames).step_by(CHUNK_FRAMES) {
        let count = (frames - start).min(CHUNK_FRAMES);
        for i in 0..count {
            let off = (start + i) * CAPTURE_BYTES_PER_FRAME
                + PLAYBACK_MIC_CHANNEL * AUDIO_BYTES_PER_SAMPLE;
            let sample = i16::from_le_bytes([recording[off], recording[off + 1]]);
            let out = sample >> PLAYBACK_ATTENUATION_SHIFT;
            chunk[i * PLAYBACK_BYTES_PER_FRAME..(i + 1) * PLAYBACK_BYTES_PER_FRAME]
                .copy_from_slice(&out.to_le_bytes());
        }
        tx.write_all(&chunk[..count * PLAYBACK_BYTES_PER_FRAME], WRITE_TIMEOUT)?;
    }

    drain(tx)
}

/// Per-channel peak and RMS over the whole recording. Task context only.
pub fn log_channel_stats(recording: &[u8]) {
    let frames = recording.len() / CAPTURE_BYTES_PER_FRAME;
    if frames == 0 {
        return;
    }

    let mut peak = [0i32; CAPTURE_CHANNELS];
    let mut sum_sq = [0f64; CAPTURE_CHANNELS];
    for frame in recording.chunks_exact(CAPTURE_BYTES_PER_FRAME) {
        for (ch, bytes) in frame.chunks_exact(AUDIO_BYTES_PER_SAMPLE).enumerate() {
            let s = i32::from(i16::from_le_bytes([bytes[0], bytes[1]]));
            peak[ch] = peak[ch].max(s.abs());
            sum_sq[ch] += f64::from(s) * f64::from(s);
        }
    }

    for (ch, (p, sq)) in peak.iter().zip(&sum_sq).enumerate() {
        let rms = (sq / frames as f64).sqrt();
        info!("ch{ch} peak={p} rms={rms:.1}");
    }
}
