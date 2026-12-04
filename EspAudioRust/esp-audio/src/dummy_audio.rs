//! Startup test tone, converted from EspAudio/main/dummy_audio.h: 16-bit
//! little-endian mono PCM, 960000 bytes.

use crate::audio_config::PLAYBACK_BYTES_PER_FRAME;

pub const RAW_AUDIO: &[u8] = include_bytes!("../assets/dummy_audio.raw");

const _: () = assert!(
    RAW_AUDIO.len() % PLAYBACK_BYTES_PER_FRAME == 0,
    "dummy audio is not frame aligned"
);
