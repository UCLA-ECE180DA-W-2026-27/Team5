#pragma once
#include "SensorTypes.h"

// Two INMP441s share BCLK, WS, and DIN. Tie one L/R LOW (left) and the
// other L/R HIGH (right). Their SD pins share DIN: INMP441 tri-states SD
// outside its selected slot. Power both from 3.3 V and use a common ground.
// Call mic_init() from setup(), before other tasks use the microphone.
struct mic_pins_t {
  int bclk;
  int ws;
  int din;
  bool right_channel; // Initial mono output selection; both slots are captured.
};

enum mic_channel_t { MIC_LEFT, MIC_RIGHT, MIC_MIX };

// Use MIC_PINS from DriverConfig.h unless overridden before initialization.
bool mic_init(uint32_t sample_rate_hz);
// One consumer. Returns available contiguous signed 16-bit mono PCM, up to
// max_samples (queue capacity 2560), or valid=false if no samples are ready.
// The driver owns the buffer. Samples stay valid until the next mic_read().
// Copy the samples before another read if an asynchronous sender needs them.
// No release is needed.
audio_chunk_t mic_read(size_t max_samples);

// Optional wiring, channel selection and diagnostics.
bool mic_configure(const mic_pins_t *pins);
// MIX emits the arithmetic average of the two buffered channels.
bool mic_select_channel(mic_channel_t channel);
// Optional compatibility helper. Clears only the caller's descriptor.
void mic_release(audio_chunk_t *chunk);

uint32_t mic_sample_rate_hz();
uint32_t mic_dropped_chunks();

// Continuous capture; no wake-word detection, Wi-Fi, or audio playback here.
// t_ms approximates the first sample's MCU millis() time. It is reconstructed
// from sample count and anchored to task read time, not a hardware timestamp.
// Keep t_ms when forwarding audio; drops are gaps, not silence samples.
// Startup-only configuration. Reset the board to change pins/rate or stop I2S.
