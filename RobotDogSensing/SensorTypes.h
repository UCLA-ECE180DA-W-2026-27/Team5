#pragma once
#include <Arduino.h>

// Team interfaces. Timestamps are milliseconds on the MCU clock.
struct imu_reading_t {
  float accel_g[3];  // Chip X, Y, Z in g, including the resting 1 g signal.
  float gyro_dps[3]; // Chip X, Y, Z in degrees per second.
  uint32_t t_ms;
  bool valid;
};
struct tof_reading_t {
  uint16_t distance_mm;
  uint32_t t_ms;
  bool valid;
};
enum tof_sensor_t { TOF_FRONT, TOF_DOWN };
struct sensing_pins_t {
  int sda;
  int scl;
  int front_xshut;
  int down_xshut;
};
struct init_status_t {
  bool i2c;
  bool imu;
  bool front_tof;
  bool down_tof;
};
struct battery_reading_t {
  float voltage_v;       // Battery-pack voltage, after undoing the divider.
  uint8_t percentage;   // Voltage-based estimate; use only if percentage_valid.
  uint32_t t_ms;         // Last successful voltage sample, MCU millis().
  bool valid;            // Voltage passed configured checks and is fresh.
  bool percentage_valid; // False until a battery-specific voltage curve is set.
};
struct audio_chunk_t {
  int16_t *samples;  // Driver-owned mono PCM. Consume or copy before the next mic_read().
  size_t n_samples;
  uint32_t t_ms;  // First sample, in MCU millis() time.
  bool valid;
};
struct camera_frame_t {
  const uint8_t *data; // Driver-owned JPEG, valid until camera_release_frame().
  size_t len;          // Payload size in bytes.
  uint16_t width;
  uint16_t height;
  uint32_t t_ms;
  bool valid;
};
