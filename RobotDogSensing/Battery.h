#pragma once
#include "SensorTypes.h"

struct battery_soc_point_t {
  float voltage_v;     // PACK voltage, for the actual chemistry/cell count.
  uint8_t percentage; // 0..100; a voltage-based estimate, not a fuel gauge.
};

struct battery_config_t {
  int adc_pin;                    // -1 disables monitoring; use a free ADC1 pin.
  float divider_ratio;            // (R_top + R_bottom) / R_bottom; >= 1.
  float max_voltage_v;            // Actual maximum pack voltage incl. tolerance.
  float calibration_scale;        // Calibrate against a multimeter; start at 1.
  float calibration_offset_v;     // PACK-voltage offset, applied after scale.
  uint32_t sample_period_ms;      // 100..60000; normally 500 or 1000.
  const battery_soc_point_t *soc_curve; // nullptr until the battery is known.
  size_t soc_point_count;         // 0, or 2..8 increasing voltage points.
};

// Setup only. Returns whether configuration was accepted, NOT a connection test.
// An unset/invalid configuration leaves the module disabled and touches no pins.
// Uses per-pin 11 dB attenuation; maximum divider output must be below 3.0 V.
// Sets the shared analogRead resolution to 12 bits. Other ADC users must keep
// that resolution, coordinate their configuration, and not reuse this pin.
// Caller must verify the physical divider and GPIO ownership before enabling.
// A floating ADC pin can look plausible: software cannot prove a battery is wired.
bool battery_init(const battery_config_t *config);

// Call in loop(). Once per period, performs 8 checked raw/millivolt conversion
// pairs and caches the millivolt average. No delay or I2C operations.
// Call init/update/read from the same application task; no internal worker.
void battery_update(void);

// Cached snapshot. Check valid for voltage, AND percentage_valid for percentage.
// No configuration/sample/error/stale -> invalid, never an assumed 0% charge.
// Data expires after three sample periods, even if update() stops being called.
battery_reading_t battery_read(void);
