#include "Battery.h"
#include <driver/gpio.h>
#include <math.h>

namespace {
constexpr unsigned kSamples = 8;
constexpr size_t kMaxSocPoints = 8;
constexpr uint32_t kAdcCeilingMv = 3000; // Margin below S3's nominal 3100 mV.
constexpr uint16_t kRawCeiling = 4090;   // Reserve a few codes below 12-bit rail.
battery_config_t active_config = {};
battery_soc_point_t active_curve[kMaxSocPoints] = {};
battery_reading_t cache = {};
bool enabled = false;
uint32_t last_sample_ms = 0;

bool adc1_pin(int pin) {
  if (!GPIO_IS_VALID_GPIO(pin)) return false;
#if CONFIG_IDF_TARGET_ESP32S3
  return pin >= 1 && pin <= 10 && pin != 3; // Leave the strap pin alone.
#elif CONFIG_IDF_TARGET_ESP32
  return pin >= 32 && pin <= 39;
#else
  return false;
#endif
}

bool valid_config(const battery_config_t *config) {
  if (!config || !adc1_pin(config->adc_pin) ||
      !isfinite(config->divider_ratio) || config->divider_ratio < 1.0f ||
      !isfinite(config->max_voltage_v) || config->max_voltage_v <= 0.0f ||
      !isfinite(config->calibration_scale) || config->calibration_scale <= 0.0f ||
      !isfinite(config->calibration_offset_v) ||
      config->sample_period_ms < 100 || config->sample_period_ms > 60000) return false;
  if (config->max_voltage_v / config->divider_ratio * 1000.0f >= kAdcCeilingMv)
    return false;
  if (config->soc_point_count == 0) return config->soc_curve == nullptr;
  if (!config->soc_curve || config->soc_point_count < 2 ||
      config->soc_point_count > kMaxSocPoints) return false;
  const battery_soc_point_t *curve = config->soc_curve;
  if (curve[0].percentage != 0 ||
      curve[config->soc_point_count - 1].percentage != 100) return false;
  for (size_t i = 0; i < config->soc_point_count; ++i) {
    if (!isfinite(curve[i].voltage_v) || curve[i].voltage_v <= 0.0f ||
        curve[i].voltage_v > config->max_voltage_v || curve[i].percentage > 100)
      return false;
    if (i && (curve[i].voltage_v <= curve[i - 1].voltage_v ||
              curve[i].percentage < curve[i - 1].percentage)) return false;
  }
  return true;
}

float pack_voltage_v(double adc_mv) {
  // Round once to the same precision as max_voltage_v, including at full charge.
  return static_cast<float>(adc_mv * active_config.divider_ratio *
                            active_config.calibration_scale / 1000.0 +
                            active_config.calibration_offset_v);
}

uint8_t estimate_percentage(float voltage_v) {
  if (voltage_v <= active_curve[0].voltage_v) return 0;
  for (size_t i = 1; i < active_config.soc_point_count; ++i) {
    if (voltage_v <= active_curve[i].voltage_v) {
      const auto &a = active_curve[i - 1];
      const auto &b = active_curve[i];
      const float fraction = (voltage_v - a.voltage_v) / (b.voltage_v - a.voltage_v);
      return static_cast<uint8_t>(a.percentage + fraction * (b.percentage - a.percentage) + 0.5f);
    }
  }
  return 100;
}

void invalidate() {
  cache.valid = false;
  cache.percentage_valid = false;
}
} // namespace

bool battery_init(const battery_config_t *config) {
  enabled = false;
  cache = {};
  if (!valid_config(config)) return false;
  active_config = *config;
  for (size_t i = 0; i < config->soc_point_count; ++i)
    active_curve[i] = config->soc_curve[i];
  active_config.soc_curve = config->soc_point_count ? active_curve : nullptr;
  // Arduino-ESP32 3.x attaches the channel on its first read. Discard that read,
  // then set this channel's attenuation, without changing other ADC channels.
  analogReadResolution(12);
  (void)analogRead(active_config.adc_pin);
  analogSetPinAttenuation(active_config.adc_pin, ADC_11db);
  last_sample_ms = millis() - active_config.sample_period_ms;
  enabled = true;
  return true;
}

void battery_update(void) {
  if (!enabled) return;
  const uint32_t now_ms = millis();
  if (uint32_t(now_ms - last_sample_ms) < active_config.sample_period_ms) return;
  last_sample_ms = now_ms;
  uint32_t sum_mv = 0;
  for (unsigned i = 0; i < kSamples; ++i) {
    const uint16_t raw = analogRead(active_config.adc_pin);
    if (raw == 0 || raw >= kRawCeiling) { invalidate(); return; }
    const uint32_t mv = analogReadMilliVolts(active_config.adc_pin);
    if (mv == 0 || mv >= kAdcCeilingMv) { invalidate(); return; }
    const float sample_v = pack_voltage_v(mv);
    // Do not hide a bad conversion by averaging it with good ones.
    if (!isfinite(sample_v) || sample_v <= 0.0f || sample_v > active_config.max_voltage_v) {
      invalidate();
      return;
    }
    sum_mv += mv;
  }
  battery_reading_t reading = {};
  reading.voltage_v = pack_voltage_v(static_cast<double>(sum_mv) / kSamples);
  reading.t_ms = millis();
  reading.valid = true;
  reading.percentage_valid = active_config.soc_point_count != 0;
  if (reading.percentage_valid) reading.percentage = estimate_percentage(reading.voltage_v);
  cache = reading;
}

battery_reading_t battery_read(void) {
  if (!enabled || uint32_t(millis() - cache.t_ms) >= active_config.sample_period_ms * 3)
    invalidate();
  return cache;
}
