# RobotDogSensing

This Arduino sketch provides IMU, distance, battery, microphone, and camera drivers for the ECE 180D robot dog. The behavior module consumes measurements to make motion decisions. The wireless module forwards audio and JPEG data to the single-board computer for processing.

## Files

| Files | Purpose |
| --- | --- |
| `SensorTypes.h` | Team reading types, timestamps, validity flags, and initialization status. |
| `Sensing.h`, `Sensing.cpp` | IMU and front/down distance acquisition over I2C. |
| `Battery.h`, `Battery.cpp` | ADC voltage measurement and optional battery charge estimate. |
| `Microphone.h`, `Microphone.cpp` | Continuous capture from two INMP441 microphones and delivery of mono PCM. |
| `Camera.h`, `Camera.cpp` | Background JPEG capture and frame access. |
| `DriverConfig.h` | Board pin assignments, acquisition settings, battery configuration, and test mode. |
| `RobotDogSensing.ino` | Initializes the selected drivers, prints status, and handles serial capture commands. |
| `capture_test.py` | Host utility for saving a serial audio transfer as a WAV file or a camera frame as a JPEG. |

## Team interfaces

Include `Sensing.h`, `Microphone.h`, or `Camera.h` for the driver you use. Each includes the shared definitions in `SensorTypes.h`. Include `DriverConfig.h` for the project's pin maps and settings. All timestamps are milliseconds since MCU boot (32-bit). Check `valid` before consuming a reading or buffer.

### IMU and front/down ToF

```cpp
struct imu_reading_t {
  float accel_g[3];
  float gyro_dps[3];
  uint32_t t_ms;
  bool valid;
};

struct tof_reading_t {
  uint16_t distance_mm;
  uint32_t t_ms;
  bool valid;
};

enum tof_sensor_t { TOF_FRONT, TOF_DOWN };

init_status_t sensing_init(const sensing_pins_t *pins);
void sensing_update(void);
imu_reading_t imu_read(void);
tof_reading_t tof_read(tof_sensor_t sensor);
```

Call `sensing_init(&SENSING_PINS)` once in setup. The input fields are `sda`, `scl`, `front_xshut`, and `down_xshut`. The returned flags `i2c`, `imu`, `front_tof`, and `down_tof` report which parts started. A background task samples the sensors. Calling `sensing_update()` from the loop wakes that task. The getters return the latest cached readings immediately.

| Reading | Meaning |
| --- | --- |
| `accel_g[0..2]` | Specific force along chip X, Y, Z in g. A stationary sensor normally measures about 1 g in total. The mounting orientation determines the robot axes. |
| `gyro_dps[0..2]` | Rotation rate about chip X, Y, Z in degrees per second. The default gyro bias correction is zero. |
| `tof_read(TOF_FRONT).distance_mm` | Distance from the front VL53L0X to a target in its field of view, in millimeters. |
| `tof_read(TOF_DOWN).distance_mm` | Distance from the downward VL53L0X to a surface below it, in millimeters. |

The same interface serves MPU6050 and MPU6500 devices. The driver probes I2C addresses `0x68` and `0x69` and selects configuration by the `WHO_AM_I` register. The IMU targets 100 Hz and each ToF targets 20 Hz. IMU readings expire at 100 ms and ToF readings at 200 ms. The behavior module uses valid measurements to decide when an obstacle or edge is present.

### Microphone

```cpp
struct audio_chunk_t {
  int16_t *samples;
  size_t n_samples;
  uint32_t t_ms;
  bool valid;
};

bool mic_init(uint32_t sample_rate_hz);
audio_chunk_t mic_read(size_t max_samples);
```

Call `mic_init(16000)` to start continuous capture at the sketch's 16 kHz setting. The two INMP441 microphones fill the left and right I2S slots. Output is signed 16-bit mono PCM from the selected channel, initially the left channel with the supplied pin map.

Use one task to call `mic_read()`. It returns immediately with up to `max_samples` contiguous buffered samples, or an empty, invalid chunk if none are ready. A chunk may be shorter at a capture gap. The queue holds up to 2560 samples. `n_samples` counts samples and `t_ms` estimates the time of the first sample.

The driver owns `samples` and reuses the buffer on the next `mic_read()`. Consume it before that call. For an asynchronous wireless send, copy `n_samples * sizeof(int16_t)` bytes into the sender's own buffer first. No audio release call is required.

### Camera

```cpp
struct camera_frame_t {
  const uint8_t *data;
  size_t len;
  uint16_t width;
  uint16_t height;
  uint32_t t_ms;
  bool valid;
};

bool camera_init(uint16_t width, uint16_t height, uint8_t jpeg_quality);
camera_frame_t camera_get_frame(void);
void camera_release_frame(camera_frame_t *frame);
```

`camera_init(320, 240, 15)` uses the configured, confirmed camera pin map. JPEG quality ranges from 0 to 63, with lower numbers producing higher quality. `camera_get_frame()` returns immediately. It reports `valid=false` when no fresh frame is available or the previous frame is still held.

A valid frame contains `len` JPEG bytes at `data`, its pixel dimensions, and the capture timestamp of the first DMA buffer. One frame can be outstanding. When the last consumer finishes with the bytes, call `camera_release_frame(&frame)` once with the original descriptor. For asynchronous transmission, wait for send completion before releasing, or copy the JPEG into sender-owned storage first.

## Optional driver features

The team calls above work directly with the configured hardware. `mic_configure()` and `camera_configure()` can override board pins before initialization. `mic_select_channel()` selects `MIC_LEFT`, `MIC_RIGHT`, or their average (`MIC_MIX`). Other optional helpers expose startup status, gyro bias correction, and capture diagnostics in the respective driver headers.

### Battery monitor extension

`Battery.h`

```cpp
bool battery_init(const battery_config_t *config);
void battery_update(void);
battery_reading_t battery_read(void);
```

- `battery_init()` returns whether the configuration was accepted. A negative `adc_pin` disables the monitor. A working configuration specifies a free ADC1 pin, the physical resistor divider ratio, a maximum pack voltage, and a sampling period. The pack voltage at its maximum must produce less than 3.0 V at the ADC input.
- Call `battery_update()` regularly from the main loop. It averages eight calibrated millivolt readings per sample period. Use `battery_init()`, `battery_update()`, and `battery_read()` from the same task.
- `battery_reading_t` contains `float voltage_v`, `uint8_t percentage`, `uint32_t t_ms`, `bool valid`, and `bool percentage_valid`. `voltage_v` is the reconstructed pack voltage. Check `valid` before using it. A reading expires after three sample periods.
- For charge percentage, configure `soc_curve` with 2 to 8 pack-voltage points for the actual battery, in ascending voltage order, spanning 0 to 100 percent. The driver interpolates between points. Use `percentage` only when both validity flags are true. Without a curve, valid voltage can still be consumed and percentage is unknown.

## Sketch configuration

The project uses the Arduino ESP32 core 3.x API and the Adafruit VL53L0X library. The development versions are 3.3.12 and 1.2.5, respectively. The IMU uses direct register access through `Wire`.

| Setting | Configured value |
| --- | --- |
| Sensor I2C SDA / SCL | GPIO8 / GPIO9 |
| Front / down XSHUT | GPIO10 / GPIO11 |
| Microphone BCLK / WS / DIN | GPIO4 / GPIO5 / GPIO6 |
| Camera | AI-Thinker ESP32-CAM pin map. Camera use on an ESP32-S3 requires an explicitly confirmed map for that board. |
| Battery | Disabled until the ADC pin, divider, and battery voltage limits are configured. |
| Serial | 921600 baud |

`DRIVER_TEST_MODE` selects sensing (1, default), microphone (2), camera (3), combined operation (4), or battery only (5). The pin map in `DriverConfig.h` must match the actual board and enabled peripherals. Mode 5 reports a startup error if the battery configuration is rejected. In mode 4, the other configured peripherals can run with battery monitoring disabled.
