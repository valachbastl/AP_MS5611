# AP_MS5611

MS5611 / MS5607 barometric pressure and temperature sensor driver for ESP-IDF new I2C master API, with automatic chip type detection.

## Features

- Automatic MS5611 vs MS5607 detection (covers Chinese clones sold as MS5611)
- CRC-4 validation of PROM calibration data
- Second-order temperature compensation (full datasheet accuracy)
- Altitude calculation with calibration from known reference altitude
- Soft reset with preserved calibration
- Sentinel values: `-126.0f` = sensor not found, `-127.0f` = read error
- Configurable oversampling ratio (OSR 256–4096)

## Installation

### PlatformIO

Add to `platformio.ini`:

```ini
lib_deps =
    https://github.com/valachbastl/AP_MS5611.git
```

Or with specific version:

```ini
lib_deps =
    https://github.com/valachbastl/AP_MS5611.git#v1.0.0
```

## Usage

### Basic Reading

```cpp
#include "AP_MS5611.h"

// i2c_bus from i2c_new_master_bus()
// address: 0x77 = CSB on GND or disconnected (default), 0x76 = CSB on VCC
AP_MS5611 ms5611(i2c_bus);

// In task or setup:
ms5611.init();  // reset, read PROM, detect chip type

float temperature, pressure;
esp_err_t ret = ms5611.read(temperature, pressure);
if (ret == ESP_OK) {
    printf("T: %.2f °C  P: %.2f hPa\n", temperature, pressure);
}
```

### Altitude

```cpp
// Without calibration — uses standard sea level pressure (1013.25 hPa)
float h = ms5611.altitude(pressure);

// With calibration — provide known altitude of your location [m]
ms5611.calibrateAltitude(310.0f);
float h = ms5611.altitude(pressure);
```

### Oversampling Ratio

| OSR | Conversion time | Noise (RMS) |
|-----|----------------|-------------|
| `OSR_256` | ~1 ms | highest |
| `OSR_512` | ~2 ms | |
| `OSR_1024` | ~3 ms | |
| `OSR_2048` | ~5 ms | |
| `OSR_4096` | ~10 ms | lowest (default) |

```cpp
ms5611.read(temperature, pressure, AP_MS5611::Osr::OSR_1024);
```

### Error Handling

```cpp
float temp, press;
esp_err_t ret = ms5611.read(temp, press);

if (ret != ESP_OK) {
    if (temp == AP_MS5611::NO_SENSOR_TEMP) {
        // Sensor not found at address (disconnected or wrong address)
    } else {
        // I2C read error — call reset() to recover
        ms5611.reset();
    }
}
```

### Chip Type Detection

```cpp
ms5611.init();

switch (ms5611.getChipType()) {
    case AP_MS5611::Chip::MS5611: printf("MS5611\n"); break;
    case AP_MS5611::Chip::MS5607: printf("MS5607\n"); break;
    default: printf("Unknown\n"); break;
}
```

## API Reference

| Method | Description |
|--------|-------------|
| `AP_MS5611(bus, address)` | Constructor (address 0x77 default) |
| `init()` | Reset, read PROM, CRC-4 check, auto-detect chip type |
| `read(temp, press, osr)` | Measure temperature [°C] and pressure [hPa] |
| `reset()` | Soft reset (~5 ms), preserves PROM and calibration |
| `calibrateAltitude(knownAltM, osr)` | Calibrate sea level pressure from known altitude |
| `altitude(pressureHPa)` | Calculate altitude [m] from pressure |
| `getSeaLevelHPa()` | Get calibrated sea level pressure [hPa] |
| `getChipType()` | Get detected chip type (MS5611 / MS5607 / UNKNOWN) |

## Sentinel Values

| Value | Meaning |
|-------|---------|
| `-126.0f` (`NO_SENSOR_TEMP`) | Sensor not found at I2C address |
| `-127.0f` (`ERROR_TEMP`) | I2C read error |

## Notes

- Chip detection works reliably for altitudes up to ~4000 m above sea level
- `calibrateAltitude()` must be called after `init()`
- On ESP32-P4, I2C NACK is reported as `ESP_ERR_INVALID_STATE`

## Author

Petr Adámek
