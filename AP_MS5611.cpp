#include "AP_MS5611.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <math.h>

static const char *TAG = "AP_MS5611";

#define I2C_TIMEOUT_MS   100

#define CMD_RESET        0x1E
#define CMD_D1           0x40   // konverze tlaku
#define CMD_D2           0x50   // konverze teploty
#define CMD_ADC_READ     0x00
#define CMD_PROM_BASE    0xA0

// Doba konverze [ms] pro OSR 256/512/1024/2048/4096
static const uint8_t OSR_DELAYS[] = { 1, 2, 3, 5, 10 };

// -------------------------------------------------------------------------

AP_MS5611::AP_MS5611(i2c_master_bus_handle_t bus, uint8_t address)
    : _chip(Chip::UNKNOWN), _seaLevelHPa(1013.25f)
{
    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address  = address;
    dev_cfg.scl_speed_hz    = 400000;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &_dev));
}

// -------------------------------------------------------------------------

esp_err_t AP_MS5611::init()
{
    _chip = Chip::UNKNOWN;

    esp_err_t ret;

    ret = _reset();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Reset selhal: %s (0x%x)", esp_err_to_name(ret), ret);
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(5));   // reset trva max 2.8 ms

    ret = _readProm();
    if (ret != ESP_OK) return ret;

    // Overeni CRC-4 (kopie, protoze _crc4 modifikuje pole)
    uint16_t prom_copy[8];
    memcpy(prom_copy, _prom, sizeof(_prom));
    uint8_t crc_calc   = _crc4(prom_copy);
    uint8_t crc_stored = _prom[7] & 0x000F;
    if (crc_calc != crc_stored) {
        ESP_LOGW(TAG, "CRC-4 nesouhlasi: vypocitano 0x%X, ulozeno 0x%X", crc_calc, crc_stored);
    }

    // Autodetekce MS5611 vs MS5607:
    // Spravny vzorec da skutecny tlak (60000–115000 Pa = 600–1150 hPa, platne do ~4000 m n.m.).
    // Spatny vzorec da ~2x nebo ~0.5x skutecny tlak -> mimo tento rozsah.
    uint32_t d1, d2;
    ret = _readRaw(d1, d2, Osr::OSR_4096);
    if (ret != ESP_OK) return ret;

    float temp, press;

    _calcMS5611(d1, d2, temp, press);
    if (press >= 60000.0f && press <= 115000.0f) {
        _chip = Chip::MS5611;
    } else {
        _calcMS5607(d1, d2, temp, press);
        if (press >= 60000.0f && press <= 115000.0f) {
            _chip = Chip::MS5607;
        } else {
            _chip = Chip::MS5611;
            ESP_LOGW(TAG, "Nelze detekovat typ cipu (P=%.1f Pa), pouzivam MS5611 jako vychozi", press);
        }
    }

    ESP_LOGI(TAG, "Inicializovano: %s | T=%.2f °C, P=%.2f hPa",
             _chip == Chip::MS5607 ? "MS5607" : "MS5611",
             temp / 100.0f, press / 100.0f);

    return ESP_OK;
}

// -------------------------------------------------------------------------

esp_err_t AP_MS5611::read(float &temperature, float &pressure, Osr osr)
{
    temperature = INVALID_TEMP;
    pressure    = INVALID_TEMP;

    if (_chip == Chip::UNKNOWN) {
        temperature = NO_SENSOR_TEMP;
        pressure    = NO_SENSOR_TEMP;
        return ESP_ERR_INVALID_STATE;
    }

    uint32_t d1, d2;
    esp_err_t ret = _readRaw(d1, d2, osr);
    if (ret != ESP_OK) {
        // ESP_ERR_INVALID_STATE = NACK na I2C sbernici (specificke pro ESP32-P4 novy I2C driver)
        if (ret == ESP_ERR_NOT_FOUND || ret == ESP_ERR_TIMEOUT || ret == ESP_ERR_INVALID_STATE) {
            temperature = NO_SENSOR_TEMP;
            pressure    = NO_SENSOR_TEMP;
        }
        return ret;
    }

    float temp_raw, press_raw;
    if (_chip == Chip::MS5607) {
        _calcMS5607(d1, d2, temp_raw, press_raw);
    } else {
        _calcMS5611(d1, d2, temp_raw, press_raw);
    }

    temperature = temp_raw  / 100.0f;   // 0.01 °C → °C
    pressure    = press_raw / 100.0f;   // Pa    → hPa
    return ESP_OK;
}

// -------------------------------------------------------------------------

esp_err_t AP_MS5611::reset()
{
    esp_err_t ret = _reset();
    if (ret == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return ret;
}

esp_err_t AP_MS5611::calibrateAltitude(float knownAltitudeM, Osr osr)
{
    float temp, press;
    esp_err_t ret = read(temp, press, osr);
    if (ret != ESP_OK) return ret;

    // Inverze barometrickeho vzorce: P0 = P / (1 - h/44330)^5.255
    _seaLevelHPa = press / powf(1.0f - knownAltitudeM / 44330.0f, 5.255f);

    ESP_LOGI(TAG, "Kalibrace: h=%.0f m, P=%.2f hPa -> P0=%.2f hPa",
             knownAltitudeM, press, _seaLevelHPa);
    return ESP_OK;
}

float AP_MS5611::altitude(float pressureHPa) const
{
    return 44330.0f * (1.0f - powf(pressureHPa / _seaLevelHPa, 0.190295f));
}

// -------------------------------------------------------------------------
// Interni metody
// -------------------------------------------------------------------------

esp_err_t AP_MS5611::_reset()
{
    return _cmd(CMD_RESET);
}

esp_err_t AP_MS5611::_readProm()
{
    for (uint8_t i = 0; i < 8; i++) {
        uint8_t buf[2];
        esp_err_t ret = _readBytes(CMD_PROM_BASE + i * 2, buf, 2);
        if (ret != ESP_OK) return ret;
        _prom[i] = ((uint16_t)buf[0] << 8) | buf[1];
    }
    return ESP_OK;
}

esp_err_t AP_MS5611::_readRaw(uint32_t &d1, uint32_t &d2, Osr osr)
{
    esp_err_t ret;
    uint8_t delay_ms = OSR_DELAYS[(uint8_t)osr >> 1];
    uint8_t buf[3];

    // Konverze D1 (tlak)
    ret = _cmd(CMD_D1 | (uint8_t)osr);
    if (ret != ESP_OK) return ret;
    vTaskDelay(pdMS_TO_TICKS(delay_ms));

    ret = _readBytes(CMD_ADC_READ, buf, 3);
    if (ret != ESP_OK) return ret;
    d1 = ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | buf[2];

    // Konverze D2 (teplota)
    ret = _cmd(CMD_D2 | (uint8_t)osr);
    if (ret != ESP_OK) return ret;
    vTaskDelay(pdMS_TO_TICKS(delay_ms));

    ret = _readBytes(CMD_ADC_READ, buf, 3);
    if (ret != ESP_OK) return ret;
    d2 = ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | buf[2];

    return ESP_OK;
}

// -------------------------------------------------------------------------
// Kompenzacni vzorce dle datasheetu MS5611-01BA03
// Vysledky: temp v 0.01 °C, press v Pa
// -------------------------------------------------------------------------

void AP_MS5611::_calcMS5611(uint32_t d1, uint32_t d2, float &temp, float &press)
{
    int32_t dT   = (int32_t)d2 - ((int32_t)_prom[5] << 8);
    int32_t TEMP = 2000 + ((int64_t)dT * _prom[6]) / (1 << 23);

    int64_t OFF  = ((int64_t)_prom[2] << 16) + ((int64_t)_prom[4] * dT) / (1 << 7);
    int64_t SENS = ((int64_t)_prom[1] << 15) + ((int64_t)_prom[3] * dT) / (1 << 8);

    // Korekce druheho radu (pod 20 °C)
    int64_t T2 = 0, OFF2 = 0, SENS2 = 0;
    if (TEMP < 2000) {
        T2    = (int64_t)dT * dT / (1LL << 31);
        OFF2  = 5LL * (TEMP - 2000) * (TEMP - 2000) / 2;
        SENS2 = 5LL * (TEMP - 2000) * (TEMP - 2000) / 4;
        if (TEMP < -1500) {
            OFF2  += 7LL  * (TEMP + 1500) * (TEMP + 1500);
            SENS2 += 11LL * (TEMP + 1500) * (TEMP + 1500) / 2;
        }
    }

    TEMP -= T2;
    OFF  -= OFF2;
    SENS -= SENS2;

    int32_t P = ((int64_t)d1 * SENS / (1LL << 21) - OFF) / (1LL << 15);

    temp  = (float)TEMP;
    press = (float)P;
}

// -------------------------------------------------------------------------
// Kompenzacni vzorce dle datasheetu MS5607-02BA03
// Lisi se posuvy bitu pro C1–C4 a korekce druheho radu
// -------------------------------------------------------------------------

void AP_MS5611::_calcMS5607(uint32_t d1, uint32_t d2, float &temp, float &press)
{
    int32_t dT   = (int32_t)d2 - ((int32_t)_prom[5] << 8);
    int32_t TEMP = 2000 + ((int64_t)dT * _prom[6]) / (1 << 23);

    int64_t OFF  = ((int64_t)_prom[2] << 17) + ((int64_t)_prom[4] * dT) / (1 << 6);
    int64_t SENS = ((int64_t)_prom[1] << 16) + ((int64_t)_prom[3] * dT) / (1 << 7);

    // Korekce druheho radu (pod 20 °C)
    int64_t T2 = 0, OFF2 = 0, SENS2 = 0;
    if (TEMP < 2000) {
        T2    = (int64_t)dT * dT / (1LL << 31);
        OFF2  = 61LL * (TEMP - 2000) * (TEMP - 2000) / 16;
        SENS2 = 2LL  * (TEMP - 2000) * (TEMP - 2000);
        if (TEMP < -1500) {
            OFF2  += 15LL * (TEMP + 1500) * (TEMP + 1500);
            SENS2 += 8LL  * (TEMP + 1500) * (TEMP + 1500);
        }
    }

    TEMP -= T2;
    OFF  -= OFF2;
    SENS -= SENS2;

    int32_t P = ((int64_t)d1 * SENS / (1LL << 21) - OFF) / (1LL << 15);

    temp  = (float)TEMP;
    press = (float)P;
}

// -------------------------------------------------------------------------
// CRC-4 dle referencni implementace TE Connectivity AN520
// Parametr prom je kopirovany — funkce modifikuje prom[7]
// -------------------------------------------------------------------------

uint8_t AP_MS5611::_crc4(uint16_t prom[8])
{
    uint16_t n_rem = 0;
    prom[7] &= 0xFF00;  // nulovani CRC nibble

    for (uint8_t cnt = 0; cnt < 16; cnt++) {
        if (cnt % 2 == 1) {
            n_rem ^= (uint8_t)(prom[cnt >> 1] & 0x00FF);
        } else {
            n_rem ^= (uint8_t)(prom[cnt >> 1] >> 8);
        }
        for (uint8_t n_bit = 8; n_bit > 0; n_bit--) {
            n_rem = (n_rem & 0x8000) ? (n_rem << 1) ^ 0x3000 : (n_rem << 1);
        }
    }
    return (n_rem >> 12) & 0x0F;
}

// -------------------------------------------------------------------------

esp_err_t AP_MS5611::_cmd(uint8_t cmd)
{
    return i2c_master_transmit(_dev, &cmd, 1, I2C_TIMEOUT_MS);
}

esp_err_t AP_MS5611::_readBytes(uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_transmit_receive(_dev, &reg, 1, buf, len, I2C_TIMEOUT_MS);
}
