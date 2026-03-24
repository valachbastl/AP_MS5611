#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"

class AP_MS5611
{
public:
    enum class Osr  { OSR_256 = 0, OSR_512 = 2, OSR_1024 = 4, OSR_2048 = 6, OSR_4096 = 8 };
    enum class Chip { UNKNOWN, MS5611, MS5607 };

    static constexpr float NO_SENSOR_TEMP = -126.0f;  // senzor nenalezen na adrese (nepripojeno)
    static constexpr float INVALID_TEMP   = -127.0f;  // senzor nalezen, ale cteni selhalo

    /**
     * @brief Konstruktor
     * @param bus     I2C master bus handle (z i2c_new_master_bus)
     * @param address I2C adresa: 0x77 = CSB na GND nebo odpojen (vychozi),
     *                            0x76 = CSB na VCC
     */
    AP_MS5611(i2c_master_bus_handle_t bus, uint8_t address = 0x77);

    /**
     * @brief Reset, nacteni PROM, overeni CRC-4, autodetekce MS5611/MS5607.
     *        Musi byt zavolano pred read().
     * @return ESP_OK pri uspechu
     */
    esp_err_t init();

    /**
     * @brief Zmeri teplotu a tlak
     * @param temperature Vystupni teplota [°C]
     * @param pressure    Vystupni tlak [hPa]
     * @param osr         Oversampling ratio (vychozi OSR_4096, nejpresnejsi)
     * @return ESP_OK pri uspechu
     */
    esp_err_t read(float &temperature, float &pressure, Osr osr = Osr::OSR_4096);

    /**
     * @brief Soft reset senzoru (~5 ms). PROM a kalibrace zustavaji zachovany.
     * @return ESP_OK pri uspechu
     */
    esp_err_t reset();

    /**
     * @brief Kalibruje referencni tlak na hladine more podle zname nadmorske vysky.
     *        Zmeri aktualni tlak a dopocita P0. Volat az po init().
     * @param knownAltitudeM Znama nadmorska vyska mista mereni [m]
     * @param osr            Oversampling ratio pro mereni (vychozi OSR_4096)
     * @return ESP_OK pri uspechu
     */
    esp_err_t calibrateAltitude(float knownAltitudeM, Osr osr = Osr::OSR_4096);

    /**
     * @brief Vypocita nadmorskou vysku z tlaku
     * @param pressureHPa Tlak [hPa]
     * @return Nadmorska vyska [m], pouziva kalibrované P0 (nebo 1013.25 hPa bez kalibrace)
     */
    float altitude(float pressureHPa) const;

    /**
     * @brief Vrati kalibrovaný referencni tlak na hladine more [hPa]
     */
    float getSeaLevelHPa() const { return _seaLevelHPa; }

    /**
     * @brief Vrati detekovany typ cipu po zavolani init()
     */
    Chip getChipType() const { return _chip; }

private:
    i2c_master_dev_handle_t _dev;
    uint16_t _prom[8];
    Chip     _chip;
    float    _seaLevelHPa;

    esp_err_t _reset();
    esp_err_t _readProm();
    esp_err_t _readRaw(uint32_t &d1, uint32_t &d2, Osr osr);
    void      _calcMS5611(uint32_t d1, uint32_t d2, float &temp, float &press);
    void      _calcMS5607(uint32_t d1, uint32_t d2, float &temp, float &press);
    uint8_t   _crc4(uint16_t prom[8]);
    esp_err_t _cmd(uint8_t cmd);
    esp_err_t _readBytes(uint8_t reg, uint8_t *buf, size_t len);
};
