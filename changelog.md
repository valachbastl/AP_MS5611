# Changelog

## [1.0.0] - 2026-03-24

### Added
- Mereni tlaku a teploty `read(temperature, pressure, osr)` s volitelnym OSR (256–4096)
- Autodetekce typu cipu MS5611 vs MS5607 v `init()` (pokryva cinske klony)
- Kompenzace druheho radu teploty dle datasheetů MS5611-01BA03 a MS5607-02BA03
- CRC-4 validace PROM dat pri inicializaci
- Výpocet nadmorske vysky `altitude(pressureHPa)` - ISA barometrický vzorec
- Kalibrace referencniho tlaku `calibrateAltitude(knownAltitudeM)` ze zname vysky
- Soft reset `reset()` - zachovava PROM a kalibraci
- Sentinel hodnoty: `-126.0f` (NO_SENSOR_TEMP) = senzor nenalezen, `-127.0f` (ERROR_TEMP) = chyba cteni
- Podpora adres 0x77 (CSB=GND, vychozi) a 0x76 (CSB=VCC)
