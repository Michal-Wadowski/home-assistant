#ifndef AHT2X_H
#define AHT2X_H

#include "Arduino.h"

// AHT20/21/25 humidity and temperature sensor on I2C, address 0x38.
//
// Split into start and read so the ~80 ms measurement runs while the node is already light
// sleeping through the DS18B20 conversion, instead of being waited out awake -- which is
// what every library driver does. The bus is brought up only around each transaction and
// released afterwards, so nothing drives SDA or SCL through a sleep: the module's pull-ups
// hold both lines high and no current flows.

struct Aht2xReading {
  float humidityPercent;
  float celsius;
};

// Checks the sensor answers and, if its calibration bit is clear, sends the init command.
// Only needed once per power-on; returns false when nothing answers at 0x38.
bool aht2xBegin(uint8_t sdaPin, uint8_t sclPin);

// Starts one measurement. The result is ready AHT2X_MEASURE_MS later.
bool aht2xStart(uint8_t sdaPin, uint8_t sclPin);

// Reads the measurement started by aht2xStart(). False when the sensor did not answer,
// was still busy, or the CRC failed -- a bad read is never returned as data.
bool aht2xRead(uint8_t sdaPin, uint8_t sclPin, Aht2xReading * reading);

static const uint32_t AHT2X_MEASURE_MS = 80;

#endif
