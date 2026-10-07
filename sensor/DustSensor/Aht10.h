#ifndef AHT10_H
#define AHT10_H

#include "Arduino.h"

// AHT10 humidity and temperature sensor on I2C, address 0x38.
//
// Split into start and read so the ~80 ms measurement never blocks loop(): the PMS pushes a
// frame every second into a serial buffer that must keep being drained, and a blocking
// driver would stall it. The AHT10, unlike the AHT20, sends no CRC, so a read is accepted
// only on a clear busy bit, a set calibration bit and values that are not stuck at the
// all-zero or all-one patterns of a bus that is not really there.

struct Aht10Reading {
  float humidityPercent;
  float celsius;
};

// Brings up the bus and sends the calibration init if the sensor asks for it. False when
// nothing answers at 0x38.
bool aht10Begin(uint8_t sdaPin, uint8_t sclPin);

// Starts one measurement. The result is ready AHT10_MEASURE_MS later.
bool aht10Start();

// Reads the measurement started by aht10Start(). False on any doubt about the frame.
bool aht10Read(Aht10Reading *reading);

static const uint32_t AHT10_MEASURE_MS = 80;

#endif
