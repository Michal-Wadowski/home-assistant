#include "Aht10.h"
#include <Wire.h>

static const uint8_t AHT10_ADDRESS = 0x38;
static const uint32_t AHT10_I2C_HZ = 100000;
static const uint8_t AHT10_STATUS_BUSY = 0x80;
static const uint8_t AHT10_STATUS_CALIBRATED = 0x08;
// The AHT10's init command; the AHT20 uses 0xBE in its place.
static const uint8_t AHT10_INIT[] = {0xE1, 0x08, 0x00};
static const uint8_t AHT10_TRIGGER[] = {0xAC, 0x33, 0x00};
static const uint32_t AHT10_INIT_MS = 20;
// Status, then 20 bits humidity and 20 bits temperature. No CRC on this part.
static const uint8_t AHT10_FRAME_BYTES = 6;
static const uint32_t AHT10_RAW_MAX = 0xFFFFF;
static const float AHT10_FULL_SCALE = 1048576.0f;   // 2^20
static const float AHT10_PERCENT = 100.0f;
static const float AHT10_CELSIUS_SPAN = 200.0f;
static const float AHT10_CELSIUS_OFFSET = 50.0f;

static bool sendCommand(const uint8_t *bytes, uint8_t length) {
  Wire.beginTransmission(AHT10_ADDRESS);
  Wire.write(bytes, length);
  return Wire.endTransmission() == 0;
}

bool aht10Begin(uint8_t sdaPin, uint8_t sclPin) {
  Wire.begin(sdaPin, sclPin);
  Wire.setClock(AHT10_I2C_HZ);
  if (Wire.requestFrom(AHT10_ADDRESS, (uint8_t) 1) != 1) {
    return false;
  }
  if (!(Wire.read() & AHT10_STATUS_CALIBRATED)) {
    if (!sendCommand(AHT10_INIT, sizeof(AHT10_INIT))) {
      return false;
    }
    delay(AHT10_INIT_MS);
  }
  return true;
}

bool aht10Start() {
  return sendCommand(AHT10_TRIGGER, sizeof(AHT10_TRIGGER));
}

bool aht10Read(Aht10Reading *reading) {
  uint8_t frame[AHT10_FRAME_BYTES] = {0};
  uint8_t received = Wire.requestFrom(AHT10_ADDRESS, AHT10_FRAME_BYTES);
  for (uint8_t index = 0; index < received; index++) {
    frame[index] = Wire.read();
  }
  if (received != AHT10_FRAME_BYTES || (frame[0] & AHT10_STATUS_BUSY)
      || !(frame[0] & AHT10_STATUS_CALIBRATED)) {
    return false;
  }
  uint32_t rawHumidity = ((uint32_t) frame[1] << 12) | ((uint32_t) frame[2] << 4)
                       | (frame[3] >> 4);
  uint32_t rawCelsius = ((uint32_t) (frame[3] & 0x0F) << 16) | ((uint32_t) frame[4] << 8)
                      | frame[5];
  if (rawHumidity == 0 || rawHumidity == AHT10_RAW_MAX
      || rawCelsius == 0 || rawCelsius == AHT10_RAW_MAX) {
    return false;
  }
  reading->humidityPercent = rawHumidity / AHT10_FULL_SCALE * AHT10_PERCENT;
  reading->celsius = rawCelsius / AHT10_FULL_SCALE * AHT10_CELSIUS_SPAN - AHT10_CELSIUS_OFFSET;
  return true;
}
