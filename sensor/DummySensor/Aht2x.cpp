#include "Aht2x.h"
#include <Wire.h>

static const uint8_t AHT2X_ADDRESS = 0x38;
static const uint32_t AHT2X_I2C_HZ = 100000;
static const uint8_t AHT2X_STATUS_BUSY = 0x80;
static const uint8_t AHT2X_STATUS_CALIBRATED = 0x08;
static const uint8_t AHT2X_INIT[] = {0xBE, 0x08, 0x00};
static const uint8_t AHT2X_TRIGGER[] = {0xAC, 0x33, 0x00};
static const uint32_t AHT2X_INIT_MS = 10;
// Status, 20 bits humidity, 20 bits temperature, CRC.
static const uint8_t AHT2X_FRAME_BYTES = 7;
static const uint8_t AHT2X_CRC_INIT = 0xFF;
static const uint8_t AHT2X_CRC_POLYNOMIAL = 0x31;
static const float AHT2X_FULL_SCALE = 1048576.0f;   // 2^20
static const float AHT2X_PERCENT = 100.0f;
static const float AHT2X_CELSIUS_SPAN = 200.0f;
static const float AHT2X_CELSIUS_OFFSET = 50.0f;

static void releaseBus(uint8_t sdaPin, uint8_t sclPin) {
  Wire.end();
  pinMode(sdaPin, INPUT);
  pinMode(sclPin, INPUT);
}

static bool sendCommand(const uint8_t * bytes, uint8_t length) {
  Wire.beginTransmission(AHT2X_ADDRESS);
  Wire.write(bytes, length);
  return Wire.endTransmission() == 0;
}

static uint8_t crc8(const uint8_t * data, uint8_t length) {
  uint8_t crc = AHT2X_CRC_INIT;
  for (uint8_t index = 0; index < length; index++) {
    crc ^= data[index];
    for (uint8_t bit = 0; bit < 8; bit++) {
      crc = (crc & 0x80) ? (uint8_t) ((crc << 1) ^ AHT2X_CRC_POLYNOMIAL) : (uint8_t) (crc << 1);
    }
  }
  return crc;
}

bool aht2xBegin(uint8_t sdaPin, uint8_t sclPin) {
  Wire.begin(sdaPin, sclPin, AHT2X_I2C_HZ);
  bool ok = Wire.requestFrom(AHT2X_ADDRESS, (uint8_t) 1) == 1;
  if (ok && !(Wire.read() & AHT2X_STATUS_CALIBRATED)) {
    ok = sendCommand(AHT2X_INIT, sizeof(AHT2X_INIT));
    delay(AHT2X_INIT_MS);
  }
  releaseBus(sdaPin, sclPin);
  return ok;
}

bool aht2xStart(uint8_t sdaPin, uint8_t sclPin) {
  Wire.begin(sdaPin, sclPin, AHT2X_I2C_HZ);
  bool ok = sendCommand(AHT2X_TRIGGER, sizeof(AHT2X_TRIGGER));
  releaseBus(sdaPin, sclPin);
  return ok;
}

bool aht2xRead(uint8_t sdaPin, uint8_t sclPin, Aht2xReading * reading) {
  Wire.begin(sdaPin, sclPin, AHT2X_I2C_HZ);
  uint8_t frame[AHT2X_FRAME_BYTES] = {0};
  uint8_t received = Wire.requestFrom(AHT2X_ADDRESS, AHT2X_FRAME_BYTES);
  for (uint8_t index = 0; index < received; index++) {
    frame[index] = Wire.read();
  }
  releaseBus(sdaPin, sclPin);

  if (received != AHT2X_FRAME_BYTES || (frame[0] & AHT2X_STATUS_BUSY)
      || crc8(frame, AHT2X_FRAME_BYTES - 1) != frame[AHT2X_FRAME_BYTES - 1]) {
    return false;
  }
  uint32_t rawHumidity = ((uint32_t) frame[1] << 12) | ((uint32_t) frame[2] << 4)
                       | (frame[3] >> 4);
  uint32_t rawCelsius = ((uint32_t) (frame[3] & 0x0F) << 16) | ((uint32_t) frame[4] << 8)
                      | frame[5];
  reading->humidityPercent = rawHumidity / AHT2X_FULL_SCALE * AHT2X_PERCENT;
  reading->celsius = rawCelsius / AHT2X_FULL_SCALE * AHT2X_CELSIUS_SPAN - AHT2X_CELSIUS_OFFSET;
  return true;
}
