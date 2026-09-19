// DS18B20 sensor node for the ESP-NOW packet bus.
//
//   this ESP32-C3 --ESP-NOW--> ESP8266 watchdog --HTTP--> espnow-service --> /home-assistant
//
// One measurement at a time, start to finish: convert, transmit, retry until the radio
// acknowledges or the attempts run out, then convert again. Nothing runs on a fixed
// cadence and nothing is ever queued, so a reading is never abandoned half-sent and the
// retransmission budget is always available in full.
//
// The sequence number is what the service counts gaps in -- an ESP8266 gateway cannot
// report RSSI, so delivery ratio derived from those gaps is the substitute for it. Every
// retransmission reuses the number, because it is the same measurement; it advances only
// once the reading is resolved, delivered or definitively lost.
//
// Board: ESP32-C3 (native USB). Build and flash with
//   arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc .
//   arduino-cli upload  --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc --port /dev/ttyACM0 .
// CDCOnBoot=cdc matters: without it Serial goes to the UART0 pins, not the USB cable,
// and the board looks mute.
//
// DS18B20 wiring -- flat face towards you, legs down: pin 1 GND, pin 2 DQ, pin 3 VDD.
//
//     3V3 ──┬──────────── VDD
//        4.7 kΩ
//   GPIO10 ─┴──────────── DQ          GND ──── GND
//
// The 4.7 kΩ is not optional. The C3's internal pull-up is ~45 kΩ, roughly ten times too
// weak: 1-Wire signals a 1 by releasing the line, and the RC rise against the bus
// capacitance is then too slow to be read reliably. It may survive a few centimetres of
// breadboard wire and fail as soon as there is a real lead on it.

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "Calibration.h"

// The access point is pinned to channel 1 and ESP-NOW cannot cross channels, so every
// peer hardcodes this. A mismatch makes every packet vanish with no error anywhere.
static const uint8_t ESPNOW_CHANNEL = 1;

// The watchdog's STA MAC. It relays whatever it receives to espnow-service.
static uint8_t gatewayMac[] = {0x68, 0xC6, 0x3A, 0xD1, 0x91, 0x18};

// Lowered TX power, and this is not optional on this module. At the default 20 dBm it
// cannot hold up on USB power -- ~/Arduino/esp32-c3 records association requests expiring
// (reason=4) -- and left at full power this sketch boot-loops on TG1WDT_SYS_RST before a
// single byte of serial escapes. The access point is metres away, so this costs nothing.
static const wifi_power_t WIFI_TX_POWER = WIFI_POWER_8_5dBm;

// The board's blue LED. Active low: LOW is lit. Toggled once per reading, which at roughly
// one reading a second is a clear heartbeat.
static const uint8_t LED_PIN = 8;
static const bool LED_ACTIVE_LOW = true;

// --- DS18B20 -------------------------------------------------------------------------
// GPIO10 has no strapping role, is not a flash pin and is not the USB pair. GPIO3..7 are
// equally fine; GPIO2, 8 and 9 are strapping pins and 11..17 belong to the flash.
static const uint8_t ONE_WIRE_PIN = 10;
static const uint8_t SENSOR_RESOLUTION_BITS = 12;
// Conversion time is set by the resolution: 9 bits 94 ms, 10 bits 188 ms, 11 bits 375 ms,
// 12 bits 750 ms. Computed here rather than asked of the library, whose signature for this
// has changed between versions. The margin covers a slow part.
static const uint32_t CONVERSION_MS = 750;
static const uint32_t CONVERSION_MARGIN_MS = 50;
// 85.00 is both the DS18B20 power-on-reset sentinel and a legitimate temperature.
// CALIBRATION.md section 6 is explicit: reject it only when other sensors in the same
// frame disagree by more than 5 C, and "with no other sensors available, treat it as
// real". There is one sensor here, so it is transmitted as a reading. This reverses the
// earlier behaviour in this sketch, which discarded it. Note the practical tension: for a
// room sensor an exact 85.00 is far more likely to be the sentinel than the weather, so if
// this node is ever left somewhere cool and starts reporting 85, suspect a read that
// raced the first conversion rather than a heatwave.
static const float SENSOR_MIN_VALID_C = -55.0f;
static const float SENSOR_MAX_VALID_C = 125.0f;

// Retransmissions after the first attempt, so up to 11 transmissions of one reading.
// ESP-NOW already retries at the MAC layer; this is the layer above it, for when the whole
// exchange fails and the send callback reports no acknowledgement. Unlike the previous
// fixed-cadence version, nothing supersedes a reading in flight, so this ceiling is now
// actually reachable.
static const uint8_t MAX_RETRANSMISSIONS = 10;

// ESCAPE HATCH ONLY, deliberately far longer than any real callback latency. It was once
// 30 ms, sized against an unreachable peer which fails fast -- but a weak *present* link
// makes the MAC layer retry harder before reporting, so the callback takes longer, the
// timeout fired early, and esp_now_send() was called again with a send still in flight.
// That overlapped transmissions and misattributed their callbacks. A timeout now abandons
// the reading; retransmission happens only on a real failure callback.
static const uint32_t ACK_TIMEOUT_MS = 500;

static const uint32_t REPORT_INTERVAL_MS = 5000;
static const uint32_t USB_SETTLE_MS = 2000;
static const int SERIAL_BAUD = 115200;

// Used only when no DS18B20 answers, so the pipeline can still be exercised with no sensor
// attached. Such packets carry "sim":1 so nothing downstream mistakes them for readings.
static const float DUMMY_BASE_CELSIUS = 21.0f;
static const float DUMMY_SWING_CELSIUS = 4.0f;
static const float DUMMY_PERIOD_READINGS = 60.0f;

OneWire oneWire(ONE_WIRE_PIN);
DallasTemperature sensors(&oneWire);
DeviceAddress sensorAddress;
static bool sensorPresent = false;

// Convert, then transmit, then convert again. Only ever in one of the two.
enum Phase { PHASE_CONVERTING, PHASE_TRANSMITTING };
static Phase phase = PHASE_CONVERTING;
static unsigned long conversionReadyAt = 0;

static uint32_t sequence = 0;
static uint32_t delivered = 0;         // readings acknowledged, first try or later
static uint32_t retransmissions = 0;   // extra transmissions spent getting them through
static uint32_t failedReadings = 0;    // gave up after MAX_RETRANSMISSIONS
static uint32_t invalidReadings = 0;   // sensor read rejected, nothing transmitted
static float lastRawCelsius = 0.0f;
static float lastCelsius = 0.0f;
// NULL when this sensor's ROM is not in the calibration table, in which case the raw
// value is reported and marked uncalibrated -- never a guessed correction.
static const SensorCalibration * calibration = NULL;

// Written by the send callback, which runs in the WiFi task -- hence volatile.
static volatile bool ackArrived = false;
static volatile bool ackWasSuccess = false;

static bool awaitingAck = false;
static char currentPayload[64];
static uint8_t currentLength = 0;
static uint8_t attemptsLeft = 0;
static unsigned long attemptSentAt = 0;

static unsigned long lastReport = 0;
static bool ledLit = false;

void setLed(bool lit) {
  digitalWrite(LED_PIN, (lit == LED_ACTIVE_LOW) ? LOW : HIGH);
}

// WiFi task context: set a flag and return. All the decisions happen in loop().
void onSent(const esp_now_send_info_t * info, esp_now_send_status_t status) {
  (void) info;
  ackWasSuccess = (status == ESP_NOW_SEND_SUCCESS);
  ackArrived = true;
}

void transmitCurrent() {
  ackArrived = false;
  attemptSentAt = millis();
  esp_now_send(gatewayMac, (const uint8_t *) currentPayload, currentLength);
}

float syntheticCelsius(uint32_t readingNumber) {
  float phase = 2.0f * (float) M_PI * (float) readingNumber / DUMMY_PERIOD_READINGS;
  return DUMMY_BASE_CELSIUS + DUMMY_SWING_CELSIUS * sinf(phase);
}

void startConversion(unsigned long now) {
  if (sensorPresent) {
    sensors.requestTemperatures();   // non-blocking: setWaitForConversion(false) in setup
  }
  conversionReadyAt = now + CONVERSION_MS + CONVERSION_MARGIN_MS;
  phase = PHASE_CONVERTING;
}

void setup() {
  // Lit immediately, before anything that could hang: the LED alone says the app booted.
  pinMode(LED_PIN, OUTPUT);
  setLed(true);

  Serial.begin(SERIAL_BAUD);
  delay(USB_SETTLE_MS);
  Serial.println();
  Serial.println("=== DS18B20 ESP-NOW sensor ===");
  Serial.printf("reset reason=%d\n", (int) esp_reset_reason());

  sensors.begin();
  sensors.setWaitForConversion(false);   // never block the loop for 750 ms
  uint8_t found = sensors.getDeviceCount();
  sensorPresent = found > 0 && sensors.getAddress(sensorAddress, 0);
  if (sensorPresent) {
    sensors.setResolution(sensorAddress, SENSOR_RESOLUTION_BITS);
    Serial.printf("DS18B20 on GPIO%u, %u-bit, address ", ONE_WIRE_PIN,
                  SENSOR_RESOLUTION_BITS);
    for (uint8_t index = 0; index < 8; index++) {
      Serial.printf("%02x", sensorAddress[index]);
    }
    Serial.println();

    calibration = calibrationForRom(sensorAddress);
    if (calibration == NULL) {
      Serial.println("  NOT in the calibration table -- raw values only, marked cal:0");
    } else {
      // The document's own test vectors, run here on this hardware. Passing them proves
      // the double-precision Horner evaluation on this chip matches the reference, not
      // merely that the coefficients were copied across correctly.
      double worstError = 0.0;
      bool passed = calibrationSelfTest(*calibration, &worstError);
      Serial.printf("  calibration %s: %u test vectors, worst error %.6f C (tol %.3f)\n",
                    passed ? "OK" : "FAILED", CALIBRATION_TEST_POINTS, worstError,
                    CALIBRATION_TEST_TOLERANCE_C);
      if (!passed) {
        // Reporting a wrong number confidently is worse than reporting a raw one.
        Serial.println("  refusing to apply a calibration that fails its own vectors");
        calibration = NULL;
      }
    }
  } else {
    Serial.printf("NO DS18B20 on GPIO%u (%u devices) -- sending synthetic values marked "
                  "\"sim\":1. Check the 4.7k pull-up to 3V3.\n", ONE_WIRE_PIN, found);
  }
  Serial.flush();

  WiFi.mode(WIFI_STA);
  // ESP-NOW only: never associate. An association would drag the radio onto the access
  // point's channel, which is the one thing that must not change here.
  WiFi.disconnect();
  WiFi.setSleep(false);           // modem sleep would park the radio between packets
  WiFi.setTxPower(WIFI_TX_POWER); // before any transmitting: see WIFI_TX_POWER above

  if (esp_now_init() != ESP_OK) {
    Serial.println("esp_now_init failed -- nothing will be sent");
    return;
  }
  esp_now_register_send_cb(onSent);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, gatewayMac, ESP_NOW_ETH_ALEN);
  peer.channel = ESPNOW_CHANNEL;
  peer.encrypt = false;
  esp_err_t peerAdded = esp_now_add_peer(&peer);
  Serial.printf("peer %02x:%02x:%02x:%02x:%02x:%02x: %s\n",
                gatewayMac[0], gatewayMac[1], gatewayMac[2],
                gatewayMac[3], gatewayMac[4], gatewayMac[5], esp_err_to_name(peerAdded));

  uint8_t primary = 0;
  wifi_second_chan_t second;
  esp_wifi_get_channel(&primary, &second);
  Serial.printf("radio on channel %u, my MAC %s\n", primary, WiFi.macAddress().c_str());
  Serial.flush();

  startConversion(millis());
}

// The finished conversion, or NAN when it cannot be trusted. Bit-banged 1-Wire needs
// microsecond timing with interrupts masked and the WiFi task will occasionally disturb
// it, so a bad read is expected now and then and must never be transmitted as data.
float readSensor() {
  if (!sensorPresent) {
    return syntheticCelsius(sequence);
  }
  float celsius = sensors.getTempC(sensorAddress);
  // -127 means disconnected: always reject. 85.00 is deliberately NOT rejected -- see the
  // note on SENSOR_MIN_VALID_C above.
  if (celsius == DEVICE_DISCONNECTED_C
      || celsius <= SENSOR_MIN_VALID_C || celsius >= SENSOR_MAX_VALID_C) {
    return NAN;
  }
  return celsius;
}

// Resolves the reading in flight: acknowledged, worth another try, or given up on.
void serviceAcknowledgement(unsigned long now) {
  if (!ackArrived) {
    if (now - attemptSentAt >= ACK_TIMEOUT_MS) {
      // The callback never came. Deliberately no retransmission here: sending again while
      // one may still be in flight is exactly what broke this on a weak link.
      failedReadings++;
      sequence++;
      awaitingAck = false;
    }
    return;
  }

  ackArrived = false;

  if (ackWasSuccess) {
    delivered++;
    sequence++;              // this measurement made it; the next one is a new number
    awaitingAck = false;
    return;
  }

  if (attemptsLeft > 0) {
    attemptsLeft--;
    retransmissions++;
    transmitCurrent();       // same bytes, same seq -- it is the same measurement
    return;
  }

  // Out of retries. Consume the number so the gap is visible to the service as real loss.
  failedReadings++;
  sequence++;
  awaitingAck = false;
}

void loop() {
  unsigned long now = millis();

  if (phase == PHASE_CONVERTING) {
    if ((long) (now - conversionReadyAt) < 0) {
      return;                        // still converting
    }
    float celsius = readSensor();
    if (isnan(celsius)) {
      invalidReadings++;
      startConversion(now);          // nothing worth sending; measure again
      return;
    }
    lastRawCelsius = celsius;
    if (calibration != NULL) {
      lastCelsius = (float) calibratedCelsius(*calibration, (double) celsius);
    } else {
      lastCelsius = celsius;
    }

    // Two decimals at most: the correction cannot outrun the sensor's own resolution, and
    // CALIBRATION.md says not to present calibrated values with more precision than that.
    if (!sensorPresent) {
      currentLength = (uint8_t) snprintf(currentPayload, sizeof(currentPayload),
                                         "{\"seq\":%lu,\"t\":%.2f,\"sim\":1}",
                                         (unsigned long) sequence, lastCelsius);
    } else if (calibration == NULL) {
      currentLength = (uint8_t) snprintf(currentPayload, sizeof(currentPayload),
                                         "{\"seq\":%lu,\"t\":%.2f,\"cal\":0}",
                                         (unsigned long) sequence, lastCelsius);
    } else {
      CalibrationQuality quality = calibrationQuality(lastCelsius);
      if (quality == CALIBRATION_QUALITY_VALID) {
        currentLength = (uint8_t) snprintf(currentPayload, sizeof(currentPayload),
                                           "{\"seq\":%lu,\"t\":%.2f,\"raw\":%.2f}",
                                           (unsigned long) sequence, lastCelsius,
                                           lastRawCelsius);
      } else {
        currentLength = (uint8_t) snprintf(currentPayload, sizeof(currentPayload),
                                           "{\"seq\":%lu,\"t\":%.2f,\"raw\":%.2f,\"q\":\"%s\"}",
                                           (unsigned long) sequence, lastCelsius,
                                           lastRawCelsius, calibrationQualityName(quality));
      }
    }
    attemptsLeft = MAX_RETRANSMISSIONS;
    awaitingAck = true;
    transmitCurrent();
    phase = PHASE_TRANSMITTING;
    ledLit = !ledLit;
    setLed(ledLit);
    return;
  }

  serviceAcknowledgement(now);
  if (!awaitingAck) {
    startConversion(now);            // resolved either way: take the next measurement
  }

  if (now - lastReport >= REPORT_INTERVAL_MS) {
    lastReport = now;
    uint32_t resolved = delivered + failedReadings;
    Serial.printf("t=%.2fC raw=%.2fC seq=%lu delivered=%lu failed=%lu invalid=%lu retx=%lu "
                  "(%.2f retx/reading, %.2f readings/s) uptime=%lus\n",
                  lastCelsius, lastRawCelsius, (unsigned long) sequence,
                  (unsigned long) delivered,
                  (unsigned long) failedReadings, (unsigned long) invalidReadings,
                  (unsigned long) retransmissions,
                  resolved ? (double) retransmissions / resolved : 0.0,
                  now ? resolved * 1000.0 / now : 0.0, now / 1000);
  }
}
