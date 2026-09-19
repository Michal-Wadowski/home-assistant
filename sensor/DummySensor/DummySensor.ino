// DS18B20 sensor node for the ESP-NOW packet bus.
//
//   this ESP32-C3 --ESP-NOW--> ESP8266 watchdog --HTTP--> espnow-service --> /home-assistant
//
// One frame at a time, start to finish: convert every sensor on the bus, transmit them
// together, retry until the radio acknowledges or the attempts run out, then convert
// again. A frame carries one sequence number however many sensors are in it. Nothing runs on a fixed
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
// Several sensors share one bus: every DQ to the same pin, one 4.7k pull-up for the bus
// as a whole, not one per sensor. They are found and read by ROM address, so nothing has
// to be configured when one is added or removed.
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
// Discovery ceiling. A frame holds fewer than this in practice -- see FRAME_BYTES.
static const uint8_t MAX_SENSORS = 8;
// Short name for a sensor in the frame: the ROM's last three bytes. Distinct across all
// eighteen sensors in the calibration chain (checked), and a collision among whatever is
// actually attached is detected at boot and falls back to the full ROM for everything.
static const uint8_t SHORT_ID_BYTES = 3;
static const uint8_t SHORT_ID_CHARS = SHORT_ID_BYTES * 2 + 1;
static const uint8_t FULL_ID_CHARS = CALIBRATION_ROM_BYTES * 2 + 1;
// Conversion time is set by the resolution: 9 bits 94 ms, 10 bits 188 ms, 11 bits 375 ms,
// 12 bits 750 ms. Computed here rather than asked of the library, whose signature for this
// has changed between versions. The margin covers a slow part.
static const uint32_t CONVERSION_MS = 750;
static const uint32_t CONVERSION_MARGIN_MS = 50;
// 85.00 is both the DS18B20 power-on-reset sentinel and a legitimate temperature.
// CALIBRATION.md section 6: reject it only when the other sensors in the same frame
// disagree by more than 5 C, and with no other sensors available treat it as real. With
// more than one sensor on the bus that test is now actually possible -- the 85.00 is
// compared against the median of the rest of the frame.
static const float SENSOR_POWER_ON_VALUE_C = 85.0f;
static const float SENTINEL_DISAGREEMENT_C = 5.0f;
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

// The ESP-NOW payload limit, which is what really caps how many sensors fit in a frame:
// roughly six with id, corrected and raw for each. Sensors beyond that are counted and
// reported rather than silently dropped.
static const size_t FRAME_BYTES = 250;

static const uint32_t REPORT_INTERVAL_MS = 5000;
// The bus is re-searched this often, so a sensor added or removed while running is picked
// up without a reset. A search costs a few milliseconds and only ever runs between
// conversions, never during one.
static const uint32_t RESCAN_INTERVAL_MS = 10000;
static const uint32_t USB_SETTLE_MS = 2000;
static const int SERIAL_BAUD = 115200;

// Used only when no DS18B20 answers, so the pipeline can still be exercised with no sensor
// attached. Such packets carry "sim":1 so nothing downstream mistakes them for readings.
static const float DUMMY_BASE_CELSIUS = 21.0f;
static const float DUMMY_SWING_CELSIUS = 4.0f;
static const float DUMMY_PERIOD_READINGS = 60.0f;

OneWire oneWire(ONE_WIRE_PIN);
DallasTemperature sensors(&oneWire);

struct SensorSlot {
  DeviceAddress address;
  // NULL when this ROM is not in the calibration table: report raw, mark it uncalibrated.
  const SensorCalibration * calibration;
  char id[FULL_ID_CHARS];
  float raw;
  float corrected;
  bool valid;          // this frame's read passed the quality rules
};

static SensorSlot slots[MAX_SENSORS];
static uint8_t sensorCount = 0;
static uint8_t omittedFromFrame = 0;   // present on the bus but did not fit the payload

// Convert, then transmit, then convert again. Only ever in one of the two.
enum Phase { PHASE_CONVERTING, PHASE_TRANSMITTING };
static Phase phase = PHASE_CONVERTING;
static unsigned long conversionReadyAt = 0;

static uint32_t sequence = 0;
static uint32_t delivered = 0;         // readings acknowledged, first try or later
static uint32_t retransmissions = 0;   // extra transmissions spent getting them through
static uint32_t failedReadings = 0;    // gave up after MAX_RETRANSMISSIONS
static uint32_t invalidReadings = 0;   // individual sensor reads rejected
static uint32_t emptyFrames = 0;       // every sensor in the frame was rejected

// Written by the send callback, which runs in the WiFi task -- hence volatile.
static volatile bool ackArrived = false;
static volatile bool ackWasSuccess = false;

static bool awaitingAck = false;
static char currentPayload[FRAME_BYTES];
static uint8_t currentLength = 0;
static uint8_t attemptsLeft = 0;
static unsigned long attemptSentAt = 0;

static unsigned long lastReport = 0;
static unsigned long lastRescan = 0;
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
  // Between conversions is the only safe moment to search the bus. Only a change in the
  // device count triggers a full re-read, so the common case costs one search and nothing
  // else -- and the sequence numbering is untouched either way.
  if (now - lastRescan >= RESCAN_INTERVAL_MS) {
    lastRescan = now;
    if (sensors.getDeviceCount() != sensorCount) {
      Serial.println("bus changed, re-scanning");
      discoverSensors();
    }
  }
  if (sensorCount > 0) {
    // One broadcast converts every sensor on the bus at once, so a frame of eight costs
    // the same 750 ms as a frame of one.
    sensors.requestTemperatures();   // non-blocking: setWaitForConversion(false) in setup
  }
  conversionReadyAt = now + CONVERSION_MS + CONVERSION_MARGIN_MS;
  phase = PHASE_CONVERTING;
}

void romText(const uint8_t * rom, char * out, uint8_t bytes) {
  for (uint8_t index = 0; index < bytes; index++) {
    // Short ids take the LAST bytes of the ROM, which is where these sensors differ.
    uint8_t source = (bytes == CALIBRATION_ROM_BYTES)
                     ? rom[index]
                     : rom[CALIBRATION_ROM_BYTES - bytes + index];
    sprintf(out + index * 2, "%02X", source);
  }
}

// Short ids are preferred because they nearly double how many sensors fit in a frame, but
// only if they are unambiguous among the sensors actually attached.
bool shortIdsAreUnique() {
  for (uint8_t a = 0; a < sensorCount; a++) {
    for (uint8_t b = a + 1; b < sensorCount; b++) {
      char first[SHORT_ID_CHARS];
      char second[SHORT_ID_CHARS];
      romText(slots[a].address, first, SHORT_ID_BYTES);
      romText(slots[b].address, second, SHORT_ID_BYTES);
      if (strcmp(first, second) == 0) {
        return false;
      }
    }
  }
  return true;
}

void discoverSensors() {
  uint8_t found = sensors.getDeviceCount();
  sensorCount = 0;
  for (uint8_t index = 0; index < found && sensorCount < MAX_SENSORS; index++) {
    if (!sensors.getAddress(slots[sensorCount].address, index)) {
      continue;
    }
    SensorSlot & slot = slots[sensorCount];
    sensors.setResolution(slot.address, SENSOR_RESOLUTION_BITS);
    slot.calibration = calibrationForRom(slot.address);
    slot.valid = false;
    sensorCount++;
  }
  if (found > MAX_SENSORS) {
    Serial.printf("WARNING %u sensors on the bus, only %u can be tracked\n",
                  found, MAX_SENSORS);
  }

  bool useShortIds = shortIdsAreUnique();
  for (uint8_t index = 0; index < sensorCount; index++) {
    romText(slots[index].address, slots[index].id,
            useShortIds ? SHORT_ID_BYTES : CALIBRATION_ROM_BYTES);
  }

  if (sensorCount == 0) {
    Serial.printf("NO DS18B20 on GPIO%u -- sending synthetic values marked \"sim\":1. "
                  "Check the 4.7k pull-up to 3V3.\n", ONE_WIRE_PIN);
    return;
  }

  Serial.printf("%u DS18B20 on GPIO%u, %u-bit, %s ids\n", sensorCount, ONE_WIRE_PIN,
                SENSOR_RESOLUTION_BITS, useShortIds ? "short" : "full ROM");
  for (uint8_t index = 0; index < sensorCount; index++) {
    SensorSlot & slot = slots[index];
    char full[FULL_ID_CHARS];
    romText(slot.address, full, CALIBRATION_ROM_BYTES);
    Serial.printf("  %s  id=%-16s ", full, slot.id);
    if (slot.calibration == NULL) {
      Serial.println("NOT in the calibration table -- raw only, cal:0");
      continue;
    }
    // The document's own vectors, on this hardware, for this sensor.
    double worstError = 0.0;
    if (calibrationSelfTest(*slot.calibration, &worstError)) {
      Serial.printf("calibrated, self-test worst %.6f C\n", worstError);
    } else {
      // Reporting a wrong number confidently is worse than reporting a raw one.
      Serial.printf("CALIBRATION FAILED its own vectors (worst %.6f C) -- refusing it\n",
                    worstError);
      slot.calibration = NULL;
    }
  }
}

float medianOf(float * values, uint8_t count) {
  // Insertion sort: count is at most MAX_SENSORS, so nothing cleverer is warranted.
  for (uint8_t i = 1; i < count; i++) {
    float key = values[i];
    int8_t j = i - 1;
    while (j >= 0 && values[j] > key) {
      values[j + 1] = values[j];
      j--;
    }
    values[j + 1] = key;
  }
  if (count % 2 == 1) {
    return values[count / 2];
  }
  return 0.5f * (values[count / 2 - 1] + values[count / 2]);
}

// CALIBRATION.md section 6: an exact 85.00 is the power-on sentinel *and* a real
// temperature. Reject it only when the rest of the frame disagrees by more than 5 C; with
// nothing to compare against, keep it.
void rejectSentinelReadings() {
  for (uint8_t index = 0; index < sensorCount; index++) {
    if (!slots[index].valid || slots[index].raw != SENSOR_POWER_ON_VALUE_C) {
      continue;
    }
    float others[MAX_SENSORS];
    uint8_t otherCount = 0;
    for (uint8_t peer = 0; peer < sensorCount; peer++) {
      if (peer != index && slots[peer].valid
          && slots[peer].raw != SENSOR_POWER_ON_VALUE_C) {
        others[otherCount++] = slots[peer].raw;
      }
    }
    if (otherCount == 0) {
      continue;                       // nothing to contradict it: treat it as real
    }
    if (fabsf(medianOf(others, otherCount) - SENSOR_POWER_ON_VALUE_C)
        > SENTINEL_DISAGREEMENT_C) {
      slots[index].valid = false;
      invalidReadings++;
      Serial.printf("sensor %s reported 85.00 while the frame median is %.2f -- "
                    "treating it as the power-on sentinel\n",
                    slots[index].id, medianOf(others, otherCount));
    }
  }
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
  discoverSensors();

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

// Reads every sensor's finished conversion and applies the quality rules. Bit-banged
// 1-Wire needs microsecond timing with interrupts masked and the WiFi task will
// occasionally disturb it, so a bad read is expected now and then and must never be
// transmitted as data. Returns how many sensors produced a usable reading.
uint8_t readFrame() {
  uint8_t usable = 0;
  for (uint8_t index = 0; index < sensorCount; index++) {
    SensorSlot & slot = slots[index];
    float celsius = sensors.getTempC(slot.address);
    // -127 means disconnected: always reject. 85.00 is handled per frame afterwards.
    slot.valid = !(celsius == DEVICE_DISCONNECTED_C
                   || celsius <= SENSOR_MIN_VALID_C
                   || celsius >= SENSOR_MAX_VALID_C);
    if (!slot.valid) {
      invalidReadings++;
      continue;
    }
    slot.raw = celsius;
    slot.corrected = (slot.calibration != NULL)
                     ? (float) calibratedCelsius(*slot.calibration, (double) celsius)
                     : celsius;
    usable++;
  }
  rejectSentinelReadings();

  usable = 0;
  for (uint8_t index = 0; index < sensorCount; index++) {
    if (slots[index].valid) {
      usable++;
    }
  }
  return usable;
}

// Builds the frame, appending sensors only while they still fit the ESP-NOW payload.
// Anything that does not fit is counted rather than quietly forgotten.
void buildFrame() {
  omittedFromFrame = 0;
  int written = snprintf(currentPayload, FRAME_BYTES, "{\"seq\":%lu,\"s\":[",
                         (unsigned long) sequence);
  bool first = true;
  for (uint8_t index = 0; index < sensorCount; index++) {
    SensorSlot & slot = slots[index];
    if (!slot.valid) {
      continue;
    }
    char entry[96];
    // Two decimals at most: the correction cannot outrun the sensor's own resolution, and
    // CALIBRATION.md says not to present corrected values with more precision than that.
    int entryLength = snprintf(entry, sizeof(entry),
                               "%s{\"id\":\"%s\",\"t\":%.2f,\"raw\":%.2f",
                               first ? "" : ",", slot.id, slot.corrected, slot.raw);
    if (slot.calibration == NULL) {
      entryLength += snprintf(entry + entryLength, sizeof(entry) - entryLength,
                              ",\"cal\":0");
    } else {
      CalibrationQuality quality = calibrationQuality(slot.corrected);
      if (quality != CALIBRATION_QUALITY_VALID) {
        entryLength += snprintf(entry + entryLength, sizeof(entry) - entryLength,
                                ",\"q\":\"%s\"", calibrationQualityName(quality));
      }
    }
    entryLength += snprintf(entry + entryLength, sizeof(entry) - entryLength, "}");

    // +2 for the closing "]}" that still has to fit after this entry.
    if ((size_t) (written + entryLength + 2) > FRAME_BYTES) {
      omittedFromFrame++;
      continue;
    }
    memcpy(currentPayload + written, entry, entryLength);
    written += entryLength;
    first = false;
  }
  written += snprintf(currentPayload + written, FRAME_BYTES - written, "]}");
  currentLength = (uint8_t) written;
  if (omittedFromFrame > 0) {
    Serial.printf("WARNING %u sensor(s) did not fit the %u byte frame\n",
                  omittedFromFrame, (unsigned) FRAME_BYTES);
  }
}

void buildSyntheticFrame() {
  currentLength = (uint8_t) snprintf(currentPayload, FRAME_BYTES,
                                     "{\"seq\":%lu,\"s\":[{\"id\":\"none\",\"t\":%.2f,"
                                     "\"sim\":1}]}",
                                     (unsigned long) sequence,
                                     syntheticCelsius(sequence));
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
    if (sensorCount == 0) {
      buildSyntheticFrame();
    } else if (readFrame() == 0) {
      emptyFrames++;
      startConversion(now);          // nothing worth sending; measure again
      return;
    } else {
      buildFrame();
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
    Serial.printf("sensors=%u seq=%lu delivered=%lu failed=%lu invalid=%lu empty=%lu "
                  "retx=%lu (%.2f retx/frame, %.2f frames/s) uptime=%lus\n",
                  sensorCount, (unsigned long) sequence, (unsigned long) delivered,
                  (unsigned long) failedReadings, (unsigned long) invalidReadings,
                  (unsigned long) emptyFrames, (unsigned long) retransmissions,
                  resolved ? (double) retransmissions / resolved : 0.0,
                  now ? resolved * 1000.0 / now : 0.0, now / 1000);
    for (uint8_t index = 0; index < sensorCount; index++) {
      SensorSlot & slot = slots[index];
      Serial.printf("  %-16s %s raw=%.2f t=%.2f (%+.2f)%s\n", slot.id,
                    slot.valid ? "ok " : "BAD", slot.raw, slot.corrected,
                    slot.corrected - slot.raw,
                    slot.calibration == NULL ? "  UNCALIBRATED" : "");
    }
  }
}
