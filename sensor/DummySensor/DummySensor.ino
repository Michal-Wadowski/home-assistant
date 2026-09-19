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
// Li-ion monitoring -- a 2:1 divider from the cell to GPIO3 (ADC1_CH3):
//
//   BAT+ ──100k──┬──100k── GND        and 100nF from the tap to GND
//                └── GPIO3
//
// ADC2 is unusable while WiFi runs, so the pin has to be one of GPIO0..4; GPIO2 is a
// strapping pin, leaving 0, 1, 3, 4. At 12 dB attenuation the ADC reads to about 2.5 V,
// and 4.2 V through a 2:1 divider is 2.10 V, so a fully charged cell sits inside the range
// with headroom for the 4.25-4.3 V a charger may briefly present.
//
// ON BATTERY, SWITCH THE DIVIDER. Tied permanently to ground it conducts 4.2/200k = 21 uA
// every second of every day, awake or asleep -- about a sixth of the whole light-sleep
// budget, and far more than any pin state saves. Take the divider's low end to a spare
// GPIO instead of GND:
//
//   BAT+ ──100k──┬──100k── GPIO2 (or any free pin)
//                └── GPIO3
//
// Drive that pin LOW for the moment of the reading and leave it as INPUT the rest of the
// time; with the low side floating, only leakage flows. Nothing else changes, and
// BATTERY_DIVIDER_RATIO stays the same. Not implemented here because the divider is not
// wired yet and the pin choice is the user's.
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
#include <esp_sleep.h>
#include <driver/gpio.h>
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
// TX power ladder, strongest first. The node starts at the top and steps down one rung
// every time it comes back from a brownout, because the transmit burst is the largest
// current draw it makes and the thing most likely to collapse a marginal supply. Each
// step roughly halves that burst. The chosen rung survives resets in RTC memory, so a
// board on a weak supply settles at a level it can actually hold instead of rebooting
// forever -- but it is a mitigation, not a cure: the real fix is bulk capacitance and a
// supply that can deliver the ~350 mA peak this chip asks for.
static const wifi_power_t TX_POWER_LADDER[] = {
  WIFI_POWER_8_5dBm, WIFI_POWER_7dBm, WIFI_POWER_5dBm, WIFI_POWER_2dBm, WIFI_POWER_MINUS_1dBm
};
static const uint8_t TX_POWER_STEPS = sizeof(TX_POWER_LADDER) / sizeof(TX_POWER_LADDER[0]);
RTC_DATA_ATTR static uint8_t txPowerStep = 0;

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

// --- battery ---------------------------------------------------------------------------
static const uint8_t BATTERY_ADC_PIN = 3;          // ADC1_CH3
// Divider ratio, cell volts per pin volt. Trim this against a meter rather than trusting
// the resistors: 1% parts alone leave about 2% of ratio error, which at 4.2 V is 80 mV.
static const float BATTERY_DIVIDER_RATIO = 2.0f;
// The ADC is noisy, especially near a transmitting radio. Averaged in the conversion
// window, which is the one moment nothing is on the air.
static const uint8_t BATTERY_SAMPLES = 16;
// Below this there is no cell on the divider. Measured: an unwired input on this chip
// floats around 315 mV at the pin, which is 630 mV through the divider -- not the near-zero
// a first guess assumed, and enough to clear a 500 mV threshold and be reported as a real,
// critically-flat battery. The boundary is set well clear of that instead.
//
// 2.0 V is safe on the other side too: a protected Li-ion pack cuts off around 2.5-3.0 V
// and an unprotected cell is already damaged below 2.5 V, so no cell worth reporting ever
// reads this low. The gap between a floating 0.63 V and a dead-flat 2.5 V is wide and
// nothing legitimate sits in it.
static const uint16_t BATTERY_ABSENT_BELOW_MV = 2000;
// Nominal Li-ion limits, for the flag only; the millivolts are always reported as measured.
static const uint16_t BATTERY_LOW_MV = 3400;

static uint16_t batteryMilliVolts = 0;
static bool batteryPresent = false;

// --- sleep -----------------------------------------------------------------------------
// The BOOT button. Active low with a pull-up, and a strapping pin only at reset -- after
// boot it is an ordinary input.
static const uint8_t BUTTON_PIN = 9;
static const uint32_t BUTTON_DEBOUNCE_MS = 50;
static const uint32_t BUTTON_POLL_MS = 5;
static const uint64_t SLEEP_DURATION_US = 60ULL * 1000000ULL;

// LIGHT sleep, not deep, and the button is what forces that choice. On the ESP32-C3
// SOC_GPIO_DEEP_SLEEP_WAKE_VALID_GPIO_MASK is GPIO0..GPIO5 only, so GPIO9 cannot wake the
// chip from deep sleep at all -- the timer would work and the second press would not.
// Light sleep takes a wake source on any GPIO.
//
// It also keeps RAM, which matters more than the power does here. Deep sleep restarts the
// program, so the sequence number would return to 0 on every wake: the service would read
// a counter reset every minute and the delivery-ratio measurement would be worthless.
// Across light sleep the sequence, the counters and the discovered sensors all survive.
//
// The cost is current: roughly 130 uA against ~5 uA for deep sleep. On USB power that is
// not a consideration; on a battery it would be the deciding one.

static const uint32_t REPORT_INTERVAL_MS = 5000;
// The bus is re-searched this often, so a sensor added or removed while running is picked
// up without a reset. A search costs a few milliseconds and only ever runs between
// conversions, never during one.
static const uint32_t RESCAN_INTERVAL_MS = 10000;
static const uint32_t USB_SETTLE_MS = 2000;
static const int SERIAL_BAUD = 115200;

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

// LED PATTERNS, so the node can be diagnosed with no USB attached. Without serial the
// blue LED is the only channel, and "it blinks" covers several very different states:
//
//   N short blinks, then a      just booted, and N is why. Seen ONCE: normal. Seen
//   pause                       REPEATING: the chip is resetting in a loop and N names
//                               the cause. 1 = power-on (a clean start), 9 = BROWNOUT
//                               (the supply collapsed), 14 = power glitch, 4 = panic,
//                               5/6/7 = a watchdog, 11 = reset by USB, 3 = software.
//                               Nine repeating blinks means fix the supply.
//   slow square wave (~0.5 Hz)   running, and frames are being delivered and acknowledged.
//   double blink (60 ms) each    running, but the frame was not acknowledged. The radio is
//     second                     alive and the gateway is not hearing it.
//
// So a steady slow square wave is healthy; anything repeating fast is not.
static const uint16_t LED_REASON_BLINK_MS = 150;
static const uint16_t LED_REASON_PAUSE_MS = 1200;
static const uint16_t LED_FAIL_BLINK_MS = 60;

// Survives a reset, so a boot loop can be counted even when no packet gets out. Cleared
// only by a power cycle.
RTC_DATA_ATTR static uint32_t bootCount = 0;

static unsigned long lastReport = 0;
static unsigned long lastRescan = 0;
static bool ledLit = false;

static bool buttonWasDown = false;
static unsigned long buttonSettledAt = 0;
// Set by the button, acted on at a clean point: never mid-transmission, so no frame is
// abandoned half-sent and the sequence stays consistent.
static bool sleepRequested = false;
static uint32_t sleepCount = 0;
// Kept for the periodic report, not just logged once. USB Serial/JTAG does not survive
// light sleep -- the host sees a disconnect -- so a message printed the instant the chip
// wakes is usually lost before the port is reattached. Carrying it in the 5 s report means
// the wake reason is still readable afterwards.
static const char * lastWakeReason = "never slept";
// How long the chip was actually in sleep, and what the call returned. Both are reported
// so a current measurement can be interpreted: a sleep that lasted milliseconds did not
// happen at all, and one that lasted its full term but drew milliamps happened badly.
static unsigned long lastSleepMs = 0;
static int lastSleepResult = 0;

void setLed(bool lit) {
  digitalWrite(LED_PIN, (lit == LED_ACTIVE_LOW) ? LOW : HIGH);
}

// delay() yields on this core, so the watchdog stays fed through these.
void ledBlink(uint8_t times, uint16_t onMs, uint16_t offMs) {
  for (uint8_t blink = 0; blink < times; blink++) {
    setLed(true);
    delay(onMs);
    setLed(false);
    delay(offMs);
  }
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

// Averaged millivolts at the cell, or 0 when nothing is wired to the divider.
// analogReadMilliVolts applies this chip's eFuse ADC calibration; raw counts on a C3 are
// several percent out and non-linear at the ends.
void sampleBattery() {
  uint32_t total = 0;
  for (uint8_t sample = 0; sample < BATTERY_SAMPLES; sample++) {
    total += analogReadMilliVolts(BATTERY_ADC_PIN);
  }
  uint32_t atPin = total / BATTERY_SAMPLES;
  uint32_t atCell = (uint32_t) (atPin * BATTERY_DIVIDER_RATIO);
  batteryPresent = atCell >= BATTERY_ABSENT_BELOW_MV;
  batteryMilliVolts = batteryPresent ? (uint16_t) atCell : 0;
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
    Serial.printf("NO DS18B20 on GPIO%u -- frames will carry no readings. "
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

// Brings WiFi and ESP-NOW up. Called at boot and again after every light sleep, because
// the radio is taken down before sleeping: light sleep with the modem running is not
// something the driver promises to survive.
void startRadio(bool verbose) {
  WiFi.mode(WIFI_STA);
  // ESP-NOW only: never associate. An association would drag the radio onto the access
  // point's channel, which is the one thing that must not change here.
  WiFi.disconnect();
  WiFi.setSleep(false);           // modem sleep would park the radio between packets
  WiFi.setTxPower(TX_POWER_LADDER[txPowerStep]);   // see TX_POWER_LADDER above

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
  if (verbose) {
    Serial.printf("peer %02x:%02x:%02x:%02x:%02x:%02x: %s\n",
                  gatewayMac[0], gatewayMac[1], gatewayMac[2],
                  gatewayMac[3], gatewayMac[4], gatewayMac[5], esp_err_to_name(peerAdded));
    uint8_t primary = 0;
    wifi_second_chan_t second;
    esp_wifi_get_channel(&primary, &second);
    Serial.printf("radio on channel %u, my MAC %s\n", primary, WiFi.macAddress().c_str());
    Serial.flush();
  }
}

void stopRadio() {
  esp_now_deinit();
  WiFi.mode(WIFI_OFF);
}

// A debounced press, reported once on the way down. A level is only accepted once it has
// held for the debounce interval, so contact bounce cannot register as several presses.
bool buttonPressed(unsigned long now) {
  bool down = digitalRead(BUTTON_PIN) == LOW;
  if (down == buttonWasDown) {
    buttonSettledAt = now;
    return false;
  }
  if (now - buttonSettledAt < BUTTON_DEBOUNCE_MS) {
    return false;
  }
  buttonWasDown = down;
  buttonSettledAt = now;
  return down;
}

// Sleeping while the button is still held would wake the chip again immediately, since the
// GPIO wake source is a level and not an edge. Same on the way out: the button is still
// down at the moment it wakes the chip.
void waitForButtonRelease() {
  unsigned long releasedSince = millis();
  while (millis() - releasedSince < BUTTON_DEBOUNCE_MS) {
    if (digitalRead(BUTTON_PIN) == LOW) {
      releasedSince = millis();
    }
    delay(BUTTON_POLL_MS);   // delay() yields, so the watchdog stays fed
  }
  buttonWasDown = false;
  buttonSettledAt = millis();
}

void enterLightSleep() {
  sleepCount++;
  Serial.printf("button -> light sleep for %llu s (press again to wake early)\n",
                SLEEP_DURATION_US / 1000000ULL);
  Serial.flush();

  // PIN STATES FOR SLEEP. Light sleep does not turn GPIOs off: output levels are retained
  // and pull-ups stay active, deliberately, because the digital domain has to stay powered
  // for GPIO wake to work at all. So each pin has to be left in a state that sinks and
  // sources nothing. Floating everything would be the wrong instinct -- an unconnected
  // floating input can draw more than a driven one, and GPIO9 must keep its pull-up or the
  // button cannot wake the chip.
  //
  //   GPIO10  1-Wire   released to input. This is the one that matters: the bus has a
  //                    4.7k pull-up to 3V3, so a pin left driving LOW would sink
  //                    3.3/4700 = 700 uA, several times the whole sleep budget. High-Z
  //                    lets the pull-up hold the bus idle-high at no cost, and the
  //                    DS18B20's own standby is under a microamp.
  //   GPIO8   LED      driven to the dark level. Active-low, so dark means the pin is HIGH
  //                    and both ends of the LED sit at 3V3: no current through it.
  //   GPIO9   button   left INPUT_PULLUP, which is required -- it is the wake source. A
  //                    released button pulls nothing; the ~45k internal pull-up only
  //                    conducts while the button is actually held down.
  //   GPIO3   ADC      high-Z as an ADC input; it draws nothing. The divider across it
  //                    does, continuously, and no pin state here can change that -- see
  //                    the wiring note at the top of the file.
  pinMode(ONE_WIRE_PIN, INPUT);
  setLed(false);                  // dark while asleep, so the state is visible
  waitForButtonRelease();
  stopRadio();

  // Measured 9 mA in sleep with nothing attached, against the ~130 uA the datasheet gives
  // for light sleep. That is close to this chip's MODEM-sleep figure, which is what you get
  // when the CPU halts but the clocks keep running -- so something is holding them up. The
  // three things that can, in order of likelihood:
  //
  //   1. USB Serial/JTAG. With CDC-on-boot the peripheral is live and needs a 48 MHz clock,
  //      costing milliamps. Shut down here and brought back after.
  //   2. The crystal, if nothing tells sleep it may be powered down.
  //   3. A wake source already asserted, which makes the call return immediately without
  //      sleeping at all -- previously invisible, because the return value was ignored.
  Serial.flush();
  Serial.end();                    // releases the USB Serial/JTAG peripheral and its clock
  esp_sleep_pd_config(ESP_PD_DOMAIN_XTAL, ESP_PD_OPTION_OFF);

  esp_sleep_enable_timer_wakeup(SLEEP_DURATION_US);
  // Low level, because the button pulls the pin down. Any GPIO can do this in light
  // sleep; in deep sleep the C3 would allow only GPIO0..5, which is why this is light.
  gpio_wakeup_enable((gpio_num_t) BUTTON_PIN, GPIO_INTR_LOW_LEVEL);
  esp_sleep_enable_gpio_wakeup();

  unsigned long sleepEnteredAt = millis();
  lastSleepResult = (int) esp_light_sleep_start();   // resumes here, with RAM intact
  lastSleepMs = millis() - sleepEnteredAt;

  Serial.begin(SERIAL_BAUD);       // USB re-enumerates; the host reattaches on its own
  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  gpio_wakeup_disable((gpio_num_t) BUTTON_PIN);
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);

  startRadio(false);
  if (cause == ESP_SLEEP_WAKEUP_GPIO) {
    lastWakeReason = "button";
    waitForButtonRelease();        // it is still held at this instant
  } else if (cause == ESP_SLEEP_WAKEUP_TIMER) {
    lastWakeReason = "timer";
  } else {
    lastWakeReason = "other";
  }
  Serial.printf("woke on the %s after %lu ms, esp_light_sleep_start -> %s\n",
                lastWakeReason, lastSleepMs,
                lastSleepResult == ESP_OK ? "ESP_OK"
                : lastSleepResult == ESP_ERR_SLEEP_REJECT ? "ESP_ERR_SLEEP_REJECT (never slept)"
                : esp_err_to_name(lastSleepResult));
  Serial.flush();

  sleepRequested = false;
  // The clock ran on through sleep, so the rescan and report deadlines are long past.
  // Rebase them rather than letting both fire immediately on the first loop back.
  unsigned long now = millis();
  lastRescan = now;
  lastReport = now;
  startConversion(now);
}

void setup() {
  // Lit immediately, before anything that could hang: the LED alone says the app booted.
  pinMode(LED_PIN, OUTPUT);
  setLed(true);

  // Read before anything else touches the radio: if the last reset was the supply giving
  // way, this boot transmits at a lower power than the one that failed.
  esp_reset_reason_t resetReason = esp_reset_reason();
  if ((resetReason == ESP_RST_BROWNOUT || resetReason == ESP_RST_PWR_GLITCH)
      && txPowerStep + 1 < TX_POWER_STEPS) {
    txPowerStep++;
  }
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  // 11db is the core's name for the 12 dB setting: about 0..2.5 V at the pin.
  analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);

  Serial.begin(SERIAL_BAUD);
  delay(USB_SETTLE_MS);
  Serial.println();
  Serial.println("=== DS18B20 ESP-NOW sensor ===");
  Serial.printf("reset reason=%d\n", (int) resetReason);

  sensors.begin();
  sensors.setWaitForConversion(false);   // never block the loop for 750 ms
  discoverSensors();

  Serial.flush();

  startRadio(true);

  bootCount++;
  Serial.printf("boot #%lu, reset reason %d, tx power step %u of %u\n",
                (unsigned long) bootCount, (int) resetReason, txPowerStep,
                TX_POWER_STEPS - 1);
  Serial.flush();
  // Blink the reset reason out, so a board with no USB attached can still say why it
  // restarted. Repeating, this is the whole diagnosis.
  ledBlink((uint8_t) resetReason, LED_REASON_BLINK_MS, LED_REASON_BLINK_MS);
  delay(LED_REASON_PAUSE_MS);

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
  int written = snprintf(currentPayload, FRAME_BYTES, "{\"seq\":%lu,", 
                         (unsigned long) sequence);
  if (batteryPresent) {
    written += snprintf(currentPayload + written, FRAME_BYTES - written,
                        "\"v\":%.3f,", batteryMilliVolts / 1000.0f);
  }
  written += snprintf(currentPayload + written, FRAME_BYTES - written, "\"s\":[");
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
    ledLit = !ledLit;        // slow square wave: delivered
    setLed(ledLit);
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
  ledBlink(2, LED_FAIL_BLINK_MS, LED_FAIL_BLINK_MS);   // double blink: not acknowledged
  setLed(ledLit);
}

void loop() {
  unsigned long now = millis();

  if (buttonPressed(now)) {
    sleepRequested = true;
  }
  // Acted on only between frames: nothing is in flight here, so no frame is abandoned
  // half-sent and the sequence number stays continuous across the sleep.
  if (sleepRequested && !awaitingAck) {
    enterLightSleep();
    return;
  }

  if (phase == PHASE_CONVERTING) {
    if ((long) (now - conversionReadyAt) < 0) {
      return;                        // still converting
    }
    // Sampled here rather than anywhere else: the conversion window is the one stretch
    // where the radio is quiet, and ADC noise near a transmitting radio is visible.
    sampleBattery();

    if (sensorCount == 0) {
      // No sensors on the bus: send the frame anyway with an empty list. It says "alive,
      // nothing to report", which is information -- and it keeps the battery reading and
      // the delivery-ratio measurement running. Inventing a temperature to fill it would
      // put a number downstream that no sensor ever produced.
      buildFrame();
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
    return;
  }

  serviceAcknowledgement(now);
  if (!awaitingAck) {
    startConversion(now);            // resolved either way: take the next measurement
  }

  if (now - lastReport >= REPORT_INTERVAL_MS) {
    lastReport = now;
    uint32_t resolved = delivered + failedReadings;
    char batteryText[24];
    if (!batteryPresent) {
      snprintf(batteryText, sizeof(batteryText), "absent");
    } else {
      snprintf(batteryText, sizeof(batteryText), "%.3fV%s", batteryMilliVolts / 1000.0f,
               batteryMilliVolts < BATTERY_LOW_MV ? " LOW" : "");
    }
    Serial.printf("sensors=%u seq=%lu delivered=%lu failed=%lu invalid=%lu empty=%lu "
                  "boot=%lu tx=step%u retx=%lu sleeps=%lu wake=%s(%lums,rc=%d) batt=%s "
                  "(%.2f retx/frame, %.2f frames/s) uptime=%lus\n",
                  sensorCount, (unsigned long) sequence, (unsigned long) delivered,
                  (unsigned long) failedReadings, (unsigned long) invalidReadings,
                  (unsigned long) emptyFrames, (unsigned long) bootCount, txPowerStep,
                  (unsigned long) retransmissions,
                  (unsigned long) sleepCount, lastWakeReason, lastSleepMs, lastSleepResult,
                  batteryText,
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
