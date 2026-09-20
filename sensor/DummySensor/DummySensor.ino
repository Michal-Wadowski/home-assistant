// DS18B20 sensor node for the ESP-NOW packet bus, on a ~10 second duty cycle.
//
//   this ESP32-C3 --ESP-NOW--> ESP8266 watchdog --HTTP--> espnow-service --> /home-assistant
//
// One cycle, then sleep:
//
//   wake -> tell every sensor to convert -> sleep through the conversion (~800 ms)
//        -> wake, read them -> radio on -> transmit, retrying -> radio off
//        -> sleep CYCLE_SECONDS -> repeat
//
// Both waits are real light sleep, so the chip is only awake for the conversion command,
// the reads and the transmission. The radio is up only for the transmission itself.
//
// Sensor addresses are HARDCODED below; the bus is never enumerated. A fixed list means a
// sensor that fails to answer reports as a bad read for that cycle instead of silently
// vanishing from the set, which is what a search would do -- and it makes the frame's
// contents the same every cycle whether or not every probe is well.
//
// Board: ESP32-C3 (native USB). Build and flash with
//   arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc .
//   arduino-cli upload  --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc --port /dev/ttyACM0 .
// CDCOnBoot=cdc matters: without it Serial goes to the UART0 pins, not the USB cable.
//
// DS18B20 wiring -- flat face towards you, legs down: pin 1 GND, pin 2 DQ, pin 3 VDD.
// Several sensors share one bus: every DQ to the same pin, one 4.7k pull-up for the bus as
// a whole, not one per sensor. The 4.7k is not optional -- the C3's internal pull-up is
// ~45k, about ten times too weak for 1-Wire, and would give intermittent CRC errors that
// look like a failing sensor.
//
//     3V3 ──┬──────────── VDD
//        4.7 kΩ
//   GPIO10 ─┴──────────── DQ          GND ──── GND
//
// Li-ion monitoring -- a 2:1 divider from the cell to GPIO3 (ADC1_CH3):
//
//   BAT+ ──100k──┬──100k── GND        and 100nF from the tap to GND
//                └── GPIO3
//
// ADC2 is unusable while WiFi runs, so the pin has to be one of GPIO0..4; GPIO2 is a
// strapping pin, leaving 0, 1, 3, 4. At 12 dB attenuation the ADC reads to about 2.5 V,
// and 4.2 V through a 2:1 divider is 2.10 V, so a full cell sits inside the range with
// headroom for the 4.25-4.3 V a charger may briefly present.
//
// ON BATTERY, SWITCH THE DIVIDER. Tied permanently to ground it conducts 4.2/200k = 21 uA
// every second of every day. Take its low end to a spare GPIO instead of GND, drive that
// pin LOW for the moment of the reading and leave it INPUT otherwise; only leakage flows
// then. Not implemented here because the divider is not wired yet and the pin is the
// user's choice.

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>
#include <driver/gpio.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "Calibration.h"

// The access point is pinned to channel 1 and ESP-NOW cannot cross channels, so every peer
// hardcodes this. A mismatch makes every packet vanish with no error anywhere.
static const uint8_t ESPNOW_CHANNEL = 1;

// The watchdog's STA MAC. It relays whatever it receives to espnow-service.
static uint8_t gatewayMac[] = {0x68, 0xC6, 0x3A, 0xD1, 0x91, 0x18};

// TX power ladder, strongest first. The node steps down one rung every time it returns
// from a brownout, because the transmit burst is the largest current draw it makes and the
// thing most likely to collapse a marginal supply. The rung survives resets in RTC memory,
// so a board on a weak supply settles where it can hold instead of rebooting forever. A
// mitigation, not a cure: the fix is bulk capacitance and a supply good for ~350 mA peaks.
// This module already boot-looped at the stock 20 dBm, which is why 8.5 is the top rung.
static const wifi_power_t TX_POWER_LADDER[] = {
  WIFI_POWER_8_5dBm, WIFI_POWER_7dBm, WIFI_POWER_5dBm, WIFI_POWER_2dBm, WIFI_POWER_MINUS_1dBm
};
static const uint8_t TX_POWER_STEPS = sizeof(TX_POWER_LADDER) / sizeof(TX_POWER_LADDER[0]);

// --- duty cycle ------------------------------------------------------------------------
static const uint64_t MICROSECONDS_PER_SECOND = 1000000ULL;
static const uint32_t CYCLE_SECONDS = 10;
// 12-bit conversion takes 750 ms; the margin covers a slow part. Slept through, not waited.
static const uint32_t CONVERSION_MS = 750;
static const uint32_t CONVERSION_MARGIN_MS = 60;

// --- sensors, by fixed address ---------------------------------------------------------
static const uint8_t ONE_WIRE_PIN = 10;
static const uint8_t SENSOR_RESOLUTION_BITS = 12;

// The probes this node reads, in the order they are reported. Add a row to add a sensor --
// its ROM is printed by the calibration rig, and appears in CALIBRATION.md. A ROM that is
// not in the calibration table still works: it is read and reported raw, marked cal:0.
static const uint8_t SENSOR_ROMS[][CALIBRATION_ROM_BYTES] = {
  {0x28, 0xAB, 0x09, 0x45, 0xD4, 0x1A, 0x53, 0x9D},   // id 1A539D
  {0x28, 0x98, 0x99, 0x45, 0xD4, 0xC7, 0x7F, 0xCF},   // id C77FCF
};
static const uint8_t SENSOR_COUNT = sizeof(SENSOR_ROMS) / sizeof(SENSOR_ROMS[0]);

// Short name in the frame: the ROM's last three bytes, distinct across all eighteen
// sensors in the calibration chain. Checked for collisions at boot.
static const uint8_t SHORT_ID_BYTES = 3;
static const uint8_t FULL_ID_CHARS = CALIBRATION_ROM_BYTES * 2 + 1;

// 85.00 is both the DS18B20 power-on-reset sentinel and a legitimate temperature.
// CALIBRATION.md section 6: reject it only when the other sensors in the same frame
// disagree by more than 5 C, and with no others available treat it as real.
static const float SENSOR_POWER_ON_VALUE_C = 85.0f;
static const float SENTINEL_DISAGREEMENT_C = 5.0f;
static const float SENSOR_MIN_VALID_C = -55.0f;
static const float SENSOR_MAX_VALID_C = 125.0f;

// --- battery ---------------------------------------------------------------------------
static const uint8_t BATTERY_ADC_PIN = 3;          // ADC1_CH3
// Cell volts per pin volt. Trim against a meter rather than trusting the resistors: 1%
// parts leave about 2% of ratio error, which at 4.2 V is 80 mV.
static const float BATTERY_DIVIDER_RATIO = 2.0f;
static const uint8_t BATTERY_SAMPLES = 16;
// An unwired input does not read zero: measured, it floats near 315 mV at the pin, 630 mV
// through the ratio. A 500 mV threshold was cleared by that and reported a flat battery.
// 2.0 V is clear of a floating input and below any cell worth reporting -- a protected pack
// cuts off at 2.5-3.0 V and an unprotected cell is damaged below that.
static const uint16_t BATTERY_ABSENT_BELOW_MV = 2000;
static const uint16_t BATTERY_LOW_MV = 3400;

// --- radio and frame -------------------------------------------------------------------
static const uint8_t MAX_RETRANSMISSIONS = 10;
// Escape hatch only, far longer than any real callback latency. It was once 30 ms, sized
// against an unreachable peer which fails fast -- but a weak *present* link makes the MAC
// layer retry harder before reporting, and the early timeout then sent again with one
// still in flight, overlapping transmissions and misattributing their callbacks.
static const uint32_t ACK_TIMEOUT_MS = 500;
static const uint32_t ACK_POLL_MS = 2;
// The ESP-NOW payload limit, which caps how many sensors fit in a frame: roughly six with
// id, corrected and raw each. Anything that does not fit is counted, never dropped quietly.
static const size_t FRAME_BYTES = 250;

// --- LED ------------------------------------------------------------------------------
// The blue LED is the only channel when no USB is attached, so the patterns are distinct:
//
//   N short blinks, then a pause   just booted, N is why. ONCE is normal; REPEATING is a
//                                  reset loop and N names the cause. 1 = power-on,
//                                  9 = BROWNOUT, 14 = power glitch, 4 = panic,
//                                  5/6/7 = a watchdog, 11 = reset by USB, 3 = software.
//                                  Nine repeating means fix the supply.
//   one short blink per cycle      a frame was delivered and acknowledged.
//   double blink                   a frame was not acknowledged.
static const uint8_t LED_PIN = 8;
static const bool LED_ACTIVE_LOW = true;
static const uint16_t LED_REASON_BLINK_MS = 150;
static const uint16_t LED_REASON_PAUSE_MS = 1200;
static const uint16_t LED_OK_BLINK_MS = 40;
static const uint16_t LED_FAIL_BLINK_MS = 60;

// The BOOT button. Active low with a pull-up, and a strapping pin only at reset. It is a
// wake source now rather than a control: a press during the idle sleep starts the next
// cycle early. Deep sleep could not do this at all -- the C3 allows deep-sleep GPIO wake
// only on GPIO0..5 -- which is why these are light sleeps.
static const uint8_t BUTTON_PIN = 9;
static const uint32_t BUTTON_DEBOUNCE_MS = 50;
static const uint32_t BUTTON_POLL_MS = 5;

static const uint32_t USB_SETTLE_MS = 2000;
static const int SERIAL_BAUD = 115200;

OneWire oneWire(ONE_WIRE_PIN);
DallasTemperature sensors(&oneWire);

struct SensorSlot {
  const uint8_t * rom;
  const SensorCalibration * calibration;   // NULL when this ROM has no calibration
  char id[FULL_ID_CHARS];
  float raw;
  float corrected;
  bool valid;
};
static SensorSlot slots[SENSOR_COUNT];

// Survive resets, so a boot loop is countable even when no packet escapes.
RTC_DATA_ATTR static uint32_t bootCount = 0;
RTC_DATA_ATTR static uint8_t txPowerStep = 0;

// SEQUENCE NUMBER POLICY. The number identifies a frame, not a transmission: every
// retransmission reuses it, so the service does not count retries as extra packets and the
// delivery ratio stays honest. It advances once the frame is resolved, delivered or
// definitively lost, so a lost frame leaves a gap the service reads as real loss.
static uint32_t sequence = 0;
static uint32_t delivered = 0;
static uint32_t failedFrames = 0;
static uint32_t retransmissions = 0;
static uint32_t invalidReadings = 0;
static uint32_t emptyFrames = 0;
static uint16_t batteryMilliVolts = 0;
static bool batteryPresent = false;
static uint8_t omittedFromFrame = 0;

// Written by the send callback, which runs in the WiFi task -- hence volatile.
static volatile bool ackArrived = false;
static volatile bool ackWasSuccess = false;

static char framePayload[FRAME_BYTES];
static uint8_t frameLength = 0;
static const char * lastWakeReason = "boot";
// Remembered from the boot-time bus search so it can be repeated in every report. The
// boot log scrolls past in a second; a probe you have just plugged in needs its address
// readable whenever you happen to look.
static char unlistedRom[FULL_ID_CHARS] = "";
static uint8_t unlistedCount = 0;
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

void romText(const uint8_t * rom, char * out, uint8_t bytes) {
  for (uint8_t index = 0; index < bytes; index++) {
    // Short ids take the LAST bytes, which is where these sensors differ.
    uint8_t source = (bytes == CALIBRATION_ROM_BYTES)
                     ? rom[index] : rom[CALIBRATION_ROM_BYTES - bytes + index];
    sprintf(out + index * 2, "%02X", source);
  }
}

bool shortIdsAreUnique() {
  for (uint8_t a = 0; a < SENSOR_COUNT; a++) {
    for (uint8_t b = a + 1; b < SENSOR_COUNT; b++) {
      char first[FULL_ID_CHARS];
      char second[FULL_ID_CHARS];
      romText(slots[a].rom, first, SHORT_ID_BYTES);
      romText(slots[b].rom, second, SHORT_ID_BYTES);
      if (strcmp(first, second) == 0) {
        return false;
      }
    }
  }
  return true;
}

// Binds the hardcoded addresses to their calibration and sets their resolution. No bus
// search: the list is the truth about what this node reads.
void bindSensors() {
  bool useShortIds = false;
  for (uint8_t index = 0; index < SENSOR_COUNT; index++) {
    slots[index].rom = SENSOR_ROMS[index];
    slots[index].calibration = calibrationForRom(SENSOR_ROMS[index]);
    slots[index].valid = false;
  }
  useShortIds = shortIdsAreUnique();

  Serial.printf("%u sensor(s) on GPIO%u, %u-bit, %s ids\n", SENSOR_COUNT, ONE_WIRE_PIN,
                SENSOR_RESOLUTION_BITS, useShortIds ? "short" : "full ROM");
  for (uint8_t index = 0; index < SENSOR_COUNT; index++) {
    SensorSlot & slot = slots[index];
    romText(slot.rom, slot.id, useShortIds ? SHORT_ID_BYTES : CALIBRATION_ROM_BYTES);
    // Writing the resolution needs the sensor present; if it is not, this is a no-op and
    // the read will report DEVICE_DISCONNECTED for that slot, which is what we want.
    sensors.setResolution((uint8_t *) slot.rom, SENSOR_RESOLUTION_BITS);

    char full[FULL_ID_CHARS];
    romText(slot.rom, full, CALIBRATION_ROM_BYTES);
    Serial.printf("  %s  id=%-16s ", full, slot.id);
    if (slot.calibration == NULL) {
      Serial.println("NOT in the calibration table -- raw only, cal:0");
      continue;
    }
    // The calibration document's own vectors, run here on this hardware. Passing them
    // proves the double-precision Horner on this chip matches the reference.
    double worstError = 0.0;
    if (calibrationSelfTest(*slot.calibration, &worstError)) {
      Serial.printf("calibrated, self-test worst %.6f C\n", worstError);
    } else {
      // Reporting a wrong number confidently is worse than reporting a raw one.
      Serial.printf("CALIBRATION FAILED its vectors (worst %.6f C) -- refusing it\n",
                    worstError);
      slot.calibration = NULL;
    }
  }
  Serial.flush();
}

// INFORMATIONAL ONLY. The bus is searched once at boot and any ROM that is not in
// SENSOR_ROMS is printed, so a newly attached sensor's address can be copied into the list.
// This changes nothing about what is read: reading is strictly from the hardcoded list, so
// a sensor stays absent from the frame until its address is added deliberately. Without
// this there is no way to learn the address of a probe you have just plugged in.
void logUnlistedSensors() {
  uint8_t rom[CALIBRATION_ROM_BYTES];
  uint8_t found = 0;
  uint8_t unlisted = 0;
  oneWire.reset_search();
  while (oneWire.search(rom)) {
    found++;
    bool listed = false;
    for (uint8_t index = 0; index < SENSOR_COUNT; index++) {
      if (memcmp(rom, SENSOR_ROMS[index], CALIBRATION_ROM_BYTES) == 0) {
        listed = true;
      }
    }
    if (listed) {
      continue;
    }
    unlisted++;
    char text[FULL_ID_CHARS];
    romText(rom, text, CALIBRATION_ROM_BYTES);
    strncpy(unlistedRom, text, sizeof(unlistedRom) - 1);   // keep the last one for reports
    Serial.printf("  ON THE BUS BUT NOT IN SENSOR_ROMS: %s\n", text);
    Serial.printf("    add as {0x%c%c, 0x%c%c, 0x%c%c, 0x%c%c, 0x%c%c, 0x%c%c, 0x%c%c, "
                  "0x%c%c} to read it\n",
                  text[0], text[1], text[2], text[3], text[4], text[5], text[6], text[7],
                  text[8], text[9], text[10], text[11], text[12], text[13], text[14],
                  text[15]);
  }
  unlistedCount = unlisted;
  Serial.printf("bus search: %u device(s) present, %u not in the list\n", found, unlisted);
  Serial.flush();
}

void onSent(const esp_now_send_info_t * info, esp_now_send_status_t status) {
  (void) info;
  ackWasSuccess = (status == ESP_NOW_SEND_SUCCESS);
  ackArrived = true;
}

void startRadio(bool verbose) {
  WiFi.mode(WIFI_STA);
  // ESP-NOW only: never associate. An association would drag the radio onto the access
  // point's channel, which is the one thing that must not change here.
  WiFi.disconnect();
  WiFi.setSleep(false);
  WiFi.setTxPower(TX_POWER_LADDER[txPowerStep]);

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
    Serial.printf("radio on channel %u, my MAC %s, tx step %u\n", primary,
                  WiFi.macAddress().c_str(), txPowerStep);
    Serial.flush();
  }
}

void stopRadio() {
  esp_now_deinit();
  WiFi.mode(WIFI_OFF);
}

void waitForButtonRelease() {
  unsigned long releasedSince = millis();
  while (millis() - releasedSince < BUTTON_DEBOUNCE_MS) {
    if (digitalRead(BUTTON_PIN) == LOW) {
      releasedSince = millis();
    }
    delay(BUTTON_POLL_MS);
  }
}

// TETHERED MODE. Light sleep takes the USB peripheral down with it, and on this chip it
// does not come back on its own -- which cost a reflash to discover: with a host attached
// the console died at the first sleep and the port never reappeared, leaving no way in
// except a power cycle. So while USB is physically plugged the node WAITS instead of
// sleeping. Same timing, same everything else; USB simply stays up, so the console is
// continuous and the board can always be reflashed. Unplugged, it really sleeps.
//
// isPlugged() and not isConnected(): the first is bus power, the second is a host having
// opened the port. Plugging in to flash without a terminal running must count as tethered,
// or the node sleeps and takes the port away again.
bool tethered() {
  return Serial.isPlugged();
}

// One light sleep. Light and not deep for two reasons: deep-sleep GPIO wake on the C3 is
// limited to GPIO0..5 so the BOOT button could never wake it, and deep sleep restarts the
// program, which would reset the sequence number every cycle and make the service read a
// counter reset every ten seconds -- destroying the delivery-ratio measurement.
void lightSleep(uint64_t microseconds, bool allowButtonWake) {
  if (tethered()) {
    // Awake wait: the button is polled through it so a press still shortens the cycle.
    lastWakeReason = "tethered";
    lastSleepResult = 0;
    unsigned long waitMs = (unsigned long) (microseconds / 1000ULL);
    unsigned long startedAt = millis();
    setLed(false);
    while (millis() - startedAt < waitMs) {
      if (allowButtonWake && digitalRead(BUTTON_PIN) == LOW) {
        waitForButtonRelease();
        lastWakeReason = "button";
        break;
      }
      delay(BUTTON_POLL_MS);
    }
    lastSleepMs = millis() - startedAt;
    return;
  }

  // PIN STATES. Light sleep does not turn GPIOs off: output levels are retained and
  // pull-ups stay active, deliberately, because the digital domain must stay powered for
  // GPIO wake. So each pin is left sinking and sourcing nothing. GPIO10 matters most: the
  // bus has a 4.7k pull-up, so a pin left driving LOW would sink 700 uA, several times the
  // whole sleep budget. High-Z lets the pull-up hold it for nothing. GPIO8 is driven to
  // the dark level, both ends of the LED then at 3V3. GPIO9 keeps its pull-up, which is
  // required -- it is the wake source, and a released button conducts nothing.
  pinMode(ONE_WIRE_PIN, INPUT);
  setLed(false);

  // The USB peripheral is always taken down, host attached or not. Leaving it up while a
  // host was connected seemed kinder for debugging, but light sleep disturbs the peripheral
  // regardless: the console died at the first sleep and never came back, because nothing
  // brought it up again. Ending and restarting it costs a re-enumeration per sleep and a
  // choppy console, which is a great deal better than no console at all. It also wants a
  // 48 MHz clock, so taking it down is what makes the sleep cheap in the first place.
  Serial.flush();
  Serial.end();
  esp_sleep_pd_config(ESP_PD_DOMAIN_XTAL, ESP_PD_OPTION_OFF);
  esp_sleep_enable_timer_wakeup(microseconds);
  if (allowButtonWake) {
    waitForButtonRelease();   // the wake source is a LEVEL, so a held button wakes at once
    gpio_wakeup_enable((gpio_num_t) BUTTON_PIN, GPIO_INTR_LOW_LEVEL);
    esp_sleep_enable_gpio_wakeup();
  }

  unsigned long enteredAt = millis();
  lastSleepResult = (int) esp_light_sleep_start();
  lastSleepMs = millis() - enteredAt;

  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  if (allowButtonWake) {
    gpio_wakeup_disable((gpio_num_t) BUTTON_PIN);
  }
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
  Serial.begin(SERIAL_BAUD);

  if (cause == ESP_SLEEP_WAKEUP_GPIO) {
    lastWakeReason = "button";
    waitForButtonRelease();   // still held at this instant
  } else if (cause == ESP_SLEEP_WAKEUP_TIMER) {
    lastWakeReason = "timer";
  } else {
    lastWakeReason = "other";
  }
}

// Averaged millivolts at the cell, or absent when nothing is on the divider.
// analogReadMilliVolts applies this chip's eFuse ADC calibration; raw counts are several
// percent out and non-linear at the ends. Read while the radio is down, which is the
// quietest the node ever is.
void sampleBattery() {
  uint32_t total = 0;
  for (uint8_t sample = 0; sample < BATTERY_SAMPLES; sample++) {
    total += analogReadMilliVolts(BATTERY_ADC_PIN);
  }
  uint32_t atCell = (uint32_t) ((total / BATTERY_SAMPLES) * BATTERY_DIVIDER_RATIO);
  batteryPresent = atCell >= BATTERY_ABSENT_BELOW_MV;
  batteryMilliVolts = batteryPresent ? (uint16_t) atCell : 0;
}

float medianOf(float * values, uint8_t count) {
  for (uint8_t i = 1; i < count; i++) {
    float key = values[i];
    int8_t j = i - 1;
    while (j >= 0 && values[j] > key) {
      values[j + 1] = values[j];
      j--;
    }
    values[j + 1] = key;
  }
  return (count % 2 == 1) ? values[count / 2]
                          : 0.5f * (values[count / 2 - 1] + values[count / 2]);
}

// CALIBRATION.md section 6: an exact 85.00 is the power-on sentinel *and* a real
// temperature. Reject it only when the rest of the frame disagrees by more than 5 C; with
// nothing to compare against, keep it.
void rejectSentinelReadings() {
  for (uint8_t index = 0; index < SENSOR_COUNT; index++) {
    if (!slots[index].valid || slots[index].raw != SENSOR_POWER_ON_VALUE_C) {
      continue;
    }
    float others[SENSOR_COUNT > 0 ? SENSOR_COUNT : 1];
    uint8_t otherCount = 0;
    for (uint8_t peer = 0; peer < SENSOR_COUNT; peer++) {
      if (peer != index && slots[peer].valid
          && slots[peer].raw != SENSOR_POWER_ON_VALUE_C) {
        others[otherCount++] = slots[peer].raw;
      }
    }
    if (otherCount == 0) {
      continue;
    }
    float reference = medianOf(others, otherCount);
    if (fabsf(reference - SENSOR_POWER_ON_VALUE_C) > SENTINEL_DISAGREEMENT_C) {
      slots[index].valid = false;
      invalidReadings++;
      Serial.printf("sensor %s read 85.00 while the frame median is %.2f -- treating it "
                    "as the power-on sentinel\n", slots[index].id, reference);
    }
  }
}

// Reads every slot's finished conversion and applies the quality rules. Bit-banged 1-Wire
// needs microsecond timing with interrupts masked, so a bad read happens now and then and
// must never be transmitted as data.
uint8_t readFrame() {
  for (uint8_t index = 0; index < SENSOR_COUNT; index++) {
    SensorSlot & slot = slots[index];
    float celsius = sensors.getTempC((uint8_t *) slot.rom);
    // -127 means disconnected or absent: always reject. 85.00 is handled per frame after.
    slot.valid = !(celsius == DEVICE_DISCONNECTED_C
                   || celsius <= SENSOR_MIN_VALID_C || celsius >= SENSOR_MAX_VALID_C);
    if (!slot.valid) {
      invalidReadings++;
      continue;
    }
    slot.raw = celsius;
    slot.corrected = (slot.calibration != NULL)
                     ? (float) calibratedCelsius(*slot.calibration, (double) celsius)
                     : celsius;
  }
  rejectSentinelReadings();

  uint8_t usable = 0;
  for (uint8_t index = 0; index < SENSOR_COUNT; index++) {
    if (slots[index].valid) {
      usable++;
    }
  }
  return usable;
}

void buildFrame() {
  omittedFromFrame = 0;
  int written = snprintf(framePayload, FRAME_BYTES, "{\"seq\":%lu,",
                         (unsigned long) sequence);
  if (batteryPresent) {
    written += snprintf(framePayload + written, FRAME_BYTES - written,
                        "\"v\":%.3f,", batteryMilliVolts / 1000.0f);
  }
  written += snprintf(framePayload + written, FRAME_BYTES - written, "\"s\":[");

  bool first = true;
  for (uint8_t index = 0; index < SENSOR_COUNT; index++) {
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
      entryLength += snprintf(entry + entryLength, sizeof(entry) - entryLength, ",\"cal\":0");
    } else {
      CalibrationQuality quality = calibrationQuality(slot.corrected);
      if (quality != CALIBRATION_QUALITY_VALID) {
        entryLength += snprintf(entry + entryLength, sizeof(entry) - entryLength,
                                ",\"q\":\"%s\"", calibrationQualityName(quality));
      }
    }
    entryLength += snprintf(entry + entryLength, sizeof(entry) - entryLength, "}");

    if ((size_t) (written + entryLength + 2) > FRAME_BYTES) {   // +2 for the closing "]}"
      omittedFromFrame++;
      continue;
    }
    memcpy(framePayload + written, entry, entryLength);
    written += entryLength;
    first = false;
  }
  written += snprintf(framePayload + written, FRAME_BYTES - written, "]}");
  frameLength = (uint8_t) written;
  if (omittedFromFrame > 0) {
    Serial.printf("WARNING %u sensor(s) did not fit the %u byte frame\n",
                  omittedFromFrame, (unsigned) FRAME_BYTES);
  }
}

// Sends the frame and waits it out, retrying on a real failure callback. Blocking is fine
// and much clearer than a state machine now that the node sleeps between cycles anyway --
// there is no loop left to keep responsive. Retries reuse the sequence number, because it
// is the same frame.
bool transmitFrame() {
  uint8_t attemptsLeft = MAX_RETRANSMISSIONS;
  for (;;) {
    ackArrived = false;
    esp_now_send(gatewayMac, (const uint8_t *) framePayload, frameLength);

    unsigned long sentAt = millis();
    while (!ackArrived && millis() - sentAt < ACK_TIMEOUT_MS) {
      delay(ACK_POLL_MS);            // yields, so the WiFi task can deliver the callback
    }
    if (!ackArrived) {
      // The callback never came. Deliberately no retransmission: sending again while one
      // may still be in flight is what corrupted this on a weak link.
      return false;
    }
    if (ackWasSuccess) {
      return true;
    }
    if (attemptsLeft == 0) {
      return false;
    }
    attemptsLeft--;
    retransmissions++;
  }
}

void report() {
  uint32_t resolved = delivered + failedFrames;
  char batteryText[24];
  if (!batteryPresent) {
    snprintf(batteryText, sizeof(batteryText), "absent");
  } else {
    snprintf(batteryText, sizeof(batteryText), "%.3fV%s", batteryMilliVolts / 1000.0f,
             batteryMilliVolts < BATTERY_LOW_MV ? " LOW" : "");
  }
  Serial.printf("seq=%lu delivered=%lu failed=%lu invalid=%lu empty=%lu boot=%lu "
                "tx=step%u retx=%lu (%.2f retx/frame) wake=%s(%lums,rc=%d) batt=%s "
                "uptime=%lus\n",
                (unsigned long) sequence, (unsigned long) delivered,
                (unsigned long) failedFrames, (unsigned long) invalidReadings,
                (unsigned long) emptyFrames, (unsigned long) bootCount, txPowerStep,
                (unsigned long) retransmissions,
                resolved ? (double) retransmissions / resolved : 0.0,
                lastWakeReason, lastSleepMs, lastSleepResult, batteryText,
                millis() / 1000);
  if (unlistedCount > 0) {
    Serial.printf("  %u sensor(s) on the bus are NOT in SENSOR_ROMS, e.g. %s\n",
                  unlistedCount, unlistedRom);
  }
  for (uint8_t index = 0; index < SENSOR_COUNT; index++) {
    SensorSlot & slot = slots[index];
    Serial.printf("  %-16s %s raw=%.2f t=%.2f (%+.2f)%s\n", slot.id,
                  slot.valid ? "ok " : "BAD", slot.raw, slot.corrected,
                  slot.corrected - slot.raw,
                  slot.calibration == NULL ? "  UNCALIBRATED" : "");
  }
  Serial.flush();
}

void setup() {
  // Lit immediately, before anything that could hang: the LED alone says the app booted.
  pinMode(LED_PIN, OUTPUT);
  setLed(true);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  // 11db is the core's name for the 12 dB setting: about 0..2.5 V at the pin.
  analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);

  // Read before anything touches the radio: if the last reset was the supply giving way,
  // this boot transmits at a lower power than the one that failed.
  esp_reset_reason_t resetReason = esp_reset_reason();
  if ((resetReason == ESP_RST_BROWNOUT || resetReason == ESP_RST_PWR_GLITCH)
      && txPowerStep + 1 < TX_POWER_STEPS) {
    txPowerStep++;
  }

  Serial.begin(SERIAL_BAUD);
  delay(USB_SETTLE_MS);
  Serial.println();
  Serial.println("=== DS18B20 ESP-NOW sensor, 10 s duty cycle ===");
  bootCount++;
  Serial.printf("boot #%lu, reset reason %d, tx power step %u of %u, %s\n",
                (unsigned long) bootCount, (int) resetReason, txPowerStep,
                TX_POWER_STEPS - 1,
                tethered() ? "USB plugged: waiting instead of sleeping"
                           : "standalone: real light sleep");

  sensors.begin();
  sensors.setWaitForConversion(false);   // conversions are slept through, never waited on
  bindSensors();
  logUnlistedSensors();

  // Blink the reset reason out, so a board with no USB can still say why it restarted.
  ledBlink((uint8_t) resetReason, LED_REASON_BLINK_MS, LED_REASON_BLINK_MS);
  delay(LED_REASON_PAUSE_MS);
}

void loop() {
  // One duty cycle per call. Sequential on purpose: every wait here is a sleep, so there
  // is nothing to interleave and the order of events is the program.

  // 1. Tell every sensor to convert, then sleep through it. One broadcast converts the
  //    whole bus at once, so six sensors cost the same 750 ms as one.
  sensors.requestTemperatures();
  lightSleep((uint64_t) (CONVERSION_MS + CONVERSION_MARGIN_MS) * 1000ULL, false);

  // 2. Read them. The radio is still down, which is the quietest moment for the ADC too.
  uint8_t usable = readFrame();
  sampleBattery();

  // 3. Send, retrying. The radio comes up only for this.
  if (usable == 0 && !batteryPresent) {
    // Nothing worth a transmission: no reading and no cell voltage either.
    emptyFrames++;
  } else {
    buildFrame();
    startRadio(false);
    bool ok = transmitFrame();
    stopRadio();
    if (ok) {
      delivered++;
      ledBlink(1, LED_OK_BLINK_MS, 0);
    } else {
      failedFrames++;
      ledBlink(2, LED_FAIL_BLINK_MS, LED_FAIL_BLINK_MS);
    }
    sequence++;                  // resolved either way; a lost frame leaves a real gap
  }
  report();

  // 4. Sleep the interval. A button press wakes the next cycle early.
  lightSleep((uint64_t) CYCLE_SECONDS * MICROSECONDS_PER_SECOND, true);
}
