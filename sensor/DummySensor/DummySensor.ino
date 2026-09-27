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
// DO NOT SWITCH THE DIVIDER'S LOW END FROM A GPIO. It looks like a way to save the 21 uA
// the divider draws, but whenever that GPIO is not driven -- between readings, and at boot
// before any code runs -- the tap floats up through the top resistor to the full cell
// voltage, 4.2 V on an ADC pin rated to VDD + 0.3 V. The low end goes to GND. To cut the
// current, use 1M + 1M instead (2.1 uA); the 100nF keeps the ADC reading accurate.

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>
#include <esp_netif.h>
#include <esp_event.h>
#include <driver/gpio.h>
#include <esp_phy_init.h>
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
// Quarter-dBm, the unit esp_wifi_set_max_tx_power takes: 8.5, 7, 5, 2 and -1 dBm.
static const int8_t TX_POWER_DBM_QUARTERS[] = {34, 28, 20, 8, -4};
static const uint8_t TX_POWER_STEPS =
  sizeof(TX_POWER_DBM_QUARTERS) / sizeof(TX_POWER_DBM_QUARTERS[0]);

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
// The divider's low end is wired straight to GND. GPIO4 is shorted to ground on the board
// and this firmware never configures it -- driving it HIGH would be a dead short, and there
// is nothing to gain from driving it at all.
//
// It was once switched from firmware to save the divider's 21 uA, which floated the tap to
// full cell voltage between readings and put 4.2 V on GPIO3 -- including at boot, before
// any code ran. A hard ground is the only arrangement with no window where that can
// happen. To get the 21 uA back, raise the divider to 1M + 1M (2.1 uA); the 100nF keeps
// the ADC's source impedance low enough to sample it accurately.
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

// --- supply arrangement ----------------------------------------------------------------
// The cell feeds the board's 5V pin, so the on-board 3.3 V LDO sits between it and the
// chip. The ADC divider taps the cell directly, ahead of the LDO, so every threshold below
// is true cell voltage and does not move with load.
//
// While the cell is above ~3.55 V the LDO regulates and the chip sees a steady 3.3 V. Below
// that it drops out and the chip sees the cell minus the dropout. The regulator's part is
// not identified (the marking decides between an ME6211 at ~100 mV and an XC6206 at
// ~250 mV), so the worse figure is used.
static const uint16_t LDO_DROPOUT_BURST_MV = 250;    // at a ~100 mA transmit burst
// ESP32-C3 brownout detector at level 7, the lowest, which this build selects
// (CONFIG_ESP_BROWNOUT_DET_LVL=7). Published as ~2.5 V; the table is not shipped here.
static const uint16_t CHIP_BROWNOUT_MV = 2500;
// The cell's own sag under a burst, which the between-transmissions ADC reading omits.
static const uint16_t CELL_SAG_BURST_MV = 15;
static const uint16_t CUTOFF_MARGIN_MV = 185;
// Where a burst would brown the chip out through the LDO in dropout: 2.95 V.
static const uint16_t CHIP_FLOOR_MV = CHIP_BROWNOUT_MV + LDO_DROPOUT_BURST_MV
                                    + CELL_SAG_BURST_MV + CUTOFF_MARGIN_MV;
// The Li-ion's own discharge limit. Below this the cell is damaged, protected pack or not.
static const uint16_t CELL_MIN_MV = 3000;

// --- undervoltage cutoff ---------------------------------------------------------------
// Whichever limit is higher. With the LDO in the path it is the cell: the chip would keep
// running down to ~2.95 V, so the node uses the whole Li-ion range and stops at the point
// where continuing would harm the cell rather than the electronics.
static const uint16_t BATTERY_CUTOFF_MV =
    CELL_MIN_MV > CHIP_FLOOR_MV ? CELL_MIN_MV : CHIP_FLOOR_MV;                       // 3.00 V
// Resume only once clearly recovering, not the moment it creeps back over the cutoff, or
// the node oscillates in and out of shutdown around the threshold.
static const uint16_t BATTERY_RESUME_MV = BATTERY_CUTOFF_MV + 150;                 // 3.15 V
// One reading never shuts the node down. The ADC occasionally returns nonsense, and a
// transmit burst can sag the rail for a moment; a real flat cell reads low every time.
static const uint8_t BATTERY_CUTOFF_STRIKES = 3;
// While parked: how often to wake, measure, report and look for a charging cell. One frame
// a quarter hour is about a fortieth of the normal duty, so the cell is left alone -- and
// unlike silence it says the node is alive and waiting rather than dead.
static const uint32_t CUTOFF_RECHECK_SECONDS = 900;

// --- radio and frame -------------------------------------------------------------------
static const uint8_t MAX_RETRANSMISSIONS = 10;
// Escape hatch only, far longer than any real callback latency. It was once 30 ms, sized
// against an unreachable peer which fails fast -- but a weak *present* link makes the MAC
// layer retry harder before reporting, and the early timeout then sent again with one
// still in flight, overlapping transmissions and misattributing their callbacks.
static const uint32_t ACK_TIMEOUT_MS = 500;
static const uint32_t ACK_POLL_MS = 2;
// Exponential backoff between retransmissions: 0.1 s, 0.2 s, 0.4 s ... doubling and held
// at 10 s. Retrying immediately is the wrong move on a link that is actually struggling --
// every attempt triggers a fresh MAC-layer burst, and hammering a busy or faded channel
// makes it worse rather than better. Backing off gives whatever is in the way time to
// clear, and costs nothing when the first attempt succeeds, which is the usual case.
//
// The ladder is bounded by RETRY_AIRTIME_BUDGET_MS below, not by MAX_RETRANSMISSIONS,
// which is now only a backstop.
static const uint32_t RETRY_BACKOFF_FIRST_MS = 100;
static const uint32_t RETRY_BACKOFF_MAX_MS = 10000;
// The radio may stay up this long for one frame, retries included -- one duty cycle, no
// more. The radio is by far the largest current draw this node makes, and it is powered
// for the whole retry sequence including every backoff wait. Left unbounded the ladder ran
// 42 s of backoff plus eleven ACK windows, so a dead link held the radio up 83% of the
// time instead of 5%: the board ran warm and the cell drained, which is how a lost link
// announced itself physically.
//
// A budget of one cycle is the natural bound. A reading that cannot be delivered within
// the interval has been overtaken by a fresher one, so spending longer buys a staler
// answer at a worse price. Whatever is wrong with the link will not be fixed by this node
// transmitting harder -- outages here last minutes and clear on their own.
static const uint32_t RETRY_AIRTIME_BUDGET_MS = CYCLE_SECONDS * 1000UL;
// The ESP-NOW payload limit, which caps how many sensors fit in a frame: roughly six with
// id, corrected and raw each. Anything that does not fit is counted, never dropped quietly.
static const size_t FRAME_BYTES = 250;

// GPIO8 carries the board's blue LED and is deliberately never configured. Left as an
// input at reset it is high-Z, the LED has no path to ground and draws nothing. It used to
// blink the reset reason so a standalone board could say why it restarted; that diagnosis
// now rides in the frame as "r" instead, which reaches the web page rather than needing
// someone stood over the board counting flashes.

// The BOOT button. Active low with a pull-up, and a strapping pin only at reset. It is a
// wake source now rather than a control: a press during the idle sleep starts the next
// cycle early. Deep sleep could not do this at all -- the C3 allows deep-sleep GPIO wake
// only on GPIO0..5 -- which is why these are light sleeps.
static const uint8_t BUTTON_PIN = 9;
static const uint32_t BUTTON_DEBOUNCE_MS = 50;
static const uint32_t BUTTON_POLL_MS = 5;

// Only paid when a host is actually attached. Standalone the console is never started at
// all: Serial.begin() brings up the USB Serial/JTAG peripheral, which wants a 48 MHz clock
// and costs milliamps for every millisecond the node is awake. HWCDC::write() and flush()
// both return early when the buffer was never allocated, so every Serial call in this file
// is a safe no-op in that state -- the logging stays readable in the source and costs
// nothing on a battery.
static const uint32_t USB_SETTLE_MS = 2000;
// How long a real boot waits to see a USB host before committing to deep sleep. Paid once
// per power-on, never on a deep-sleep wake, so it costs a battery node nothing.
static const uint32_t USB_DETECT_MS = 1500;
static bool consoleEnabled = false;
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
// Deep sleep restarts the program, so everything that must outlive a cycle lives in RTC
// memory. It survives deep sleep and a reset; it does NOT survive a power cut, which is
// exactly the right boundary -- a cold start should look like a cold start.
RTC_DATA_ATTR static uint32_t bootCount = 0;
RTC_DATA_ATTR static uint8_t txPowerStep = 0;
// The sequence number now HAS to be here. Without it every cycle would restart at 0, the
// service would read a counter reset every ten seconds, and the delivery-ratio measurement
// would be worthless -- which is the reason light sleep was chosen in the first place.
RTC_DATA_ATTR static uint32_t sequenceStore = 0;
// The last reset that was not a deep-sleep wake. After deep sleep esp_reset_reason() always
// says DEEPSLEEP, which would hide a brownout; this keeps the real one visible in the frame.
RTC_DATA_ATTR static int lastRealResetReason = 0;
// The cutoff latch and its strike count live here so a park survives the deep sleep it
// sleeps in. They do NOT survive a power cut, which is right: pulling the cell and putting
// a charged one in should start clean rather than inherit a shutdown.
RTC_DATA_ATTR static bool batteryCutoff = false;
RTC_DATA_ATTR static uint8_t lowVoltageStrikes = 0;
// Carried into the frame, so why the node restarted is visible on the web page. This is
// what replaced blinking it out on the LED.
static esp_reset_reason_t resetReason = ESP_RST_UNKNOWN;

// SEQUENCE NUMBER POLICY. The number identifies a frame, not a transmission: every
// retransmission reuses it, so the service does not count retries as extra packets and the
// delivery ratio stays honest. It advances once the frame is resolved, delivered or
// definitively lost, so a lost frame leaves a gap the service reads as real loss.
#define sequence sequenceStore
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
// How long the node was awake in the last cycle, radio and all. Sleep current only
// matters against this: at a ten second cycle a few hundred milliseconds of radio at tens
// of milliamps dwarfs ten seconds at 200 uA, so this is the number that decides whether
// chasing sleep current is worth anything.
static unsigned long lastAwakeMs = 0;
static unsigned long awakeSince = 0;
static unsigned long lastSleepMs = 0;
static int lastSleepResult = 0;
// The same two figures, but for the 10 s cycle sleep only. lastSleepMs is overwritten by
// the short conversion sleep before the frame is built, and it is the long sleep whose
// current matters.
static unsigned long cycleSleepMs = 0;
static int cycleSleepResult = 0;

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
    // Kept, because it is a safety check and not logging: it stops a broken calibration
    // being applied. Silent when it passes.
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

void onSent(const esp_now_send_info_t * info, esp_now_send_status_t status) {
  (void) info;
  ackWasSuccess = (status == ESP_NOW_SEND_SUCCESS);
  ackArrived = true;
}

// ESP-NOW rides on the WiFi MAC, so the driver must be initialised and started -- that
// part cannot be skipped. Everything ABOVE the MAC can be, and is: no station netif, no
// DHCP client, no lwIP, no association, and WIFI_STORAGE_RAM so the driver never writes
// its config to NVS. The Arduino WiFi class brings all of that up; going straight to the
// IDF calls avoids it. This is paid once per power-on now: light sleep keeps the driver
// in RAM, so a cycle re-enables the RF front end and nothing more.
// Survives the cycle now that light sleep keeps RAM: the driver, the ESP-NOW module and
// the callback are set up once and then left alone. Only the RF front end is cycled.
static bool radioInitialised = false;
// Whether the RF front end is powered right now. Tracked so start/stop are idempotent and
// so the measurement phase can assert the radio is down rather than assume it.
static bool radioPowered = false;

void startRadio(bool verbose) {
  if (radioPowered) {
    return;
  }
  esp_err_t started = ESP_OK;
  if (!radioInitialised) {
    // Throw away the saved RF calibration before the radio is first brought up, so this
    // boot calibrates from scratch. The WiFi driver stores its calibration in NVS and every
    // later boot reuses it (CONFIG_ESP_PHY_CALIBRATION_AND_DATA_STORAGE, partial cal). One
    // stored around a brownout left the radio's analog side partly powered through every
    // sleep: ~20 mA instead of <1 mA, surviving resets and power-off because it lives in
    // flash, cleared only by wiping NVS. Deleting it only after a brownout was not enough --
    // the node recalibrated at once, on the same sagging supply, and saved another bad one.
    // Deleting it on every boot means a bad calibration can never outlive the boot that
    // made it. Cost: one full calibration and one small NVS write per boot, and with light
    // sleep a boot is rare -- the parked low-battery state is the exception, at one per
    // quarter hour.
    esp_phy_erase_cal_data_in_nvs();
    // Both are idempotent and needed before esp_wifi_start(), which posts driver events.
    esp_netif_init();
    esp_event_loop_create_default();

    wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
    // Keep the WiFi driver out of flash entirely. WIFI_STORAGE_RAM below only applies once
    // the driver is up, and by then esp_wifi_init() has already written its defaults to
    // NVS (nvs.net80211 was found there right after a reflash). Every flash write is a
    // chance for a brownout to leave something half-written that outlives resets.
    config.nvs_enable = 0;
    started = esp_wifi_init(&config);
    if (started == ESP_OK) {
      esp_wifi_set_storage(WIFI_STORAGE_RAM); // no NVS writes, no flash wear, no delay
      esp_wifi_set_mode(WIFI_MODE_STA);       // STA mode only for the MAC; never associates
    }
  }
  if (started == ESP_OK) {
    started = esp_wifi_start();
  }
  if (started != ESP_OK) {
    Serial.printf("wifi start failed: %s\n", esp_err_to_name(started));
    return;
  }
  esp_wifi_set_ps(WIFI_PS_NONE);              // no modem sleep; the radio is up only briefly
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  // Quarter-dBm units, so the ladder's dBm values are multiplied by four.
  esp_wifi_set_max_tx_power((int8_t) (TX_POWER_DBM_QUARTERS[txPowerStep]));

  if (!radioInitialised) {
    if (esp_now_init() != ESP_OK) {
      Serial.println("esp_now_init failed -- nothing will be sent");
      return;
    }
    esp_now_register_send_cb(onSent);
  }

  // Re-added after every esp_wifi_start(): some IDF builds clear the peer table when the
  // interface stops, and adding one that is already there is a cheap, harmless no-op.
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, gatewayMac, ESP_NOW_ETH_ALEN);
  peer.channel = ESPNOW_CHANNEL;
  peer.encrypt = false;
  esp_err_t peerAdded = esp_now_add_peer(&peer);
  if (peerAdded == ESP_ERR_ESPNOW_EXIST) {
    peerAdded = ESP_OK;
  }
  radioInitialised = true;
  radioPowered = true;
  if (verbose) {
    uint8_t mac[6];
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    Serial.printf("radio up on channel %u, my MAC %02x:%02x:%02x:%02x:%02x:%02x, peer %s\n",
                  ESPNOW_CHANNEL, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                  esp_err_to_name(peerAdded));
    Serial.flush();
  }
}

void stopRadio() {
  if (!radioPowered) {
    return;
  }
  // Only the RF front end. The driver, the ESP-NOW module and the peer table stay in RAM
  // across the light sleep, so the next cycle skips the whole bring-up -- which used to be
  // the most expensive thing the node did, repeated six times a minute.
  esp_wifi_stop();
  radioPowered = false;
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
// isPlugged() and not isConnected(): the first means a host is enumerating the device
// (start-of-frame packets arriving), the second that software on it has opened the port. Plugging in to flash without a terminal running must count as tethered,
// or the node sleeps and takes the port away again.
// Sleep takes USB down with it and a sleeping node cannot be flashed, so a genuine
// power-on pauses briefly to see whether a host turns up. If one does, the node stays awake
// between cycles for that whole session, which keeps the port alive for flashing and the
// console readable. On battery nothing is plugged, the pause ends after USB_DETECT_MS, and
// every cycle after that sleeps.
//
// isPlugged() follows USB start-of-frame packets, which only a host sends -- it does not
// look at VBUS. So a charger, a power bank, or a cell wired to the 5V pin all read as not
// plugged and the node sleeps normally; only a computer keeps it awake.
bool tethered() {
  return consoleEnabled;
}

void detectHost() {
  unsigned long until = millis() + USB_DETECT_MS;
  while (millis() < until) {
    if (Serial.isPlugged()) {
      consoleEnabled = true;
      Serial.begin(SERIAL_BAUD);
      delay(USB_SETTLE_MS);
      Serial.printf("\n=== DS18B20 ESP-NOW sensor ===\n");
      Serial.printf("power-on #%lu, reset reason %d, tx step %u, USB present: staying awake "
                    "between cycles\n", (unsigned long) bootCount, lastRealResetReason,
                    txPowerStep);
      Serial.flush();
      return;
    }
    delay(20);
  }
}

// Brings the console up the first time a host is seen, and announces itself then rather
// than at boot -- by the time anyone is reading, boot is long past.
// Cycles in a row with no USB host before the node gives up tethered mode. isPlugged()
// follows the host's start-of-frame packets and can glitch false for a moment, so one
// miss is not enough -- two cycles is ~20 s of genuinely no host.
static const uint8_t HOST_GONE_CYCLES = 2;
static uint8_t hostMissingCycles = 0;

// Leaves tethered mode once the host has gone. Without this it was a latch: a node that
// once saw a computer waited awake, at ~20 mA, forever after the cable came out -- until a
// reset, and indistinguishable from outside from a fault. The frame's "t":1 is what showed
// it: every frame tethered while the only host was long unplugged.
void releaseConsoleIfUnplugged() {
  if (!consoleEnabled) {
    return;
  }
  if (Serial.isPlugged()) {
    hostMissingCycles = 0;
    return;
  }
  if (++hostMissingCycles < HOST_GONE_CYCLES) {
    return;
  }
  hostMissingCycles = 0;
  Serial.end();
  consoleEnabled = false;
}

void enableConsoleIfPlugged() {
  if (consoleEnabled || !Serial.isPlugged()) {
    return;
  }
  consoleEnabled = true;
  Serial.begin(SERIAL_BAUD);
  delay(USB_SETTLE_MS);
  Serial.printf("\n=== DS18B20 ESP-NOW sensor, %u s duty cycle ===\n", CYCLE_SECONDS);
  Serial.printf("boot #%lu, reset reason %d, tx step %u of %u, USB plugged: waiting "
                "instead of sleeping\n", (unsigned long) bootCount, (int) resetReason,
                txPowerStep, TX_POWER_STEPS - 1);
  for (uint8_t index = 0; index < SENSOR_COUNT; index++) {
    char full[FULL_ID_CHARS];
    romText(slots[index].rom, full, CALIBRATION_ROM_BYTES);
    Serial.printf("  %s  id=%-16s %s\n", full, slots[index].id,
                  slots[index].calibration == NULL ? "uncalibrated" : "calibrated");
  }
  Serial.flush();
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

  // The USB peripheral is always taken down, host attached or not. Leaving it up while a
  // host was connected seemed kinder for debugging, but light sleep disturbs the peripheral
  // regardless: the console died at the first sleep and never came back, because nothing
  // brought it up again. Ending and restarting it costs a re-enumeration per sleep and a
  // choppy console, which is a great deal better than no console at all. It also wants a
  // 48 MHz clock, so taking it down is what makes the sleep cheap in the first place.
  if (consoleEnabled) {
    Serial.flush();
    Serial.end();
  }
  // The crystal is deliberately NOT powered down. It was added speculatively while chasing
  // a 9 mA sleep current and never shown to help -- and it is only ever reached standalone,
  // because tethered mode waits instead of sleeping. The first time it actually ran, the
  // node completed eight cycles and then stopped: no reboot, no frames, simply gone, which
  // is what failing to wake from light sleep looks like. Powering the crystal down lengthens
  // wake-up and, if the wake timer's clock depends on it, can prevent waking at all. Not
  // worth an unproven microamp against a node that stops.
  esp_sleep_enable_timer_wakeup(microseconds);
  if (allowButtonWake) {
    waitForButtonRelease();   // the wake source is a LEVEL, so a held button wakes at once
    gpio_wakeup_enable((gpio_num_t) BUTTON_PIN, GPIO_INTR_LOW_LEVEL);
    esp_sleep_enable_gpio_wakeup();
  }

  unsigned long enteredAt = millis();
  if (awakeSince != 0) {
    lastAwakeMs = enteredAt - awakeSince;
  }
  lastSleepResult = (int) esp_light_sleep_start();
  lastSleepMs = millis() - enteredAt;

  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  if (allowButtonWake) {
    gpio_wakeup_disable((gpio_num_t) BUTTON_PIN);
  }
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
  if (consoleEnabled) {
    Serial.begin(SERIAL_BAUD);
  }

  awakeSince = millis();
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
  // The divider is hard-wired to ground, so the tap is always at half the cell voltage and
  // the 100nF is already charged: nothing to wait for.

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

// `attempt` is 1 for the first transmission of a reading and counts up for each
// retransmission, so the frame on air says which attempt it is. The gateway relays every
// copy it receives, which makes the difference between the two failure modes readable from
// the outside: a reading whose a=1 copy arrived was delivered first time and the node only
// retried because the acknowledgement did not come back, while a reading that first shows
// up as a=4 lost its first three attempts on the way out. The backoff is not sent because
// it follows from the attempt number -- the ladder is fixed.
void buildFrame(uint8_t attempt) {
  omittedFromFrame = 0;
  int written = snprintf(framePayload, FRAME_BYTES, "{\"seq\":%lu,\"a\":%u,",
                         (unsigned long) sequence, attempt);
  if (batteryPresent) {
    written += snprintf(framePayload + written, FRAME_BYTES - written,
                        "\"v\":%.3f,", batteryMilliVolts / 1000.0f);
  }
  // Ahead of the sensor list so they are never the fields an overflow drops: 9 is a
  // brownout, and a boot count that keeps climbing is a node resetting in a loop.
  written += snprintf(framePayload + written, FRAME_BYTES - written,
                      "\"b\":%lu,\"r\":%d,", (unsigned long) bootCount, lastRealResetReason);
  // How the previous cycle sleep actually went -- milliseconds asleep and the result code
  // -- and "t":1 if the node is tethered and waiting awake instead. The ~20 mA fault looked
  // identical from outside whether the chip was awake or asleep with something left on;
  // these tell the two apart from the frames alone, without a USB host that would itself
  // keep the node awake. Tethered is the one cheap case: an awake wait IS ~20 mA.
  written += snprintf(framePayload + written, FRAME_BYTES - written,
                      "\"sl\":%lu,\"sr\":%d,", (unsigned long) cycleSleepMs, cycleSleepResult);
  if (tethered()) {
    written += snprintf(framePayload + written, FRAME_BYTES - written, "\"t\":1,");
  }
  if (batteryCutoff) {
    // Ahead of the sensor list, like b and r, so an overflow can never drop it: a reader
    // has to be able to tell "parked to protect the cell" from "stopped transmitting".
    written += snprintf(framePayload + written, FRAME_BYTES - written, "\"lv\":1,");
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
  if (omittedFromFrame > 0 && attempt == 1) {
    // Once per reading, not once per retransmission.
    Serial.printf("WARNING %u sensor(s) did not fit the %u byte frame\n",
                  omittedFromFrame, (unsigned) FRAME_BYTES);
  }
}

// Waits out a backoff with the radio down and the chip asleep.
//
// The backoff used to be a plain delay() with the RF front end still powered: up to ten
// seconds of a node doing nothing at transmit-idle current, which is most of what made a
// bad link warm the board. Now the front end goes down, the chip light sleeps, and it
// comes back up for the next attempt -- which costs nothing much, because the driver and
// the peer table stay in RAM and only the PHY is cycled.
//
// The sleep bookkeeping is saved and restored so the cycle-level report still describes
// the cycle's own sleep. The awake figure it prints is therefore an upper bound: backoff
// sleeps happen inside the window it measures.
void backoffSleep(uint32_t milliseconds) {
  if (tethered()) {
    delay(milliseconds);          // cannot sleep with a host attached; USB would drop
    return;
  }
  const char * wakeReason = lastWakeReason;
  unsigned long sleptMs = lastSleepMs;
  unsigned long awakeMs = lastAwakeMs;
  unsigned long awakeFrom = awakeSince;
  int sleepResult = lastSleepResult;

  stopRadio();
  lightSleep((uint64_t) milliseconds * 1000ULL, false);
  startRadio(false);

  lastWakeReason = wakeReason;
  lastSleepMs = sleptMs;
  lastAwakeMs = awakeMs;
  awakeSince = awakeFrom;
  lastSleepResult = sleepResult;
}

// Sends the frame and waits it out, retrying on a real failure callback. Blocking is fine
// and much clearer than a state machine now that the node sleeps between cycles anyway --
// there is no loop left to keep responsive. Retries reuse the sequence number, because it
// is the same frame.
bool transmitFrame() {
  uint8_t attemptsLeft = MAX_RETRANSMISSIONS;
  uint8_t attempt = 1;
  uint32_t backoffMs = RETRY_BACKOFF_FIRST_MS;
  const unsigned long startedAt = millis();
  for (;;) {
    // Rebuilt every attempt, because the attempt number is part of what goes on air.
    // Formatting ~120 bytes costs microseconds against a 500 ms ACK window.
    buildFrame(attempt);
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
    // Stop unless the next attempt fits entirely inside the budget -- backoff and the ACK
    // window it would need. Checked before waiting rather than after, so the radio is
    // never held up for a retry there was no time left to make.
    if (millis() - startedAt + backoffMs + ACK_TIMEOUT_MS > RETRY_AIRTIME_BUDGET_MS) {
      return false;
    }
    attemptsLeft--;
    retransmissions++;
    attempt++;

    // Wait before trying again, doubling each time -- asleep, with the radio down.
    backoffSleep(backoffMs);
    backoffMs = (backoffMs * 2 > RETRY_BACKOFF_MAX_MS) ? RETRY_BACKOFF_MAX_MS
                                                       : backoffMs * 2;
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
                "tx=step%u retx=%lu (%.2f retx/frame) wake=%s(%lums,rc=%d) awake=%lums "
                "batt=%s uptime=%lus\n",
                (unsigned long) sequence, (unsigned long) delivered,
                (unsigned long) failedFrames, (unsigned long) invalidReadings,
                (unsigned long) emptyFrames, (unsigned long) bootCount, txPowerStep,
                (unsigned long) retransmissions,
                resolved ? (double) retransmissions / resolved : 0.0,
                lastWakeReason, lastSleepMs, lastSleepResult, lastAwakeMs, batteryText,
                millis() / 1000);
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
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  // 11db is the core's name for the 12 dB setting: about 0..2.5 V at the pin.
  analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);

  // Read before anything touches the radio: if the last reset was the supply giving way,
  // this boot transmits at a lower power than the one that failed.
  resetReason = esp_reset_reason();
  bool wokeFromDeepSleep = (resetReason == ESP_RST_DEEPSLEEP);
  if (!wokeFromDeepSleep) {
    // A genuine power-on or reset. Everything in RTC memory may or may not have survived,
    // and this is the only moment the real reset reason is visible -- after a deep sleep
    // esp_reset_reason() always says DEEPSLEEP and would hide a brownout.
    lastRealResetReason = (int) resetReason;
    bootCount++;
    const bool supplyGaveWay = resetReason == ESP_RST_BROWNOUT
                            || resetReason == ESP_RST_PWR_GLITCH;
    if (supplyGaveWay && txPowerStep + 1 < TX_POWER_STEPS) {
      txPowerStep++;
    }
  }

  // The console is NOT decided here. Checking isPlugged() at boot races USB enumeration:
  // the host has usually not finished when setup() runs, so the check said "standalone",
  // the console was never started, and a tethered board stayed mute for its whole session.
  // enableConsoleIfPlugged() is called from the loop instead, so the console appears within
  // a cycle of a cable going in -- and a battery node never pays a settling delay for a
  // host that is not there.

  // Only a real boot looks for a host: a deep-sleep wake must go straight back to work, and
  // USB is not enumerated at that point anyway.
  if (!wokeFromDeepSleep) {
    detectHost();
  }

  sensors.begin();
  sensors.setWaitForConversion(false);   // conversions are slept through, never waited on
  bindSensors();
}

// Decides whether the node should park instead of running a normal cycle, and keeps the
// latch up to date. Called right after the cell is sampled and before anything expensive.
//
// Deliberately does nothing when no cell is detected: on USB with the divider unwired the
// tap floats and reads far below any threshold, and a node that shut itself down because it
// could not see a battery would be impossible to work on.
bool updateBatteryCutoff() {
  if (!batteryPresent) {
    // Nothing to protect, so the latch is meaningless -- and left set it would keep
    // flagging every frame as parked while the node ran perfectly normally on USB.
    batteryCutoff = false;
    lowVoltageStrikes = 0;
    return false;
  }
  if (batteryCutoff) {
    if (batteryMilliVolts >= BATTERY_RESUME_MV) {
      batteryCutoff = false;
      lowVoltageStrikes = 0;
      Serial.printf("cell back to %.3fV, resuming normal cycles\n",
                    batteryMilliVolts / 1000.0f);
      return false;
    }
    return true;
  }
  if (batteryMilliVolts >= BATTERY_CUTOFF_MV) {
    lowVoltageStrikes = 0;
    return false;
  }
  if (lowVoltageStrikes < BATTERY_CUTOFF_STRIKES) {
    lowVoltageStrikes++;
  }
  if (lowVoltageStrikes < BATTERY_CUTOFF_STRIKES) {
    Serial.printf("cell at %.3fV, below %.3fV cutoff (%u/%u)\n",
                  batteryMilliVolts / 1000.0f, BATTERY_CUTOFF_MV / 1000.0f,
                  lowVoltageStrikes, BATTERY_CUTOFF_STRIKES);
    return false;
  }
  batteryCutoff = true;
  Serial.printf("cell at %.3fV: shutting down to protect it, rechecking every %lu s\n",
                batteryMilliVolts / 1000.0f, (unsigned long) CUTOFF_RECHECK_SECONDS);
  return true;
}

// Parks the node in the deepest sleep it has, for far longer than a duty cycle.
//
// Deep sleep here, not the light sleep a normal cycle uses: a few uA against roughly a
// hundred, and there is no RAM worth keeping -- everything that has to survive is already
// in RTC memory, including the latch that brought us here. Tethered it waits awake instead,
// because taking USB down would make a node with a flat cell impossible to reflash, which
// is exactly when you most need to.
void parkUntilRecheck() {
  report();
  if (tethered()) {
    delay(CUTOFF_RECHECK_SECONDS * 1000UL);
    return;
  }
  pinMode(ONE_WIRE_PIN, INPUT);
  esp_sleep_enable_timer_wakeup((uint64_t) CUTOFF_RECHECK_SECONDS * MICROSECONDS_PER_SECOND);
  esp_deep_sleep_start();          // no return; the chip restarts into setup()
}

// Ends the cycle.
//
// Tethered, it waits awake instead -- deep sleep would drop USB every cycle and there would
// be no way to flash the board or read the console.
// Light sleep, not deep. Deep sleep is cheaper per second -- a few uA against roughly a
// hundred -- but it restarts the program every cycle, and the restart is not free: the
// bootloader reloads the image, setup() runs again, the calibration self-test runs again,
// and the whole WiFi and ESP-NOW stack is initialised from nothing, six times a minute.
// Light sleep keeps RAM, so all of that happens once and the wake costs microseconds.
// Which one wins depends on the duty cycle, and at 10 s the wake work is the larger term.
//
// It also means the radio is ready the moment the node wakes rather than being rebuilt
// each time, which is one fewer thing between a reading and the gateway.
void sleepUntilNextCycle() {
  if (tethered()) {
    // report() has already run for this cycle in loop(); calling it again here printed
    // every line twice.
    delay(CYCLE_SECONDS * 1000UL);
    return;
  }
  // Nothing sinks or sources through the sleep: the 1-Wire bus has a 4.7k pull-up, so a pin
  // left driving LOW would waste 700 uA -- far more than everything else here put together.
  pinMode(ONE_WIRE_PIN, INPUT);
  lightSleep((uint64_t) CYCLE_SECONDS * MICROSECONDS_PER_SECOND, false);
  cycleSleepMs = lastSleepMs;
  cycleSleepResult = lastSleepResult;
}

void loop() {
  // Cheap: one register read until a cable actually appears.
  releaseConsoleIfUnplugged();
  enableConsoleIfPlugged();

  // One duty cycle per call, in three phases that never overlap. The separation is
  // enforced here rather than assumed: on a scope the conversion and the transmit bursts
  // have to be distinguishable, or a current trace cannot be read at all -- and a failed
  // transmit stretches its phase to seconds, which is exactly when the two would otherwise
  // run into each other.

  // PHASE 1 -- MEASURE. The radio is provably down for all of it: stopRadio() is
  //   idempotent, so this costs nothing when the last cycle already left it down, and
  //   guarantees it when a retry path did not.
  stopRadio();

  // The cell comes first, before anything is spent. It is the cheapest measurement the node
  // makes and it decides whether the rest of the cycle should happen at all -- there is no
  // sense burning 810 ms of conversion on a battery that is about to be protected from
  // exactly that kind of spending. The radio being down also makes this the quietest
  // moment the ADC will get.
  sampleBattery();
  const bool parked = updateBatteryCutoff();

  uint8_t usable = 0;
  if (parked) {
    // No conversion while parked. RAM survives a light sleep, so the slots would otherwise
    // still hold the last real readings and go out as though they were fresh.
    for (uint8_t index = 0; index < SENSOR_COUNT; index++) {
      slots[index].valid = false;
    }
  } else {
    // One broadcast converts the whole bus at once, so six sensors cost the same 750 ms as
    // one. Light sleep, not deep: 810 ms at ~130 uA is 0.1 mA*s, and deep sleeping it would
    // mean carrying "a conversion is in flight" across a restart for no measurable gain.
    sensors.requestTemperatures();
    lightSleep((uint64_t) (CONVERSION_MS + CONVERSION_MARGIN_MS) * 1000ULL, false);
    usable = readFrame();
  }

  // The boundary. Everything the measurement needed is now parked before any RF starts:
  // the 1-Wire line goes high-Z so its 4.7k pull-up holds it with nothing driving. After
  // this point no sensor draws and no conversion is in flight, so whatever the scope shows
  // during a transmit is the radio, the divider's constant 21 uA, and nothing else.
  pinMode(ONE_WIRE_PIN, INPUT);

  // PHASE 2 -- TRANSMIT. The radio comes up only for this, and goes down again for every
  //   backoff in between.
  if (usable == 0 && !batteryPresent) {
    // Nothing worth a transmission: no reading and no cell voltage either.
    emptyFrames++;
  } else {
    startRadio(false);
    bool ok = transmitFrame();
    stopRadio();
    if (ok) {
      delivered++;
    } else {
      failedFrames++;
    }
    sequence++;                  // resolved either way; a lost frame leaves a real gap
  }

  // PHASE 3 -- IDLE, or parked. Parked is a deep sleep far longer than a duty cycle, so the
  //   flat cell is left alone; the frame above has already said why.
  if (parked) {
    parkUntilRecheck();
    return;
  }
  report();
  sleepUntilNextCycle();
}
