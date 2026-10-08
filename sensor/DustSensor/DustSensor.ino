// Dust sensor node: a Plantower PMS particulate sensor on the old ESP8266, reporting over
// WiFi straight to espnow-service -- the same frames the ESP-NOW nodes send, POSTed to the
// same endpoint the watchdog gateway relays them to, so nothing downstream can tell the
// difference. Mains powered, so a WiFi association costs nothing that matters, and it
// takes the watchdog relay out of this node's path. WiFi credentials live in Secrets.h,
// which is not committed:
//
//   static const char WIFI_SSID[] = "...";
//   static const char WIFI_PASSWORD[] = "...";
//
//   arduino-cli compile --fqbn esp8266:esp8266:nodemcuv2 .
//
// The ESP8266 (84:F3:EB:DA:F4:8E) is the board that used to POST these readings to
// home-manager over WiFi. It is mains powered and the PMS fan runs continuously -- the
// sensor's SET pin is not wired -- so nothing here sleeps.
//
// WIRING. The PMS needs 5 V: its fan is specified for 4.5-5.5 V and runs slow below that,
// which reads low. Its logic is 3.3 V, so its TX goes straight to the ESP8266.
//
//   PMS VCC ──── 5V            PMS TX ──── RX (GPIO3)
//   PMS GND ──── GND           PMS RX, SET, RESET: not connected
//
// PMS RX really must stay unconnected: the ESP's TX carries a console line every cycle.
//
// DS18B20, on GPIO4, with a 4.7k pull-up to 3V3 (the ESP8266's internal pull-up is far
// too weak for 1-Wire). Flat face towards you, legs down: pin 1 GND, pin 2 DQ, pin 3 VDD.
// Any number may share the bus. They are FOUND, not listed: the bus is searched at boot
// and every minute after, so adding or swapping a sensor needs no reflash. Each one found
// is printed on the console with its full ROM, and corrected from CALIBRATION.md if its
// ROM is in the table; a ROM that is not is reported raw and flagged uncalibrated.
//
// TABLET CHARGER, on GPIO5. Pulled externally so that a FLOATING pin means the charger is
// on; driving it HIGH cuts it off. The pin is only ever an input (floating) or an output
// driven HIGH -- never LOW. GPIO5 is not a strapping pin and stays high-impedance through
// boot, so the charger stays on across resets and flashing.
//
// AHT10, on I2C: SDA GPIO12 (D6), SCL GPIO14 (D5), powered from 3V3 -- the bare part is
// rated to 3.6 V and the module's pull-ups go to its VIN. The usual GPIO4/5 I2C pins are
// taken by the 1-Wire bus and the charger, and GPIO0/2/15 are strapping pins. Its reading
// rides in the "s" list as one more entry, with humidity as "h".
//
// FLASHING. PMS TX drives the ESP8266's RX, which is also the pin esptool talks through.
// Disconnect PMS TX (or its power) before flashing, or the upload fails with sync errors.
//
// THE PMS FRAME. In its default active mode the sensor pushes a 32-byte frame about once a
// second, at 9600 8N1, big-endian throughout:
//
//   0-1    0x42 0x4D          start of frame
//   2-3    28                 length of what follows (20 on the older PMS3003)
//   4-9    PM1.0 PM2.5 PM10   ug/m3, "CF=1" standard particle
//   10-15  PM1.0 PM2.5 PM10   ug/m3, atmospheric environment
//   16-27  particle counts per 0.1 L, >0.3 0.5 1.0 2.5 5.0 10 um
//   28-29  reserved
//   30-31  checksum: sum of bytes 0-29
//
// The CF=1 values are what the old system stored and what its -6 ug/m3 calibration was
// fitted against, so they are what this sends. The old sketch read 32 bytes blind and never
// checked the header or the checksum; a read that started mid-frame was stored as data.
// Here nothing counts unless it starts on 0x42 0x4D and its checksum adds up.

#include <ESP8266WiFi.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "Calibration.h"
#include "Aht10.h"

#include <ESP8266HTTPClient.h>
#include <WiFiClient.h>
#include "Secrets.h"

extern "C" {
#include <user_interface.h>
}

// --- network ---------------------------------------------------------------------------
// The LAN entry point: nginx lets LAN clients through without a password.
static const char BUS_URL[] = "http://192.168.0.52/espnow";
// Every request blocks loop(), and the PMS keeps writing into a 1 KB buffer meanwhile --
// about a second of frames -- so a request that hangs must give up well before that fills.
static const uint16_t HTTP_TIMEOUT_MS = 800;
static const int HTTP_STATUS_OK = 200;
// How long setup() waits for the first association before starting anyway. Frames sent
// before it count as failed attempts, which is what they are.
static const uint32_t WIFI_CONNECT_WAIT_MS = 10000;
static const char COMMAND_ID_HEADER[] = "X-Command-Id";
static const char COMMAND_LAST_ID_HEADER[] = "X-Command-Last-Id";

// --- cycle -----------------------------------------------------------------------------
// One frame per cycle, carrying the average of every good PMS frame since the last one.
// The same 10 s as the temperature node, so the recorder buckets both the same way.
static const uint32_t CYCLE_MS = 10000;

// --- retransmission --------------------------------------------------------------------
// The same policy as the temperature node: exponential backoff from 100 ms, and never more
// than one cycle's worth of trying -- by then a fresher reading is due anyway.
static const uint8_t MAX_RETRANSMISSIONS = 10;
static const uint32_t ACK_TIMEOUT_MS = 500;
static const uint32_t RETRY_BACKOFF_FIRST_MS = 100;
static const uint32_t RETRY_BACKOFF_MAX_MS = 10000;
static const uint32_t RETRY_AIRTIME_BUDGET_MS = CYCLE_MS;
static const uint8_t FIRST_ATTEMPT = 1;
// The ESP-NOW payload limit, kept so the frame stays the shape the other nodes send.
static const size_t FRAME_BYTES = 250;

// --- PMS -------------------------------------------------------------------------------
static const uint32_t PMS_BAUD = 9600;
static const uint8_t PMS_START_1 = 0x42;
static const uint8_t PMS_START_2 = 0x4D;
// The frame's own length field says how long it is: 28 on the PMS5003/7003/A003 (32-byte
// frame), 20 on the older PMS3003 (24 bytes). Both carry PM1.0/2.5/10 CF=1 in bytes 4-9 and
// end in a checksum of everything before it, so both are accepted and the model does not
// have to be known. The header and length are the first four bytes.
static const uint8_t PMS_HEADER_BYTES = 4;
static const uint8_t PMS_FRAME_BYTES = 32;          // the largest frame accepted
static const uint16_t PMS_MIN_BODY_LENGTH = 20;
static const uint16_t PMS_MAX_BODY_LENGTH = PMS_FRAME_BYTES - PMS_HEADER_BYTES;
static const uint8_t PMS_CHECKSUM_BYTES = 2;
static const uint8_t PMS_CF1_AT = 4;
static const uint8_t PMS_CHANNELS = 3;              // PM1.0, PM2.5, PM10
// The waits below all keep reading the PMS, but a burst of work still has to fit in the
// UART's buffer; 256 bytes is about a quarter second at 9600 baud, so give it more.
static const size_t PMS_RX_BUFFER_BYTES = 1024;

// --- tablet charger --------------------------------------------------------------------
// Home Assistant queues {"charger":"on"} or {"charger":"off"} on the bus, addressed to this
// node as its own gateway, and the node fetches it once a cycle. Absolute commands,
// re-sent every few minutes.
static const uint8_t CHARGER_PIN = 5;
// If "off" is not refreshed for this long, release the pin and let the charger run. The
// service re-sends every 5 min; missing six in a row means it, the bus or the gateway is
// down, and a tablet charged to 100% is better than one that has gone flat.
static const uint32_t CHARGER_FAILSAFE_MS = 30UL * 60UL * 1000UL;
static const uint8_t COMMAND_BYTES = 64;

// --- DS18B20 ---------------------------------------------------------------------------
static const uint8_t ONE_WIRE_PIN = 4;
static const uint8_t SENSOR_RESOLUTION_BITS = 12;
// 750 ms at 12 bits, with margin. The node never waits on it: the conversion starts when a
// frame goes out and is read back on a later pass of loop(), so the PMS keeps being read.
static const uint32_t CONVERSION_MS = 800;
// How often the bus is searched again, so a sensor plugged in later is picked up.
static const uint32_t BUS_RESCAN_MS = 60000UL;
// Frame budget: each sensor costs ~45 bytes of a 250-byte frame, and the PM fields ~70.
static const uint8_t MAX_SENSORS = 4;
static const uint8_t SHORT_ID_BYTES = 3;
static const uint8_t FULL_ID_CHARS = CALIBRATION_ROM_BYTES * 2 + 1;
static const float SENSOR_MIN_VALID_C = -55.0f;
static const float SENSOR_MAX_VALID_C = 125.0f;
// The DS18B20 power-on value, which is also a genuine temperature. See rejectSentinels().
static const float SENSOR_POWER_ON_VALUE_C = 85.0f;
static const float SENTINEL_DISAGREEMENT_C = 5.0f;
static const size_t SENSOR_JSON_BYTES = 200;

// --- AHT10 -----------------------------------------------------------------------------
static const uint8_t AHT_SDA_PIN = 12;
static const uint8_t AHT_SCL_PIN = 14;
// Distinct from the temperature node's "AHT": the service merges sensors by id across
// nodes, so a shared id would average two rooms into one line.
static const char AHT_ID[] = "AHT10";
static const float AHT_MIN_VALID_C = -40.0f;
static const float AHT_MAX_VALID_C = 85.0f;
static const float AHT_MIN_VALID_PERCENT = 0.0f;
static const float AHT_MAX_VALID_PERCENT = 100.0f;

// --- calibration -----------------------------------------------------------------------
// Carried over from home-manager's application.yml (dust-sensor.sensorProperties): scale 1,
// offset -6 ug/m3 on all three channels. The raw values go out too, so a better
// calibration can be applied later without losing history.
static const float PM_SCALE = 1.0f;
static const float PM_OFFSET_UG = -6.0f;

// --- state -----------------------------------------------------------------------------
static uint8_t pmsFrame[PMS_FRAME_BYTES];
static uint8_t pmsFill = 0;
static uint32_t pmSum[PMS_CHANNELS] = {0, 0, 0};
static uint16_t pmFramesInCycle = 0;
// Counters that go into every frame, so a sensor that has stopped talking, or a noisy
// line, is visible from the web page rather than only as missing data.
static uint32_t pmsFramesTotal = 0;
static uint32_t pmsChecksumErrors = 0;

static uint32_t sequence = 0;
static char framePayload[FRAME_BYTES];
static uint8_t frameLength = 0;
static uint16_t framePm[PMS_CHANNELS];
static uint16_t frameFramesAveraged = 0;

enum TxState { TX_IDLE, TX_WAIT_ACK, TX_BACKOFF };
static TxState txState = TX_IDLE;
static uint8_t attempt = FIRST_ATTEMPT;
static uint32_t backoffMs = RETRY_BACKOFF_FIRST_MS;
static unsigned long readingStartedAt = 0;
static unsigned long sentAt = 0;
static unsigned long backoffUntil = 0;
static unsigned long cycleStartedAt = 0;

// The DS18B20 bus. Slots are filled by searching it, not from a list.
OneWire oneWire(ONE_WIRE_PIN);
DallasTemperature sensors(&oneWire);
struct SensorSlot {
  uint8_t rom[CALIBRATION_ROM_BYTES];
  const SensorCalibration *calibration;   // NULL when the ROM is not in the table
  char id[FULL_ID_CHARS];
  float raw;
  float corrected;
  bool valid;
  bool everRead;                          // a previous good reading exists
  float previousRaw;
};
static SensorSlot slots[MAX_SENSORS];
static uint8_t sensorCount = 0;
static bool converting = false;
static unsigned long conversionStartedAt = 0;
static unsigned long lastScanAt = 0;
static bool scanned = false;
// This cycle's temperatures, frozen when the cycle closes, so every retransmission of the
// reading carries the same numbers even if a newer conversion finishes during a backoff.
static char frameSensors[SENSOR_JSON_BYTES] = "";
static uint32_t invalidReadings = 0;

static bool ahtPresent = false;
static bool ahtMeasuring = false;
static unsigned long ahtStartedAt = 0;
static Aht10Reading ahtReading = {0.0f, 0.0f};
static bool ahtValid = false;
static uint32_t ahtFailures = 0;

// The charger pin: true while it is driven HIGH (charger cut off).
static bool chargerCut = false;
static unsigned long chargerCommandAt = 0;
// A received command, handed from pollCommands() to the charger logic in loop().
static volatile bool commandPending = false;
static char commandText[COMMAND_BYTES];
static uint32_t commandsAccepted = 0;

// The outcome of the last POST, read by the retry state machine in loop().
static volatile bool ackArrived = false;
static volatile bool ackSuccess = false;

static uint32_t delivered = 0;
static uint32_t failedFrames = 0;

// One HTTP request against the bus. The WiFiClient lives here, not in a global, so a
// connection that went wrong is never reused.
String busUrl(const char *path) {
  return String(BUS_URL) + path;
}

bool postFrame() {
  if (WiFi.status() != WL_CONNECTED) {
    return false;
  }
  WiFiClient client;
  HTTPClient http;
  http.setTimeout(HTTP_TIMEOUT_MS);
  // rssi rides along: unlike an ESP-NOW frame, this link can report its own signal.
  String url = busUrl("/packets?src=") + WiFi.macAddress() + "&rssi=" + WiFi.RSSI();
  if (!http.begin(client, url)) {
    return false;
  }
  http.addHeader("Content-Type", "application/json");
  int status = http.POST((uint8_t *) framePayload, frameLength);
  http.end();
  return status == HTTP_STATUS_OK;
}

// Tells the bus the command arrived, so its attempt log reads the same as for a gateway.
void reportCommand(const String &commandId) {
  WiFiClient client;
  HTTPClient http;
  http.setTimeout(HTTP_TIMEOUT_MS);
  if (http.begin(client, busUrl("/commands/") + commandId + "/status?result=ok&gw="
                         + WiFi.macAddress())) {
    http.POST((uint8_t *) nullptr, 0);
    http.end();
  }
}

// Fetches at most one command for this node per call. The first call starts from the
// beginning of the log: only this node's commands match, and the bus has already dropped
// any past their two-minute ttl, so a reboot replays the latest charger state instead of
// waiting up to five minutes for the next refresh.
void pollCommands() {
  static bool haveCursor = false;
  static String cursor;
  if (WiFi.status() != WL_CONNECTED || commandPending) {
    return;
  }
  WiFiClient client;
  HTTPClient http;
  http.setTimeout(HTTP_TIMEOUT_MS);
  String mac = WiFi.macAddress();
  String url = busUrl("/commands/next?gw=") + mac + "&dst=" + mac + "&since="
             + (haveCursor ? cursor : String("0"));
  if (!http.begin(client, url)) {
    return;
  }
  const char *wanted[] = {COMMAND_ID_HEADER, COMMAND_LAST_ID_HEADER};
  http.collectHeaders(wanted, sizeof(wanted) / sizeof(wanted[0]));
  if (http.GET() != HTTP_STATUS_OK) {
    http.end();
    return;
  }
  String body = http.getString();
  String commandId = http.header(COMMAND_ID_HEADER);
  String lastId = http.header(COMMAND_LAST_ID_HEADER);
  http.end();
  // `since` is exclusive. After a command, carry on from it; after an empty answer, from
  // the end of the log -- nothing before that is addressed to this node.
  if (commandId.length() > 0) {
    cursor = commandId;
    haveCursor = true;
  } else if (lastId.length() > 0) {
    cursor = lastId;
    haveCursor = true;
  }
  if (commandId.length() == 0 || body.length() == 0) {
    return;
  }
  size_t copied = body.length() < COMMAND_BYTES - 1 ? body.length() : COMMAND_BYTES - 1;
  memcpy(commandText, body.c_str(), copied);
  commandText[copied] = '\0';
  commandPending = true;
  reportCommand(commandId);
}

void releaseCharger() {
  pinMode(CHARGER_PIN, INPUT);          // floating: the external pull keeps the charger on
  chargerCut = false;
}

void cutCharger() {
  // Latch HIGH first, then enable the driver: the pin goes from floating straight to HIGH
  // and is never driven LOW, not even for the instant between the two calls.
  digitalWrite(CHARGER_PIN, HIGH);
  pinMode(CHARGER_PIN, OUTPUT);
  chargerCut = true;
}

// Acts on a command handed over by pollCommands(), and applies the failsafe.
void serviceCharger(unsigned long now) {
  if (commandPending) {
    const char *key = strstr(commandText, "\"charger\"");
    if (key != NULL) {
      // "off" is checked first: it is the only one of the two that contains no "on".
      if (strstr(key, "\"off\"") != NULL) {
        cutCharger();
        chargerCommandAt = now;
        commandsAccepted++;
      } else if (strstr(key, "\"on\"") != NULL) {
        releaseCharger();
        chargerCommandAt = now;
        commandsAccepted++;
      }
    }
    commandPending = false;
  }
  if (chargerCut && now - chargerCommandAt >= CHARGER_FAILSAFE_MS) {
    releaseCharger();
    Serial.printf("charger: no command for %lu min, released\n",
                  (unsigned long) (CHARGER_FAILSAFE_MS / 60000UL));
  }
}

uint16_t word16(const uint8_t *at) {
  return (uint16_t) ((at[0] << 8) | at[1]);
}

void acceptPmsFrame(uint8_t frameBytes);

// Reads whatever the PMS has sent, completing frames as they arrive. Called every loop and
// from inside every wait, so the UART never overflows while a retry is pending.
void pollPms() {
  while (Serial.available() > 0) {
    uint8_t byte = (uint8_t) Serial.read();
    // Resync on the two-byte header: anything before it is the tail of a frame we joined
    // part-way through, or line noise.
    if (pmsFill == 0 && byte != PMS_START_1) {
      continue;
    }
    if (pmsFill == 1 && byte != PMS_START_2) {
      pmsFill = (byte == PMS_START_1) ? 1 : 0;
      continue;
    }
    pmsFrame[pmsFill++] = byte;
    if (pmsFill < PMS_HEADER_BYTES) {
      continue;
    }
    const uint16_t length = word16(&pmsFrame[2]);
    if (length < PMS_MIN_BODY_LENGTH || length > PMS_MAX_BODY_LENGTH) {
      // Not a length any PMS sends: a false header inside the data. Drop it and resync.
      pmsChecksumErrors++;
      pmsFill = 0;
      continue;
    }
    if (pmsFill < PMS_HEADER_BYTES + length) {
      continue;
    }
    pmsFill = 0;
    acceptPmsFrame(PMS_HEADER_BYTES + length);
  }
}


void acceptPmsFrame(uint8_t frameBytes) {
  const uint8_t checksumAt = frameBytes - PMS_CHECKSUM_BYTES;
  uint16_t sum = 0;
  for (uint8_t index = 0; index < checksumAt; index++) {
    sum += pmsFrame[index];
  }
  if (sum != word16(&pmsFrame[checksumAt])) {
    pmsChecksumErrors++;
    return;
  }
  for (uint8_t channel = 0; channel < PMS_CHANNELS; channel++) {
    pmSum[channel] += word16(&pmsFrame[PMS_CF1_AT + channel * 2]);
  }
  pmFramesInCycle++;
  pmsFramesTotal++;
}

uint16_t calibrated(uint16_t raw) {
  float value = raw * PM_SCALE + PM_OFFSET_UG;
  // A negative concentration is the offset overshooting clean air, not a measurement.
  return value < 0 ? 0 : (uint16_t) (value + 0.5f);
}

// Hex id from a ROM. Short ids take the LAST bytes, which is where these sensors differ,
// and match the ids the temperature node sends, so the page and recorder treat both alike.
void romText(const uint8_t *rom, char *out, uint8_t bytes) {
  for (uint8_t index = 0; index < bytes; index++) {
    uint8_t source = (bytes == CALIBRATION_ROM_BYTES)
                     ? rom[index] : rom[CALIBRATION_ROM_BYTES - bytes + index];
    sprintf(out + index * 2, "%02X", source);
  }
}

// Searches the bus and rebuilds the slot list. A sensor already known keeps its history
// (for the 85.00 check), so a rescan that finds the same sensors changes nothing.
void scanBus(unsigned long now) {
  SensorSlot previous[MAX_SENSORS];
  uint8_t previousCount = sensorCount;
  memcpy(previous, slots, sizeof(slots));

  sensors.begin();
  sensors.setWaitForConversion(false);    // conversions are polled for, never waited on
  uint8_t found = 0;
  uint8_t rom[CALIBRATION_ROM_BYTES];
  uint8_t devices = sensors.getDeviceCount();
  for (uint8_t index = 0; index < devices && found < MAX_SENSORS; index++) {
    if (!sensors.getAddress(rom, index)) {
      continue;
    }
    SensorSlot &slot = slots[found];
    memcpy(slot.rom, rom, CALIBRATION_ROM_BYTES);
    slot.calibration = calibrationForRom(rom);
    romText(rom, slot.id, SHORT_ID_BYTES);
    slot.valid = false;
    slot.everRead = false;
    for (uint8_t old = 0; old < previousCount; old++) {
      if (memcmp(previous[old].rom, rom, CALIBRATION_ROM_BYTES) == 0) {
        slot.everRead = previous[old].everRead;
        slot.previousRaw = previous[old].previousRaw;
      }
    }
    sensors.setResolution(rom, SENSOR_RESOLUTION_BITS);
    found++;
  }
  bool changed = found != previousCount;
  for (uint8_t index = 0; !changed && index < found; index++) {
    changed = memcmp(slots[index].rom, previous[index].rom, CALIBRATION_ROM_BYTES) != 0;
  }
  sensorCount = found;
  lastScanAt = now;
  if (changed || !scanned) {
    // The one place the full ROM is shown -- this is how a new sensor's address is learned.
    Serial.printf("DS18B20 bus: %u sensor(s) on GPIO%u\n", sensorCount, ONE_WIRE_PIN);
    for (uint8_t index = 0; index < sensorCount; index++) {
      char full[FULL_ID_CHARS];
      romText(slots[index].rom, full, CALIBRATION_ROM_BYTES);
      Serial.printf("  %s  id=%s  %s\n", full, slots[index].id,
                    slots[index].calibration ? "calibrated" : "NOT in CALIBRATION.md, raw");
    }
  }
  scanned = true;
}

// 85.00 is the DS18B20's power-on value and also a real temperature. CALIBRATION.md's rule
// compares against the other sensors in the frame: reject it only if they disagree by
// more than 5 C, and with no other sensor treat it as real. That rule is applied as
// written. This node usually has a single sensor, where it can never fire, so a second
// check uses the sensor's own history instead: an 85.00 that jumps more than 5 C from its
// previous good reading, or arrives with none, is the power-on value, not the weather.
void rejectSentinels() {
  for (uint8_t index = 0; index < sensorCount; index++) {
    SensorSlot &slot = slots[index];
    if (!slot.valid || slot.raw != SENSOR_POWER_ON_VALUE_C) {
      continue;
    }
    float peerSum = 0;
    uint8_t peers = 0;
    for (uint8_t other = 0; other < sensorCount; other++) {
      if (other != index && slots[other].valid
          && slots[other].raw != SENSOR_POWER_ON_VALUE_C) {
        peerSum += slots[other].raw;
        peers++;
      }
    }
    bool peersDisagree = peers > 0
        && fabsf(peerSum / peers - SENSOR_POWER_ON_VALUE_C) > SENTINEL_DISAGREEMENT_C;
    bool historyDisagrees = !slot.everRead
        || fabsf(slot.previousRaw - SENSOR_POWER_ON_VALUE_C) > SENTINEL_DISAGREEMENT_C;
    if (peersDisagree || historyDisagrees) {
      slot.valid = false;
      invalidReadings++;
    }
  }
}

// Reads a finished conversion into the slots.
void readConversion() {
  for (uint8_t index = 0; index < sensorCount; index++) {
    SensorSlot &slot = slots[index];
    float celsius = sensors.getTempC(slot.rom);
    // -127 is a disconnected sensor or a failed CRC: never a temperature.
    slot.valid = !(celsius == DEVICE_DISCONNECTED_C
                   || celsius <= SENSOR_MIN_VALID_C || celsius >= SENSOR_MAX_VALID_C);
    if (!slot.valid) {
      invalidReadings++;
      continue;
    }
    slot.raw = celsius;
    slot.corrected = slot.calibration
        ? (float) calibratedCelsius(*slot.calibration, (double) celsius) : celsius;
  }
  rejectSentinels();
  for (uint8_t index = 0; index < sensorCount; index++) {
    if (slots[index].valid) {
      slots[index].everRead = true;
      slots[index].previousRaw = slots[index].raw;
    }
  }
}

// Starts an AHT10 measurement alongside the DS18B20 conversion. A sensor absent at boot is
// looked for again every cycle, so plugging one in needs no reset.
void startAht(unsigned long now) {
  if (!ahtPresent) {
    ahtPresent = aht10Begin(AHT_SDA_PIN, AHT_SCL_PIN);
  }
  ahtMeasuring = ahtPresent && aht10Start();
  ahtStartedAt = now;
  if (!ahtMeasuring) {
    ahtValid = false;
    ahtPresent = false;
    ahtFailures++;
  }
}

void serviceAht(unsigned long now) {
  if (!ahtMeasuring || now - ahtStartedAt < AHT10_MEASURE_MS) {
    return;
  }
  ahtMeasuring = false;
  ahtValid = aht10Read(&ahtReading)
             && ahtReading.celsius > AHT_MIN_VALID_C && ahtReading.celsius < AHT_MAX_VALID_C
             && ahtReading.humidityPercent >= AHT_MIN_VALID_PERCENT
             && ahtReading.humidityPercent <= AHT_MAX_VALID_PERCENT;
  if (!ahtValid) {
    ahtFailures++;
  }
}

// Starts a conversion; rescans first when due. Called when a cycle closes.
void startConversion(unsigned long now) {
  startAht(now);
  if (!scanned || now - lastScanAt >= BUS_RESCAN_MS) {
    scanBus(now);
  }
  if (sensorCount == 0) {
    return;
  }
  sensors.requestTemperatures();
  conversionStartedAt = now;
  converting = true;
}

void serviceTemperature(unsigned long now) {
  if (converting && now - conversionStartedAt >= CONVERSION_MS) {
    converting = false;
    readConversion();
  }
}

// The "s" list for this cycle's frame, in the temperature node's format, so the recorder
// and the page need nothing new to read it. Built once when the cycle closes.
void snapshotSensors() {
  int written = 0;
  frameSensors[0] = '\0';
  bool first = true;
  for (uint8_t index = 0; index < sensorCount; index++) {
    const SensorSlot &slot = slots[index];
    if (!slot.valid) {
      continue;
    }
    char entry[96];
    int length = snprintf(entry, sizeof(entry), "%s{\"id\":\"%s\",\"t\":%.2f,\"raw\":%.2f",
                          first ? "" : ",", slot.id, slot.corrected, slot.raw);
    if (!slot.calibration) {
      length += snprintf(entry + length, sizeof(entry) - length, ",\"cal\":0");
    } else {
      CalibrationQuality quality = calibrationQuality(slot.corrected);
      if (quality != CALIBRATION_QUALITY_VALID) {
        length += snprintf(entry + length, sizeof(entry) - length, ",\"q\":\"%s\"",
                           calibrationQualityName(quality));
      }
    }
    length += snprintf(entry + length, sizeof(entry) - length, "}");
    if (written + length + 1 >= (int) SENSOR_JSON_BYTES) {
      break;                                // keep the frame under the ESP-NOW limit
    }
    memcpy(frameSensors + written, entry, length + 1);
    written += length;
    first = false;
  }
  if (ahtValid) {
    char entry[64];
    int length = snprintf(entry, sizeof(entry), "%s{\"id\":\"%s\",\"t\":%.2f,\"h\":%.1f}",
                          first ? "" : ",", AHT_ID, ahtReading.celsius,
                          ahtReading.humidityPercent);
    if (written + length + 1 < (int) SENSOR_JSON_BYTES) {
      memcpy(frameSensors + written, entry, length + 1);
    }
  }
}

// Takes this cycle's average and starts the next cycle's accumulation. The average is kept
// for every retransmission of this reading, so retries repeat the same numbers.
void closeCycle() {
  frameFramesAveraged = pmFramesInCycle;
  for (uint8_t channel = 0; channel < PMS_CHANNELS; channel++) {
    framePm[channel] = pmFramesInCycle
        ? (uint16_t) ((pmSum[channel] + pmFramesInCycle / 2) / pmFramesInCycle) : 0;
    pmSum[channel] = 0;
  }
  pmFramesInCycle = 0;
}

void buildFrame() {
  int written = snprintf(framePayload, FRAME_BYTES, "{\"seq\":%lu,\"a\":%u,",
                         (unsigned long) sequence, attempt);
  if (frameFramesAveraged > 0) {
    // "pm" is calibrated, "pmr" raw, both [PM1.0, PM2.5, PM10] in ug/m3; "n" is how many
    // PMS frames the average is over.
    written += snprintf(framePayload + written, FRAME_BYTES - written,
                        "\"pm\":[%u,%u,%u],\"pmr\":[%u,%u,%u],\"n\":%u,",
                        calibrated(framePm[0]), calibrated(framePm[1]),
                        calibrated(framePm[2]), framePm[0], framePm[1], framePm[2],
                        frameFramesAveraged);
  }
  // "chg": 1 while the charger pin is driven HIGH (cut off), 0 while floating; "cc" is how
  // many charger commands have been accepted since boot.
  written += snprintf(framePayload + written, FRAME_BYTES - written,
                      "\"chg\":%u,\"cc\":%lu,", chargerCut ? 1 : 0,
                      (unsigned long) commandsAccepted);
  written += snprintf(framePayload + written, FRAME_BYTES - written,
                      "\"pf\":%lu,\"pe\":%lu,\"r\":%lu,\"s\":[%s]}",
                      (unsigned long) pmsFramesTotal, (unsigned long) pmsChecksumErrors,
                      (unsigned long) ESP.getResetInfoPtr()->reason, frameSensors);
  frameLength = (uint8_t) written;
}

void sendAttempt() {
  // Rebuilt every attempt, because the attempt number is part of what goes on air.
  buildFrame();
  sentAt = millis();
  // Synchronous: the HTTP status is the acknowledgement, so it has arrived by the time the
  // request returns, and the retry state machine below runs unchanged.
  ackSuccess = postFrame();
  ackArrived = true;
  txState = TX_WAIT_ACK;
}

void finishReading(bool ok) {
  if (ok) {
    delivered++;
  } else {
    failedFrames++;
  }
  Serial.printf("seq=%lu %s after %u attempt(s), pms frames=%lu errors=%lu, ch=%u, "
                "charger %s, ds18b20=%u, aht10 %s %.2fC %.1f%% failures=%lu\n",
                (unsigned long) sequence, ok ? "delivered" : "FAILED", attempt,
                (unsigned long) pmsFramesTotal, (unsigned long) pmsChecksumErrors,
                wifi_get_channel(), chargerCut ? "CUT" : "on", sensorCount,
                ahtValid ? "ok" : (ahtPresent ? "BAD" : "absent"), ahtReading.celsius,
                ahtReading.humidityPercent, (unsigned long) ahtFailures);
  sequence++;                  // resolved either way; a lost reading leaves a real gap
  txState = TX_IDLE;
}

// One step of the transmit state machine. Non-blocking, unlike the temperature node's,
// because the PMS keeps streaming and has to be read throughout.
void serviceTransmit(unsigned long now) {
  if (txState == TX_WAIT_ACK) {
    if (!ackArrived) {
      if (now - sentAt >= ACK_TIMEOUT_MS) {
        // No callback at all. Do not resend while one may still be in flight.
        finishReading(false);
      }
      return;
    }
    if (ackSuccess) {
      finishReading(true);
      return;
    }
    // Only retry if the next attempt fits in the budget, backoff and ACK window included.
    if (attempt > MAX_RETRANSMISSIONS
        || now - readingStartedAt + backoffMs + ACK_TIMEOUT_MS > RETRY_AIRTIME_BUDGET_MS) {
      finishReading(false);
      return;
    }
    backoffUntil = now + backoffMs;
    backoffMs = (backoffMs * 2 > RETRY_BACKOFF_MAX_MS) ? RETRY_BACKOFF_MAX_MS : backoffMs * 2;
    txState = TX_BACKOFF;
    return;
  }
  if (txState == TX_BACKOFF && (long) (now - backoffUntil) >= 0) {
    attempt++;
    sendAttempt();
  }
}

void startWifi() {
  // Nothing about the radio goes to flash. The ESP8266 core saves WiFi settings to flash
  // on every mode/config call by default, and a flash write interrupted by a brownout is
  // how the C3 node ended up in a state only a reflash could clear.
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  // The SDK re-associates by itself after the router restarts or the link drops.
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  WiFi.waitForConnectResult(WIFI_CONNECT_WAIT_MS);
}

void setup() {
  releaseCharger();                     // floating from the first instant: charger on
  // UART0 is shared: the PMS talks on RX, and TX carries a one-line console at the same
  // 9600 baud. That is safe only because PMS RX is left unconnected (see WIRING) -- the
  // sensor never hears it. Without it a node that is silent on the radio is undebuggable.
  Serial.setRxBufferSize(PMS_RX_BUFFER_BYTES);
  Serial.begin(PMS_BAUD);
  startWifi();
  Serial.printf("\ndust node %s, WiFi %s, %s, channel %u\n", WiFi.macAddress().c_str(),
                WiFi.status() == WL_CONNECTED ? "connected" : "NOT connected",
                WiFi.localIP().toString().c_str(), wifi_get_channel());
  cycleStartedAt = millis();
  // Search the bus and start the first conversion now, so the first frame already has
  // temperatures rather than waiting a cycle for them.
  startConversion(cycleStartedAt);
}

void loop() {
  pollPms();
  unsigned long now = millis();
  serviceCharger(now);
  serviceTemperature(now);
  serviceAht(now);

  if (txState == TX_IDLE && now - cycleStartedAt >= CYCLE_MS) {
    cycleStartedAt += CYCLE_MS;
    closeCycle();
    snapshotSensors();
    attempt = FIRST_ATTEMPT;
    backoffMs = RETRY_BACKOFF_FIRST_MS;
    readingStartedAt = now;
    sendAttempt();
    pollCommands();
    // Timed from millis(), not `now`: the two HTTP requests above block for hundreds of
    // milliseconds, and a measurement stamped with the earlier time was read back before it
    // finished -- the AHT10 answered busy and was dropped from five frames in six.
    startConversion(millis());
    return;
  }
  serviceTransmit(now);
}
