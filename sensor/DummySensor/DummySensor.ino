// Dummy ESP-NOW sensor for sanity-checking the packet bus end to end.
//
//   this ESP32-C3 --ESP-NOW--> ESP8266 watchdog --HTTP--> espnow-service --> /home-assistant
//
// It sends nothing real: a sequence number and a slow synthetic temperature, ten times a
// second. The sequence number is the point -- espnow-service derives delivery ratio from
// the gaps in it, which is what the web page shows as signal strength. An ESP8266 gateway
// cannot report RSSI, so this is the substitute for it.
//
// Board: ESP32-C3 (native USB). Flash with
//   arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc .
// CDCOnBoot=cdc matters: without it Serial goes to the UART0 pins, not the USB cable,
// and the board looks mute.

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>

// The access point is pinned to channel 1 and ESP-NOW cannot cross channels, so every
// peer hardcodes this. A mismatch makes every packet vanish with no error anywhere.
static const uint8_t ESPNOW_CHANNEL = 1;

// The watchdog's STA MAC. It relays whatever it receives to espnow-service.
static uint8_t gatewayMac[] = {0x68, 0xC6, 0x3A, 0xD1, 0x91, 0x18};

// Lowered TX power, and this is not optional on this module. At the default 20 dBm it
// cannot hold up on USB power -- ~/Arduino/esp32-c3 records association requests expiring
// (reason=4), and an ESP-NOW duty cycle of ten packets a second is a much heavier RF load
// than that. Left at full power this sketch boot-loops on TG1WDT_SYS_RST (watchdog reset)
// before a single byte of serial escapes. The access point is metres away, so the lower
// power costs nothing.
static const wifi_power_t WIFI_TX_POWER = WIFI_POWER_8_5dBm;

// The board's blue LED, from the same reference. Active low: LOW is lit.
static const uint8_t LED_PIN = 8;
static const bool LED_ACTIVE_LOW = true;
// Toggled once per this many packets, so at 10 packets/s the eye sees a 1 Hz blink
// rather than a blur.
static const uint32_t LED_TOGGLE_EVERY_PACKETS = 5;

static const uint32_t PACKETS_PER_SECOND = 10;
static const uint32_t SEND_INTERVAL_MS = 1000 / PACKETS_PER_SECOND;
static const uint32_t REPORT_INTERVAL_MS = 5000;

// Retransmissions after the first attempt, so up to 11 transmissions of one reading.
// ESP-NOW already retries at the MAC layer; this is the layer above that, for when the
// whole exchange fails and the send callback reports no acknowledgement.
//
// MEASURED: this ceiling is not reachable at 10 readings/s. A failed unicast costs about
// 23 ms before the callback reports it, so only ~4 retries fit inside SEND_INTERVAL_MS
// before the next reading supersedes this one -- against an unreachable peer the counters
// settle at ~4.3 retx per reading and `failed` stays 0, because the time budget binds long
// before the count does. The ceiling only starts to matter below ~4 readings/s. It is left
// at 10 deliberately: it costs nothing, and it is the right cap if the rate ever drops.
static const uint8_t MAX_RETRANSMISSIONS = 10;
// Retries go out as fast as the callbacks come back, with no backoff: the entire retry
// budget has to fit inside one SEND_INTERVAL_MS or it would delay the next reading, and
// an ESP-NOW exchange settles in single-digit milliseconds.
//
// ESCAPE HATCH ONLY, and deliberately far longer than any real callback latency. It used
// to be 30 ms, sized against an unreachable peer which fails fast -- but a weak *present*
// link makes the MAC layer retry harder before reporting, so the callback takes longer,
// the timeout fired early, and the code called esp_now_send() again with a send still in
// flight. That overlapped transmissions, misattributed the callbacks to the wrong attempt,
// and burned the retry budget on sends that never went out. A timeout now abandons the
// reading; it never retransmits. Retransmission happens only on a real failure callback.
static const uint32_t ACK_TIMEOUT_MS = 500;

// Retries stop once this much of the interval has gone, even with attempts left. Without
// it the sender transmits continuously on a bad link -- every retry triggers a fresh
// MAC-layer burst, and that airtime competes with the gateway's own WiFi on this same
// channel, which is how retrying made delivery worse rather than better. Stopping early
// leaves the channel quiet and gets the next, fresher measurement out sooner.
static const uint32_t RETRY_BUDGET_MS = (SEND_INTERVAL_MS * 6) / 10;

// A superseded reading consumes its sequence number. On a weak link EVERY reading is
// superseded, so not consuming one froze the number entirely: the few readings that did
// get through all carried the same seq, the service read them as duplicates rather than
// progress, and the ratio showed 100% while almost nothing arrived. Set this false to go
// back to treating a dropped measurement as invisible.
static const bool SUPERSEDED_READING_CONSUMES_SEQUENCE = true;

// A slow synthetic wave, so the web page shows a value that visibly moves.
static const float DUMMY_BASE_CELSIUS = 21.0f;
static const float DUMMY_SWING_CELSIUS = 4.0f;
static const float DUMMY_PERIOD_PACKETS = 300.0f;   // ~30 s at 10 packets/s

// Native USB CDC needs this long before the host has the port open; 400 ms was not enough
// and the opening lines were lost.
static const uint32_t USB_SETTLE_MS = 2000;
static const int SERIAL_BAUD = 115200;

// Counted from the radio's own send callback. ESP-NOW acknowledges at the MAC layer, so
// these are real delivery figures for the first hop -- worth having independently of what
// the service works out from sequence gaps.
// SEQUENCE NUMBER POLICY. The number identifies a *measurement*, not a transmission:
//
//   - every retransmission of a reading carries the same seq, so the service does not
//     count retries as extra packets and the delivery ratio stays honest;
//   - a reading dropped because a fresher one came due does NOT consume a number. Stale
//     measurements are worthless, so discarding one is a deliberate choice rather than a
//     lost packet, and it must not show up as link loss;
//   - a reading that exhausts all its retries DOES consume one. That measurement really
//     never arrived, and leaving no gap would let the ratio read 100% while readings
//     quietly vanish.
//
// So the number advances on delivery or on definitive failure, never on a drop.
static uint32_t sequence = 0;

static uint32_t delivered = 0;        // readings acknowledged, first try or later
static uint32_t retransmissions = 0;  // extra transmissions spent getting them through
static uint32_t failedReadings = 0;   // gave up after MAX_RETRANSMISSIONS
static uint32_t droppedReadings = 0;  // superseded by a fresher measurement

// Written by the send callback, which runs in the WiFi task -- hence volatile.
static volatile bool ackArrived = false;
static volatile bool ackWasSuccess = false;

// The reading currently in flight. Kept so a retransmission resends exactly the same
// bytes, same seq and all, rather than re-measuring.
static bool awaitingAck = false;
static char currentPayload[64];
static uint8_t currentLength = 0;
static uint8_t attemptsLeft = 0;
static unsigned long attemptSentAt = 0;
static unsigned long readingStartedAt = 0;

static unsigned long lastSend = 0;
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

// Puts the buffered reading on the air and arms the acknowledgement wait.
void transmitCurrent() {
  ackArrived = false;
  attemptSentAt = millis();
  esp_now_send(gatewayMac, (const uint8_t *) currentPayload, currentLength);
}

void setup() {
  // Lit immediately, before anything that could hang: the LED alone says the app booted.
  pinMode(LED_PIN, OUTPUT);
  setLed(true);

  Serial.begin(SERIAL_BAUD);
  delay(USB_SETTLE_MS);
  Serial.println();
  Serial.println("=== dummy ESP-NOW sensor ===");
  Serial.printf("reset reason=%d\n", (int) esp_reset_reason());
  Serial.flush();

  WiFi.mode(WIFI_STA);
  // ESP-NOW only: never associate. An association would drag the radio onto the access
  // point's channel, which is the one thing that must not change here.
  WiFi.disconnect();
  // Modem sleep would park the radio between packets and cost transmissions.
  WiFi.setSleep(false);
  // Before any transmitting: see WIFI_TX_POWER above.
  WiFi.setTxPower(WIFI_TX_POWER);
  Serial.printf("tx power set to %d (enum)\n", (int) WiFi.getTxPower());
  Serial.flush();

  esp_err_t channelSet = esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  Serial.printf("channel %u: %s\n", ESPNOW_CHANNEL, esp_err_to_name(channelSet));
  Serial.printf("my MAC (arrives as src): %s\n", WiFi.macAddress().c_str());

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
                gatewayMac[3], gatewayMac[4], gatewayMac[5],
                esp_err_to_name(peerAdded));
  uint8_t primary = 0;
  wifi_second_chan_t second;
  esp_wifi_get_channel(&primary, &second);
  Serial.printf("radio is on channel %u (peers must match)\n", primary);
  Serial.printf("sending %u packets/s\n", PACKETS_PER_SECOND);
  Serial.flush();
}

float dummyCelsius(uint32_t packetNumber) {
  float phase = 2.0f * (float) M_PI * (float) packetNumber / DUMMY_PERIOD_PACKETS;
  return DUMMY_BASE_CELSIUS + DUMMY_SWING_CELSIUS * sinf(phase);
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
    sequence++;               // this measurement made it; the next one is a new number
    awaitingAck = false;
    return;
  }

  bool budgetSpent = (now - readingStartedAt) >= RETRY_BUDGET_MS;
  if (attemptsLeft > 0 && !budgetSpent) {
    attemptsLeft--;
    retransmissions++;
    transmitCurrent();        // same bytes, same seq -- it is the same measurement
    return;
  }

  // Out of retries, or out of time. Consume the number so the gap is visible as real loss.
  failedReadings++;
  sequence++;
  awaitingAck = false;
}

// Takes a fresh measurement and starts transmitting it, replacing anything still in
// flight. Nothing is queued: a reading that has not got through by the time the next one
// is due is stale, and a stale measurement is worth less than the current one.
void startReading(unsigned long now) {
  if (awaitingAck) {
    droppedReadings++;
    if (SUPERSEDED_READING_CONSUMES_SEQUENCE) {
      // It was transmitted and never acknowledged, so from the receiver's side this
      // measurement is simply missing. Leaving a gap is what keeps the ratio honest.
      sequence++;
    }
  }

  currentLength = (uint8_t) snprintf(currentPayload, sizeof(currentPayload),
                                     "{\"seq\":%lu,\"t\":%.2f}",
                                     (unsigned long) sequence, dummyCelsius(sequence));
  attemptsLeft = MAX_RETRANSMISSIONS;
  awaitingAck = true;
  readingStartedAt = now;
  transmitCurrent();
}

void loop() {
  unsigned long now = millis();

  if (awaitingAck) {
    serviceAcknowledgement(now);
  }

  if (now - lastSend >= SEND_INTERVAL_MS) {
    lastSend = now;
    startReading(now);
    if (sequence % LED_TOGGLE_EVERY_PACKETS == 0) {
      ledLit = !ledLit;
      setLed(ledLit);
    }
  }

  if (now - lastReport >= REPORT_INTERVAL_MS) {
    lastReport = now;
    // retx/reading is the useful number: 0.00 means the link never needed a retry, and
    // it climbing is the early warning before delivery actually starts failing.
    // Superseded readings count toward the denominator -- they consumed transmissions too,
    // and leaving them out reads 0.00 on a dead link while retx climbs into the thousands.
    uint32_t resolved = delivered + failedReadings + droppedReadings;
    Serial.printf("seq=%lu delivered=%lu failed=%lu dropped=%lu retx=%lu "
                  "(%.2f retx/reading) uptime=%lus\n",
                  (unsigned long) sequence, (unsigned long) delivered,
                  (unsigned long) failedReadings, (unsigned long) droppedReadings,
                  (unsigned long) retransmissions,
                  resolved ? (double) retransmissions / resolved : 0.0,
                  now / 1000);
  }
}
