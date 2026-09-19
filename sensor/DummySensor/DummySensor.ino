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
static uint32_t sequence = 0;
static uint32_t acknowledged = 0;
static uint32_t unacknowledged = 0;

static unsigned long lastSend = 0;
static unsigned long lastReport = 0;
static bool ledLit = false;

void setLed(bool lit) {
  digitalWrite(LED_PIN, (lit == LED_ACTIVE_LOW) ? LOW : HIGH);
}

void onSent(const esp_now_send_info_t * info, esp_now_send_status_t status) {
  (void) info;
  if (status == ESP_NOW_SEND_SUCCESS) {
    acknowledged++;
  } else {
    unacknowledged++;
  }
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

void loop() {
  unsigned long now = millis();

  if (now - lastSend >= SEND_INTERVAL_MS) {
    lastSend = now;
    char payload[64];
    // seq is what the service counts gaps in; keep it the first field for readability.
    int length = snprintf(payload, sizeof(payload), "{\"seq\":%lu,\"t\":%.2f}",
                          (unsigned long) sequence, dummyCelsius(sequence));
    esp_now_send(gatewayMac, (const uint8_t *) payload, length);
    sequence++;
    if (sequence % LED_TOGGLE_EVERY_PACKETS == 0) {
      ledLit = !ledLit;
      setLed(ledLit);
    }
  }

  if (now - lastReport >= REPORT_INTERVAL_MS) {
    lastReport = now;
    Serial.printf("sent=%lu acked=%lu noack=%lu uptime=%lus\n",
                  (unsigned long) sequence, (unsigned long) acknowledged,
                  (unsigned long) unacknowledged, now / 1000);
  }
}
