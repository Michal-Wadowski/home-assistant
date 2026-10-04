// Air cleaner controller: an ESP32-C3 Super Mini wired in parallel with the cleaner's own
// control board, taking fan speed and buzzer commands over ESP-NOW.
//
//   page --POST /cleaner--> home-assistant --> espnow-service --> watchdog --ESP-NOW--> here
//   here --ESP-NOW--> watchdog --> espnow-service --> home-assistant --> page
//
// THE LINES. The cleaner's board drives four signals; each was brought out on a wire:
//
//   LOW, MED, HIGH   fan speed. Active HIGH: the line is up while that speed runs.
//   BUZZER           active HIGH. Holding it at GND mutes the buzzer.
//
// The C3 sits on the same wires and can override any of them. That is safe for the buzzer
// (grounding it only silences it) but not for the speeds: two speed lines up at once means
// two relays on, two motor taps on one winding. So the speeds are never driven unless all
// three lines are seen idle, and the instant the cleaner's own board raises a line while
// this node is driving another, this node lets go.
//
// SENSING IS ANALOG. A line tapped at a transistor's base sits at ~0.65 V when active,
// which a digital input reads as LOW -- the safety check would pass with the panel driving.
// Every line is therefore on ADC1 (which keeps working with the radio on) and judged in
// millivolts: active above ACTIVE_MV, idle below CLEAR_MV. A line that idles anywhere in
// between is neither, so nothing is ever driven -- the check fails closed. Every frame
// carries the four voltages, so that is visible from the page.
//
// WIRING -- each line through a 220 ohm series resistor, and GND to the cleaner's GND:
//
//   cleaner LOW    ──220Ω── GPIO0   (ADC1_CH0)
//   cleaner MED    ──220Ω── GPIO1   (ADC1_CH1)
//   cleaner HIGH   ──220Ω── GPIO3   (ADC1_CH3)
//   cleaner BUZZER ──220Ω── GPIO4   (ADC1_CH4)
//   cleaner GND    ──────── GND
//
// A line must never go above 3.3 V. If the cleaner's logic is 5 V, the pins need a level
// shifter, not just the resistor.
//
// FLOATING AT BOOT. These four were picked because the datasheet (table 2-1, 2-2) gives them
// no pull-up, no pull-down and no power-up glitch at reset, and none is a strapping pin. They
// are only ever floating (output and input buffers off -- the ADC reads through the analog
// path) or driven; pulls are never enabled. setup() reads each pad's state BEFORE touching
// it and every frame reports the result ("bp"), so every boot proves nothing drove them on
// the way up. Avoided: GPIO2/8/9 (strapping),
// GPIO6/7/10 (power-up glitches), GPIO18/19 (USB), GPIO20/21 (UART0), GPIO5 (ADC2 only).
//
// WHO WINS. The latest action: a command from the page, or a button on the cleaner. If the
// cleaner's board raises a speed line, this node releases its own and forgets its request,
// so turning the cleaner off from its panel afterwards leaves it off rather than handing it
// back to the page. A command that arrives while the panel is running a speed is refused.
// The request survives a reset in RTC memory (not flash) and is re-applied under the same
// checks; a power cut clears it.
//
// Board: ESP32-C3 Super Mini (native USB).
//   arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc .
//   arduino-cli upload  --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc --port /dev/ttyACM0 .

#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_netif.h>
#include <esp_event.h>
#include <esp_system.h>
#include <esp_attr.h>
#include <driver/gpio.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>

// --- radio -----------------------------------------------------------------------------
// The AP is pinned to channel 1 and ESP-NOW cannot cross channels.
static const uint8_t ESPNOW_CHANNEL = 1;
// The watchdog's STA MAC. Only it may command this node.
static const uint8_t gatewayMac[] = {0x68, 0xC6, 0x3A, 0xD1, 0x91, 0x18};
// 8.5 dBm: the Super Mini's antenna gains nothing from the stock 20 dBm, and the transmit
// burst at full power is what browns out a weak supply. Quarter-dBm units.
static const int8_t TX_POWER_QUARTER_DBM = 34;
static const size_t FRAME_BYTES = 250;
static const size_t COMMAND_BYTES = 128;

// --- reporting -------------------------------------------------------------------------
// A heartbeat every 10 s, like the other nodes, and a frame at once on any change.
static const uint32_t HEARTBEAT_MS = 10000;
static const uint8_t MAX_ATTEMPTS = 4;
static const uint32_t ACK_TIMEOUT_MS = 300;
static const uint32_t RETRY_BACKOFF_FIRST_MS = 100;
static const uint8_t FIRST_ATTEMPT = 1;

// --- lines -----------------------------------------------------------------------------
enum SpeedLine : int8_t { NO_LINE = -1, LINE_LOW = 0, LINE_MED = 1, LINE_HIGH = 2 };
static const uint8_t SPEED_LINES = 3;
static const gpio_num_t SPEED_PINS[SPEED_LINES] = {GPIO_NUM_0, GPIO_NUM_1, GPIO_NUM_3};
static const adc_channel_t SPEED_CHANNELS[SPEED_LINES] = {ADC_CHANNEL_0, ADC_CHANNEL_1,
                                                          ADC_CHANNEL_3};
static const char *SPEED_NAMES[SPEED_LINES] = {"low", "med", "high"};
static const char *OFF_NAME = "off";
static const gpio_num_t BUZZER_PIN = GPIO_NUM_4;
static const adc_channel_t BUZZER_CHANNEL = ADC_CHANNEL_4;
// Onboard blue LED, active LOW: lit while this node drives a speed. GPIO8 is a strapping
// pin, but only its level AT reset matters and the LED's pull-up keeps that HIGH.
static const gpio_num_t LED_PIN = GPIO_NUM_8;
static const uint8_t ALL_LINES = SPEED_LINES + 1;          // the speeds plus the buzzer
static const uint8_t BUZZER_INDEX = SPEED_LINES;
static const int NOT_SENSED_MV = -1;                       // a line this node is driving

// --- thresholds ------------------------------------------------------------------------
// Active: well under a transistor's ~0.65 V base voltage, well over ground noise.
static const int ACTIVE_MV = 350;
// Idle: what every line must stay under before a speed is driven.
static const int CLEAR_MV = 200;
// Consecutive samples over ACTIVE_MV before a line counts as driven by the panel.
static const uint8_t ACTIVE_SAMPLES = 3;
static const uint32_t SAMPLE_PERIOD_US = 2000;
// How long every line must have been idle before a speed is driven.
static const uint32_t CLEAR_STABLE_MS = 150;
// Break-before-make between two speeds: one relay must have dropped out before the next
// pulls in. Relays release in ~10 ms; the motor is given far longer to stop being fed.
static const uint32_t DEAD_TIME_MS = 500;
// Exponential smoothing of the reported voltages, 1/N of each new sample.
static const int REPORT_SMOOTHING = 8;

// --- state -----------------------------------------------------------------------------
struct LineSense {
  int mv;            // latest sample
  int smoothedMv;    // for the frame only, never for decisions
  uint8_t above;     // consecutive samples over ACTIVE_MV
  bool active;       // the panel is driving it
};
static LineSense lines[ALL_LINES];

static int8_t desiredLine = NO_LINE;
static int8_t drivenLine = NO_LINE;
static bool muted = false;
static bool refused = false;                // the last command was refused: panel running
static unsigned long releasedAt = 0;
static unsigned long lastBusyAt = 0;        // a non-driven speed line was last not idle
static unsigned long lastSampleAt = 0;
static uint32_t takeovers = 0;
static uint32_t commandsAccepted = 0;
static uint64_t lastCommandId = 0;

// Survives a software reset, a watchdog and a brownout; garbage after a power cut, which the
// magic number catches.
static const uint32_t RETAINED_MAGIC = 0xC1EA4E52;
RTC_NOINIT_ATTR static uint32_t retainedMagic;
RTC_NOINIT_ATTR static int8_t retainedLine;
RTC_NOINIT_ATTR static bool retainedMute;

static adc_oneshot_unit_handle_t adc = NULL;
static adc_cali_handle_t adcCalibration = NULL;

// Command handed from the radio task to loop().
static volatile bool commandPending = false;
static char commandText[COMMAND_BYTES];

// Transmit state machine.
enum TxState { TX_IDLE, TX_WAIT_ACK, TX_BACKOFF };
static TxState txState = TX_IDLE;
static volatile bool ackArrived = false;
static volatile bool ackSuccess = false;
static uint8_t attempt = FIRST_ATTEMPT;
static uint32_t backoffMs = RETRY_BACKOFF_FIRST_MS;
static unsigned long sentAt = 0;
static unsigned long backoffUntil = 0;
static unsigned long lastFrameAt = 0;
static bool reportDue = true;
static uint32_t sequence = 0;
static uint32_t delivered = 0;
static uint32_t failedFrames = 0;
static char framePayload[FRAME_BYTES];
static uint8_t frameLength = 0;

const char *lineName(int8_t line) {
  return line == NO_LINE ? OFF_NAME : SPEED_NAMES[line];
}

void retain() {
  retainedLine = desiredLine;
  retainedMute = muted;
  retainedMagic = RETAINED_MAGIC;
}

// --- pins ------------------------------------------------------------------------------

void floatPin(gpio_num_t pin) {
  gpio_set_direction(pin, GPIO_MODE_DISABLE);
}

// Level first, then the driver: the pin goes from floating straight to `level`, never
// through the other one for the instant between the two calls.
void drivePin(gpio_num_t pin, uint32_t level) {
  gpio_set_level(pin, level);
  gpio_set_direction(pin, GPIO_MODE_OUTPUT);
}

void setLed(bool lit) {
  gpio_set_level(LED_PIN, lit ? 0 : 1);
}

// The pads as the boot left them, captured before anything here configures them: the proof
// that nothing drove them and no pull was on through reset and boot. Captured once, then
// printed and reported, because over USB CDC the first second of output is usually gone
// before a terminal has attached.
static gpio_io_config_t bootPads[ALL_LINES];
static bool bootPadsFloating = false;

gpio_num_t padOf(uint8_t index) {
  return index == BUZZER_INDEX ? BUZZER_PIN : SPEED_PINS[index];
}

void capturePads() {
  bootPadsFloating = true;
  for (uint8_t index = 0; index < ALL_LINES; index++) {
    bootPads[index] = {};
    gpio_get_io_config(padOf(index), &bootPads[index]);
    bootPadsFloating = bootPadsFloating
        && !bootPads[index].oe && !bootPads[index].pu && !bootPads[index].pd;
  }
}

void printBootPads() {
  const char *names[ALL_LINES] = {"LOW", "MED", "HIGH", "BUZZER"};
  Serial.println("pads at boot, before setup touched them:");
  for (uint8_t index = 0; index < ALL_LINES; index++) {
    const gpio_io_config_t &pad = bootPads[index];
    Serial.printf("  GPIO%-2d %-6s oe=%d pu=%d pd=%d ie=%d fun=%lu\n", padOf(index),
                  names[index], pad.oe, pad.pu, pad.pd, pad.ie, (unsigned long) pad.fun_sel);
  }
  Serial.printf("  => %s\n", bootPadsFloating ? "all floating: nothing driven, no pulls"
                                                : "NOT ALL FLOATING -- check the pads");
}

void setupPins() {
  // Every line: GPIO function, no pulls, both buffers off. gpio_reset_pin() is avoided on
  // purpose -- it enables the pull-up.
  gpio_config_t config = {};
  for (uint8_t index = 0; index < SPEED_LINES; index++) {
    config.pin_bit_mask |= 1ULL << SPEED_PINS[index];
  }
  config.pin_bit_mask |= 1ULL << BUZZER_PIN;
  config.mode = GPIO_MODE_DISABLE;
  config.pull_up_en = GPIO_PULLUP_DISABLE;
  config.pull_down_en = GPIO_PULLDOWN_DISABLE;
  config.intr_type = GPIO_INTR_DISABLE;
  gpio_config(&config);

  gpio_set_level(LED_PIN, 1);
  gpio_set_direction(LED_PIN, GPIO_MODE_OUTPUT);

  adc_oneshot_unit_init_cfg_t unitConfig = {};
  unitConfig.unit_id = ADC_UNIT_1;
  unitConfig.ulp_mode = ADC_ULP_MODE_DISABLE;
  adc_oneshot_new_unit(&unitConfig, &adc);
  adc_oneshot_chan_cfg_t channelConfig = {};
  channelConfig.atten = ADC_ATTEN_DB_12;
  channelConfig.bitwidth = ADC_BITWIDTH_DEFAULT;
  for (uint8_t index = 0; index < SPEED_LINES; index++) {
    adc_oneshot_config_channel(adc, SPEED_CHANNELS[index], &channelConfig);
  }
  adc_oneshot_config_channel(adc, BUZZER_CHANNEL, &channelConfig);

  adc_cali_curve_fitting_config_t calibrationConfig = {};
  calibrationConfig.unit_id = ADC_UNIT_1;
  calibrationConfig.chan = ADC_CHANNEL_0;
  calibrationConfig.atten = ADC_ATTEN_DB_12;
  calibrationConfig.bitwidth = ADC_BITWIDTH_DEFAULT;
  if (adc_cali_create_scheme_curve_fitting(&calibrationConfig, &adcCalibration) != ESP_OK) {
    adcCalibration = NULL;
    Serial.println("ADC calibration unavailable -- millivolts are estimated from raw");
  }
  // The ADC driver may have touched the pads; put them back exactly as above.
  gpio_config(&config);
}

// --- sensing ---------------------------------------------------------------------------

// Millivolts on a channel. A failed read returns full scale, so a broken ADC reads as
// "something is driving this line" and nothing gets driven -- never the reverse.
int readMillivolts(adc_channel_t channel) {
  static const int FULL_SCALE_MV = 3300;
  static const int RAW_FULL_SCALE = 4095;
  int raw = 0;
  if (adc_oneshot_read(adc, channel, &raw) != ESP_OK) {
    return FULL_SCALE_MV;
  }
  int mv = 0;
  if (adcCalibration == NULL || adc_cali_raw_to_voltage(adcCalibration, raw, &mv) != ESP_OK) {
    mv = raw * FULL_SCALE_MV / RAW_FULL_SCALE;
  }
  return mv;
}

void sampleLine(LineSense &line, adc_channel_t channel) {
  int mv = readMillivolts(channel);
  line.mv = mv;
  line.smoothedMv = line.smoothedMv == NOT_SENSED_MV
      ? mv : line.smoothedMv + (mv - line.smoothedMv) / REPORT_SMOOTHING;
  if (mv >= ACTIVE_MV) {
    if (line.above < ACTIVE_SAMPLES) {
      line.above++;
    }
    line.active = line.above >= ACTIVE_SAMPLES;
  } else if (mv < CLEAR_MV) {
    line.above = 0;
    line.active = false;
  }
  // Between the two: hold. Hysteresis, so a line hovering at a threshold does not flap.
}

// Samples every line this node is not itself driving. A line it drives cannot be sensed --
// the reading would be its own output -- so it is marked unsensed instead.
void sampleLines(unsigned long now) {
  for (uint8_t index = 0; index < SPEED_LINES; index++) {
    LineSense &line = lines[index];
    if (index == drivenLine) {
      line = {NOT_SENSED_MV, NOT_SENSED_MV, 0, false};
      continue;
    }
    sampleLine(line, SPEED_CHANNELS[index]);
    if (line.mv >= CLEAR_MV) {
      lastBusyAt = now;
    }
  }
  if (muted) {
    lines[BUZZER_INDEX] = {NOT_SENSED_MV, NOT_SENSED_MV, 0, false};
  } else {
    sampleLine(lines[BUZZER_INDEX], BUZZER_CHANNEL);
  }
}

uint8_t panelMask() {
  uint8_t mask = 0;
  for (uint8_t index = 0; index < SPEED_LINES; index++) {
    if (lines[index].active) {
      mask |= 1 << index;
    }
  }
  return mask;
}

// The last check before driving: a fresh read of all three, not the debounced state.
bool allSpeedLinesIdleNow() {
  for (uint8_t index = 0; index < SPEED_LINES; index++) {
    if (readMillivolts(SPEED_CHANNELS[index]) >= CLEAR_MV) {
      return false;
    }
  }
  return true;
}

// --- control ---------------------------------------------------------------------------

void releaseSpeed(unsigned long now, const char *why) {
  if (drivenLine == NO_LINE) {
    return;
  }
  floatPin(SPEED_PINS[drivenLine]);
  Serial.printf("released %s: %s\n", lineName(drivenLine), why);
  drivenLine = NO_LINE;
  releasedAt = now;
  // Its own line has to prove idle like the others before anything is driven again.
  lastBusyAt = now;
  setLed(false);
  reportDue = true;
}

void applyMute(bool mute) {
  if (mute == muted) {
    return;
  }
  muted = mute;
  if (mute) {
    drivePin(BUZZER_PIN, 0);
  } else {
    floatPin(BUZZER_PIN);
    lines[BUZZER_INDEX] = {NOT_SENSED_MV, NOT_SENSED_MV, 0, false};
  }
  retain();
  reportDue = true;
}

// The panel raised a speed line: it wins, and this node forgets what it wanted.
void yieldToPanel(unsigned long now) {
  releaseSpeed(now, "the cleaner's own board raised a speed line");
  if (desiredLine != NO_LINE) {
    Serial.printf("panel took over, dropping request for %s\n", lineName(desiredLine));
    desiredLine = NO_LINE;
    takeovers++;
    retain();
    reportDue = true;
  }
}

void serviceSpeed(unsigned long now) {
  if (panelMask() != 0) {
    yieldToPanel(now);
    return;
  }
  if (drivenLine != NO_LINE && drivenLine != desiredLine) {
    releaseSpeed(now, desiredLine == NO_LINE ? "turned off" : "changing speed");
  }
  if (desiredLine == NO_LINE || drivenLine != NO_LINE) {
    return;
  }
  if (now - releasedAt < DEAD_TIME_MS || now - lastBusyAt < CLEAR_STABLE_MS) {
    return;
  }
  if (!allSpeedLinesIdleNow()) {
    lastBusyAt = now;
    return;
  }
  drivePin(SPEED_PINS[desiredLine], 1);
  drivenLine = desiredLine;
  setLed(true);
  Serial.printf("driving %s\n", lineName(drivenLine));
  reportDue = true;
}

// --- commands --------------------------------------------------------------------------

// The value after "key": in a flat JSON object, or NULL. Enough for the gateway's commands,
// which this service writes; anything else is ignored rather than half-parsed.
const char *valueOf(const char *json, const char *key) {
  char pattern[24];
  snprintf(pattern, sizeof(pattern), "\"%s\"", key);
  const char *at = strstr(json, pattern);
  if (at == NULL) {
    return NULL;
  }
  at += strlen(pattern);
  while (*at == ' ' || *at == ':') {
    at++;
  }
  return at;
}

// {"cid":1727800000123,"fan":"low"|"med"|"high"|"off","mute":true|false}; every field is
// optional. Absolute values, so a command delivered twice changes nothing the second time;
// `cid` makes the second delivery a no-op even after a panel takeover in between.
void handleCommand(unsigned long now) {
  if (!commandPending) {
    return;
  }
  char text[COMMAND_BYTES];
  memcpy(text, commandText, sizeof(text));
  commandPending = false;

  const char *cid = valueOf(text, "cid");
  if (cid != NULL) {
    uint64_t id = strtoull(cid, NULL, 10);
    if (id <= lastCommandId) {
      Serial.printf("command %llu already applied, ignored\n", (unsigned long long) id);
      return;
    }
    lastCommandId = id;
  }
  commandsAccepted++;
  reportDue = true;
  // Describes the latest command only: a mute after a refused speed is not refused.
  refused = false;

  const char *mute = valueOf(text, "mute");
  if (mute != NULL) {
    applyMute(strncmp(mute, "true", 4) == 0 || *mute == '1');
  }

  const char *fan = valueOf(text, "fan");
  if (fan == NULL || *fan != '"') {
    return;
  }
  int8_t requested = NO_LINE;
  bool known = strncmp(fan + 1, OFF_NAME, strlen(OFF_NAME)) == 0;
  for (uint8_t index = 0; index < SPEED_LINES && !known; index++) {
    if (strncmp(fan + 1, SPEED_NAMES[index], strlen(SPEED_NAMES[index])) == 0
        && fan[1 + strlen(SPEED_NAMES[index])] == '"') {
      requested = index;
      known = true;
    }
  }
  if (!known) {
    Serial.printf("unknown fan value in %s\n", text);
    return;
  }
  refused = requested != NO_LINE && panelMask() != 0;
  if (refused) {
    Serial.printf("refused %s: the panel is running a speed\n", lineName(requested));
    return;
  }
  desiredLine = requested;
  retain();
  Serial.printf("command: fan %s\n", lineName(desiredLine));
  serviceSpeed(now);
}

// --- radio -----------------------------------------------------------------------------

void onSent(const esp_now_send_info_t *info, esp_now_send_status_t status) {
  (void) info;
  ackSuccess = (status == ESP_NOW_SEND_SUCCESS);
  ackArrived = true;
}

// Radio task: copy and leave. Anything not from the gateway is ignored.
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int length) {
  if (memcmp(info->src_addr, gatewayMac, sizeof(gatewayMac)) != 0 || commandPending) {
    return;
  }
  size_t copied = length < (int) COMMAND_BYTES - 1 ? (size_t) length : COMMAND_BYTES - 1;
  memcpy(commandText, data, copied);
  commandText[copied] = '\0';
  commandPending = true;
}

// Straight to the IDF, as on the temperature node: no netif for the station, no DHCP, no
// association, and nothing written to NVS. Unlike that node this one is mains powered and
// must hear commands at any moment, so the radio stays up with power save off.
void startRadio() {
  esp_netif_init();
  esp_event_loop_create_default();
  wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
  config.nvs_enable = 0;
  esp_err_t started = esp_wifi_init(&config);
  if (started == ESP_OK) {
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_wifi_set_mode(WIFI_MODE_STA);
    started = esp_wifi_start();
  }
  if (started != ESP_OK) {
    Serial.printf("wifi start failed: %s\n", esp_err_to_name(started));
    return;
  }
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_max_tx_power(TX_POWER_QUARTER_DBM);
  if (esp_now_init() != ESP_OK) {
    Serial.println("esp_now_init failed -- deaf and mute");
    return;
  }
  esp_now_register_send_cb(onSent);
  esp_now_register_recv_cb(onReceive);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, gatewayMac, ESP_NOW_ETH_ALEN);
  peer.channel = ESPNOW_CHANNEL;
  peer.encrypt = false;
  esp_now_add_peer(&peer);
  uint8_t mac[ESP_NOW_ETH_ALEN];
  esp_wifi_get_mac(WIFI_IF_STA, mac);
  Serial.printf("radio up on channel %u, my MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
                ESPNOW_CHANNEL, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

const char *stateName() {
  if (drivenLine != NO_LINE) {
    return "on";
  }
  if (panelMask() != 0) {
    return "panel";
  }
  return desiredLine == NO_LINE ? OFF_NAME : "wait";
}

// One frame, rebuilt each attempt because the attempt number is part of it.
//   fan   what this node is asked to run       drv  what it is driving now
//   st    on | wait | panel | off              pnl  bitmask of lines the panel drives
//   mv    LOW, MED, HIGH, BUZZER in mV, -1 where this node is driving the line
//   rej   1 if the last command was refused     tk  panel takeovers since boot
//   bp    1 if all four pads were floating, no pulls, when setup() started
void buildFrame() {
  frameLength = (uint8_t) snprintf(
      framePayload, FRAME_BYTES,
      "{\"seq\":%lu,\"a\":%u,\"dev\":\"cleaner\",\"fan\":\"%s\",\"drv\":\"%s\",\"st\":\"%s\","
      "\"pnl\":%u,\"mute\":%u,\"mv\":[%d,%d,%d,%d],\"cid\":%llu,\"rej\":%u,\"tk\":%lu,"
      "\"cc\":%lu,\"bp\":%u,\"r\":%d,\"up\":%lu}",
      (unsigned long) sequence, attempt, lineName(desiredLine), lineName(drivenLine),
      stateName(), panelMask(), muted ? 1 : 0, lines[0].smoothedMv, lines[1].smoothedMv,
      lines[2].smoothedMv, lines[BUZZER_INDEX].smoothedMv,
      (unsigned long long) lastCommandId, refused ? 1 : 0, (unsigned long) takeovers,
      (unsigned long) commandsAccepted, bootPadsFloating ? 1 : 0, (int) esp_reset_reason(),
      (unsigned long) (millis() / 1000));
}

void sendAttempt() {
  buildFrame();
  ackArrived = false;
  sentAt = millis();
  if (esp_now_send(gatewayMac, (const uint8_t *) framePayload, frameLength) != ESP_OK) {
    ackSuccess = false;
    ackArrived = true;
  }
  txState = TX_WAIT_ACK;
}

void finishFrame(bool ok) {
  if (ok) {
    delivered++;
  } else {
    failedFrames++;
    Serial.printf("seq=%lu FAILED after %u attempt(s)\n", (unsigned long) sequence, attempt);
  }
  sequence++;
  txState = TX_IDLE;
}

void serviceTransmit(unsigned long now) {
  if (txState == TX_IDLE) {
    if (reportDue || now - lastFrameAt >= HEARTBEAT_MS) {
      reportDue = false;
      lastFrameAt = now;
      attempt = FIRST_ATTEMPT;
      backoffMs = RETRY_BACKOFF_FIRST_MS;
      sendAttempt();
    }
    return;
  }
  if (txState == TX_WAIT_ACK) {
    if (!ackArrived) {
      if (now - sentAt >= ACK_TIMEOUT_MS) {
        finishFrame(false);
      }
      return;
    }
    // A state change since this frame was built makes it stale: send the new one instead.
    if (ackSuccess || reportDue || attempt >= MAX_ATTEMPTS) {
      finishFrame(ackSuccess);
      return;
    }
    backoffUntil = now + backoffMs;
    backoffMs *= 2;
    txState = TX_BACKOFF;
    return;
  }
  if ((long) (now - backoffUntil) >= 0) {
    attempt++;
    sendAttempt();
  }
}

// --- main ------------------------------------------------------------------------------

void setup() {
  // First, before Serial or anything else could plausibly touch a pad.
  capturePads();
  Serial.begin(115200);
  unsigned long now = millis();
  for (uint8_t index = 0; index < ALL_LINES; index++) {
    lines[index] = {NOT_SENSED_MV, NOT_SENSED_MV, 0, false};
  }
  setupPins();

  esp_reset_reason_t reason = esp_reset_reason();
  if (retainedMagic == RETAINED_MAGIC && reason != ESP_RST_POWERON
      && retainedLine >= NO_LINE && retainedLine < (int8_t) SPEED_LINES) {
    desiredLine = retainedLine;
    Serial.printf("restored after reset (reason %d): fan %s, mute %d\n", reason,
                  lineName(desiredLine), retainedMute);
    applyMute(retainedMute);
  }
  retain();
  // Every line has to prove idle from here before a speed is driven.
  lastBusyAt = now;
  releasedAt = now;
  startRadio();
}

void loop() {
  static const uint32_t BOOT_REPORT_AT_MS = 5000;
  static bool bootReported = false;
  unsigned long now = millis();
  if (micros() - lastSampleAt >= SAMPLE_PERIOD_US) {
    lastSampleAt = micros();
    sampleLines(now);
    serviceSpeed(now);
  }
  handleCommand(now);
  serviceTransmit(now);
  if (!bootReported && now >= BOOT_REPORT_AT_MS) {
    bootReported = true;
    printBootPads();
    Serial.printf("lines mV: LOW %d  MED %d  HIGH %d  BUZZER %d\n", lines[0].mv, lines[1].mv,
                  lines[2].mv, lines[BUZZER_INDEX].mv);
  }
}
