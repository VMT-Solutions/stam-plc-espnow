/*
  StamPLC ESP-NOW receiver

  Board:   M5Stack StamPLC
  Library: M5StamPLC

  Listens for the sender broadcast and mirrors it:
    sender IN1 high -> relay 1 on
    sender IN2 high -> relay 2 on
    sender IN3 high -> relay 3 on

  The screen shows WAITING, CONNECTED, or NO LINK.
  While the link is up, this unit sends a hello so the sender can
  count it. Flash this same sketch onto every extra receiver.
  The sender sketch stays as it is.

  The sender repeats the current input level. A missed packet is replaced
  by the next copy, since the inputs stay on or off until toggled again.
  Relays hold their last state for LINK_TIMEOUT_MS while the radio
  recovers from a relay click.

  WIFI_CHANNEL and LINK_TOKEN must match the sender sketch.
*/

#include <Arduino.h>
#include <M5StamPLC.h>
#include <WiFi.h>
#include <esp_arduino_version.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <cstdio>
#include <cstring>

static constexpr uint8_t WIFI_CHANNEL = 1;
static constexpr uint16_t LINK_TOKEN = 0x51C1;

static constexpr uint8_t PACKET_MAGIC = 0xA5;
static constexpr uint8_t PACKET_VERSION = 1;
static constexpr uint8_t PACKET_STATE = 1;
static constexpr uint8_t PACKET_ACK = 2;

static constexpr uint32_t LINK_TIMEOUT_MS = 5000;
static constexpr uint32_t COIL_DELAY_MS = 8;
static constexpr uint32_t TX_TIMEOUT_MS = 400;

static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

struct __attribute__((packed)) RadioPacket {
  uint8_t magic;
  uint8_t version;
  uint8_t type;
  uint8_t inputs;
  uint16_t token;
  uint8_t seq;
};

static_assert(sizeof(RadioPacket) == 7, "RadioPacket layout drifted");

static portMUX_TYPE gRadioMux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t gPendingInputs = 0;
static uint8_t gPendingSeq = 0;
static int8_t gRssi = -128;
static uint32_t gLastStateMs = 0;
static volatile bool gStateSeen = false;
static volatile bool gStatePending = false;
static volatile uint8_t gAckTicket = 0;
static uint8_t gAckWait = 0;
static uint32_t gAckStartedMs = 0;
static uint8_t gAckSeqOut = 0;
static uint8_t gAckInputs = 0;
static bool gAckNeed = false;

static void handleRadio(const uint8_t* mac, const uint8_t* data, int len, int8_t rssi) {
  (void)mac;
  if (data == nullptr || len != (int)sizeof(RadioPacket)) {
    return;
  }
  RadioPacket packet;
  memcpy(&packet, data, sizeof(packet));
  if (packet.magic != PACKET_MAGIC || packet.version != PACKET_VERSION || packet.token != LINK_TOKEN) {
    return;
  }
  if (packet.type != PACKET_STATE) {
    return;
  }

  portENTER_CRITICAL(&gRadioMux);
  gPendingInputs = packet.inputs & 0x07;
  gPendingSeq = packet.seq;
  gRssi = rssi;
  gLastStateMs = millis();
  gStateSeen = true;
  gStatePending = true;
  portEXIT_CRITICAL(&gRadioMux);
}

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
static void onRadioRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (info == nullptr) {
    return;
  }
  int8_t rssi = -128;
  if (info->rx_ctrl != nullptr) {
    rssi = info->rx_ctrl->rssi;
  }
  handleRadio(info->src_addr, data, len, rssi);
}
#else
static void onRadioRecv(const uint8_t* mac, const uint8_t* data, int len) {
  handleRadio(mac, data, len, -128);
}
#endif

static void onAckSent(const esp_now_send_info_t*, esp_now_send_status_t) {
  gAckTicket++;
}

static bool ackIdle(uint32_t now) {
  if (gAckTicket == gAckWait) {
    return true;
  }
  if ((uint32_t)(now - gAckStartedMs) >= TX_TIMEOUT_MS) {
    gAckWait = gAckTicket;
    return true;
  }
  return false;
}

static bool startRadio() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  WiFi.setChannel(WIFI_CHANNEL);
  const uint32_t start = millis();
  while (!WiFi.STA.started() && millis() - start < 2000) {
    delay(10);
  }
#else
  delay(100);
#endif

  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  // 11b + long-range rides through the noise burst when a relay coil switches.
  esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_LR);
  esp_wifi_set_max_tx_power(80);

  if (esp_now_init() != ESP_OK) {
    return false;
  }
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_LR);
  esp_wifi_set_max_tx_power(80);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST_MAC, 6);
  peer.channel = 0;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    return false;
  }
  if (esp_now_register_send_cb(onAckSent) != ESP_OK) {
    return false;
  }
  return esp_now_register_recv_cb(onRadioRecv) == ESP_OK;
}

static esp_err_t sendAck(uint8_t seq, uint8_t inputs) {
  RadioPacket packet = {};
  packet.magic = PACKET_MAGIC;
  packet.version = PACKET_VERSION;
  packet.type = PACKET_ACK;
  packet.inputs = inputs & 0x07;
  packet.token = LINK_TOKEN;
  packet.seq = seq;
  return esp_now_send(BROADCAST_MAC, reinterpret_cast<uint8_t*>(&packet), sizeof(packet));
}

// A, B, and C toggle R1, R2, and R3 so the outputs can be tested with no radio signal.
static uint8_t readButtonBits() {
  static uint8_t bits = 0;
  if (M5StamPLC.BtnA().wasPressed()) {
    bits ^= 1 << 0;
  }
  if (M5StamPLC.BtnB().wasPressed()) {
    bits ^= 1 << 1;
  }
  if (M5StamPLC.BtnC().wasPressed()) {
    bits ^= 1 << 2;
  }
  return bits;
}

static void applyRelays(uint8_t bits) {
  static uint8_t applied = 0;
  if (bits == applied) {
    return;
  }
  for (int i = 0; i < 3; i++) {
    const bool want = (bits & (1 << i)) != 0;
    const bool have = (applied & (1 << i)) != 0;
    if (want != have) {
      M5StamPLC.writePlcRelay(i, want);
    }
  }
  applied = bits;
}

static int8_t smoothRssi(int8_t sample) {
  static int16_t value = 0;
  static int8_t lastSample = -128;
  static bool have = false;
  if (sample < -120) {
    have = false;
    lastSample = -128;
    return -128;
  }
  if (!have) {
    value = sample;
    have = true;
    lastSample = sample;
    return (int8_t)value;
  }
  if (sample != lastSample) {
    value = (int16_t)((value * 3 + sample) / 4);
    lastSample = sample;
  }
  return (int8_t)value;
}

static int signalBars(int8_t rssi) {
  if (rssi < -120) {
    return -1;
  }
  if (rssi >= -55) {
    return 4;
  }
  if (rssi >= -67) {
    return 3;
  }
  if (rssi >= -78) {
    return 2;
  }
  if (rssi >= -88) {
    return 1;
  }
  return 0;
}

static uint16_t signalColor(int bars) {
  if (bars >= 4) {
    return TFT_GREEN;
  }
  if (bars == 3) {
    return TFT_YELLOW;
  }
  if (bars == 2) {
    return TFT_ORANGE;
  }
  if (bars == 1) {
    return TFT_RED;
  }
  return 0x4A69;
}

static void drawSignal(int8_t rssi) {
  auto& lcd = M5StamPLC.Display();
  const int x0 = lcd.width() - 108;
  lcd.fillRect(x0, 0, 108, 24, TFT_BLACK);

  const int bars = signalBars(rssi);
  const uint16_t color = signalColor(bars);
  const int heights[4] = {6, 10, 14, 18};
  int x = x0 + 2;
  for (int i = 0; i < 4; i++) {
    const int h = heights[i];
    const bool lit = bars > i;
    lcd.fillRoundRect(x, 21 - h, 5, h, 1, lit ? color : 0x3186);
    x += 7;
  }

  lcd.setFont(&fonts::Font0);
  lcd.setTextSize(1);
  lcd.setTextColor(color);
  char text[12];
  if (bars < 0) {
    snprintf(text, sizeof(text), "--");
  } else {
    snprintf(text, sizeof(text), "%d dBm", (int)rssi);
  }
  lcd.setCursor(x + 2, 8);
  lcd.print(text);
}

static void drawChannels(uint8_t bits) {
  auto& lcd = M5StamPLC.Display();
  const int y = 100;
  const int h = 28;
  const int w = 72;
  const int gap = 6;
  const int total = 3 * w + 2 * gap;
  int x = (lcd.width() - total) / 2;
  static const uint16_t onColor[3] = {TFT_GREEN, TFT_YELLOW, TFT_RED};
  static const uint16_t offColor[3] = {0x0320, 0x6300, 0x6000};
  lcd.setTextSize(2);
  for (int i = 0; i < 3; i++) {
    const bool on = (bits & (1 << i)) != 0;
    lcd.fillRoundRect(x, y, w, h, 5, on ? onColor[i] : offColor[i]);
    lcd.setTextColor(on && i != 2 ? TFT_BLACK : TFT_WHITE);
    char label[4];
    snprintf(label, sizeof(label), "R%d", i + 1);
    const int textWidth = (int)strlen(label) * 12;
    lcd.setCursor(x + (w - textWidth) / 2, y + 6);
    lcd.print(label);
    x += w + gap;
  }
}

static void drawReceiver(const char* status, uint16_t color, uint8_t relays, int8_t rssi) {
  auto& lcd = M5StamPLC.Display();
  lcd.fillScreen(TFT_BLACK);
  lcd.setFont(&fonts::Font0);
  lcd.setTextWrap(false);

  lcd.setTextSize(2);
  lcd.setTextColor(TFT_WHITE);
  lcd.setCursor(8, 6);
  lcd.print("RECEIVER");
  drawSignal(rssi);

  lcd.fillRoundRect(8, 34, lcd.width() - 16, 58, 8, color);
  lcd.setTextSize(3);
  lcd.setTextColor(TFT_BLACK);
  const int textWidth = (int)strlen(status) * 18;
  lcd.setCursor((lcd.width() - textWidth) / 2, 51);
  lcd.print(status);

  drawChannels(relays);
}

static void setLight(uint8_t mode) {
  static uint8_t current = 255;
  if (mode == current) {
    return;
  }
  current = mode;
  if (mode == 0) {
    M5StamPLC.setStatusLight(0, 255, 0);
  } else if (mode == 1) {
    M5StamPLC.setStatusLight(255, 0, 0);
  } else {
    M5StamPLC.setStatusLight(0, 0, 255);
  }
}

static void showRadioError() {
  auto& lcd = M5StamPLC.Display();
  lcd.fillScreen(TFT_RED);
  lcd.setTextColor(TFT_WHITE);
  lcd.setTextSize(2);
  lcd.setCursor(8, 48);
  lcd.print("RADIO FAILED");
  M5StamPLC.setStatusLight(255, 0, 0);
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  M5StamPLC.begin();
  M5StamPLC.setBacklight(true);
  for (int i = 0; i < 4; i++) {
    M5StamPLC.writePlcRelay(i, false);
  }

  if (M5StamPLC.Display().width() < M5StamPLC.Display().height()) {
    M5StamPLC.Display().setRotation((M5StamPLC.Display().getRotation() + 1) & 3);
  }

  drawReceiver("WAITING", TFT_ORANGE, 0, -128);

  if (!startRadio()) {
    showRadioError();
    while (true) {
      delay(1000);
    }
  }

  Serial.printf("StamPLC receiver  MAC %s  channel %u\n", WiFi.macAddress().c_str(), WIFI_CHANNEL);
}

void loop() {
  M5StamPLC.update();
  const uint32_t now = millis();

  uint8_t inputs = 0;
  uint8_t seq = 0;
  int8_t heardRssi = -128;
  uint32_t lastStateMs = 0;
  bool seen = false;
  bool pending = false;
  portENTER_CRITICAL(&gRadioMux);
  inputs = gPendingInputs;
  seq = gPendingSeq;
  heardRssi = gRssi;
  lastStateMs = gLastStateMs;
  seen = gStateSeen;
  pending = gStatePending;
  gStatePending = false;
  portEXIT_CRITICAL(&gRadioMux);

  if (pending) {
    gAckSeqOut = seq;
    gAckInputs = inputs;
    gAckNeed = true;
  }
  static uint32_t ackNotBefore = 0;
  if (gAckNeed && ackIdle(now) && (int32_t)(now - ackNotBefore) >= 0) {
    const uint8_t ticket = gAckTicket;
    gAckStartedMs = now;
    if (sendAck(gAckSeqOut, gAckInputs) == ESP_OK) {
      gAckWait = ticket + 1;
      gAckNeed = false;
    } else {
      ackNotBefore = now + 25;
    }
  }

  const bool linked = seen && (uint32_t)(now - lastStateMs) <= LINK_TIMEOUT_MS;

  static uint8_t radioBits = 0;
  static uint8_t heldBits = 0;
  static uint32_t coilAt = 0;
  if (pending && inputs != radioBits) {
    radioBits = inputs;
    coilAt = now + COIL_DELAY_MS;
  }
  if (!linked) {
    radioBits = 0;
    heldBits = 0;
  } else if ((int32_t)(now - coilAt) >= 0) {
    heldBits = radioBits;
  }

  const uint8_t relayBits = heldBits | readButtonBits();
  applyRelays(relayBits);

  enum LinkView { VIEW_WAITING = 0, VIEW_LOST = 1, VIEW_CONNECTED = 2 };
  LinkView view = VIEW_WAITING;
  const char* status = "WAITING";
  uint16_t color = TFT_ORANGE;
  uint8_t light = 2;
  if (seen && !linked) {
    view = VIEW_LOST;
    status = "NO LINK";
    color = TFT_RED;
    light = 1;
  } else if (linked) {
    view = VIEW_CONNECTED;
    status = "CONNECTED";
    color = TFT_GREEN;
    light = 0;
  }

  const int8_t rssi = smoothRssi(linked ? heardRssi : (int8_t)-128);

  static int drawnView = 0;
  static uint8_t drawnRelays = 0;
  static int8_t drawnRssi = -128;
  if ((int)view != drawnView) {
    drawReceiver(status, color, relayBits, rssi);
    drawnView = (int)view;
    drawnRelays = relayBits;
    drawnRssi = rssi;
  } else {
    if (relayBits != drawnRelays) {
      drawChannels(relayBits);
      drawnRelays = relayBits;
    }
    const int rssiDelta = rssi > drawnRssi ? rssi - drawnRssi : drawnRssi - rssi;
    if (drawnRssi < -120 || rssi < -120 || signalBars(rssi) != signalBars(drawnRssi) || rssiDelta >= 4) {
      drawSignal(rssi);
      drawnRssi = rssi;
    }
  }

  setLight(light);
  delay(1);
}
