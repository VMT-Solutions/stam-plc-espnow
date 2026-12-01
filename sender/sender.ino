/*
  StamPLC ESP-NOW sender

  Board:   M5Stack StamPLC
  Library: M5StamPLC

  Reads IN1, IN2, and IN3 and broadcasts their state. Every receiver
  running the matching sketch mirrors those inputs on relay 1, 2, and 3.
  Receivers answer with a hello, so this screen can show how many are
  currently connected. A new receiver does not require a change here.

  WIFI_CHANNEL and LINK_TOKEN must match the receiver sketch.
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

// Inputs are levels, not pulses. A change goes out at once. The same level
// is repeated only while the radio is idle, so old copies cannot pile up.
static constexpr uint32_t RESEND_MS = 200;
static constexpr uint32_t TX_TIMEOUT_MS = 400;
static constexpr uint32_t INPUT_DEBOUNCE_MS = 10;
static constexpr uint32_t RECEIVER_TIMEOUT_MS = 5000;
static constexpr int MAX_RECEIVERS = 20;
static constexpr int HELLO_QUEUE = 16;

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

struct ReceiverSlot {
  uint8_t mac[6];
  uint32_t lastMs;
  int8_t rssi;
  bool used;
};

struct HelloNote {
  uint8_t mac[6];
  int8_t rssi;
  bool pending;
};

static ReceiverSlot gReceivers[MAX_RECEIVERS];
static HelloNote gHelloNotes[HELLO_QUEUE];
static portMUX_TYPE gRadioMux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t gCurrentSeq = 0;
static volatile uint8_t gTxTicket = 0;
static uint8_t gTxWait = 0;
static uint32_t gTxStartedMs = 0;
static bool gNeedSend = true;

static uint8_t readInputBits() {
  uint8_t bits = 0;
  for (int i = 0; i < 3; i++) {
    if (M5StamPLC.readPlcInput(i)) {
      bits |= (1 << i);
    }
  }
  return bits;
}

// A, B, and C toggle IN1, IN2, and IN3 so the relays can be tested with no field signal.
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

static void pushHello(const uint8_t* mac, int8_t rssi) {
  portENTER_CRITICAL(&gRadioMux);
  for (auto& note : gHelloNotes) {
    if (note.pending && memcmp(note.mac, mac, 6) == 0) {
      note.rssi = rssi;
      portEXIT_CRITICAL(&gRadioMux);
      return;
    }
  }
  for (auto& note : gHelloNotes) {
    if (!note.pending) {
      memcpy(note.mac, mac, 6);
      note.rssi = rssi;
      note.pending = true;
      portEXIT_CRITICAL(&gRadioMux);
      return;
    }
  }
  memcpy(gHelloNotes[0].mac, mac, 6);
  gHelloNotes[0].rssi = rssi;
  gHelloNotes[0].pending = true;
  portEXIT_CRITICAL(&gRadioMux);
}

static void handleRadio(const uint8_t* mac, const uint8_t* data, int len, int8_t rssi) {
  if (mac == nullptr || data == nullptr || len != (int)sizeof(RadioPacket)) {
    return;
  }
  RadioPacket packet;
  memcpy(&packet, data, sizeof(packet));
  if (packet.magic != PACKET_MAGIC || packet.version != PACKET_VERSION || packet.token != LINK_TOKEN) {
    return;
  }
  if (packet.type != PACKET_ACK) {
    return;
  }
  pushHello(mac, rssi);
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

static void onRadioSent(const esp_now_send_info_t*, esp_now_send_status_t) {
  gTxTicket++;
}

static bool txIdle(uint32_t now) {
  if (gTxTicket == gTxWait) {
    return true;
  }
  if ((uint32_t)(now - gTxStartedMs) >= TX_TIMEOUT_MS) {
    gTxWait = gTxTicket;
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
  if (esp_now_register_send_cb(onRadioSent) != ESP_OK) {
    return false;
  }
  return esp_now_register_recv_cb(onRadioRecv) == ESP_OK;
}

static esp_err_t sendState(uint8_t inputs, uint8_t seq) {
  RadioPacket packet = {};
  packet.magic = PACKET_MAGIC;
  packet.version = PACKET_VERSION;
  packet.type = PACKET_STATE;
  packet.inputs = inputs & 0x07;
  packet.token = LINK_TOKEN;
  packet.seq = seq;
  return esp_now_send(BROADCAST_MAC, reinterpret_cast<uint8_t*>(&packet), sizeof(packet));
}

static void noteReceiver(const uint8_t* mac, uint32_t now, int8_t rssi) {
  int freeSlot = -1;
  int oldest = 0;
  for (int i = 0; i < MAX_RECEIVERS; i++) {
    if (gReceivers[i].used && memcmp(gReceivers[i].mac, mac, 6) == 0) {
      gReceivers[i].lastMs = now;
      gReceivers[i].rssi = rssi;
      return;
    }
    if (!gReceivers[i].used && freeSlot < 0) {
      freeSlot = i;
    }
    if (gReceivers[i].lastMs < gReceivers[oldest].lastMs) {
      oldest = i;
    }
  }

  const int slot = freeSlot >= 0 ? freeSlot : oldest;
  memcpy(gReceivers[slot].mac, mac, 6);
  gReceivers[slot].lastMs = now;
  gReceivers[slot].rssi = rssi;
  gReceivers[slot].used = true;
}

// Weakest receiver still inside the timeout. -128 means nobody is heard.
static int8_t worstRssi(uint32_t now) {
  bool any = false;
  int8_t worst = 0;
  for (const auto& receiver : gReceivers) {
    if (!receiver.used || (uint32_t)(now - receiver.lastMs) > RECEIVER_TIMEOUT_MS) {
      continue;
    }
    if (!any || receiver.rssi < worst) {
      worst = receiver.rssi;
      any = true;
    }
  }
  return any ? worst : -128;
}

static int countReceivers(uint32_t now) {
  int count = 0;
  for (const auto& receiver : gReceivers) {
    if (receiver.used && (uint32_t)(now - receiver.lastMs) <= RECEIVER_TIMEOUT_MS) {
      count++;
    }
  }
  return count;
}

static void drainHellos(uint32_t now) {
  for (auto& note : gHelloNotes) {
    uint8_t mac[6];
    int8_t rssi = -128;
    bool pending = false;
    portENTER_CRITICAL(&gRadioMux);
    if (note.pending) {
      memcpy(mac, note.mac, 6);
      rssi = note.rssi;
      note.pending = false;
      pending = true;
    }
    portEXIT_CRITICAL(&gRadioMux);
    if (pending) {
      noteReceiver(mac, now, rssi);
    }
  }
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
    snprintf(label, sizeof(label), "IN%d", i + 1);
    const int textWidth = (int)strlen(label) * 12;
    lcd.setCursor(x + (w - textWidth) / 2, y + 6);
    lcd.print(label);
    x += w + gap;
  }
}

static void drawSender(int count, uint8_t inputs, int8_t rssi) {
  auto& lcd = M5StamPLC.Display();
  lcd.fillScreen(TFT_BLACK);
  lcd.setFont(&fonts::Font0);
  lcd.setTextWrap(false);

  lcd.setTextSize(2);
  lcd.setTextColor(TFT_WHITE);
  lcd.setCursor(8, 6);
  lcd.print("SENDER");
  drawSignal(rssi);

  lcd.setTextSize(2);
  lcd.setTextColor(TFT_WHITE);
  lcd.setCursor(8, 50);
  lcd.print("RECEIVERS");

  char number[4];
  snprintf(number, sizeof(number), "%d", count);
  lcd.setTextSize(6);
  lcd.setTextColor(count > 0 ? TFT_GREEN : TFT_ORANGE);
  lcd.setCursor(lcd.width() - (int)strlen(number) * 36 - 12, 34);
  lcd.print(number);

  drawChannels(inputs);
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

  drawSender(0, 0, -128);

  if (!startRadio()) {
    showRadioError();
    while (true) {
      delay(1000);
    }
  }

  Serial.printf("StamPLC sender  MAC %s  channel %u\n", WiFi.macAddress().c_str(), WIFI_CHANNEL);
}

void loop() {
  M5StamPLC.update();
  const uint32_t now = millis();

  static uint8_t lastSample = 0;
  static uint8_t stableInputs = 0;
  static uint32_t lastChangeMs = 0;
  static bool debounceInit = false;
  if (!debounceInit) {
    lastSample = readInputBits();
    lastChangeMs = now;
    debounceInit = true;
  }

  const uint8_t sample = readInputBits();
  if (sample != lastSample) {
    lastSample = sample;
    lastChangeMs = now;
  } else if ((uint32_t)(now - lastChangeMs) >= INPUT_DEBOUNCE_MS) {
    stableInputs = sample;
  }

  const uint8_t outputBits = stableInputs | readButtonBits();

  static uint8_t lastSent = 0xFF;
  static uint32_t nextSendMs = 0;
  static uint32_t sendNotBefore = 0;
  if (outputBits != lastSent) {
    gCurrentSeq++;
    lastSent = outputBits;
    gNeedSend = true;
  }

  const bool due = gNeedSend || (int32_t)(now - nextSendMs) >= 0;
  if (due && txIdle(now) && (int32_t)(now - sendNotBefore) >= 0) {
    const uint8_t ticket = gTxTicket;
    gTxStartedMs = now;
    if (sendState(outputBits, gCurrentSeq) == ESP_OK) {
      gTxWait = ticket + 1;
      gNeedSend = false;
      nextSendMs = now + RESEND_MS;
    } else {
      sendNotBefore = now + 25;
    }
  }

  drainHellos(now);
  const int count = countReceivers(now);
  const int8_t rssi = smoothRssi(worstRssi(now));

  static int drawnCount = 0;
  static uint8_t drawnInputs = 0;
  static int8_t drawnRssi = -128;
  if (count != drawnCount) {
    drawSender(count, outputBits, rssi);
    drawnCount = count;
    drawnInputs = outputBits;
    drawnRssi = rssi;
  } else {
    if (outputBits != drawnInputs) {
      drawChannels(outputBits);
      drawnInputs = outputBits;
    }
    const int rssiDelta = rssi > drawnRssi ? rssi - drawnRssi : drawnRssi - rssi;
    if (drawnRssi < -120 || rssi < -120 || signalBars(rssi) != signalBars(drawnRssi) || rssiDelta >= 4) {
      drawSignal(rssi);
      drawnRssi = rssi;
    }
  }

  setLight(count > 0 ? 0 : 2);
  delay(1);
}
