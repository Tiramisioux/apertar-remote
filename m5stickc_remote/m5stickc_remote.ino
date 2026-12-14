// Apertar remote for the original M5StickC.
//
// The firmware turns presses into events (A click, B click, B hold) and looks each event up in
// EVENT_ACTIONS below. Today the table is fixed in this file; later Apertar can hand it over, so the
// firmware itself stays the same.
//
//   A click (front button)  record start/stop (as Core's record_toggle: in standby a press wakes)
//   B click (side button)   focus peaking on/off
//   B hold                  battery screen for a few seconds
//   red LED                 lit while the camera records
//
// It talks to Apertar Core's WebUI port over Wi-Fi (HTTP, port 8000): GET /api/buffer and
// GET /api/state to read the camera, POST /api/command to send commands.
//
// Power: CPU at 80 MHz, Wi-Fi max modem sleep (automatic light sleep is tried; the prebuilt cores refuse it), screen
// off after SCREEN_ON_MS, slower polling while idle, and deep sleep (wake with button A) after
// DEEP_SLEEP_AFTER_MS without contact to the camera.
//
// Hardware code (AXP192 power chip, ST7735 screen, buttons) comes from m5stickc-sony-remote-tally.

#include <Arduino.h>
#include <ESPmDNS.h>
#include <HTTPClient.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiMulti.h>
#include <WebServer.h>
#include <Wire.h>
#include <ctype.h>
#include <driver/gpio.h>
#include <esp_pm.h>
#include <esp_sleep.h>
#include <esp_wifi.h>

#if __has_include("config.h")
#include "config.h"
#endif

#ifndef APERTAR_WIFI_SSID
#define APERTAR_WIFI_SSID "SET_ME"
#endif
#ifndef APERTAR_WIFI_PASSWORD
#define APERTAR_WIFI_PASSWORD "SET_ME"
#endif
#ifndef APERTAR_WIFI2_SSID
#define APERTAR_WIFI2_SSID ""
#endif
#ifndef APERTAR_WIFI2_PASSWORD
#define APERTAR_WIFI2_PASSWORD ""
#endif
#ifndef APERTAR_HOST
#define APERTAR_HOST "apertar.local"
#endif
#ifndef APERTAR_PORT
#define APERTAR_PORT 8000
#endif
#ifndef APERTAR_PEAKING_COLOR
#define APERTAR_PEAKING_COLOR "Green"
#endif

namespace {

// ---------------------------------------------------------------- settings

constexpr uint32_t FAST_POLL_ACTIVE_MS = 300;     // record state while the screen is on or recording
constexpr uint32_t FAST_POLL_IDLE_MS = 1000;      // record state while idle
constexpr uint32_t STATE_POLL_MS = 3000;          // full state (standby, peaking)
constexpr uint32_t HTTP_TIMEOUT_MS = 1500;
constexpr uint32_t CONTACT_LOST_MS = 4000;        // no answer this long: the LED goes out
constexpr uint32_t SCREEN_ON_MS = 15000;          // screen stays on this long after a press or a change
constexpr uint32_t MESSAGE_MS = 2500;
constexpr uint32_t BATTERY_SCREEN_MS = 4000;
constexpr uint32_t DEEP_SLEEP_AFTER_MS = 5UL * 60UL * 1000UL;  // no camera this long: deep sleep
constexpr bool AUTO_LIGHT_SLEEP = true;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 25;
constexpr uint32_t BUTTON_LONG_PRESS_MS = 700;
constexpr uint8_t SCREEN_BRIGHTNESS_PERCENT = 40;
constexpr uint16_t BATTERY_EMPTY_MV = 3300;
constexpr uint16_t BATTERY_FULL_MV = 4150;
constexpr uint16_t BATTERY_CAPACITY_MAH = 95;     // original M5StickC (80 on early-2019 units)
constexpr int LOW_BATTERY_MINUTES = 15;           // warn at about this much operating time left

constexpr int BUTTON_A_PIN = 37;
constexpr int BUTTON_B_PIN = 39;
constexpr int REC_LED_PIN = 10;
constexpr int REC_LED_ON = LOW;
constexpr int REC_LED_OFF = HIGH;

constexpr int TFT_MOSI_PIN = 15;
constexpr int TFT_SCLK_PIN = 13;
constexpr int TFT_CS_PIN = 5;
constexpr int TFT_DC_PIN = 23;
constexpr int TFT_RST_PIN = 18;
constexpr int PMU_SDA_PIN = 21;
constexpr int PMU_SCL_PIN = 22;
constexpr uint8_t PMU_I2C_ADDR = 0x34;

constexpr uint16_t COLOR_BLACK = 0x0000;
constexpr uint16_t COLOR_WHITE = 0xFFFF;
constexpr uint16_t COLOR_RED = 0xF800;
constexpr uint16_t COLOR_GREEN = 0x07E0;
constexpr uint16_t COLOR_YELLOW = 0xFFE0;
constexpr uint16_t COLOR_GREY = 0x8410;
constexpr uint16_t COLOR_ORANGE = 0xFD20;
constexpr uint16_t COLOR_BLUE = 0x3B7F;  // light blue, readable on black

// ---------------------------------------------------------------- events and actions

enum class Event : uint8_t { AClick, BClick, BHold, Count };
enum class Action : uint8_t { None, RecordToggle, PeakingToggle, BatteryScreen };

// The one place that says what each press does. Later this table comes from Apertar.
Action EVENT_ACTIONS[static_cast<size_t>(Event::Count)] = {
    Action::RecordToggle,   // A click
    Action::PeakingToggle,  // B click
    Action::BatteryScreen,  // B hold
};

// ---------------------------------------------------------------- shared state (UI task <-> network task)

struct RemoteState {
  bool wifi = false;
  bool camera = false;       // answered within CONTACT_LOST_MS
  bool recording = false;
  bool standby = false;
  bool peaking = false;
  bool peakingKnown = false;
  bool busy = false;
  uint32_t lastContactMs = 0;
  uint32_t changeSeq = 0;    // bumps when recording/peaking/standby change
  char message[24] = {0};
  uint32_t messageAtMs = 0;
};

RemoteState shared;
portMUX_TYPE sharedMux = portMUX_INITIALIZER_UNLOCKED;
QueueHandle_t actionQueue = nullptr;

// Battery facts, sampled on the UI task (the only one that talks to the AXP192), served by the network task.
struct BatteryFacts {
  uint16_t mv = 0;
  float ma = 0;          // discharge current now
  float maAvg = 0;       // 60 s average
  bool usb = false;
  bool charging = false;
};
BatteryFacts battery;
char lightSleepStatus[32] = "off";
bool screenIsOn = true;

RemoteState snapshot() {
  portENTER_CRITICAL(&sharedMux);
  RemoteState copy = shared;
  portEXIT_CRITICAL(&sharedMux);
  return copy;
}

void setMessage(const char *text) {
  portENTER_CRITICAL(&sharedMux);
  strncpy(shared.message, text, sizeof(shared.message) - 1);
  shared.message[sizeof(shared.message) - 1] = 0;
  shared.messageAtMs = millis();
  portEXIT_CRITICAL(&sharedMux);
}

// ---------------------------------------------------------------- hardware (from m5stickc-sony-remote-tally)

class DebouncedButton {
 public:
  DebouncedButton(int pin, bool clickOnPress) : pin_(pin), clickOnPress_(clickOnPress) {}

  void begin() {
    pinMode(pin_, INPUT);
    stable_ = raw();
    lastRaw_ = stable_;
    lastChangeMs_ = millis();
    armed_ = !stable_;  // a button held at boot does not count
  }

  void tick() {
    const uint32_t now = millis();
    const bool r = raw();
    if (r != lastRaw_) {
      lastRaw_ = r;
      lastChangeMs_ = now;
    }
    if (r != stable_ && now - lastChangeMs_ >= BUTTON_DEBOUNCE_MS) {
      stable_ = r;
      if (stable_) {
        pressMs_ = now;
        longReported_ = false;
        if (clickOnPress_ && armed_) click_ = true;
      } else {
        if (armed_ && !clickOnPress_ && !longReported_) click_ = true;
        armed_ = true;
        longReported_ = false;
      }
    }
    if (stable_ && armed_ && !longReported_ && now - pressMs_ >= BUTTON_LONG_PRESS_MS) {
      long_ = true;
      longReported_ = true;
    }
  }

  bool pressed() const { return stable_; }
  bool takeClick() { const bool c = click_; click_ = false; return c; }
  bool takeLong() { const bool l = long_; long_ = false; return l; }

 private:
  bool raw() const { return digitalRead(pin_) == LOW; }
  const int pin_;
  const bool clickOnPress_;
  bool stable_ = false, lastRaw_ = false, armed_ = false, click_ = false, long_ = false, longReported_ = false;
  uint32_t lastChangeMs_ = 0, pressMs_ = 0;
};

class PmuControl {
 public:
  void begin() {
    wire_.begin(PMU_SDA_PIN, PMU_SCL_PIN, 400000);
    writeByte(0x10, 0xFF);
    writeByte(0x28, 0xCC);
    writeByte(0x84, 0xF2);
    writeByte(0x82, 0xFF);
    writeByte(0x33, 0xC0);
    writeByte(0x12, (readByte(0x12) & 0xEF) | 0x4D);
    writeByte(0x36, 0x0C);
    writeByte(0x91, 0xA0);
    writeByte(0x90, 0x02);
    writeByte(0x30, 0x80);
    writeByte(0x39, 0xFC);
    writeByte(0x35, 0xA2);
    writeByte(0x32, 0x46);
    writeByte(0x31, (readByte(0x31) & 0xF8) | (1 << 2));
    backlight(true);
  }

  void backlight(bool on) {
    const uint8_t buf = readByte(0x28);
    if (!on) {
      writeByte(0x28, buf & 0x0F);
      return;
    }
    int mv = map(SCREEN_BRIGHTNESS_PERCENT, 0, 100, 2500, 3200);
    const uint8_t step = mv < 1800 ? 0 : static_cast<uint8_t>((mv - 1800) / 100);
    writeByte(0x28, (buf & 0x0F) | (step << 4));
  }

  uint16_t batteryMillivolts() {
    const uint16_t raw = read12(0x78);
    return raw == 0 ? 0 : static_cast<uint16_t>((static_cast<uint32_t>(raw) * 11 + 5) / 10);
  }
  // Discharge current in mA (AXP192 register 0x7C, 0.5 mA per step).
  float dischargeMilliamps() { return read13(0x7C) * 0.5f; }
  bool charging() { return (readByte(0x01) & 0x40) != 0; }
  bool usbPower() { return (readByte(0x00) & 0x30) != 0; }

 private:
  void writeByte(uint8_t addr, uint8_t data) {
    wire_.beginTransmission(PMU_I2C_ADDR);
    wire_.write(addr);
    wire_.write(data);
    wire_.endTransmission();
  }
  uint8_t readByte(uint8_t addr) {
    wire_.beginTransmission(PMU_I2C_ADDR);
    wire_.write(addr);
    wire_.endTransmission();
    wire_.requestFrom(static_cast<int>(PMU_I2C_ADDR), 1);
    return wire_.available() ? wire_.read() : 0;
  }
  uint16_t read12(uint8_t addr) { return (static_cast<uint16_t>(readByte(addr)) << 4) | (readByte(addr + 1) & 0x0F); }
  uint16_t read13(uint8_t addr) { return (static_cast<uint16_t>(readByte(addr)) << 5) | (readByte(addr + 1) & 0x1F); }
  TwoWire wire_ = TwoWire(1);
};

class StickDisplay {
 public:
  void begin() {
    pinMode(TFT_CS_PIN, OUTPUT);
    pinMode(TFT_DC_PIN, OUTPUT);
    pinMode(TFT_RST_PIN, OUTPUT);
    digitalWrite(TFT_CS_PIN, HIGH);
    digitalWrite(TFT_DC_PIN, HIGH);
    digitalWrite(TFT_RST_PIN, HIGH);
    spi_ = new SPIClass(HSPI);
    spi_->begin(TFT_SCLK_PIN, -1, TFT_MOSI_PIN, TFT_CS_PIN);
    digitalWrite(TFT_RST_PIN, LOW);
    delay(20);
    digitalWrite(TFT_RST_PIN, HIGH);
    delay(150);
    initPanel();
    fill(COLOR_BLACK);
  }

  void sleep(bool on) {
    writeCommand(on ? 0x28 : 0x29);  // display off / on
    writeCommand(on ? 0x10 : 0x11);  // sleep in / out
    if (!on) delay(120);
  }

  void fill(uint16_t color) { rect(0, 0, 160, 80, color); }

  void rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > 160) w = 160 - x;
    if (y + h > 80) h = 80 - y;
    if (w <= 0 || h <= 0) return;
    window(x, y, x + w - 1, y + h - 1);
    begin(true);
    // Byte-swapped as in the verified Sony tally driver: without it the panel shows wrong colours (blue as red).
    const uint16_t panel = static_cast<uint16_t>((color << 8) | (color >> 8));
    const uint8_t hi = panel >> 8, lo = panel & 0xFF;
    for (uint32_t i = 0; i < static_cast<uint32_t>(w) * h; ++i) {
      spi_->transfer(hi);
      spi_->transfer(lo);
    }
    end();
  }

  // 3x5 pixel font, each pixel scale x scale; a character is 4*scale wide.
  void text(int16_t x, int16_t y, const char *s, uint16_t color, uint8_t scale) {
    for (; *s; ++s, x += 4 * scale) {
      uint8_t rows[5];
      glyph(*s, rows);
      for (uint8_t r = 0; r < 5; ++r)
        for (uint8_t c = 0; c < 3; ++c)
          if (rows[r] & (1 << (2 - c))) rect(x + c * scale, y + r * scale, scale, scale, color);
    }
  }

  void centred(int16_t y, const char *s, uint16_t color, uint8_t scale) {
    const int16_t w = static_cast<int16_t>(strlen(s)) * 4 * scale - scale;
    text((160 - w) / 2, y, s, color, scale);
  }

 private:
  void initPanel() {
    writeCommand(0x01); delay(150);
    writeCommand(0x11); delay(255);
    cmd(0xB1, {0x01, 0x2C, 0x2D});
    cmd(0xB2, {0x01, 0x2C, 0x2D});
    cmd(0xB3, {0x01, 0x2C, 0x2D, 0x01, 0x2C, 0x2D});
    cmd(0xB4, {0x07});
    cmd(0xC0, {0xA2, 0x02, 0x84});
    cmd(0xC1, {0xC5});
    cmd(0xC2, {0x0A, 0x00});
    cmd(0xC3, {0x8A, 0x2A});
    cmd(0xC4, {0x8A, 0xEE});
    cmd(0xC5, {0x0E});
    cmd(0x20, {});
    cmd(0x3A, {0x05});
    cmd(0xE0, {0x02, 0x1C, 0x07, 0x12, 0x37, 0x32, 0x29, 0x2D, 0x29, 0x25, 0x2B, 0x39, 0x00, 0x01, 0x03, 0x10});
    cmd(0xE1, {0x03, 0x1D, 0x07, 0x06, 0x2E, 0x2C, 0x29, 0x2D, 0x2E, 0x2E, 0x37, 0x3F, 0x00, 0x00, 0x02, 0x10});
    writeCommand(0x13); delay(10);
    writeCommand(0x29); delay(100);
    cmd(0x36, {0x68});  // landscape, 160 x 80
  }

  void window(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
    const uint16_t xs = x0 + 1, xe = x1 + 1, ys = y0 + 26, ye = y1 + 26;
    cmd(0x2A, {uint8_t(xs >> 8), uint8_t(xs), uint8_t(xe >> 8), uint8_t(xe)});
    cmd(0x2B, {uint8_t(ys >> 8), uint8_t(ys), uint8_t(ye >> 8), uint8_t(ye)});
    writeCommand(0x2C);
  }

  static void glyph(char in, uint8_t r[5]) {
    static const struct { char c; uint8_t rows[5]; } kFont[] = {
        {'A', {2, 5, 7, 5, 5}}, {'B', {6, 5, 6, 5, 6}}, {'C', {3, 4, 4, 4, 3}}, {'D', {6, 5, 5, 5, 6}},
        {'E', {7, 4, 6, 4, 7}}, {'F', {7, 4, 6, 4, 4}}, {'G', {3, 4, 5, 5, 3}}, {'H', {5, 5, 7, 5, 5}},
        {'I', {7, 2, 2, 2, 7}}, {'J', {1, 1, 1, 5, 2}}, {'K', {5, 5, 6, 5, 5}}, {'L', {4, 4, 4, 4, 7}},
        {'M', {5, 7, 7, 5, 5}}, {'N', {5, 7, 7, 7, 5}}, {'O', {2, 5, 5, 5, 2}}, {'P', {6, 5, 6, 4, 4}},
        {'Q', {2, 5, 5, 2, 1}}, {'R', {6, 5, 6, 5, 5}}, {'S', {3, 4, 2, 1, 6}}, {'T', {7, 2, 2, 2, 2}},
        {'U', {5, 5, 5, 5, 7}}, {'V', {5, 5, 5, 5, 2}}, {'W', {5, 5, 7, 7, 5}}, {'X', {5, 5, 2, 5, 5}},
        {'Y', {5, 5, 2, 2, 2}}, {'Z', {7, 1, 2, 4, 7}}, {'0', {7, 5, 5, 5, 7}}, {'1', {2, 6, 2, 2, 7}},
        {'2', {6, 1, 7, 4, 7}}, {'3', {6, 1, 7, 1, 6}}, {'4', {5, 5, 7, 1, 1}}, {'5', {7, 4, 7, 1, 6}},
        {'6', {3, 4, 6, 5, 2}}, {'7', {7, 1, 2, 4, 4}}, {'8', {7, 5, 7, 5, 7}}, {'9', {2, 5, 3, 1, 6}},
        {'-', {0, 0, 7, 0, 0}}, {':', {0, 2, 0, 2, 0}}, {'.', {0, 0, 0, 0, 2}}, {'/', {1, 1, 2, 4, 4}},
        {'?', {6, 1, 2, 0, 2}}, {'%', {5, 1, 2, 4, 5}}, {'+', {0, 2, 7, 2, 0}}, {'!', {2, 2, 2, 0, 2}}, {'_', {0, 0, 0, 0, 7}}, {'#', {5, 7, 5, 7, 5}},
    };
    memset(r, 0, 5);
    const char c = static_cast<char>(toupper(static_cast<unsigned char>(in)));
    for (const auto &g : kFont)
      if (g.c == c) { memcpy(r, g.rows, 5); return; }
  }

  void writeCommand(uint8_t c) { begin(false); spi_->transfer(c); end(); }
  void cmd(uint8_t c, std::initializer_list<uint8_t> data) {
    begin(false);
    spi_->transfer(c);
    if (data.size()) {
      digitalWrite(TFT_DC_PIN, HIGH);
      for (uint8_t v : data) spi_->transfer(v);
    }
    end();
  }
  void begin(bool data) {
    spi_->beginTransaction(SPISettings(27000000, MSBFIRST, SPI_MODE0));
    digitalWrite(TFT_DC_PIN, data ? HIGH : LOW);
    digitalWrite(TFT_CS_PIN, LOW);
  }
  void end() {
    digitalWrite(TFT_CS_PIN, HIGH);
    spi_->endTransaction();
  }
  SPIClass *spi_ = nullptr;
};

DebouncedButton buttonA(BUTTON_A_PIN, true);   // record fires on press, not on release
DebouncedButton buttonB(BUTTON_B_PIN, false);  // click on release, so a hold is not also a click
PmuControl pmu;
StickDisplay screen;

// ---------------------------------------------------------------- network task

WiFiMulti wifiMulti;
IPAddress cameraIp;
bool cameraIpKnown = false;
bool bufferRouteMissing = false;  // upstream builds without GET /api/buffer: use /api/state
bool wasConnected = false;

struct StateScan {
  int recording = -1;  // -1 = not seen, 0 = false, 1 = true
  int standby = -1;
  int peaking = -1;
};

bool configured() { return strcmp(APERTAR_WIFI_SSID, "SET_ME") != 0 && strlen(APERTAR_WIFI_SSID) > 0; }

String baseUrl(const IPAddress &ip) { return "http://" + ip.toString() + ":" + String(APERTAR_PORT); }

// Reads a JSON body as it arrives and keeps the first value of each wanted key. Stops once all are seen.
bool getState(const IPAddress &ip, StateScan &out, bool needPeaking) {
  WiFiClient client;
  HTTPClient http;
  http.setConnectTimeout(HTTP_TIMEOUT_MS);
  http.setTimeout(HTTP_TIMEOUT_MS);
  if (!http.begin(client, baseUrl(ip) + "/api/state")) return false;
  const int code = http.GET();
  if (code != 200) {
    http.end();
    return false;
  }
  static const char *kKeys[3] = {"\"recording\":", "\"standby\":", "\"focus_peaking_enabled\":"};
  int *slots[3] = {&out.recording, &out.standby, &out.peaking};
  char tail[32] = {0};
  size_t tailLen = 0;
  int pending = -1;
  WiFiClient *stream = http.getStreamPtr();
  int remaining = http.getSize();
  const uint32_t started = millis();
  uint8_t buf[256];
  while ((remaining > 0 || remaining == -1) && millis() - started < HTTP_TIMEOUT_MS * 2) {
    const size_t avail = stream->available();
    if (!avail) {
      if (!http.connected()) break;
      delay(2);
      continue;
    }
    const int n = stream->readBytes(buf, avail < sizeof(buf) ? avail : sizeof(buf));
    if (remaining > 0) remaining -= n;
    for (int i = 0; i < n; ++i) {
      const char ch = static_cast<char>(buf[i]);
      if (pending >= 0) {
        if (ch == ' ') continue;
        if (*slots[pending] < 0) *slots[pending] = (ch == 't') ? 1 : 0;
        pending = -1;
      }
      if (tailLen == sizeof(tail) - 1) {
        memmove(tail, tail + 1, tailLen - 1);
        --tailLen;
      }
      tail[tailLen++] = ch;
      tail[tailLen] = 0;
      for (int k = 0; k < 3; ++k) {
        const size_t kl = strlen(kKeys[k]);
        if (tailLen >= kl && memcmp(tail + tailLen - kl, kKeys[k], kl) == 0) pending = k;
      }
    }
    if (out.recording >= 0 && out.standby >= 0 && (!needPeaking || out.peaking >= 0)) break;
  }
  http.end();  // early close is fine: Core sends with MSG_NOSIGNAL and Connection: close
  return out.recording >= 0;
}

// GET /api/buffer: a small reply with "recording". Returns -1 on no answer, -2 if the route is missing.
int getBufferRecording(const IPAddress &ip) {
  WiFiClient client;
  HTTPClient http;
  http.setConnectTimeout(HTTP_TIMEOUT_MS);
  http.setTimeout(HTTP_TIMEOUT_MS);
  if (!http.begin(client, baseUrl(ip) + "/api/buffer")) return -1;
  const int code = http.GET();
  if (code == 404) {
    http.end();
    return -2;
  }
  if (code != 200) {
    http.end();
    return -1;
  }
  const String body = http.getString();
  http.end();
  if (body.indexOf("\"recording\":true") >= 0) return 1;
  if (body.indexOf("\"recording\":false") >= 0) return 0;
  return -1;
}

// POST /api/command. Fills error with Core's error text when the reply is not ok.
bool postCommand(const String &json, String &error) {
  WiFiClient client;
  HTTPClient http;
  http.setConnectTimeout(HTTP_TIMEOUT_MS);
  http.setTimeout(HTTP_TIMEOUT_MS * 2);
  if (!http.begin(client, baseUrl(cameraIp) + "/api/command")) {
    error = "NO CAMERA";
    return false;
  }
  http.addHeader("Content-Type", "application/json");
  const int code = http.POST(json);
  const String reply = code > 0 ? http.getString() : String();
  http.end();
  Serial.printf("POST %s -> %d %s\n", json.c_str(), code, reply.c_str());
  if (code > 0 && reply.indexOf("\"ok\":true") >= 0) return true;
  const int at = reply.indexOf("\"error\":\"");
  if (at >= 0) {
    const int start = at + 9;
    const int stop = reply.indexOf('"', start);
    error = reply.substring(start, stop > start ? stop : reply.length());
  } else {
    error = code > 0 ? "ERROR " + String(code) : "NO CAMERA";
  }
  return false;
}

void noteContact(const StateScan &s) {
  portENTER_CRITICAL(&sharedMux);
  bool changed = false;
  if (s.recording >= 0 && shared.recording != (s.recording == 1)) {
    shared.recording = s.recording == 1;
    changed = true;
  }
  if (s.standby >= 0 && shared.standby != (s.standby == 1)) {
    shared.standby = s.standby == 1;
    changed = true;
  }
  if (s.peaking >= 0 && (!shared.peakingKnown || shared.peaking != (s.peaking == 1))) {
    shared.peaking = s.peaking == 1;
    shared.peakingKnown = true;
    changed = true;
  }
  if (!shared.camera) changed = true;
  shared.camera = true;
  shared.lastContactMs = millis();
  if (changed) ++shared.changeSeq;
  portEXIT_CRITICAL(&sharedMux);
}

bool probe(const IPAddress &ip) {
  StateScan s;
  if (!getState(ip, s, true)) return false;
  noteContact(s);
  return true;
}

// apertar.local by mDNS, a plain name by DNS, an IP as is; on the camera's own hotspot the camera is
// also the gateway, which is tried first there.
bool findCamera() {
  IPAddress ip;
  const String host = APERTAR_HOST;
  if (WiFi.SSID() == APERTAR_WIFI_SSID && probe(WiFi.gatewayIP())) {
    cameraIp = WiFi.gatewayIP();
    return true;
  }
  if (ip.fromString(host)) {
    if (probe(ip)) { cameraIp = ip; return true; }
    return false;
  }
  if (host.endsWith(".local")) {
    ip = MDNS.queryHost(host.substring(0, host.length() - 6), 2000);
  } else if (!WiFi.hostByName(host.c_str(), ip)) {
    ip = IPAddress(0, 0, 0, 0);
  }
  if (ip != IPAddress(0, 0, 0, 0) && probe(ip)) {
    cameraIp = ip;
    return true;
  }
  if (WiFi.SSID() != APERTAR_WIFI_SSID && probe(WiFi.gatewayIP())) {
    cameraIp = WiFi.gatewayIP();
    return true;
  }
  return false;
}

void setBusy(bool busy) {
  portENTER_CRITICAL(&sharedMux);
  shared.busy = busy;
  portEXIT_CRITICAL(&sharedMux);
}

void runAction(Action action) {
  if (action == Action::None || action == Action::BatteryScreen) return;  // local actions
  if (!cameraIpKnown) {
    setMessage("NO CAMERA");
    return;
  }
  setBusy(true);
  StateScan s;
  if (!getState(cameraIp, s, action == Action::PeakingToggle)) {
    setBusy(false);
    setMessage("NO CAMERA");
    return;
  }
  noteContact(s);
  String error;
  bool ok = false;
  if (s.standby == 1) {
    // As a hardware button: in standby a press only wakes the camera.
    ok = postCommand("{\"cmd\":\"user_activity\"}", error);
    setMessage(ok ? "WAKING" : error.c_str());
  } else if (action == Action::RecordToggle) {
    const bool stop = s.recording == 1;
    ok = postCommand(stop ? "{\"cmd\":\"record_stop\"}" : "{\"cmd\":\"record_start\"}", error);
    setMessage(ok ? (stop ? "STOPPED" : "RECORDING") : error.c_str());
  } else if (action == Action::PeakingToggle) {
    const bool on = s.peaking != 1;
    if (on && strlen(APERTAR_PEAKING_COLOR) > 0) {
      String ignored;
      postCommand(String("{\"cmd\":\"set_focus_peaking_color\",\"value\":\"") + APERTAR_PEAKING_COLOR + "\"}", ignored);
    }
    ok = postCommand(String("{\"cmd\":\"set_focus_peaking_enabled\",\"enabled\":\"") + (on ? "true" : "false") + "\"}",
                     error);
    setMessage(ok ? (on ? "PEAKING ON" : "PEAKING OFF") : error.c_str());
  }
  StateScan after;
  if (getState(cameraIp, after, true)) noteContact(after);
  setBusy(false);
}

WebServer statusServer(80);

int batteryPercentOf(uint16_t mv) {
  if (mv == 0) return -1;
  const int p = (static_cast<int>(mv) - BATTERY_EMPTY_MV) * 100 / (BATTERY_FULL_MV - BATTERY_EMPTY_MV);
  return p < 0 ? 0 : (p > 100 ? 100 : p);
}

// GET /status: the remote's own state as JSON, for a person or for Apertar.
void serveStatus() {
  portENTER_CRITICAL(&sharedMux);
  const BatteryFacts b = battery;
  const RemoteState st = shared;
  portEXIT_CRITICAL(&sharedMux);
  const int pct = batteryPercentOf(b.mv);
  const int minutes = (!b.usb && b.maAvg > 1.0f && pct >= 0) ? static_cast<int>(BATTERY_CAPACITY_MAH * pct / 100.0f / b.maAvg * 60.0f) : -1;
  char json[480];
  snprintf(json, sizeof(json),
           "{\"device\":\"apertar-remote\",\"board\":\"m5stickc\",\"battery_mv\":%u,\"battery_percent\":%d,"
           "\"discharge_ma\":%.1f,\"discharge_ma_avg60\":%.1f,\"minutes_left\":%d,\"usb\":%s,\"charging\":%s,"
           "\"uptime_s\":%lu,\"light_sleep\":\"%s\",\"screen\":%s,\"rssi\":%d,\"camera\":%s,\"recording\":%s}",
           b.mv, pct, b.ma, b.maAvg, minutes, b.usb ? "true" : "false", b.charging ? "true" : "false",
           static_cast<unsigned long>(millis() / 1000), lightSleepStatus, screenIsOn ? "true" : "false", WiFi.RSSI(),
           st.camera ? "true" : "false", st.recording ? "true" : "false");
  statusServer.send(200, "application/json", json);
}

void networkTask(void *) {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("apertar-remote");
  // Max modem sleep: the radio wakes every few beacons. Automatic light sleep needs CONFIG_PM_ENABLE,
  // which the prebuilt Arduino cores (M5Stack 2.1.4, Espressif 3.3.10) leave out.
  WiFi.setSleep(WIFI_PS_MAX_MODEM);
  wifiMulti.addAP(APERTAR_WIFI_SSID, APERTAR_WIFI_PASSWORD);
  if (strlen(APERTAR_WIFI2_SSID) > 0) wifiMulti.addAP(APERTAR_WIFI2_SSID, APERTAR_WIFI2_PASSWORD);

  uint32_t lastFast = 0, lastState = 0, lastFind = 0;
  for (;;) {
    if (wifiMulti.run(8000) != WL_CONNECTED) {
      if (wasConnected) Serial.println("Wi-Fi lost");
      wasConnected = false;
      cameraIpKnown = false;
      portENTER_CRITICAL(&sharedMux);
      shared.wifi = false;
      shared.camera = false;
      portEXIT_CRITICAL(&sharedMux);
      Action dropped;
      while (xQueueReceive(actionQueue, &dropped, 0) == pdTRUE) setMessage("NO WIFI");
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    if (!wasConnected) {
      wasConnected = true;
      Serial.printf("Wi-Fi %s, ip %s, gateway %s\n", WiFi.SSID().c_str(), WiFi.localIP().toString().c_str(),
                    WiFi.gatewayIP().toString().c_str());
      MDNS.end();
      MDNS.begin("apertar-remote");
      portENTER_CRITICAL(&sharedMux);
      shared.wifi = true;
      portEXIT_CRITICAL(&sharedMux);
      cameraIpKnown = false;
      lastFind = 0;
      statusServer.on("/status", serveStatus);
      statusServer.begin();
    }
    statusServer.handleClient();
    if (!cameraIpKnown) {
      if (lastFind == 0 || millis() - lastFind > 3000) {
        lastFind = millis();
        cameraIpKnown = findCamera();
        Serial.printf("camera %s\n", cameraIpKnown ? cameraIp.toString().c_str() : "not found");
      }
      Action dropped;
      if (!cameraIpKnown && xQueueReceive(actionQueue, &dropped, pdMS_TO_TICKS(200)) == pdTRUE)
        setMessage("NO CAMERA");
      continue;
    }

    const RemoteState now = snapshot();
    const bool active = now.recording || now.busy || millis() - now.messageAtMs < SCREEN_ON_MS;
    const uint32_t fastEvery = active ? FAST_POLL_ACTIVE_MS : FAST_POLL_IDLE_MS;
    const uint32_t nextFast = lastFast + fastEvery;
    const uint32_t t = millis();
    const uint32_t wait = nextFast > t ? nextFast - t : 0;
    Action action;
    if (xQueueReceive(actionQueue, &action, pdMS_TO_TICKS(wait)) == pdTRUE) {
      runAction(action);
      lastFast = lastState = millis();
      continue;
    }
    lastFast = millis();
    if (bufferRouteMissing || millis() - lastState >= STATE_POLL_MS) {
      lastState = millis();
      StateScan s;
      if (getState(cameraIp, s, true)) noteContact(s);
    } else {
      const int rec = getBufferRecording(cameraIp);
      if (rec == -2) {
        bufferRouteMissing = true;
      } else if (rec >= 0) {
        StateScan s;
        s.recording = rec;
        noteContact(s);
      }
    }
    portENTER_CRITICAL(&sharedMux);
    if (shared.camera && millis() - shared.lastContactMs > CONTACT_LOST_MS) {
      shared.camera = false;
      ++shared.changeSeq;
    }
    portEXIT_CRITICAL(&sharedMux);
    if (!snapshot().camera && millis() - snapshot().lastContactMs > CONTACT_LOST_MS * 3) cameraIpKnown = false;
  }
}

// ---------------------------------------------------------------- screen and power (UI task)

bool screenOn = true;
uint32_t screenOnSinceMs = 0;
uint32_t lastActivityMs = 0;     // last press or camera change
uint32_t lastCameraSeenMs = 0;   // for deep sleep
uint32_t batteryScreenUntilMs = 0;
uint32_t lastBatterySampleMs = 0;
uint32_t lastSeq = 0;
String lastDrawn;

int batteryPercent(uint16_t mv) {
  if (mv == 0) return -1;
  const int p = (static_cast<int>(mv) - BATTERY_EMPTY_MV) * 100 / (BATTERY_FULL_MV - BATTERY_EMPTY_MV);
  return p < 0 ? 0 : (p > 100 ? 100 : p);
}

void wakeScreen() {
  lastActivityMs = millis();
  if (screenOn) return;
  screen.sleep(false);
  pmu.backlight(true);
  screenOn = true;
  lastDrawn = "";
}

void sleepScreen() {
  if (!screenOn) return;
  pmu.backlight(false);
  screen.sleep(true);
  screenOn = false;
}

void drawBatteryScreen() {
  const uint16_t mv = pmu.batteryMillivolts();
  const int pct = batteryPercent(mv);
  const float ma = pmu.dischargeMilliamps();
  const bool usb = pmu.usbPower();
  char line1[24], line2[24], line3[24];
  snprintf(line1, sizeof(line1), pct < 0 ? "NO BATTERY" : "%d%%", pct);
  snprintf(line2, sizeof(line2), "%d.%02dV", mv / 1000, (mv % 1000) / 10);
  if (usb)
    snprintf(line3, sizeof(line3), "%s", pmu.charging() ? "CHARGING" : "USB POWER");
  else if (ma > 1.0f)
    snprintf(line3, sizeof(line3), "%dMA ABOUT %dMIN", static_cast<int>(ma + 0.5f),
             static_cast<int>(95.0f * pct / 100.0f / ma * 60.0f));
  else
    snprintf(line3, sizeof(line3), "BATTERY");
  const String key = String("B") + line1 + line2 + line3;
  if (key == lastDrawn) return;
  lastDrawn = key;
  const uint16_t color = pct >= 0 && pct < 15 ? COLOR_RED : (pct >= 0 && pct < 35 ? COLOR_YELLOW : COLOR_GREEN);
  screen.fill(COLOR_BLACK);
  // battery outline with fill
  screen.rect(30, 6, 92, 34, COLOR_WHITE);
  screen.rect(32, 8, 88, 30, COLOR_BLACK);
  screen.rect(122, 15, 6, 16, COLOR_WHITE);
  if (pct > 0) screen.rect(34, 10, 84 * pct / 100, 26, color);
  screen.centred(48, line1, COLOR_WHITE, 2);
  screen.text(4, 66, line2, COLOR_GREY, 2);
  screen.text(160 - static_cast<int16_t>(strlen(line3)) * 4 - 4, 70, line3, COLOR_GREY, 1);
}

// Searching: which network and port this stick belongs to, and three blue dots filling in turn.
// Each stick is set up for one camera (its hotspot name and WebUI port), so the screen says which.
void drawSearch(const char *title, const String &line1, const String &line2) {
  const uint8_t phase = (millis() / 400) % 4;  // 0..3 dots lit
  const String key = String("S") + title + line1 + line2 + phase;
  if (key == lastDrawn) return;
  const bool full = lastDrawn.length() == 0 || lastDrawn[0] != 'S' ||
                    lastDrawn.substring(0, lastDrawn.length() - 1) != key.substring(0, key.length() - 1);
  lastDrawn = key;
  if (full) {
    screen.fill(COLOR_BLACK);
    screen.text(4, 4, "APERTAR", COLOR_GREY, 1);
    screen.centred(16, title, COLOR_WHITE, 2);
    screen.centred(34, line1.c_str(), COLOR_BLUE, 2);
    screen.centred(52, line2.c_str(), COLOR_GREY, 1);
  }
  for (uint8_t i = 0; i < 3; ++i) screen.rect(62 + i * 14, 64, 8, 8, i < phase ? COLOR_BLUE : COLOR_BLACK);
}

// Operating time left in minutes, from the battery percent and the 60 s average current.
// -1 on USB or before there is a current reading. Without a reading, under 15 % counts as 15 min.
int minutesLeft() {
  portENTER_CRITICAL(&sharedMux);
  const BatteryFacts b = battery;
  portEXIT_CRITICAL(&sharedMux);
  const int pct = batteryPercent(b.mv);
  if (b.usb || pct < 0) return -1;
  if (b.maAvg > 1.0f) return static_cast<int>(BATTERY_CAPACITY_MAH * pct / 100.0f / b.maAvg * 60.0f);
  return pct < 15 ? LOW_BATTERY_MINUTES : -1;
}

void drawMain(const RemoteState &s) {
  if (configured() && !s.wifi) {
    String ssid = APERTAR_WIFI_SSID;
    if (strlen(APERTAR_WIFI2_SSID) > 0) ssid += String(" / ") + APERTAR_WIFI2_SSID;
    if (ssid.length() > 19) ssid = ssid.substring(0, 19);
    drawSearch("LOOKING FOR WIFI", ssid, String(APERTAR_HOST) + " PORT " + String(APERTAR_PORT));
    return;
  }
  if (configured() && !s.camera) {
    drawSearch("LOOKING FOR CAMERA", String("PORT ") + String(APERTAR_PORT), String("ON ") + WiFi.SSID());
    return;
  }
  const char *big;
  uint16_t bigColor, bg = COLOR_BLACK;
  if (!configured()) { big = "EDIT CFG"; bigColor = COLOR_ORANGE; }
  else if (!s.wifi) { big = "NO WIFI"; bigColor = COLOR_ORANGE; }
  else if (!s.camera) { big = "NO CAMERA"; bigColor = COLOR_ORANGE; }
  else if (s.standby) { big = "STANDBY"; bigColor = COLOR_GREY; }
  else if (s.recording) { big = "REC"; bigColor = COLOR_WHITE; bg = COLOR_RED; }
  else { big = "READY"; bigColor = COLOR_GREEN; }

  const char *peak = !s.camera || !s.peakingKnown ? "" : (s.peaking ? "PEAKING ON" : "PEAKING OFF");
  const bool showMessage = s.messageAtMs != 0 && millis() - s.messageAtMs < MESSAGE_MS;
  const String bottom = s.busy ? String("...") : (showMessage ? String(s.message) : String(peak));
  const int left = minutesLeft();
  const bool low = left >= 0 && left <= LOW_BATTERY_MINUTES;
  char lowText[16] = "";
  if (low) snprintf(lowText, sizeof(lowText), "BATT %dMIN", left);

  const String key = String(big) + "|" + bottom + "|" + lowText + (s.peaking ? "P" : "");
  if (key == lastDrawn) return;
  lastDrawn = key;

  screen.fill(bg);
  screen.text(4, 4, "APERTAR", bg == COLOR_RED ? COLOR_WHITE : COLOR_GREY, 1);
  if (low) screen.text(160 - static_cast<int16_t>(strlen(lowText)) * 4 - 4, 4, lowText, bg == COLOR_RED ? COLOR_WHITE : COLOR_RED, 1);
  const uint8_t scale = strlen(big) <= 5 ? 5 : 3;
  screen.centred(scale == 5 ? 22 : 28, big, bigColor, scale);
  const uint16_t bottomColor = showMessage || s.busy ? COLOR_WHITE : (s.peaking ? COLOR_GREEN : COLOR_GREY);
  screen.centred(64, bottom.c_str(), bg == COLOR_RED ? COLOR_WHITE : bottomColor, 2);
}

void goDeepSleep() {
  Serial.println("deep sleep: press A to wake");
  wakeScreen();
  screen.fill(COLOR_BLACK);
  screen.centred(22, "SLEEP", COLOR_GREY, 4);
  screen.centred(60, "PRESS A TO WAKE", COLOR_GREY, 1);
  delay(1500);
  digitalWrite(REC_LED_PIN, REC_LED_OFF);
  pmu.backlight(false);
  screen.sleep(true);
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  esp_sleep_enable_ext0_wakeup(static_cast<gpio_num_t>(BUTTON_A_PIN), 0);
  esp_deep_sleep_start();
}

void enableAutoLightSleep() {
  if (!AUTO_LIGHT_SLEEP) return;
  // Keep the display, LED and power-chip pins as they are while the chip light-sleeps. Without this
  // ESP-IDF switches them to their sleep setting, the screen's reset line floats and the panel goes white.
  for (const int pin : {TFT_MOSI_PIN, TFT_SCLK_PIN, TFT_CS_PIN, TFT_DC_PIN, TFT_RST_PIN, REC_LED_PIN, PMU_SDA_PIN, PMU_SCL_PIN})
    gpio_sleep_sel_dis(static_cast<gpio_num_t>(pin));
  esp_pm_config_esp32_t pm = {};
  pm.max_freq_mhz = 80;
  pm.min_freq_mhz = 80;  // no frequency scaling: at 40 MHz the UART clock shifts and the serial log garbles
  pm.light_sleep_enable = true;
  Serial.flush();  // light sleep cuts off text still in the UART buffer
  const esp_err_t err = esp_pm_configure(&pm);
  snprintf(lightSleepStatus, sizeof(lightSleepStatus), "%s", err == ESP_OK ? "on" : esp_err_to_name(err));
  Serial.printf("automatic light sleep: %s\n", lightSleepStatus);
  Serial.flush();
}

}  // namespace

void setup() {
  Serial.begin(115200);
  setCpuFrequencyMhz(80);
  pinMode(REC_LED_PIN, OUTPUT);
  digitalWrite(REC_LED_PIN, REC_LED_OFF);
  pmu.begin();
  screen.begin();
  buttonA.begin();
  buttonB.begin();
  screenOnSinceMs = lastActivityMs = lastCameraSeenMs = millis();
  Serial.printf("apertar-remote: wifi '%s', host %s:%d\n", APERTAR_WIFI_SSID, APERTAR_HOST, APERTAR_PORT);

  actionQueue = xQueueCreate(4, sizeof(Action));
  if (configured()) {
    enableAutoLightSleep();
    xTaskCreatePinnedToCore(networkTask, "net", 8192, nullptr, 1, nullptr, 0);
  }
  // A wake from deep sleep by button A is a wake, not a record press (A is still down: begin() skips it).
}

void sampleBattery() {
  if (millis() - lastBatterySampleMs < 1000) return;
  lastBatterySampleMs = millis();
  BatteryFacts b;
  b.mv = pmu.batteryMillivolts();
  b.ma = pmu.dischargeMilliamps();
  b.usb = pmu.usbPower();
  b.charging = pmu.charging();
  portENTER_CRITICAL(&sharedMux);
  b.maAvg = battery.maAvg == 0 ? b.ma : battery.maAvg + (b.ma - battery.maAvg) / 60.0f;
  battery = b;
  screenIsOn = screenOn;
  portEXIT_CRITICAL(&sharedMux);
}

bool lowWarned = false;

void loop() {
  sampleBattery();
  {
    const int left = minutesLeft();
    if (left >= 0 && left <= LOW_BATTERY_MINUTES && !lowWarned) {
      lowWarned = true;
      wakeScreen();
      setMessage("BATTERY LOW");
    } else if (left < 0 || left > LOW_BATTERY_MINUTES + 5) {
      lowWarned = false;  // charged, or back on USB
    }
  }
  buttonA.tick();
  buttonB.tick();

  Event fired = Event::Count;
  if (buttonA.takeClick()) fired = Event::AClick;
  if (buttonB.takeClick()) fired = Event::BClick;
  if (buttonB.takeLong()) fired = Event::BHold;

  if (fired != Event::Count) {
    const bool wasDark = !screenOn;
    wakeScreen();
    const Action action = EVENT_ACTIONS[static_cast<size_t>(fired)];
    if (action == Action::BatteryScreen) {
      batteryScreenUntilMs = millis() + BATTERY_SCREEN_MS;
      lastDrawn = "";
    } else if (action != Action::None && !(wasDark && fired != Event::AClick)) {
      // A dark screen: B only lights it. A always acts, so REC works without looking.
      batteryScreenUntilMs = 0;
      if (xQueueSend(actionQueue, &action, 0) != pdTRUE) setMessage("BUSY");
    }
  }

  const RemoteState s = snapshot();
  digitalWrite(REC_LED_PIN, s.camera && s.recording && !s.standby ? REC_LED_ON : REC_LED_OFF);

  if (s.changeSeq != lastSeq) {
    lastSeq = s.changeSeq;
    wakeScreen();
  }
  if (s.camera) lastCameraSeenMs = millis();

  if (screenOn) {
    if (batteryScreenUntilMs && millis() < batteryScreenUntilMs) {
      drawBatteryScreen();
      lastActivityMs = millis();
    } else {
      if (batteryScreenUntilMs) {
        batteryScreenUntilMs = 0;
        lastDrawn = "";
      }
      drawMain(s);
    }
    if (!s.busy && millis() - lastActivityMs > SCREEN_ON_MS) sleepScreen();
  }

  if (configured() && !s.camera && !pmu.usbPower() && millis() - lastCameraSeenMs > DEEP_SLEEP_AFTER_MS) goDeepSleep();

  delay(screenOn ? 10 : 40);  // longer naps with the screen off let the chip light-sleep (PM build)
}
