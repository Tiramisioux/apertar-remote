// Apertar remote for the original M5StickC: one generic firmware, set up from the camera.
//
// Each button (A = front, B = side) gives the gestures of Core's own buttons (ButtonGesture.hpp, after
// Cinemate's SmartButton): press (at once), single, double and triple click (read 0.5 s after the last
// release), and hold (3 s). The stick sends each gesture to the camera; the camera's hardware file
// ([m5_remote] in apertar-hardware.conf, the WebUI's Hardware page) says what it does.
//
// Managed mode (Core knows remote_hello / remote_input):
//   POST {"cmd":"remote_hello", id, name, battery...}  every poll; the reply says the stick's name,
//        whether it is in use, whether the tally LED is on, and recording / standby.
//   POST {"cmd":"remote_input", id, button, gesture}   per gesture; Core runs the assigned action.
//   A stick is in use once the camera has a name for its id. Sticks with the same name share one
//   set of buttons and act together (for example one on the top handle, one on the side handle).
//
// Built-in mode (a camera whose Core answers "unknown command" to remote_hello):
//   A press          record start/stop (as Core's record_toggle: in standby a press wakes)
//   B single click   focus peaking on/off
//   B hold           battery screen for a few seconds
//   red LED          lit while the camera records
//
// Either way it talks to Apertar Core's WebUI port over Wi-Fi (HTTP, port 8000).
//
// Power: CPU at 80 MHz, Wi-Fi max modem sleep (automatic light sleep is tried; the prebuilt cores refuse it), screen
// off after SCREEN_ON_MS, slower polling while idle, and deep sleep (wake with button A) after
// DEEP_SLEEP_AFTER_MS without contact to the camera.
//
// Hardware code (AXP192 power chip, ST7735 screen, buttons) comes from m5stickc-sony-remote-tally.

#include <Arduino.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include <HTTPClient.h>
#include <SPI.h>
#include <WiFi.h>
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
#ifndef APERTAR_REMOTE_NAME
#define APERTAR_REMOTE_NAME "apertar-remote"  // suggested to the camera; the camera's hardware file decides
#endif
#ifndef APERTAR_TALLY
#define APERTAR_TALLY 1  // built-in mode: red LED while recording (managed mode: the camera says)
#endif

#ifndef APERTAR_GROVE
#define APERTAR_GROVE "auto"  // until the camera says: auto, none, buttons, pot, pots, encoder or neorotary4
#endif

#ifndef APERTAR_STAY_AWAKE
#define APERTAR_STAY_AWAKE 0  // 1 = Wi-Fi at full speed all the time (more battery); the camera's setting wins
#endif
#ifndef APERTAR_NEO_INT_PIN
#define APERTAR_NEO_INT_PIN -1  // 36 when the NeoRotary 4's INT is wired to G36 (optional: the knobs are polled)
#endif

#define REMOTE_FIRMWARE "2"

namespace {

// ---------------------------------------------------------------- settings

constexpr uint32_t FAST_POLL_ACTIVE_MS = 300;     // record state while the screen is on or recording
constexpr uint32_t FAST_POLL_TALLY_MS = 1000;     // screen off, recording: the tally goes out within a second
constexpr uint32_t FAST_POLL_IDLE_MS = 2000;      // screen off, not recording: the tally lights within 2 s
constexpr uint32_t STATE_POLL_MS = 3000;          // full state (standby, peaking) while the screen is on
constexpr uint32_t REPORT_EVERY_MS = 60UL * 1000UL;  // battery report to the camera; quiet in between
constexpr uint32_t HTTP_TIMEOUT_MS = 1500;
constexpr uint32_t CONTACT_LOST_MS = 4000;        // no answer this long: the LED goes out
constexpr uint32_t SCREEN_ON_MS = 15000;          // screen stays on this long after a press or a change
constexpr uint32_t MESSAGE_MS = 2500;
constexpr uint32_t BATTERY_SCREEN_MS = 4000;
constexpr uint32_t KNOB_SCREEN_MS = 2500;          // a knob's label and value stay this long after the last turn
constexpr uint32_t DEEP_SLEEP_AFTER_MS = 5UL * 60UL * 1000UL;  // no camera this long: deep sleep
constexpr bool AUTO_LIGHT_SLEEP = true;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 25;
// Core's ButtonGesture timings, so a stick button counts like a GPIO button.
constexpr uint32_t CLICK_WINDOW_MS = 500;   // clicks read this long after the last release
constexpr uint32_t LONG_PRESS_MS = 500;     // a press this long is no click
constexpr uint32_t HOLD_MS = 3000;          // a press this long fires hold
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

// The screen's colours for its background (set in the WebUI): on white, the text is black and the colours darker.
struct Ink {
  uint16_t bg, text, dim, green, blue, orange, yellow, red;
};
constexpr Ink INK_ON_BLACK = {COLOR_BLACK, COLOR_WHITE, COLOR_GREY, COLOR_GREEN, COLOR_BLUE, COLOR_ORANGE, COLOR_YELLOW, COLOR_RED};
constexpr Ink INK_ON_WHITE = {COLOR_WHITE, COLOR_BLACK, 0x6B4D, 0x0480, 0x041F, 0xC2A0, 0xE5A0, COLOR_RED};
Ink ink = INK_ON_BLACK;

// ---------------------------------------------------------------- events and actions

enum class Gesture : uint8_t { Press, Single, Double, Triple, Hold };
const char *const GESTURE_NAMES[] = {"press", "single", "double", "triple", "hold"};

// The inputs this board offers, sent in remote_hello so the camera shows only these. Inputs are named so
// more can follow without a protocol change: Grove or GPIO pins ("g26", "g36": pushes with gestures) and
// potentiometers ("pot0": a value 0..1 in remote_input's value field instead of a gesture).
//
// The Grove port (G32 yellow, G33 white, 3.3 V) takes one of these, set per name on the camera
// (<name>_grove=) or, until the camera says, by APERTAR_GROVE in config.h:
//   none      nothing
//   buttons   two push buttons to GND: inputs g32, g33 (gestures, as a and b)
//   pot       one potentiometer, wiper on G33: input pot0 (value 0..4095)
//   pots      two potentiometers, wipers on G32 and G33: inputs pot0, pot1
//   encoder   a rotary encoder, A on G32, B on G33, common to GND: input enc0 (gestures cw / ccw with steps)
//   auto      (default) an Adafruit NeoRotary 4 (Quad Rotary Encoder, seesaw I2C 0x49) when one is
//             attached: SDA G32, SCL G33. Inputs enc0..enc3, each with turns (cw / ccw) and push gestures.
//             Checked every few seconds; plugged in or out, the camera hears at once.
//   neorotary4  the same, named explicitly
enum class Grove : uint8_t { None, Buttons, Pot, Pots, Encoder, Auto, NeoRotary4 };
const char *const GROVE_NAMES[] = {"none", "buttons", "pot", "pots", "encoder", "auto", "neorotary4"};
constexpr int GROVE_COUNT = 7;
volatile bool neoAttached = false;
volatile bool screenReady = false;  // the panel is set up: light sleep may start  // a NeoRotary 4 answers on the Grove port
constexpr int GROVE_PIN_1 = 32;   // yellow
constexpr int GROVE_PIN_2 = 33;   // white
constexpr int POT_DEADBAND = 32;  // of 4095, as Core's [grove_analog] deadband
constexpr uint32_t POT_SEND_MS = 80;

Grove groveFromName(const String &name, Grove fallback) {
  for (uint8_t i = 0; i < GROVE_COUNT; ++i)
    if (name == GROVE_NAMES[i]) return static_cast<Grove>(i);
  return fallback;
}

const char *inputsFor(Grove g) {
  switch (g) {
    case Grove::Buttons: return "a,b,g32,g33";
    case Grove::Pot: return "a,b,pot0";
    case Grove::Pots: return "a,b,pot0,pot1";
    case Grove::Encoder: return "a,b,enc0";
    case Grove::Auto:
    case Grove::NeoRotary4: return neoAttached ? "a,b,enc0,enc1,enc2,enc3" : "a,b";
    default: return "a,b";
  }
}

enum class InputKind : uint8_t { Gesture, Turn, Value, Refresh };  // Refresh: the screen lit, read the camera now

struct InputEvent {
  char input[6];    // "a", "b", "g32", "g33", "pot0", "pot1", "enc0"
  InputKind kind;
  Gesture gesture;  // kind Gesture
  int16_t amount;   // kind Turn: steps, + = cw, - = ccw; kind Value: 0..4095
};

InputEvent gestureEvent(const char *input, Gesture g) {
  InputEvent e{};
  strncpy(e.input, input, sizeof(e.input) - 1);
  e.kind = InputKind::Gesture;
  e.gesture = g;
  return e;
}

// Built-in mode only: what each gesture does when the camera has no remote settings.
enum class Action : uint8_t { None, RecordToggle, PeakingToggle, BatteryScreen };
Action builtInAction(const InputEvent &e) {
  if (e.kind != InputKind::Gesture) return Action::None;
  if (strcmp(e.input, "a") == 0 && e.gesture == Gesture::Press) return Action::RecordToggle;
  if (strcmp(e.input, "b") == 0 && e.gesture == Gesture::Single) return Action::PeakingToggle;
  if (strcmp(e.input, "b") == 0 && e.gesture == Gesture::Hold) return Action::BatteryScreen;
  return Action::None;
}

// ---------------------------------------------------------------- shared state (UI task <-> network task)

enum class Mode : uint8_t { Unknown, Managed, BuiltIn };

struct RemoteState {
  bool wifi = false;
  bool camera = false;       // answered within CONTACT_LOST_MS
  bool recording = false;
  bool standby = false;
  bool peaking = false;
  bool peakingKnown = false;
  bool busy = false;
  Mode mode = Mode::Unknown;
  bool used = false;         // managed: the camera has a name for this stick
  bool tally = APERTAR_TALLY != 0;
  char name[24] = APERTAR_REMOTE_NAME;
  Grove grove = Grove::None;  // set in setup() from APERTAR_GROVE, then by the camera
  bool stayAwake = APERTAR_STAY_AWAKE != 0;  // Wi-Fi power saving off all the time
  bool dropBlink = true;     // the tally blinks while the take drops frames
  uint32_t dropSeq = 0;      // frames dropped in takes, as the network task counted them
  bool netIdle = false;
  uint32_t lastReportMs = 0;  // last answered remote_hello       // the network task waits for the next report or press (nothing in flight)
  uint32_t lastContactMs = 0;
  uint32_t changeSeq = 0;    // bumps when recording/peaking/standby/name/use change
  uint32_t batterySeq = 0;   // bumps when the camera asks for the battery screen
  uint32_t identifySeq = 0;  // bumps when the WebUI asks the stick to show itself (Identify)
  char message[24] = {0};
  uint32_t messageAtMs = 0;
  uint8_t rotation = 0;      // the screen, set in the WebUI: 0..3 = turned 0/90/180/270 degrees clockwise
  char knobLabel[16] = {0};  // the camera's answer to a turn or press: what changed and its value now
  char knobValue[20] = {0};
  uint8_t knobWidth = 0;     // characters the control's widest value takes (FOCUS 0.23-0.26M: 10), from the camera
  uint32_t knobSeq = 0;
  bool white = false;        // the screen's background, set in the WebUI: black (false) or white
};
char stickId[13] = "";       // the Wi-Fi MAC as 12 hex digits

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

// A debounced button with Core's gestures (src/hardware/ButtonGesture.hpp): press fires on every press, at
// once; releases count as clicks, read CLICK_WINDOW_MS after the last one (1 single, 2 double, 3+ triple);
// a press held LONG_PRESS_MS is no click and clears the count; one held HOLD_MS fires hold.
class GestureButton {
 public:
  explicit GestureButton(int pin) : pin_(pin) {}

  void begin() {
    if (pin_ >= 0) pinMode(pin_, INPUT);
    beginWith(raw());
  }

  void beginWith(bool pressedNow) {
    stable_ = pressedNow;
    lastRaw_ = stable_;
    lastChangeMs_ = millis();
    armed_ = !stable_;  // a button held at boot (the deep-sleep wake) counts from its next press
  }

  // Call every loop; appends the gestures that fired (at most 3) to out, returns how many.
  int tick(Gesture *out) { return update(raw(), out); }

  // The same for a button read some other way (a NeoRotary 4 push over I2C): r = pressed now.
  int update(bool r, Gesture *out) {
    int n = 0;
    const uint32_t now = millis();
    if (r != lastRaw_) {
      lastRaw_ = r;
      lastChangeMs_ = now;
    }
    if (r != stable_ && now - lastChangeMs_ >= BUTTON_DEBOUNCE_MS) {
      stable_ = r;
      if (!armed_) {
        if (!stable_) armed_ = true;
        return 0;
      }
      if (stable_) {
        downAtMs_ = now;
        longPress_ = false;
        holdFired_ = false;
        out[n++] = Gesture::Press;
      } else {
        if (longPress_ || now - downAtMs_ >= LONG_PRESS_MS)
          clicks_ = 0;
        else
          ++clicks_;
        lastReleaseMs_ = now;
      }
    }
    if (!armed_) return n;
    if (stable_) {
      if (!longPress_ && now - downAtMs_ >= LONG_PRESS_MS) {
        longPress_ = true;
        clicks_ = 0;
      }
      if (!holdFired_ && now - downAtMs_ >= HOLD_MS) {
        holdFired_ = true;
        out[n++] = Gesture::Hold;
      }
    } else if (clicks_ > 0 && now - lastReleaseMs_ >= CLICK_WINDOW_MS) {
      out[n++] = clicks_ == 1 ? Gesture::Single : clicks_ == 2 ? Gesture::Double : Gesture::Triple;
      clicks_ = 0;
    }
    return n;
  }

  // The press so far fires nothing more (a press that only lit the screen).
  void consume() {
    clicks_ = 0;
    if (stable_) {
      longPress_ = true;
      holdFired_ = true;
    }
  }

  bool pressed() const { return stable_; }

 private:
  bool raw() const { return pin_ >= 0 && digitalRead(pin_) == LOW; }
  const int pin_;
  bool stable_ = false, lastRaw_ = false, armed_ = false, longPress_ = false, holdFired_ = false;
  int clicks_ = 0;
  uint32_t lastChangeMs_ = 0, downAtMs_ = 0, lastReleaseMs_ = 0;
};

class PmuControl {
 public:
  void begin() {
    wire_.begin(PMU_SDA_PIN, PMU_SCL_PIN, 400000);
    writeByte(0x10, 0xFF);
    writeByte(0x28, 0xCC);
    writeByte(0x84, 0x32);  // ADC at 25 Hz (was 200 Hz): the battery is read once a second
    writeByte(0x82, 0xC0);  // ADCs for battery voltage and current only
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

  // LDO2 drives the backlight. Off: its lowest 1.8 V, below the LED's forward voltage, so the light is out and the
  // panel keeps its settings. (Switched off in register 0x12, the panel lost them: black showed as white on wake.)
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
    fill(ink.bg);
  }

  void sleep(bool on) {
    writeCommand(on ? 0x28 : 0x29);  // display off / on
    writeCommand(on ? 0x10 : 0x11);  // sleep in / out
    if (!on) delay(120);
  }

  // The screen as the viewer sees it: turned rotation x 90 degrees clockwise (1 and 3: 80 x 160, portrait).
  // Drawing is in these coordinates; rect() maps each rectangle onto the 160 x 80 panel.
  void orient(uint8_t rotation) { rot_ = rotation & 3; }
  int16_t width() const { return rot_ & 1 ? 80 : 160; }
  int16_t height() const { return rot_ & 1 ? 160 : 80; }
  bool tall() const { return rot_ & 1; }

  void fill(uint16_t color) { rect(0, 0, width(), height(), color); }

  void rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
    const int16_t lw = width(), lh = height();
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > lw) w = lw - x;
    if (y + h > lh) h = lh - y;
    if (w <= 0 || h <= 0) return;
    int16_t px = x, py = y, pw = w, ph = h;
    switch (rot_) {
      // The stick turned right (1) draws turned left on the panel, and the other way round, so the text stays upright.
      case 1: px = 160 - y - h; py = x; pw = h; ph = w; break;
      case 2: px = 160 - x - w; py = 80 - y - h; break;
      case 3: px = y; py = 80 - x - w; pw = h; ph = w; break;
      default: break;
    }
    window(px, py, px + pw - 1, py + ph - 1);
    begin(true);
    // RGB 565, high byte first (the panel's 16-bit order); BGR is set in MADCTL. With inversion on, the colours come out
    // as drawn (2026-12-15: with it off and the bytes swapped, black showed as white and white as black).
    const uint8_t hi = color >> 8, lo = color & 0xFF;
    for (uint32_t i = 0; i < static_cast<uint32_t>(pw) * ph; ++i) {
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
    text((width() - w) / 2, y, s, color, scale);
  }

  // The largest scale up to maxScale at which text fits in maxWidth (1 when nothing fits).
  static uint8_t fitScale(const char *s, int16_t maxWidth, uint8_t maxScale) {
    return fitScaleFor(static_cast<int16_t>(strlen(s)), maxWidth, maxScale);
  }

  // The same for a text of n characters.
  static uint8_t fitScaleFor(int16_t n, int16_t maxWidth, uint8_t maxScale) {
    for (uint8_t sc = maxScale; sc > 1; --sc)
      if (n * 4 * sc - sc <= maxWidth) return sc;
    return 1;
  }

  // Centred lines from y, wrapped at spaces: the largest scale up to maxScale that needs at most maxLines lines.
  // Returns the y below the last line.
  int16_t wrapped(int16_t y, const String &text, uint16_t color, uint8_t maxScale, uint8_t maxLines) {
    String lines[4];
    uint8_t count = 0, scale = maxScale;
    for (; scale >= 1; --scale) {
      count = wrap(text, (width() - 4 + scale) / (4 * scale), lines, maxLines);
      if (count <= maxLines || scale == 1) break;
    }
    for (uint8_t i = 0; i < count && i < maxLines; ++i, y += 7 * scale) centred(y, lines[i].c_str(), color, scale);
    return y;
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
    cmd(0x21, {});  // inversion on: this panel shows black as white without it (as TFT_eSPI's 160x80 green-tab init)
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
        {'6', {7, 4, 7, 5, 7}}, {'7', {7, 1, 2, 4, 4}}, {'8', {7, 5, 7, 5, 7}}, {'9', {7, 5, 7, 1, 7}},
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
  // Greedy word wrap at perLine characters (a longer word is cut). Returns the number of lines it needs.
  static uint8_t wrap(const String &text, int perLine, String *out, uint8_t maxOut) {
    uint8_t count = 0;
    String line;
    int at = 0;
    const int n = text.length();
    while (at < n) {
      while (at < n && text[at] == ' ') ++at;
      if (at >= n) break;
      int end = text.indexOf(' ', at);
      if (end < 0) end = n;
      String word = text.substring(at, end);
      at = end;
      while (static_cast<int>(word.length()) > perLine) {  // a word wider than the line: cut it
        if (line.length()) { if (count < maxOut) out[count] = line; ++count; line = ""; }
        if (count < maxOut) out[count] = word.substring(0, perLine);
        ++count;
        word = word.substring(perLine);
      }
      if (!word.length()) continue;
      if (line.length() && static_cast<int>(line.length() + 1 + word.length()) > perLine) {
        if (count < maxOut) out[count] = line;
        ++count;
        line = "";
      }
      line += line.length() ? " " + word : word;
    }
    if (line.length()) { if (count < maxOut) out[count] = line; ++count; }
    return count;
  }

  SPIClass *spi_ = nullptr;
  uint8_t rot_ = 0;
};

GestureButton buttonA(BUTTON_A_PIN);
GestureButton buttonB(BUTTON_B_PIN);
PmuControl pmu;
StickDisplay screen;

// ---------------------------------------------------------------- network task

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
int getBufferRecording(const IPAddress &ip, long *dropped = nullptr) {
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
  if (dropped) {
    const int at = body.indexOf("\"recording_dropped_frames\":");
    *dropped = at < 0 ? -1 : body.substring(at + 27).toInt();
  }
  if (body.indexOf("\"recording\":true") >= 0) return 1;
  if (body.indexOf("\"recording\":false") >= 0) return 0;
  return -1;
}

// POST /api/command. reply gets Core's whole reply; error gets its error text when the reply is not ok.
bool postCommand(const String &json, String &error, String *replyOut = nullptr) {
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
  if (replyOut) *replyOut = reply;
  if (code > 0 && reply.indexOf("\"ok\":true") >= 0) return true;
  Serial.printf("POST %s -> %d %s\n", json.c_str(), code, reply.c_str());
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

// Small reply readers: the first "key":true/false, or "key":"text". -1 / false when the key is missing.
int jsonBool(const String &body, const char *key) {
  const String k = String("\"") + key + "\":";
  int at = body.indexOf(k);
  if (at < 0) return -1;
  at += k.length();
  while (at < static_cast<int>(body.length()) && body[at] == ' ') ++at;
  if (body.startsWith("true", at) || body.startsWith("\"true\"", at)) return 1;
  if (body.startsWith("false", at) || body.startsWith("\"false\"", at)) return 0;
  return -1;
}

// "key":123 or "key":"123"; fallback when the key is missing.
int jsonInt(const String &body, const char *key, int fallback) {
  const String k = String("\"") + key + "\":";
  int at = body.indexOf(k);
  if (at < 0) return fallback;
  at += k.length();
  while (at < static_cast<int>(body.length()) && (body[at] == ' ' || body[at] == '"')) ++at;
  if (at >= static_cast<int>(body.length()) || !(isdigit(body[at]) || body[at] == '-')) return fallback;
  return body.substring(at).toInt();
}

bool jsonString(const String &body, const char *key, String &out) {
  const String k = String("\"") + key + "\":\"";
  const int at = body.indexOf(k);
  if (at < 0) return false;
  const int start = at + k.length();
  const int stop = body.indexOf('"', start);
  if (stop < 0) return false;
  out = body.substring(start, stop);
  return true;
}

String upper(String text) {
  text.toUpperCase();
  return text;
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

int batteryPercentOf(uint16_t mv) {
  if (mv == 0) return -1;
  const int p = (static_cast<int>(mv) - BATTERY_EMPTY_MV) * 100 / (BATTERY_FULL_MV - BATTERY_EMPTY_MV);
  return p < 0 ? 0 : (p > 100 ? 100 : p);
}

// The draw measured on battery, kept in flash: on USB the stick reports how long it would run on battery from it.
// Until it has run on battery for a few minutes, a rough figure for light sleep with the screen mostly off.
constexpr float DEFAULT_BATTERY_MA = 30.0f;
float rememberedMa = 0;  // 0: not measured yet

// Approximate minutes on battery at the remembered draw (on USB too); -1 without a battery reading.
int minutesOnBatteryOf(const BatteryFacts &b) {
  const int pct = batteryPercentOf(b.mv);
  if (pct < 0) return -1;
  const float ma = rememberedMa > 1.0f ? rememberedMa : DEFAULT_BATTERY_MA;
  return static_cast<int>(BATTERY_CAPACITY_MAH * pct / 100.0f / ma * 60.0f);
}

int minutesLeftOf(const BatteryFacts &b) {
  const int pct = batteryPercentOf(b.mv);
  if (b.usb || pct < 0) return -1;
  if (b.maAvg > 1.0f) return static_cast<int>(BATTERY_CAPACITY_MAH * pct / 100.0f / b.maAvg * 60.0f);
  return pct < 15 ? LOW_BATTERY_MINUTES : -1;
}

// What is on the Grove port, for the camera: the setting, or "neorotary4" once auto found one.
const char *groveReport(Grove g) {
  if (g == Grove::Auto) return neoAttached ? "neorotary4" : "auto";
  return GROVE_NAMES[static_cast<int>(g)];
}

// remote_hello: who this stick is and how its battery is; the reply says its name, whether it is in use,
// the tally, the Grove setup and the camera's state. Core without the command: built-in mode.
bool sendHelloOk() {
  portENTER_CRITICAL(&sharedMux);
  const BatteryFacts b = battery;
  const Grove grove = shared.grove;
  const bool stayAwakeNow = shared.stayAwake;
  portEXIT_CRITICAL(&sharedMux);
  char json[440];
  snprintf(json, sizeof(json),
           "{\"cmd\":\"remote_hello\",\"id\":\"%s\",\"name\":\"%s\",\"board\":\"m5stickc\",\"firmware\":\"%s\","
           "\"inputs\":\"%s\",\"grove\":\"%s\",\"ip\":\"%s\",\"rssi\":\"%d\",\"battery_mv\":\"%u\","
           "\"battery_percent\":\"%d\",\"minutes_left\":\"%d\",\"usb\":\"%s\",\"charging\":\"%s\",\"stay_awake\":\"%s\"}",
           stickId, APERTAR_REMOTE_NAME, REMOTE_FIRMWARE, inputsFor(grove), groveReport(grove),
           WiFi.localIP().toString().c_str(), WiFi.RSSI(), b.mv, batteryPercentOf(b.mv), b.usb ? minutesOnBatteryOf(b) : minutesLeftOf(b),
           b.usb ? "true" : "false", b.charging ? "true" : "false", stayAwakeNow ? "true" : "false");
  String error, reply;
  const bool ok = postCommand(json, error, &reply);
  if (!ok) {
    String lower = error;
    lower.toLowerCase();
    if (lower.indexOf("unknown") >= 0 || lower.indexOf("unsupported") >= 0) {
      portENTER_CRITICAL(&sharedMux);
      if (shared.mode != Mode::BuiltIn) ++shared.changeSeq;
      shared.mode = Mode::BuiltIn;
      shared.used = true;
      shared.tally = APERTAR_TALLY != 0;
      portEXIT_CRITICAL(&sharedMux);
      Serial.println("camera has no remote settings: built-in buttons");
      return true;
    }
    return error != "NO CAMERA" && !error.startsWith("ERROR");
  }
  StateScan s;
  s.recording = jsonBool(reply, "recording");
  s.standby = jsonBool(reply, "standby");
  s.peaking = jsonBool(reply, "focus_peaking_enabled");
  String name, groveName;
  const bool hasName = jsonString(reply, "name", name);
  const bool hasGrove = jsonString(reply, "grove", groveName);
  const int used = jsonBool(reply, "used");
  const int tally = jsonBool(reply, "tally");
  const int stayAwake = jsonBool(reply, "stay_awake");
  const int dropBlink = jsonBool(reply, "drop_blink");
  const int rotation = jsonInt(reply, "screen_rotation", -1);
  String background;
  const bool hasBackground = jsonString(reply, "screen_background", background);
  portENTER_CRITICAL(&sharedMux);
  bool changed = shared.mode != Mode::Managed;
  shared.mode = Mode::Managed;
  if (used >= 0 && shared.used != (used == 1)) { shared.used = used == 1; changed = true; }
  if (tally >= 0) shared.tally = tally == 1;
  if (stayAwake >= 0) shared.stayAwake = stayAwake == 1;
  if (dropBlink >= 0) shared.dropBlink = dropBlink == 1;
  if (rotation >= 0) shared.rotation = static_cast<uint8_t>((rotation / 90) & 3);
  if (hasBackground) shared.white = background == "white";
  if (hasName && name != shared.name) {
    strncpy(shared.name, name.c_str(), sizeof(shared.name) - 1);
    shared.name[sizeof(shared.name) - 1] = 0;
    changed = true;
  }
  if (hasGrove) shared.grove = groveFromName(groveName, shared.grove);
  // Queued in the WebUI for this stick's next hello: the battery screen, or Identify.
  String local;
  if (jsonString(reply, "local", local)) {
    if (local == "battery") ++shared.batterySeq;
    else if (local == "identify") ++shared.identifySeq;
  }
  shared.lastReportMs = millis();
  if (changed) ++shared.changeSeq;
  portEXIT_CRITICAL(&sharedMux);
  noteContact(s);
  return true;
}

void sendHello() { sendHelloOk(); }

// The camera stopped answering: search again (the next camera may be another build).
void markLost() {
  cameraIpKnown = false;
  portENTER_CRITICAL(&sharedMux);
  if (shared.camera) ++shared.changeSeq;
  shared.camera = false;
  shared.mode = Mode::Unknown;
  portEXIT_CRITICAL(&sharedMux);
}

// Built-in mode: the first firmware's buttons, from a fresh /api/state read.
void runBuiltIn(Action action) {
  if (action == Action::None || action == Action::BatteryScreen) return;  // battery: the UI task shows it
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

// Managed mode: Core looks the input up under the stick's name and runs it. The reply may carry a short
// text for the screen ("text") and a stick-side action ("local":"battery").
void runManaged(const InputEvent &e) {
  char json[200];
  if (e.kind == InputKind::Gesture)
    snprintf(json, sizeof(json), "{\"cmd\":\"remote_input\",\"id\":\"%s\",\"input\":\"%s\",\"gesture\":\"%s\"}", stickId,
             e.input, GESTURE_NAMES[static_cast<int>(e.gesture)]);
  else if (e.kind == InputKind::Turn)
    snprintf(json, sizeof(json), "{\"cmd\":\"remote_input\",\"id\":\"%s\",\"input\":\"%s\",\"gesture\":\"%s\",\"steps\":\"%d\"}",
             stickId, e.input, e.amount >= 0 ? "cw" : "ccw", abs(e.amount));
  else
    snprintf(json, sizeof(json), "{\"cmd\":\"remote_input\",\"id\":\"%s\",\"input\":\"%s\",\"value\":\"%d\"}", stickId,
             e.input, e.amount);
  const bool quiet = e.kind != InputKind::Gesture;  // turns and pots: no "..." on the screen
  if (!quiet) setBusy(true);
  String error, reply;
  const uint32_t sentMs = millis();
  const bool ok = postCommand(json, error, &reply);
  Serial.printf("%s %s: %s in %lu ms\n", e.input, e.kind == InputKind::Gesture ? GESTURE_NAMES[static_cast<int>(e.gesture)] : "turn",
                ok ? "answered" : error.c_str(), static_cast<unsigned long>(millis() - sentMs));
  String text, local, label, value;
  if (ok && jsonString(reply, "local", local) && local == "battery") {
    portENTER_CRITICAL(&sharedMux);
    ++shared.batterySeq;
    portEXIT_CRITICAL(&sharedMux);
  }
  if (!ok) {
    setMessage(upper(error).c_str());
  } else if (jsonString(reply, "label", label) && label.length() > 0) {
    // What the knob or button changed and its value now (ISO 800): its own screen while turning.
    jsonString(reply, "value", value);
    const int width = jsonInt(reply, "value_width", 0);
    label = upper(label);
    value = upper(value);
    portENTER_CRITICAL(&sharedMux);
    strncpy(shared.knobLabel, label.c_str(), sizeof(shared.knobLabel) - 1);
    shared.knobLabel[sizeof(shared.knobLabel) - 1] = 0;
    strncpy(shared.knobValue, value.c_str(), sizeof(shared.knobValue) - 1);
    shared.knobValue[sizeof(shared.knobValue) - 1] = 0;
    shared.knobWidth = static_cast<uint8_t>(constrain(width, 0, 19));
    ++shared.knobSeq;
    portEXIT_CRITICAL(&sharedMux);
  } else if (jsonString(reply, "text", text) && text.length() > 0) {
    setMessage(upper(text).c_str());
  }
  // The state after a press; turns go on at once (the next poll or report brings the state).
  if (!quiet) {
    sendHello();
    setBusy(false);
  }
}

void handleInput(const InputEvent &e) {
  if (e.kind == InputKind::Refresh) {
    if (snapshot().mode == Mode::BuiltIn) {
      StateScan s;
      if (getState(cameraIp, s, true)) noteContact(s);
    } else {
      sendHello();
    }
    return;
  }
  if (snapshot().mode == Mode::Unknown) sendHello();
  const RemoteState s = snapshot();
  if (s.mode == Mode::BuiltIn) {
    runBuiltIn(builtInAction(e));
  } else if (s.mode == Mode::Managed) {
    if (s.used)
      runManaged(e);
    else if (e.kind == InputKind::Gesture)
      setMessage("NAME IT IN WEBUI");
  } else {
    setMessage("NO CAMERA");
  }
}

WebServer statusServer(80);

// GET /status: the remote's own state as JSON, for a person or for Apertar.
void serveStatus() {
  portENTER_CRITICAL(&sharedMux);
  const BatteryFacts b = battery;
  const RemoteState st = shared;
  portEXIT_CRITICAL(&sharedMux);
  const int pct = batteryPercentOf(b.mv);
  static const char *const kModes[] = {"unknown", "managed", "built-in"};
  char json[720];
  snprintf(json, sizeof(json),
           "{\"device\":\"apertar-remote\",\"board\":\"m5stickc\",\"firmware\":\"%s\",\"id\":\"%s\",\"name\":\"%s\","
           "\"mode\":\"%s\",\"used\":%s,\"tally\":%s,\"grove\":\"%s\",\"inputs\":\"%s\",\"battery_mv\":%u,"
           "\"battery_percent\":%d,\"discharge_ma\":%.1f,\"discharge_ma_avg60\":%.1f,\"minutes_left\":%d,\"usb\":%s,"
           "\"charging\":%s,\"uptime_s\":%lu,\"light_sleep\":\"%s\",\"screen\":%s,\"rssi\":%d,\"camera\":%s,"
           "\"recording\":%s,\"stay_awake\":%s}",
           REMOTE_FIRMWARE, stickId, st.name, kModes[static_cast<int>(st.mode)], st.used ? "true" : "false",
           st.tally ? "true" : "false", groveReport(st.grove), inputsFor(st.grove), b.mv, pct, b.ma,
           b.maAvg, b.usb ? minutesOnBatteryOf(b) : minutesLeftOf(b), b.usb ? "true" : "false", b.charging ? "true" : "false",
           static_cast<unsigned long>(millis() / 1000), lightSleepStatus, screenIsOn ? "true" : "false", WiFi.RSSI(),
           st.camera ? "true" : "false", st.recording ? "true" : "false", st.stayAwake ? "true" : "false");
  statusServer.send(200, "application/json", json);
}

void enableAutoLightSleep();

// Fast radio: Wi-Fi power saving off while someone uses the stick (a press, or the screen lit), and 3 s after.
// With power saving on, the camera's hotspot holds every packet for the stick until the next beacon it listens
// to (DTIM 2: up to about 0.2 s per round trip, and an HTTP request takes several). Off, a press reaches Core in
// a few tens of ms; between uses the chip light-sleeps and stays on the network.
constexpr uint32_t FAST_RADIO_MS = 3000;
bool fastRadio = false;
uint32_t fastRadioUntilMs = 0;

void radioFast() {
  if (!fastRadio) {
    esp_wifi_set_ps(WIFI_PS_NONE);
    fastRadio = true;
  }
  fastRadioUntilMs = millis() + FAST_RADIO_MS;
}

void radioQuietWhenDone() {
  if (fastRadio && static_cast<int32_t>(millis() - fastRadioUntilMs) >= 0) {
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
    fastRadio = false;
  }
}

// Fast join: the network, channel and access point of the last join, in RTC memory (kept through deep sleep) and
// flash (kept through power off). A join to a known channel and BSSID skips the scan of every channel that
// WiFiMulti made before each attempt (2-3 s): about 0.5 s from the start of the join to the access point.
// When it fails, each configured network is joined the normal way.
RTC_DATA_ATTR uint8_t joinedBssid[6];
RTC_DATA_ATTR int32_t joinedChannel = 0;
RTC_DATA_ATTR int8_t joinedNet = -1;
Preferences wifiStore;

bool waitJoined(uint32_t ms) {
  const uint32_t start = millis();
  while (millis() - start < ms) {
    if (WiFi.status() == WL_CONNECTED) return true;
    vTaskDelay(pdMS_TO_TICKS(50));
  }
  return false;
}

void rememberJoin(int8_t net) {
  const uint8_t *bssid = WiFi.BSSID();
  const int32_t channel = WiFi.channel();
  if (!bssid || channel <= 0) return;
  if (net == joinedNet && channel == joinedChannel && memcmp(bssid, joinedBssid, 6) == 0) return;
  joinedNet = net;
  joinedChannel = channel;
  memcpy(joinedBssid, bssid, 6);
  wifiStore.putChar("net", net);
  wifiStore.putInt("ch", channel);
  wifiStore.putBytes("bssid", joinedBssid, 6);
}

bool joinWifi() {
  const char *ssids[2] = {APERTAR_WIFI_SSID, APERTAR_WIFI2_SSID};
  const char *passwords[2] = {APERTAR_WIFI_PASSWORD, APERTAR_WIFI2_PASSWORD};
  const int8_t nets = strlen(APERTAR_WIFI2_SSID) > 0 ? 2 : 1;
  const uint32_t started = millis();
  if (joinedNet >= 0 && joinedNet < nets && joinedChannel > 0) {
    WiFi.begin(ssids[joinedNet], passwords[joinedNet], joinedChannel, joinedBssid);
    // A join to a known access point with DHCP takes about 1.5 s. After a restart without a goodbye (reset, power
    // button) the camera's hotspot keeps the old session for about 40 s and lets a new join wait meanwhile.
    if (waitJoined(3000)) {
      Serial.printf("Wi-Fi joined in %lu ms (known channel %ld)\n", static_cast<unsigned long>(millis() - started),
                    static_cast<long>(joinedChannel));
      return true;
    }
    WiFi.disconnect();
  }
  for (int8_t i = 0; i < nets; ++i) {
    WiFi.begin(ssids[i], passwords[i]);
    if (waitJoined(6000)) {
      rememberJoin(i);
      Serial.printf("Wi-Fi joined in %lu ms (scan)\n", static_cast<unsigned long>(millis() - started));
      return true;
    }
    WiFi.disconnect();
  }
  return false;
}

void networkTask(void *) {
  WiFi.persistent(false);  // the credentials come from config.h; no flash write at each join
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(APERTAR_REMOTE_NAME);
  // Min modem sleep: the radio wakes at every DTIM beacon. Max modem sleep (wake every few beacons) with a
  // stick silent between reports crashed the Pi 5's Wi-Fi firmware in hotspot mode three times in 12 minutes
  // on 2026-12-14 (brcmf_fw_crashed, BCM43455 7.45.265); firmware 1, polling every second, had none in a week.
  // Automatic light sleep needs CONFIG_PM_ENABLE, which the prebuilt Arduino cores leave out.
  WiFi.setSleep(WIFI_PS_MIN_MODEM);
  wifiStore.begin("wifi", false);
  if (joinedChannel <= 0) {  // a power-on start: RTC memory is empty, flash has the last join
    joinedNet = wifiStore.getChar("net", -1);
    joinedChannel = wifiStore.getInt("ch", 0);
    if (wifiStore.getBytes("bssid", joinedBssid, 6) != 6) joinedChannel = 0;
  }

  uint32_t lastFast = 0, lastState = 0, lastFind = 0, lastReport = 0;
  for (;;) {
    if (WiFi.status() != WL_CONNECTED && !joinWifi()) {
      if (wasConnected) Serial.println("Wi-Fi lost");
      wasConnected = false;
      cameraIpKnown = false;
      portENTER_CRITICAL(&sharedMux);
      shared.wifi = false;
      shared.camera = false;
      portEXIT_CRITICAL(&sharedMux);
      InputEvent dropped;
      while (xQueueReceive(actionQueue, &dropped, 0) == pdTRUE)
        if (dropped.kind == InputKind::Gesture) setMessage("NO WIFI");
      vTaskDelay(pdMS_TO_TICKS(300));
      continue;
    }
    if (!wasConnected) {
      wasConnected = true;
      Serial.printf("Wi-Fi %s, ip %s, gateway %s\n", WiFi.SSID().c_str(), WiFi.localIP().toString().c_str(),
                    WiFi.gatewayIP().toString().c_str());
      // Light sleep from here on: the chip sleeps between Wi-Fi beacons and stays on the network.
      static bool sleepOn = false;
      if (!sleepOn) {
        sleepOn = true;
        while (!screenReady) vTaskDelay(pdMS_TO_TICKS(10));  // the panel's pins set up first (else it can go white)
        enableAutoLightSleep();
      }
      MDNS.end();
      MDNS.begin(APERTAR_REMOTE_NAME);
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
        if (cameraIpKnown) {
          sendHello();
          lastReport = millis();
        }
      }
      InputEvent dropped;
      if (!cameraIpKnown && xQueueReceive(actionQueue, &dropped, pdMS_TO_TICKS(200)) == pdTRUE &&
          dropped.kind == InputKind::Gesture)
        setMessage("NO CAMERA");
      continue;
    }

    const RemoteState now = snapshot();
    portENTER_CRITICAL(&sharedMux);
    const bool screenLit = screenIsOn;
    portEXIT_CRITICAL(&sharedMux);
    // Power saving stays on while the screen is merely lit (each poll waits for a beacon, under 0.2 s); presses
    // turn it off for 3 s (radioFast in the input path), stay awake for good.
    if (now.stayAwake) radioFast();
    radioQuietWhenDone();
    // Live only while someone looks or the tally needs it; otherwise quiet until the next report or press.
    const bool live = screenLit || now.busy || (now.tally && now.used);
    const uint32_t t = millis();
    uint32_t wait;
    if (live) {
      const uint32_t every = screenLit ? FAST_POLL_ACTIVE_MS : (now.recording ? FAST_POLL_TALLY_MS : FAST_POLL_IDLE_MS);
      wait = lastFast + every > t ? lastFast + every - t : 0;
    } else {
      wait = lastReport + REPORT_EVERY_MS > t ? lastReport + REPORT_EVERY_MS - t : 0;
    }
    if (fastRadio) wait = min(wait, fastRadioUntilMs > t ? fastRadioUntilMs - t : 0);
    InputEvent input;
    if (!live) {
      portENTER_CRITICAL(&sharedMux);
      shared.netIdle = true;
      portEXIT_CRITICAL(&sharedMux);
    }
    const bool got = xQueueReceive(actionQueue, &input, pdMS_TO_TICKS(wait)) == pdTRUE;
    portENTER_CRITICAL(&sharedMux);
    shared.netIdle = false;
    portEXIT_CRITICAL(&sharedMux);
    if (got) {
      radioFast();
      const bool knob = input.kind == InputKind::Turn || input.kind == InputKind::Value;
      if (knob) {
        // Turns that queued while the last one was on its way go as one: the steps added up, the newest pot value.
        InputEvent next;
        while (xQueuePeek(actionQueue, &next, 0) == pdTRUE && next.kind == input.kind &&
               strcmp(next.input, input.input) == 0 && xQueueReceive(actionQueue, &next, 0) == pdTRUE)
          input.amount = input.kind == InputKind::Turn ? static_cast<int16_t>(constrain(input.amount + next.amount, -100, 100))
                                                       : next.amount;
      }
      handleInput(input);
      lastFast = lastState = millis();
      if (now.mode == Mode::Managed && !knob) lastReport = millis();  // runManaged ended with a hello
      continue;
    }
    lastFast = millis();
    const bool reportDue = millis() - lastReport >= REPORT_EVERY_MS;
    if (now.mode == Mode::BuiltIn && reportDue) {
      // Built-in mode asks again at each report: after a Core update with remote_hello, the stick switches to
      // managed within a minute (an unknown command keeps it built-in; no answer: search again).
      lastReport = lastState = millis();
      if (!sendHelloOk()) markLost();
    } else if (now.mode != Mode::BuiltIn && (reportDue || (screenLit && millis() - lastState >= STATE_POLL_MS))) {
      // remote_hello: the battery report (every REPORT_EVERY_MS), and name/use/state while the screen is on.
      lastReport = lastState = millis();
      if (!sendHelloOk()) markLost();
    } else if (!live) {
      // quiet until the next report or press
    } else if (now.mode == Mode::BuiltIn && (bufferRouteMissing || (screenLit && millis() - lastState >= STATE_POLL_MS))) {
      lastState = millis();
      StateScan s;
      if (getState(cameraIp, s, true)) noteContact(s);
    } else {
      long dropped = -1;
      const int rec = getBufferRecording(cameraIp, &dropped);
      // Dropped frames in the take: Core's count since the take began (it starts again at 0 with each take).
      static long lastDropped = -1;
      if (dropped >= 0) {
        if (rec == 1 && lastDropped >= 0 && dropped > lastDropped) {
          portENTER_CRITICAL(&sharedMux);
          shared.dropSeq += static_cast<uint32_t>(dropped - lastDropped);
          portEXIT_CRITICAL(&sharedMux);
        }
        lastDropped = dropped;
      }
      if (rec == -2) {
        bufferRouteMissing = true;
      } else if (rec >= 0) {
        StateScan s;
        s.recording = rec;
        noteContact(s);
      }
    }
    if (live) {
      portENTER_CRITICAL(&sharedMux);
      if (shared.camera && millis() - shared.lastContactMs > CONTACT_LOST_MS) {
        shared.camera = false;
        ++shared.changeSeq;
      }
      portEXIT_CRITICAL(&sharedMux);
      if (!snapshot().camera && millis() - snapshot().lastContactMs > CONTACT_LOST_MS * 3) markLost();
    }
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
  const uint16_t color = pct >= 0 && pct < 15 ? ink.red : (pct >= 0 && pct < 35 ? ink.yellow : ink.green);
  screen.fill(ink.bg);
  if (screen.tall()) {
    screen.rect(8, 24, 56, 28, ink.text);
    screen.rect(10, 26, 52, 24, ink.bg);
    screen.rect(64, 32, 5, 12, ink.text);
    if (pct > 0) screen.rect(12, 28, 48 * pct / 100, 20, color);
    screen.centred(66, line1, ink.text, StickDisplay::fitScale(line1, 76, 2));
    screen.centred(88, line2, ink.dim, 2);
    screen.wrapped(110, line3, ink.dim, 1, 3);
    return;
  }
  // battery outline with fill
  screen.rect(30, 6, 92, 34, ink.text);
  screen.rect(32, 8, 88, 30, ink.bg);
  screen.rect(122, 15, 6, 16, ink.text);
  if (pct > 0) screen.rect(34, 10, 84 * pct / 100, 26, color);
  screen.centred(48, line1, ink.text, 2);
  screen.text(4, 66, line2, ink.dim, 2);
  screen.text(160 - static_cast<int16_t>(strlen(line3)) * 4 - 4, 70, line3, ink.dim, 1);
}

// Top right on every screen: a battery symbol filled to the charge (blue while charging) and the time it runs
// on battery as h:mm (on USB: from the draw measured earlier). Red text: about LOW_BATTERY_MINUTES left.
struct BatteryBadge {
  int pct = -1;
  int minutes = -1;
  bool charging = false;
  bool low = false;
  String key() const { return String(pct < 0 ? -1 : pct / 5) + "/" + minutes + (charging ? "c" : "") + (low ? "l" : ""); }
};

BatteryBadge batteryBadge() {
  portENTER_CRITICAL(&sharedMux);
  const BatteryFacts b = battery;
  portEXIT_CRITICAL(&sharedMux);
  BatteryBadge badge;
  badge.pct = batteryPercentOf(b.mv);
  if (badge.pct < 0) return badge;
  const int left = minutesLeftOf(b);
  badge.minutes = b.usb || left < 0 ? minutesOnBatteryOf(b) : left;
  badge.charging = b.usb && b.charging;
  badge.low = !b.usb && left >= 0 && left <= LOW_BATTERY_MINUTES;
  return badge;
}

// The badge's width from the right margin, so a name beside it can stop short of it.
int16_t badgeWidth(const BatteryBadge &badge) {
  if (badge.pct < 0) return 0;
  if (badge.minutes < 0) return 16;
  char text[12];
  snprintf(text, sizeof(text), "%d:%02d", badge.minutes / 60, badge.minutes % 60);
  return 16 + 4 + static_cast<int16_t>(strlen(text)) * 4 - 1;
}

// The stick's name top left, cut short of the battery badge (4 px margins, 6 px apart).
String fitLabel(const String &label, const BatteryBadge &badge) {
  const int chars = (screen.width() - 8 - badgeWidth(badge) - 6 + 1) / 4;
  return static_cast<int>(label.length()) > chars ? label.substring(0, chars > 0 ? chars : 0) : label;
}

void drawBatteryBadge(const BatteryBadge &badge, uint16_t bg) {
  if (badge.pct < 0) return;
  const uint16_t outline = ink.dim;
  const int16_t x = screen.width() - 4 - 16;  // 14 px body and a 2 px tip
  screen.rect(x, 3, 14, 7, outline);
  screen.rect(x + 1, 4, 12, 5, bg);
  screen.rect(x + 14, 5, 2, 3, outline);
  const uint16_t fill = badge.charging ? ink.blue
                        : badge.pct < 15 ? ink.red
                        : badge.pct < 35 ? ink.yellow : ink.green;
  const int16_t w = static_cast<int16_t>(10 * badge.pct / 100);
  if (w > 0) screen.rect(x + 2, 5, w, 3, fill);
  if (badge.minutes < 0) return;
  char text[12];
  snprintf(text, sizeof(text), "%d:%02d", badge.minutes / 60, badge.minutes % 60);
  const int16_t width = static_cast<int16_t>(strlen(text)) * 4 - 1;
  screen.text(x - 4 - width, 4, text, badge.low ? ink.red : ink.dim, 1);
}

// Searching: which network and port this stick belongs to, and three blue dots filling in turn.
// Each stick is set up for one camera (its hotspot name and WebUI port), so the screen says which.
void drawSearch(const char *title, const String &line1, const String &line2) {
  const uint8_t phase = (millis() / 400) % 4;  // 0..3 dots lit
  const BatteryBadge badge = batteryBadge();
  const String key = String("S") + title + line1 + line2 + badge.key() + phase;
  if (key == lastDrawn) return;
  const bool full = lastDrawn.length() == 0 || lastDrawn[0] != 'S' ||
                    lastDrawn.substring(0, lastDrawn.length() - 1) != key.substring(0, key.length() - 1);
  lastDrawn = key;
  if (full) {
    screen.fill(ink.bg);
    screen.text(4, 4, "APERTAR", ink.dim, 1);
    drawBatteryBadge(badge, ink.bg);
    if (screen.tall()) {
      int16_t y = screen.wrapped(26, title, ink.text, 2, 3);
      y = screen.wrapped(y + 8, line1, ink.blue, 2, 2);
      screen.wrapped(y + 8, line2, ink.dim, 1, 3);
    } else {
      screen.centred(16, title, ink.text, 2);
      screen.centred(34, line1.c_str(), ink.blue, 2);
      screen.centred(52, line2.c_str(), ink.dim, 1);
    }
  }
  const int16_t dotsX = screen.width() / 2 - 18, dotsY = screen.height() - 16;
  for (uint8_t i = 0; i < 3; ++i) screen.rect(dotsX + i * 14, dotsY, 8, 8, i < phase ? ink.blue : ink.bg);
}

// Operating time left in minutes, from the battery percent and the 60 s average current.
// -1 on USB or before there is a current reading. Without a reading, under 15 % counts as 15 min.
int minutesLeft() {
  portENTER_CRITICAL(&sharedMux);
  const BatteryFacts b = battery;
  portEXIT_CRITICAL(&sharedMux);
  return minutesLeftOf(b);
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
  uint16_t bigColor;
  const uint16_t bg = ink.bg;
  if (!configured()) { big = "EDIT CFG"; bigColor = ink.orange; }
  else if (!s.wifi) { big = "NO WIFI"; bigColor = ink.orange; }
  else if (!s.camera) { big = "NO CAMERA"; bigColor = ink.orange; }
  else if (s.mode == Mode::Managed && !s.used) { big = "NEW"; bigColor = ink.orange; }
  else if (s.standby) { big = "STANDBY"; bigColor = ink.dim; }
  else if (s.recording) { big = "REC"; bigColor = ink.red; }  // red REC on the background
  else { big = "READY"; bigColor = ink.green; }

  const char *peak = !s.camera || !s.peakingKnown ? "" : (s.peaking ? "PEAKING ON" : "PEAKING OFF");
  const bool showMessage = s.messageAtMs != 0 && millis() - s.messageAtMs < MESSAGE_MS;
  const String bottom = s.busy ? String("...") : (showMessage ? String(s.message) : String(peak));
  const BatteryBadge badge = batteryBadge();

  const String label = upper(String(s.name));
  const bool unused = s.mode == Mode::Managed && !s.used;
  const String key = String(big) + "|" + bottom + "|" + badge.key() + "|" + label + (s.peaking ? "P" : "");
  if (key == lastDrawn) return;
  lastDrawn = key;

  screen.fill(bg);
  const uint16_t bottomColor = showMessage || s.busy ? ink.text : (s.peaking ? ink.green : ink.dim);
  if (screen.tall()) {
    // Portrait, 80 x 160: the badge on top, the name under it, the status in the middle, the line below it wrapped.
    drawBatteryBadge(badge, bg);
    screen.centred(15, label.substring(0, 19).c_str(), ink.dim, 1);
    if (unused) {
      screen.centred(28, big, bigColor, StickDisplay::fitScale(big, 72, 5));
      screen.wrapped(64, String("ID ") + upper(String(stickId)), ink.dim, 1, 2);
      screen.wrapped(92, showMessage ? String(s.message) : String("NAME IN WEBUI"), ink.text, 2, 4);
      return;
    }
    const uint8_t scale = StickDisplay::fitScale(big, 72, 5);
    screen.centred(67 - 5 * scale / 2, big, bigColor, scale);
    screen.wrapped(108, bottom, bottomColor, 2, 3);
    return;
  }
  screen.text(4, 4, fitLabel(label, badge).c_str(), ink.dim, 1);
  if (unused) {
    // A stick the camera has no name for: say so, with the id the WebUI lists it under.
    drawBatteryBadge(badge, bg);
    screen.centred(16, big, bigColor, 5);
    screen.centred(48, (String("ID ") + upper(String(stickId))).c_str(), ink.dim, 1);
    screen.centred(62, showMessage ? s.message : "NAME IN WEBUI", ink.text, 2);
    return;
  }
  drawBatteryBadge(badge, bg);
  const uint8_t scale = strlen(big) <= 5 ? 5 : 3;
  screen.centred(scale == 5 ? 25 : 31, big, bigColor, scale);
  screen.centred(64, bottom.c_str(), bottomColor, 2);
}

// While a knob turns (and after a press that changed a value): what it changes and the value now, large, and a
// small red REC while the camera records. A new value redraws only the value band, so a fast turn does not flicker.
void drawKnob(const RemoteState &s) {
  const uint16_t bg = ink.bg;
  const String frame = String("K") + s.knobLabel + (s.recording ? "|R|" : "|-|");
  const String key = frame + s.knobValue;
  if (key == lastDrawn) return;
  const bool sameFrame = lastDrawn.startsWith(frame);
  lastDrawn = key;
  const int16_t W = screen.width(), H = screen.height();
  const bool tall = screen.tall();
  // Portrait: the label and the value 19 px below it, as one group; landscape: the value centred under the label.
  const int16_t valueTop = tall ? 72 : 28;
  const int16_t valueHeight = H - valueTop - (tall ? 8 : 0);
  const bool hasValue = s.knobValue[0] != 0;
  if (!sameFrame) {
    screen.fill(bg);
    if (s.recording) screen.text(4, 4, "REC", ink.red, 1);
    if (hasValue) {
      if (tall)
        screen.centred(47, s.knobLabel, ink.dim, StickDisplay::fitScale(s.knobLabel, W - 8, 2));
      else
        screen.centred(18, s.knobLabel, ink.dim, StickDisplay::fitScale(s.knobLabel, W - 8, 2));
    }
  } else {
    screen.rect(0, valueTop, W, valueHeight, bg);
  }
  const char *big = hasValue ? s.knobValue : s.knobLabel;
  // One size for every value of the control: the size its widest form fits at (FOCUS 0.23-0.26M, from the camera),
  // so the digits keep their size while the knob turns. Portrait: a range too wide for one line takes two.
  const int16_t length = static_cast<int16_t>(strlen(big));
  // The widest value seen for this label too, so a value without the camera's width (or wider than it) never makes the
  // next ones grow back.
  static String seenLabel;
  static int16_t seenWidest = 0;
  if (seenLabel != s.knobLabel) { seenLabel = s.knobLabel; seenWidest = 0; }
  const int16_t widest = max<int16_t>(max<int16_t>(hasValue ? s.knobWidth : 0, length), seenWidest);
  seenWidest = widest;
  uint8_t scale = StickDisplay::fitScaleFor(widest, W - 8, tall ? 4 : 5);
  if (tall && scale < 3) scale = max(scale, StickDisplay::fitScaleFor((widest + 1) / 2, W - 8, 4));
  const bool fits = length * 4 * scale - scale <= W - 8;
  const char *dash = big[0] ? strchr(big + 1, '-') : nullptr;
  if (tall && !fits && dash) {
    // Portrait, a range (2.2-6.5M): two lines, broken after the dash.
    const String first = String(big).substring(0, dash - big + 1), second = String(dash + 1);
    const uint8_t sc = min<uint8_t>(scale, min(StickDisplay::fitScale(first.c_str(), W - 8, 4), StickDisplay::fitScale(second.c_str(), W - 8, 4)));
    screen.centred(valueTop, first.c_str(), ink.text, sc);
    screen.centred(valueTop + 7 * sc, second.c_str(), ink.text, sc);
    return;
  }
  if (!fits) scale = StickDisplay::fitScale(big, W - 8, scale);  // wider than the camera said: smaller
  screen.centred(tall ? valueTop : valueTop + (valueHeight - 5 * scale) / 2, big, ink.text, scale);
}

void goDeepSleep() {
  Serial.println("deep sleep: press A to wake");
  wakeScreen();
  screen.fill(ink.bg);
  screen.centred(screen.height() / 2 - 18, "SLEEP", ink.dim, StickDisplay::fitScale("SLEEP", screen.width() - 8, 4));
  screen.wrapped(screen.height() / 2 + 20, "PRESS A TO WAKE", ink.dim, 1, 2);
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

// ---------------------------------------------------------------- Grove port (UI task)

GestureButton groveButton1(GROVE_PIN_1);
GestureButton groveButton2(GROVE_PIN_2);
Grove groveApplied = Grove::None;
int potSent[2] = {-1000, -1000};
float potAvg[2] = {-1, -1};
uint32_t potLastSendMs = 0;

// Quadrature decoding on both edges of both pins: +1 / -1 per valid transition, 4 per detent.
constexpr int ENCODER_TRANSITIONS_PER_DETENT = 4;
volatile int32_t encoderTransitions = 0;
volatile uint8_t encoderLast = 0;
int32_t encoderTaken = 0;

void IRAM_ATTR encoderIsr() {
  static const int8_t kTable[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
  const uint8_t now = (digitalRead(GROVE_PIN_1) << 1) | digitalRead(GROVE_PIN_2);
  encoderTransitions += kTable[(encoderLast << 2) | now];
  encoderLast = now;
}

// A turn or pot move: to the network task, and the screen lights (its label and value follow with the answer).
bool queueKnob(const InputEvent &e) {
  if (xQueueSend(actionQueue, &e, 0) != pdTRUE) return false;
  const bool wasDark = !screenOn;
  wakeScreen();
  if (wasDark) {
    const InputEvent refresh{"", InputKind::Refresh, Gesture::Press, 0};  // the state for the screen after the value
    xQueueSend(actionQueue, &refresh, 0);
  }
  return true;
}

// Adafruit NeoRotary 4 (Quad Rotary Encoder with NeoPixels) over seesaw I2C, as Core's NeoRotary4Input.cpp:
// hardware ID 0x87 at 0x00/0x01, encoder delta at 0x11/0x40+n (big-endian int32, cleared on read), buttons on
// seesaw pins 12, 14, 17, 9 (GPIO bulk read 0x01/0x04, low = pressed).
class NeoRotary {
 public:
  static constexpr uint8_t kAddress = 0x49;

  void beginBus() {
    if (busUp_) return;
    Wire.begin(GROVE_PIN_1, GROVE_PIN_2, 100000);  // SDA yellow G32, SCL white G33
    Wire.setTimeOut(20);
    busUp_ = true;
  }

  void endBus() {
    if (!busUp_) return;
    Wire.end();
    busUp_ = false;
    attached_ = false;
  }

  // Look for the board (call every few seconds while it is missing). True when it answers and is set up.
  bool probe() {
    beginBus();
    uint8_t id = 0;
    if (!read(0x00, 0x01, &id, 1) || id != 0x87) return false;
    uint8_t mask[4] = {0, 0, 0, 0};
    uint32_t m = 0;
    for (const uint8_t pin : kPins) m |= 1UL << pin;
    mask[0] = m >> 24; mask[1] = m >> 16; mask[2] = m >> 8; mask[3] = m;
    if (!write(0x01, 0x03, mask, 4) || !write(0x01, 0x0b, mask, 4) || !write(0x01, 0x05, mask, 4)) return false;
    for (int i = 0; i < 4; ++i) {
      int32_t ignored;
      delta(i, ignored);  // start from zero
    }
    uint32_t bits = 0;
    readButtons(bits);
    for (int i = 0; i < 4; ++i) buttons_[i].beginWith(!(bits & (1UL << kPins[i])));
    if (APERTAR_NEO_INT_PIN >= 0) {
      // INT goes low on a push or a turn (optional: the knobs are polled every 40 ms anyway).
      write(0x01, 0x08, mask, 4);  // GPIO INTENSET: the four pushes
      const uint8_t on = 0x01;
      for (uint8_t i = 0; i < 4; ++i) write(0x11, static_cast<uint8_t>(0x10 | i), &on, 1);  // ENCODER INTENSET
      pinMode(APERTAR_NEO_INT_PIN, INPUT);
    }
    failures_ = 0;
    attached_ = true;
    return true;
  }

  bool attached() const { return attached_; }

  // One poll: turns and push gestures to the queue. Three failed reads in a row: the board is gone.
  void poll() {
    if (!attached_) return;
    bool ok = true;
    for (int i = 0; i < 4 && ok; ++i) {
      int32_t d = 0;
      ok = delta(i, d);
      if (ok && d != 0) {
        InputEvent e{};
        snprintf(e.input, sizeof(e.input), "enc%c", static_cast<char>('0' + i));
        e.kind = InputKind::Turn;
        e.amount = static_cast<int16_t>(constrain(d, -100, 100));
        queueKnob(e);
      }
    }
    uint32_t bits = 0;
    if (ok) ok = readButtons(bits);
    if (!ok) {
      if (++failures_ >= 3) attached_ = false;
      return;
    }
    failures_ = 0;
    if (APERTAR_NEO_INT_PIN >= 0) {
      uint8_t flags[4];
      read(0x01, 0x0a, flags, 4);  // GPIO INTFLAG: reading clears it, INT goes high again
    }
    for (int i = 0; i < 4; ++i) {
      Gesture fired[3];
      const int n = buttons_[i].update(!(bits & (1UL << kPins[i])), fired);
      for (int k = 0; k < n; ++k) {
        char name[6];
        snprintf(name, sizeof(name), "enc%c", static_cast<char>('0' + i));
        onGesture(name, fired[k]);
      }
    }
  }

  void (*onGesture)(const char *input, Gesture g) = nullptr;

 private:
  static constexpr uint8_t kPins[4] = {12, 14, 17, 9};

  bool write(uint8_t base, uint8_t reg, const uint8_t *data, size_t n) {
    Wire.beginTransmission(kAddress);
    Wire.write(base);
    Wire.write(reg);
    Wire.write(data, n);
    return Wire.endTransmission() == 0;
  }
  bool read(uint8_t base, uint8_t reg, uint8_t *out, size_t n) {
    Wire.beginTransmission(kAddress);
    Wire.write(base);
    Wire.write(reg);
    if (Wire.endTransmission() != 0) return false;
    delayMicroseconds(1000);  // seesaw needs a moment between the register write and the read
    if (Wire.requestFrom(static_cast<int>(kAddress), static_cast<int>(n)) != static_cast<int>(n)) return false;
    for (size_t i = 0; i < n; ++i) out[i] = Wire.read();
    return true;
  }
  bool delta(int encoder, int32_t &out) {
    uint8_t b[4];
    if (!read(0x11, static_cast<uint8_t>(0x40 | encoder), b, 4)) return false;
    out = static_cast<int32_t>((uint32_t(b[0]) << 24) | (uint32_t(b[1]) << 16) | (uint32_t(b[2]) << 8) | b[3]);
    return true;
  }
  bool readButtons(uint32_t &bits) {
    uint8_t b[4];
    if (!read(0x01, 0x04, b, 4)) return false;
    bits = (uint32_t(b[0]) << 24) | (uint32_t(b[1]) << 16) | (uint32_t(b[2]) << 8) | b[3];
    return true;
  }

  GestureButton buttons_[4] = {GestureButton(-1), GestureButton(-1), GestureButton(-1), GestureButton(-1)};
  bool busUp_ = false, attached_ = false;
  int failures_ = 0;
};
constexpr uint8_t NeoRotary::kPins[4];

// Gestures from the NeoRotary 4 pushes wait here for the loop, which handles them like the stick's buttons.
struct PendingGesture { char input[6]; Gesture gesture; };
PendingGesture neoPending[8];
int neoPendingCount = 0;
void neoGesture(const char *input, Gesture g) {
  if (neoPendingCount >= 8) return;
  strncpy(neoPending[neoPendingCount].input, input, sizeof(neoPending[0].input) - 1);
  neoPending[neoPendingCount].input[sizeof(neoPending[0].input) - 1] = 0;
  neoPending[neoPendingCount++].gesture = g;
}

NeoRotary neo;
uint32_t neoLastProbeMs = 0, neoLastPollMs = 0;
constexpr uint32_t NEO_PROBE_MS = 3000;
constexpr uint32_t NEO_POLL_MS = 30;

void applyGrove(Grove g) {
  if (g == groveApplied) return;
  neo.endBus();
  neoAttached = false;
  if (groveApplied == Grove::Encoder) {
    detachInterrupt(digitalPinToInterrupt(GROVE_PIN_1));
    detachInterrupt(digitalPinToInterrupt(GROVE_PIN_2));
  }
  pinMode(GROVE_PIN_1, INPUT);
  pinMode(GROVE_PIN_2, INPUT);
  potSent[0] = potSent[1] = -1000;
  potAvg[0] = potAvg[1] = -1;
  switch (g) {
    case Grove::Buttons:
      pinMode(GROVE_PIN_1, INPUT_PULLUP);
      pinMode(GROVE_PIN_2, INPUT_PULLUP);
      groveButton1.begin();
      groveButton2.begin();
      break;
    case Grove::Pot:
    case Grove::Pots:
      analogReadResolution(12);
      analogSetPinAttenuation(GROVE_PIN_1, ADC_11db);  // full 0..3.3 V
      analogSetPinAttenuation(GROVE_PIN_2, ADC_11db);
      break;
    case Grove::Auto:
    case Grove::NeoRotary4:
      neoLastProbeMs = 0;  // look at once
      break;
    case Grove::Encoder:
      pinMode(GROVE_PIN_1, INPUT_PULLUP);
      pinMode(GROVE_PIN_2, INPUT_PULLUP);
      encoderLast = (digitalRead(GROVE_PIN_1) << 1) | digitalRead(GROVE_PIN_2);
      encoderTransitions = 0;
      encoderTaken = 0;
      attachInterrupt(digitalPinToInterrupt(GROVE_PIN_1), encoderIsr, CHANGE);
      attachInterrupt(digitalPinToInterrupt(GROVE_PIN_2), encoderIsr, CHANGE);
      break;
    default:
      break;
  }
  groveApplied = g;
  Serial.printf("grove: %s\n", GROVE_NAMES[static_cast<int>(g)]);
}

void queueInput(const InputEvent &e) {
  if (xQueueSend(actionQueue, &e, 0) != pdTRUE && e.kind == InputKind::Gesture) setMessage("BUSY");
}

// Turns and pot moves, for the network task. Pots: averaged, sent on a move past the deadband, at most
// every POT_SEND_MS (the newest value wins). Encoder: whole detents since the last send.
void pollGrove() {
  if (groveApplied == Grove::Auto || groveApplied == Grove::NeoRotary4) {
    const bool was = neoAttached;
    if (!neo.attached() && (neoLastProbeMs == 0 || millis() - neoLastProbeMs >= NEO_PROBE_MS)) {
      neoLastProbeMs = millis();
      neo.probe();
    }
    if (neo.attached() && millis() - neoLastPollMs >= NEO_POLL_MS) {
      neoLastPollMs = millis();
      neo.poll();
    }
    neoAttached = neo.attached();
    if (neoAttached != was) {
      Serial.printf("NeoRotary 4 %s\n", neoAttached ? "attached" : "gone");
      const InputEvent refresh{"", InputKind::Refresh, Gesture::Press, 0};  // tell the camera now
      xQueueSend(actionQueue, &refresh, 0);
    }
    return;
  }
  if (groveApplied == Grove::Pot || groveApplied == Grove::Pots) {
    const int count = groveApplied == Grove::Pots ? 2 : 1;
    for (int i = 0; i < count; ++i) {
      const int pin = (groveApplied == Grove::Pot || i == 1) ? GROVE_PIN_2 : GROVE_PIN_1;
      const float raw = analogRead(pin);
      potAvg[i] = potAvg[i] < 0 ? raw : potAvg[i] + (raw - potAvg[i]) * 0.25f;
    }
    if (millis() - potLastSendMs < POT_SEND_MS) return;
    for (int i = 0; i < count; ++i) {
      const int value = static_cast<int>(potAvg[i] + 0.5f);
      if (abs(value - potSent[i]) < POT_DEADBAND) continue;
      InputEvent e{};
      snprintf(e.input, sizeof(e.input), "pot%d", i);
      e.kind = InputKind::Value;
      e.amount = static_cast<int16_t>(value);
      if (queueKnob(e)) {
        potSent[i] = value;
        potLastSendMs = millis();
      }
    }
  } else if (groveApplied == Grove::Encoder) {
    const int32_t detents = encoderTransitions / ENCODER_TRANSITIONS_PER_DETENT;
    const int32_t steps = detents - encoderTaken;
    if (steps == 0) return;
    InputEvent e{};
    strcpy(e.input, "enc0");
    e.kind = InputKind::Turn;
    e.amount = static_cast<int16_t>(constrain(steps, -100, 100));
    if (queueKnob(e)) encoderTaken += e.amount;
  }
}

}  // namespace

void loadRememberedDraw();
void loadOrientation();

void setup() {
  Serial.begin(115200);
  esp_log_level_set("gpio", ESP_LOG_WARN);  // the pot's analog read logs a line every 50 ms at INFO
  setCpuFrequencyMhz(80);
  pinMode(REC_LED_PIN, OUTPUT);
  digitalWrite(REC_LED_PIN, REC_LED_OFF);
  pmu.begin();
  loadRememberedDraw();
  loadOrientation();
  buttonA.begin();
  buttonB.begin();
  screenOnSinceMs = lastActivityMs = lastCameraSeenMs = millis();
  const uint64_t mac = ESP.getEfuseMac();  // the Wi-Fi station MAC, low byte first
  snprintf(stickId, sizeof(stickId), "%02x%02x%02x%02x%02x%02x", static_cast<unsigned>(mac & 0xff),
           static_cast<unsigned>((mac >> 8) & 0xff), static_cast<unsigned>((mac >> 16) & 0xff),
           static_cast<unsigned>((mac >> 24) & 0xff), static_cast<unsigned>((mac >> 32) & 0xff),
           static_cast<unsigned>((mac >> 40) & 0xff));
  shared.grove = groveFromName(APERTAR_GROVE, Grove::Auto);
  neo.onGesture = neoGesture;
  Serial.printf("apertar-remote %s (%s), firmware %s\n", APERTAR_REMOTE_NAME, stickId, REMOTE_FIRMWARE);
  Serial.printf("apertar-remote: wifi '%s', host %s:%d\n", APERTAR_WIFI_SSID, APERTAR_HOST, APERTAR_PORT);

  actionQueue = xQueueCreate(8, sizeof(InputEvent));
  if (configured()) {
    xTaskCreatePinnedToCore(networkTask, "net", 8192, nullptr, 1, nullptr, 0);
  }
  screen.begin();  // after the network task starts: Wi-Fi comes up during the panel's 0.8 s of init
  screenReady = true;
  // A wake from deep sleep by button A is a wake, not a record press (A is still down: begin() skips it).
}

Preferences store;
uint32_t onBatterySinceMs = 0;
uint32_t lastDrawSaveMs = 0;

void loadRememberedDraw() {
  store.begin("remote", false);
  rememberedMa = store.getFloat("ma", 0);
}

// The screen's orientation from the WebUI, kept in flash so the stick starts with it (written only on a change).
uint8_t shownRotation = 0;

void loadOrientation() {
  shownRotation = store.getUChar("rot", 0) & 3;
  shared.rotation = shownRotation;
  screen.orient(shownRotation);
  shared.white = store.getBool("white", false);
  ink = shared.white ? INK_ON_WHITE : INK_ON_BLACK;
  Serial.printf("screen: turned %u x 90, %s background (from flash)\n", shownRotation, shared.white ? "white" : "black");
}

// The background from the WebUI (black or white), kept in flash (written only on a change).
void applyBackground(bool white) {
  if (white == (ink.bg == COLOR_WHITE)) return;
  ink = white ? INK_ON_WHITE : INK_ON_BLACK;
  if (screenOn) screen.fill(ink.bg);
  lastDrawn = "";
  store.putBool("white", white);
  Serial.printf("screen: %s background (from the camera)\n", white ? "white" : "black");
}

void applyOrientation(uint8_t rotation) {
  if (rotation == shownRotation) return;
  shownRotation = rotation;
  screen.orient(rotation);
  if (screenOn) screen.fill(ink.bg);
  lastDrawn = "";
  store.putUChar("rot", rotation);
}

// After 3 minutes on battery, keep the 60 s average draw; written to flash at most every 5 minutes, and only
// when it moved by more than a tenth.
void rememberDraw(const BatteryFacts &b) {
  if (b.usb) {
    onBatterySinceMs = 0;
    return;
  }
  if (onBatterySinceMs == 0) onBatterySinceMs = millis();
  if (millis() - onBatterySinceMs < 180000 || b.maAvg <= 1.0f) return;
  rememberedMa = b.maAvg;
  if (lastDrawSaveMs != 0 && millis() - lastDrawSaveMs < 300000) return;
  const float saved = store.getFloat("ma", 0);
  if (saved > 1.0f && fabsf(saved - b.maAvg) < saved * 0.1f) return;
  store.putFloat("ma", b.maAvg);
  lastDrawSaveMs = millis();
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
  rememberDraw(b);
}

bool lowWarned = false;
uint32_t lastBatterySeq = 0;
uint32_t lastIdentifySeq = 0;
uint32_t identifyUntilMs = 0;   // Identify: the LED blinks and the screen shows the name until then
uint32_t lastDropSeq = 0;
uint32_t lastKnobSeq = 0;
uint32_t knobUntilMs = 0;       // the knob screen shows until then
uint32_t dropWarnUntilMs = 0;   // dropped frames: the tally blinks (dark 100 ms, lit 100 ms) until then
constexpr uint32_t DROP_WARN_MS = 2000;   // each new drop: at least 2 s of blinking from that moment
constexpr uint32_t IDENTIFY_MS = 4000;

void showBattery() {
  batteryScreenUntilMs = millis() + BATTERY_SCREEN_MS;
  lastDrawn = "";
}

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
  {
    portENTER_CRITICAL(&sharedMux);
    const Grove wanted = shared.grove;
    portEXIT_CRITICAL(&sharedMux);
    applyGrove(wanted);
  }

  // Front and side buttons, then Grove buttons: every gesture goes to the network task. On a dark screen
  // the first press of the side button (or a Grove button) only lights it; the front button always acts,
  // so REC works without looking.
  struct Source { GestureButton *button; const char *name; bool actsWhenDark; };
  Source sources[4] = {{&buttonA, "a", true}, {&buttonB, "b", false}, {&groveButton1, "g32", false}, {&groveButton2, "g33", false}};
  const int sourceCount = groveApplied == Grove::Buttons ? 4 : 2;
  PendingGesture fired[16];
  GestureButton *firedFrom[16];
  bool firedActsWhenDark[16];
  int firedCount = 0;
  for (int i = 0; i < sourceCount; ++i) {
    Gesture g[3];
    const int n = sources[i].button->tick(g);
    for (int k = 0; k < n && firedCount < 16; ++k, ++firedCount) {
      strcpy(fired[firedCount].input, sources[i].name);
      fired[firedCount].gesture = g[k];
      firedFrom[firedCount] = sources[i].button;
      firedActsWhenDark[firedCount] = sources[i].actsWhenDark;
    }
  }
  pollGrove();  // turns and pots go straight to the queue; NeoRotary 4 pushes come back in neoPending
  for (int i = 0; i < neoPendingCount && firedCount < 16; ++i, ++firedCount) {
    fired[firedCount] = neoPending[i];
    firedFrom[firedCount] = nullptr;
    firedActsWhenDark[firedCount] = false;
  }
  neoPendingCount = 0;
  bool litByThisPress = false;
  for (int i = 0; i < firedCount; ++i) {
    const bool wasDark = !screenOn;
    wakeScreen();
    if (wasDark) {
      const InputEvent refresh{"", InputKind::Refresh, Gesture::Press, 0};
      xQueueSend(actionQueue, &refresh, 0);
    }
    if ((wasDark || litByThisPress) && !firedActsWhenDark[i]) {
      if (firedFrom[i]) firedFrom[i]->consume();  // this press only lit the screen
      litByThisPress = true;
      continue;
    }
    const InputEvent e = gestureEvent(fired[i].input, fired[i].gesture);
    if (snapshot().mode == Mode::BuiltIn && builtInAction(e) == Action::BatteryScreen) {
      showBattery();
      continue;
    }
    queueInput(e);
  }

  const RemoteState s = snapshot();
  if (s.identifySeq != lastIdentifySeq) {
    lastIdentifySeq = s.identifySeq;
    identifyUntilMs = millis() + IDENTIFY_MS;
    wakeScreen();
    setMessage(s.name[0] ? upper(String(s.name)).c_str() : "IDENTIFY");
  }
  const bool tallyLit = s.tally && s.used && s.camera && s.recording && !s.standby;
  if (s.dropSeq != lastDropSeq) {
    // Frames dropped since the last look: blink for 2 s from now, longer while drops keep coming.
    if (s.dropBlink && tallyLit) dropWarnUntilMs = millis() + DROP_WARN_MS;
    lastDropSeq = s.dropSeq;
  }
  if (identifyUntilMs && millis() < identifyUntilMs)
    digitalWrite(REC_LED_PIN, (millis() / 150) % 2 ? REC_LED_ON : REC_LED_OFF);
  else if (dropWarnUntilMs && static_cast<int32_t>(millis() - dropWarnUntilMs) < 0 && tallyLit)
    digitalWrite(REC_LED_PIN, (millis() / 100) % 2 ? REC_LED_ON : REC_LED_OFF);
  else {
    identifyUntilMs = 0;
    dropWarnUntilMs = 0;
    digitalWrite(REC_LED_PIN, tallyLit ? REC_LED_ON : REC_LED_OFF);
  }

  // A change seen by the network task redraws a lit screen; it leaves a dark screen dark.
  if (s.changeSeq != lastSeq) {
    lastSeq = s.changeSeq;
    if (screenOn) lastActivityMs = millis();
  }
  if (s.batterySeq != lastBatterySeq) {
    lastBatterySeq = s.batterySeq;
    wakeScreen();
    showBattery();
  }
  if (s.camera) lastCameraSeenMs = millis();
  applyOrientation(s.rotation);
  applyBackground(s.white);
  if (s.knobSeq != lastKnobSeq) {
    lastKnobSeq = s.knobSeq;
    knobUntilMs = millis() + KNOB_SCREEN_MS;
    wakeScreen();
  }

  if (screenOn) {
    if (knobUntilMs && static_cast<int32_t>(millis() - knobUntilMs) < 0) {
      drawKnob(s);
    } else if (knobUntilMs) {
      knobUntilMs = 0;
      lastDrawn = "";
    }
    if (knobUntilMs) {
      // the knob screen is up
    } else if (batteryScreenUntilMs && millis() < batteryScreenUntilMs) {
      drawBatteryScreen();
      lastActivityMs = millis();
    } else {
      if (batteryScreenUntilMs) {
        batteryScreenUntilMs = 0;
        lastDrawn = "";
      }
      drawMain(s);
    }
    // While it looks for the Wi-Fi the screen stays on; the 15 s start once the Wi-Fi is found.
    if (configured() && !s.wifi) lastActivityMs = millis();
    if (!s.busy && millis() - lastActivityMs > SCREEN_ON_MS) sleepScreen();
  }

  if (configured() && !s.camera && !pmu.usbPower() && millis() - lastCameraSeenMs > DEEP_SLEEP_AFTER_MS) goDeepSleep();

  // Between turns the chip light-sleeps (automatic, PlatformIO build) and stays on the Wi-Fi; buttons, knobs and
  // pots are read every 40 ms with the screen off.
  delay(screenOn || s.stayAwake ? 10 : 40);
}
