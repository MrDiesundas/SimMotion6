// M5Stack Core: 3-axis encoder test display + jog wheel
//
// Receives the Teensy test sketch's AX lines (sketches/blink_pin4) on UART2 and
// shows, per axis P / R / Y: drive EN status, AS5048A angle, AGC and sensor flags.
//
// Wiring: UART2 115200 8N1 (M5Stack Core Port C), common GND:
//         GPIO16 = RXD2 <- Teensy pin 1 (TX1), PCB net M5_RX, DB_M5 pin 3
//         GPIO17 = TXD2 -> Teensy pin 0 (RX1), PCB net M5_TX, DB_M5 pin 2
//
// Line format (newline terminated):
//   AX,<ms>,<P en>,<P deg>,<P agc>,<P flags>,<R en>,<R deg>,<R agc>,<R flags>,
//          <Y en>,<Y deg>,<Y agc>,<Y flags>
//   en: 1 = EN output on (follows the Teensy's EN_ON_DETECT pin 32)   flags: 1 SPI_ERR, 2 MAG_LOW, 4 MAG_HIGH, 8 COF, 16 OCF
//
// Jog wheel: M5Stack Unit Encoder (U135) on Port A (I2C SDA 21 / SCL 22, address 0x40).
//   Click = next axis P -> R -> Y -> P. Turning sends J,<P|R|Y>,<ticks> to the Teensy,
//   only while the link is up and the drive is enabled (EN of the selected axis = 1).
//   Encoder LED: axis colour when the jog is armed, red when the drive is off / no link.
#include <M5Stack.h>
#include <Wire.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

namespace {
constexpr int kUartRxPin = 16;  // RXD2
constexpr int kUartTxPin = 17;  // TXD2
constexpr uint32_t kUartBaud = 115200;
constexpr uint32_t kLinkTimeoutMs = 500;  // no AX line for this long -> "NO DATA"

constexpr uint8_t kFlagSpiErr = 1;
constexpr uint8_t kFlagMagLow = 2;
constexpr uint8_t kFlagMagHigh = 4;
constexpr uint8_t kFlagCof = 8;
constexpr uint8_t kFlagOcf = 16;

constexpr int kAxisCount = 3;
const char* const kAxisNames[kAxisCount] = {"P", "R", "Y"};
constexpr uint16_t kAxisColors[kAxisCount] = {TFT_ORANGE, TFT_CYAN, TFT_MAGENTA};
constexpr int kRowTop = 34;
constexpr int kRowHeight = 62;

struct AxisData {
  bool valid = false;  // false until the first line, and after a link timeout
  bool enabled = false;
  float degrees = NAN;
  int agc = -1;
  int flags = 0;
};

// Unit Encoder U135 (Port A)
constexpr int kEncoderSdaPin = 21;
constexpr int kEncoderSclPin = 22;
constexpr uint8_t kEncoderAddress = 0x40;
constexpr uint8_t kEncoderCountRegister = 0x10;   // int16 LE, signed, wraps
constexpr uint8_t kEncoderButtonRegister = 0x20;  // 0 = pressed
constexpr uint8_t kEncoderLedRegister = 0x30;     // [index, R, G, B], index 0 = all
constexpr uint32_t kEncoderPollMs = 30;
constexpr uint32_t kButtonDebounceMs = 30;
constexpr int16_t kEncoderJumpThreshold = 64;     // larger jumps = counter reset, ignored

int jogAxis = 0;              // 0 = P, 1 = R, 2 = Y
bool encoderOk = false;
int shownJogAxis = -1;
int shownJogState = -1;       // 0 = no encoder, 1 = locked, 2 = armed

AxisData axes[kAxisCount];
AxisData shown[kAxisCount];
bool shownValid[kAxisCount] = {};

char lineBuffer[160];
size_t lineLength = 0;
bool lineOverflow = false;

uint32_t lastLineAtMs = 0;
uint32_t lineCount = 0;
bool linkUp = false;
bool shownLinkUp = true;  // forces the first link draw

bool parseLong(const char* token, long& value) {
  if (token == nullptr || *token == '\0') return false;
  char* end = nullptr;
  value = strtol(token, &end, 10);
  return *end == '\0';
}

bool parseFloat(const char* token, float& value) {
  if (token == nullptr || *token == '\0') return false;
  char* end = nullptr;
  value = strtof(token, &end);
  return *end == '\0';
}

// Returns true when the line was a valid AX record.
bool parseLine(char* line) {
  constexpr size_t kTokens = 2 + 4 * kAxisCount;
  char* tokens[kTokens + 1] = {};
  size_t count = 0;
  char* save = nullptr;
  for (char* t = strtok_r(line, ",", &save); t != nullptr;
       t = strtok_r(nullptr, ",", &save)) {
    if (count > kTokens) return false;
    tokens[count++] = t;
  }
  if (count != kTokens || strcmp(tokens[0], "AX") != 0) return false;

  AxisData parsed[kAxisCount];
  for (int i = 0; i < kAxisCount; ++i) {
    long en, agc, flags;
    float deg;
    char** f = &tokens[2 + 4 * i];
    if (!parseLong(f[0], en) || !parseFloat(f[1], deg) ||
        !parseLong(f[2], agc) || !parseLong(f[3], flags)) {
      return false;
    }
    parsed[i].valid = true;
    parsed[i].enabled = en != 0;
    parsed[i].degrees = deg;
    parsed[i].agc = static_cast<int>(agc);
    parsed[i].flags = static_cast<int>(flags);
  }
  memcpy(axes, parsed, sizeof(axes));
  return true;
}

void readUart() {
  while (Serial2.available() > 0) {
    const char c = static_cast<char>(Serial2.read());
    if (c == '\r') continue;
    if (c == '\n') {
      if (!lineOverflow && lineLength > 0) {
        lineBuffer[lineLength] = '\0';
        if (parseLine(lineBuffer)) {
          lastLineAtMs = millis();
          ++lineCount;
        }
      }
      lineLength = 0;
      lineOverflow = false;
      continue;
    }
    if (lineLength + 1 < sizeof(lineBuffer)) {
      lineBuffer[lineLength++] = c;
    } else {
      lineOverflow = true;
    }
  }
}

// Sensor status: worst condition first.
const char* sensorText(const AxisData& a, uint16_t& color) {
  if (a.flags & kFlagSpiErr) { color = TFT_RED; return "SPI ERROR"; }
  if (a.flags & kFlagCof) { color = TFT_RED; return "CORDIC OVF"; }
  if (a.flags & kFlagMagLow) { color = TFT_ORANGE; return "MAG WEAK"; }
  if (a.flags & kFlagMagHigh) { color = TFT_ORANGE; return "MAG STRONG"; }
  if (!(a.flags & kFlagOcf)) { color = TFT_YELLOW; return "NOT READY"; }
  color = TFT_GREEN;
  return "OK";
}

bool sameAxis(const AxisData& a, const AxisData& b) {
  if (a.valid != b.valid || a.enabled != b.enabled || a.agc != b.agc ||
      a.flags != b.flags) {
    return false;
  }
  if (isnan(a.degrees) || isnan(b.degrees)) {
    return isnan(a.degrees) == isnan(b.degrees);
  }
  return a.degrees == b.degrees;
}

void drawStatic() {
  M5.Lcd.fillScreen(TFT_BLACK);
  M5.Lcd.setTextSize(2);
  M5.Lcd.setTextColor(TFT_CYAN, TFT_BLACK);
  M5.Lcd.setCursor(8, 6);
  M5.Lcd.print("AS5048 AXIS TEST");
  M5.Lcd.drawFastHLine(0, 28, 320, TFT_DARKGREY);
  for (int i = 0; i < kAxisCount; ++i) {
    const int y = kRowTop + i * kRowHeight;
    M5.Lcd.drawFastHLine(0, y + kRowHeight - 3, 320, TFT_DARKGREY);
  }
}

void drawAxis(int i) {
  const AxisData& a = axes[i];
  const int y = kRowTop + i * kRowHeight;

  // EN badge
  const uint16_t enColor = !a.valid ? TFT_DARKGREY : (a.enabled ? TFT_GREEN : TFT_RED);
  M5.Lcd.fillRoundRect(44, y + 4, 56, 24, 4, enColor);
  M5.Lcd.setTextSize(2);
  M5.Lcd.setTextColor(TFT_BLACK, enColor);
  M5.Lcd.setCursor(a.valid && !a.enabled ? 54 : 61, y + 9);
  M5.Lcd.print(!a.valid ? "--" : (a.enabled ? "EN" : "OFF"));

  // Angle
  char text[16];
  if (a.valid && !(a.flags & kFlagSpiErr) && isfinite(a.degrees)) {
    snprintf(text, sizeof(text), "%7.2f", a.degrees);
  } else {
    snprintf(text, sizeof(text), "%7s", "---.--");
  }
  M5.Lcd.setTextSize(3);
  M5.Lcd.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Lcd.setCursor(112, y + 6);
  M5.Lcd.print(text);
  M5.Lcd.setTextSize(2);
  M5.Lcd.setCursor(242, y + 6);
  M5.Lcd.print("deg");

  // Sensor status + AGC
  uint16_t color = TFT_DARKGREY;
  const char* status = a.valid ? sensorText(a, color) : "NO DATA";
  if (!a.valid) color = TFT_DARKGREY;
  M5.Lcd.fillRect(44, y + 34, 276, 20, TFT_BLACK);
  M5.Lcd.setTextSize(2);
  M5.Lcd.setTextColor(color, TFT_BLACK);
  M5.Lcd.setCursor(44, y + 36);
  M5.Lcd.print(status);
  if (a.valid && !(a.flags & kFlagSpiErr)) {
    M5.Lcd.setTextColor(TFT_DARKGREY, TFT_BLACK);
    M5.Lcd.setCursor(200, y + 36);
    M5.Lcd.printf("AGC %3d", a.agc);
  }
}

bool readEncoderCount(int16_t& value) {
  Wire.beginTransmission(kEncoderAddress);
  Wire.write(kEncoderCountRegister);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(static_cast<int>(kEncoderAddress), 2) != 2) return false;
  const uint16_t raw = static_cast<uint16_t>(Wire.read()) |
                       (static_cast<uint16_t>(Wire.read()) << 8);
  value = static_cast<int16_t>(raw);
  return true;
}

bool readEncoderButtonPressed(bool& pressed) {
  Wire.beginTransmission(kEncoderAddress);
  Wire.write(kEncoderButtonRegister);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(static_cast<int>(kEncoderAddress), 1) != 1) return false;
  pressed = Wire.read() == 0;
  return true;
}

void setEncoderLed(uint8_t red, uint8_t green, uint8_t blue) {
  const uint8_t data[4] = {0, red, green, blue};
  Wire.beginTransmission(kEncoderAddress);
  Wire.write(kEncoderLedRegister);
  Wire.write(data, sizeof(data));
  Wire.endTransmission();
}

// Jog is armed only with a live link and the selected drive enabled.
bool jogArmed() { return linkUp && axes[jogAxis].valid && axes[jogAxis].enabled; }

void serviceEncoder() {
  static int16_t lastCount = 0;
  static bool haveCount = false;
  static bool buttonRaw = false;
  static bool buttonStable = false;
  static uint32_t buttonChangedAtMs = 0;
  static uint32_t lastPollMs = 0;

  const uint32_t now = millis();
  if (now - lastPollMs < kEncoderPollMs) return;
  lastPollMs = now;

  int16_t count = 0;
  if (!readEncoderCount(count)) {
    encoderOk = false;
    haveCount = false;                       // re-sync; never jog from a stale count
    return;
  }
  encoderOk = true;
  if (!haveCount) {
    lastCount = count;
    haveCount = true;
  } else if (count != lastCount) {
    const int16_t delta = static_cast<int16_t>(count - lastCount);  // wrap-safe
    lastCount = count;                       // turns while locked are discarded
    if (delta >= -kEncoderJumpThreshold && delta <= kEncoderJumpThreshold && jogArmed()) {
      Serial2.printf("J,%s,%d\n", kAxisNames[jogAxis], delta);
      Serial.printf("jog %s %+d\n", kAxisNames[jogAxis], delta);
    }
  }

  bool pressed = false;
  if (readEncoderButtonPressed(pressed)) {
    if (pressed != buttonRaw) {
      buttonRaw = pressed;
      buttonChangedAtMs = now;
    }
    if (buttonRaw != buttonStable && now - buttonChangedAtMs >= kButtonDebounceMs) {
      buttonStable = buttonRaw;
      if (buttonStable) jogAxis = (jogAxis + 1) % kAxisCount;  // P -> R -> Y -> P
    }
  }
}

// Selected-axis marker, bottom status line and encoder LED.
void drawJog() {
  const int state = !encoderOk ? 0 : (jogArmed() ? 2 : 1);
  for (int i = 0; i < kAxisCount; ++i) {
    const int y = kRowTop + i * kRowHeight;
    M5.Lcd.fillRect(0, y + 2, 4, kRowHeight - 6, i == jogAxis ? kAxisColors[i] : TFT_BLACK);
    M5.Lcd.setTextSize(4);
    M5.Lcd.setTextColor(i == jogAxis ? kAxisColors[i] : TFT_DARKGREY, TFT_BLACK);
    M5.Lcd.setCursor(8, y + 14);
    M5.Lcd.print(kAxisNames[i]);
  }
  M5.Lcd.fillRect(0, 222, 320, 18, TFT_BLACK);
  M5.Lcd.setTextSize(2);
  M5.Lcd.setCursor(4, 223);
  if (state == 0) {
    M5.Lcd.setTextColor(TFT_RED, TFT_BLACK);
    M5.Lcd.print("ENCODER NOT FOUND (PORT A)");
  } else if (state == 1) {
    M5.Lcd.setTextColor(TFT_RED, TFT_BLACK);
    M5.Lcd.printf("JOG %s LOCKED: DRIVE OFF", kAxisNames[jogAxis]);
    setEncoderLed(60, 0, 0);
  } else {
    M5.Lcd.setTextColor(kAxisColors[jogAxis], TFT_BLACK);
    M5.Lcd.printf("JOG %s  click = next axis", kAxisNames[jogAxis]);
    static const uint8_t kLed[kAxisCount][3] = {{255, 140, 0}, {0, 170, 255}, {200, 0, 200}};
    setEncoderLed(kLed[jogAxis][0], kLed[jogAxis][1], kLed[jogAxis][2]);
  }
  shownJogAxis = jogAxis;
  shownJogState = state;
}

void drawLink() {
  M5.Lcd.setTextSize(1);
  M5.Lcd.fillRect(220, 4, 100, 20, TFT_BLACK);
  M5.Lcd.fillCircle(232, 14, 6, linkUp ? TFT_GREEN : TFT_RED);
  M5.Lcd.setTextColor(linkUp ? TFT_GREEN : TFT_RED, TFT_BLACK);
  M5.Lcd.setCursor(244, 10);
  M5.Lcd.print(linkUp ? "LINK OK" : "NO DATA");
}
}  // namespace

void setup() {
  M5.begin();
  M5.Lcd.setRotation(1);
  drawStatic();
  for (int i = 0; i < kAxisCount; ++i) drawAxis(i);
  drawLink();
  Wire.begin(kEncoderSdaPin, kEncoderSclPin);
  Wire.setClock(100000);
  drawJog();
  Serial2.begin(kUartBaud, SERIAL_8N1, kUartRxPin, kUartTxPin);
  Serial.printf("axis_display: waiting for AX lines on UART2 (RX %d, TX %d)\n",
                kUartRxPin, kUartTxPin);
}

void loop() {
  M5.update();
  readUart();

  // USB diagnostics once per second: number of valid AX lines received so far
  static uint32_t lastReportMs = 0;
  if (millis() - lastReportMs >= 1000) {
    lastReportMs = millis();
    Serial.printf("RX lines %lu, link %s\n", static_cast<unsigned long>(lineCount),
                  linkUp ? "OK" : "NO DATA");
  }

  linkUp = lineCount > 0 && millis() - lastLineAtMs < kLinkTimeoutMs;
  if (!linkUp) {
    for (AxisData& a : axes) a.valid = false;  // stale data is not shown
  }
  if (linkUp != shownLinkUp) {
    shownLinkUp = linkUp;
    drawLink();
  }
  serviceEncoder();
  const int jogState = !encoderOk ? 0 : (jogArmed() ? 2 : 1);
  if (jogAxis != shownJogAxis || jogState != shownJogState) drawJog();
  for (int i = 0; i < kAxisCount; ++i) {
    if (!shownValid[i] || !sameAxis(axes[i], shown[i])) {
      drawAxis(i);
      shown[i] = axes[i];
      shownValid[i] = true;
    }
  }
}
