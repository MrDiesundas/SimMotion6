#include <M5Stack.h>
#include <Wire.h>

#include <math.h>
#include <stdlib.h>
#include <string.h>

namespace {
constexpr int kUartRxPin = 3;  // was 22 for port A
constexpr int kUartTxPin = 1;  // was 21 for port A
constexpr uint32_t kUartBaud = 115200;
constexpr size_t kLineBufferSize = 128;
constexpr size_t kTokenCount = 10;  // SIM=7, NET=4, RIG=9 tokens now.

// M5Stack Unit Encoder (SKU U135) on Port A (Grove): I2C address 0x40, int16 LE
// signed count at 0x10, button at 0x20 (0 = pressed), RGB LED at 0x30. The UART
// moved to pins 1/3, freeing 21/22 (the ESP32 default Wire pins) for the wheel.
constexpr int kEncoderSdaPin = 21;
constexpr int kEncoderSclPin = 22;
constexpr uint8_t kEncoderAddress = 0x40;
constexpr uint8_t kEncoderCountRegister = 0x10;   // int16 LE, signed, wraps.
constexpr uint8_t kEncoderButtonRegister = 0x20;  // 0 = pressed, 1 = released.
constexpr uint8_t kEncoderLedRegister = 0x30;     // Payload: [index, R, G, B].
constexpr uint32_t kEncoderPollIntervalMs = 30;
constexpr uint32_t kButtonDebounceMs = 30;
// Counter-reset guard: the unit's firmware can reset its count (e.g. after a
// brownout); deltas beyond this threshold only re-sync and never move the rig.
constexpr int16_t kEncoderJumpThreshold = 64;
// RIG status 0 = telemetry streaming; the jog wheel is inhibited while live.
constexpr int kRigStatusStreaming = 0;

struct DisplayState {
  float simulationTime = NAN;
  float frameRate = NAN;
  float simulatorPitch = NAN;
  float simulatorRoll = NAN;
  float simulatorYaw = NAN;
  char ipAddress[20] = "---";
  char port[8] = "---";
  char firmwareVersion[12] = "---";
  int rigStatus = -1;
  float pitchAbsolute = NAN;
  float pitchOffset = NAN;
  float rollAbsolute = NAN;
  float rollOffset = NAN;
  float yawAbsolute = NAN;
  float yawOffset = NAN;
  bool haveSim = false;
  bool haveNet = false;
  bool haveRig = false;
};

DisplayState state;
char lineBuffer[kLineBufferSize];
size_t lineLength = 0;
bool lineOverflow = false;

// Manual jog-wheel axis selection: None -> Pitch -> Roll -> None ... via the
// encoder's push button. Encoder turns then send J <P|R> <ticks> to the Teensy.
enum JogMode : uint8_t { kJogOff = 0, kJogPitch = 1, kJogRoll = 2 };
JogMode jogMode = kJogOff;

enum : uint16_t {
  kNoUpdate = 0,
  kNetUpdate = 1 << 0,
  kRigStatusUpdate = 1 << 1,
  kRigPitchUpdate = 1 << 2,
  kRigRollUpdate = 1 << 3,
  kRigYawUpdate = 1 << 4,
  kSimTimeUpdate = 1 << 5,
  kSimFrameRateUpdate = 1 << 6,
  kSimPitchUpdate = 1 << 7,
  kSimRollUpdate = 1 << 8,
  kSimYawUpdate = 1 << 9,
  kJogUpdate = 1 << 10,
};

bool readEncoderCount(int16_t& value) {
  Wire.beginTransmission(kEncoderAddress);
  Wire.write(kEncoderCountRegister);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom(static_cast<int>(kEncoderAddress), 2) != 2) {
    return false;
  }
  const uint16_t raw = static_cast<uint16_t>(Wire.read()) |
                       (static_cast<uint16_t>(Wire.read()) << 8);
  value = static_cast<int16_t>(raw);
  return true;
}

bool readEncoderButtonPressed(bool& pressed) {
  Wire.beginTransmission(kEncoderAddress);
  Wire.write(kEncoderButtonRegister);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom(static_cast<int>(kEncoderAddress), 1) != 1) {
    return false;
  }
  pressed = Wire.read() == 0;
  return true;
}

void setEncoderLed(uint8_t red, uint8_t green, uint8_t blue) {
  const uint8_t data[4] = {0, red, green, blue};  // Index 0 = all LEDs.
  Wire.beginTransmission(kEncoderAddress);
  Wire.write(kEncoderLedRegister);
  Wire.write(data, sizeof(data));
  Wire.endTransmission();
}

// Wheel LED mirrors the selected axis: amber = pitch, cyan = roll, off = none.
void applyJogModeIndicators() {
  switch (jogMode) {
    case kJogPitch:
      setEncoderLed(255, 140, 0);
      break;
    case kJogRoll:
      setEncoderLed(0, 170, 255);
      break;
    default:
      setEncoderLed(0, 0, 0);
      break;
  }
}

uint16_t serviceJogEncoder() {
  static int16_t lastCount = 0;
  static bool haveCount = false;
  static bool buttonRaw = false;
  static bool buttonStable = false;
  static uint32_t buttonChangedAtMs = 0;
  static uint32_t lastPollAtMs = 0;

  const uint32_t nowMs = millis();
  if (nowMs - lastPollAtMs < kEncoderPollIntervalMs) {
    return kNoUpdate;
  }
  lastPollAtMs = nowMs;

  int16_t count = 0;
  if (!readEncoderCount(count)) {
    haveCount = false;  // Bus hiccup: re-sync; never jog from a stale count.
    return kNoUpdate;
  }
  if (!haveCount) {
    lastCount = count;
    haveCount = true;
  } else if (count != lastCount) {
    const int16_t delta = static_cast<int16_t>(count - lastCount);  // Wrap-safe.
    lastCount = count;
    if (delta >= -kEncoderJumpThreshold && delta <= kEncoderJumpThreshold &&
        jogMode != kJogOff) {
      // The Teensy owns the deg-per-tick step size and all safety gates.
      Serial2.printf("J %c %d\n", jogMode == kJogPitch ? 'P' : 'R', delta);
    }
  }

  uint16_t updates = kNoUpdate;
  bool pressed = false;
  if (readEncoderButtonPressed(pressed)) {
    if (pressed != buttonRaw) {
      buttonRaw = pressed;
      buttonChangedAtMs = nowMs;
    }
    if (buttonRaw != buttonStable &&
        nowMs - buttonChangedAtMs >= kButtonDebounceMs) {
      buttonStable = buttonRaw;
      if (buttonStable) {  // Toggle on stable press: off -> pitch -> roll.
        jogMode = static_cast<JogMode>((jogMode + 1) % 3);
        applyJogModeIndicators();
        updates |= kJogUpdate;
      }
    }
  }
  return updates;
}

bool parseFloat(const char* token, float& value) {
  if (token == nullptr || *token == '\0') {
    return false;
  }
  char* end = nullptr;
  value = strtof(token, &end);
  return end != token && *end == '\0';
}

bool floatChanged(float previous, float current) {
  if (isnan(previous) || isnan(current)) {
    return isnan(previous) != isnan(current);
  }
  return previous != current;
}

size_t splitCsv(char* line, char* tokens[], size_t capacity) {
  size_t count = 0;
  char* save = nullptr;
  for (char* token = strtok_r(line, ",", &save); token != nullptr;
       token = strtok_r(nullptr, ",", &save)) {
    if (count == capacity) {
      return 0;
    }
    tokens[count++] = token;
  }
  return count;
}

uint16_t parseStatusLine(char* line) {
  char* tokens[kTokenCount] = {};
  const size_t count = splitCsv(line, tokens, kTokenCount);
  if (count == 0) {
    return kNoUpdate;
  }

  // tokens: SIM,boot_ms,time,framerate,pitch,roll,yaw
  if (strcmp(tokens[0], "SIM") == 0 && count == 7) {
    float values[5];
    for (size_t index = 0; index < 5; ++index) {
      if (!parseFloat(tokens[index + 2], values[index])) {
        return kNoUpdate;
      }
    }

    uint16_t updates = kNoUpdate;
    if (!state.haveSim || floatChanged(state.simulationTime, values[0])) {
      updates |= kSimTimeUpdate;
    }
    if (!state.haveSim || floatChanged(state.frameRate, values[1])) {
      updates |= kSimFrameRateUpdate;
    }
    if (!state.haveSim || floatChanged(state.simulatorPitch, values[2])) {
      updates |= kSimPitchUpdate;
    }
    if (!state.haveSim || floatChanged(state.simulatorRoll, values[3])) {
      updates |= kSimRollUpdate;
    }
    if (!state.haveSim || floatChanged(state.simulatorYaw, values[4])) {
      updates |= kSimYawUpdate;
    }
    state.simulationTime = values[0];
    state.frameRate = values[1];
    state.simulatorPitch = values[2];
    state.simulatorRoll = values[3];
    state.simulatorYaw = values[4];
    state.haveSim = true;
    return updates;
  }

  if (strcmp(tokens[0], "NET") == 0 && (count == 3 || count == 4)) {
    const char* version = count == 4 ? tokens[3] : "---";
    const bool changed = !state.haveNet ||
                         strcmp(state.ipAddress, tokens[1]) != 0 ||
                         strcmp(state.port, tokens[2]) != 0 ||
                         strcmp(state.firmwareVersion, version) != 0;
    snprintf(state.ipAddress, sizeof(state.ipAddress), "%s", tokens[1]);
    snprintf(state.port, sizeof(state.port), "%s", tokens[2]);
    snprintf(state.firmwareVersion, sizeof(state.firmwareVersion), "%s",
             version);
    state.haveNet = true;
    return changed ? kNetUpdate : kNoUpdate;
  }

  // tokens: RIG,boot_ms,status,pitch_abs,pitch,roll_abs,roll,yaw_abs,yaw
  if (strcmp(tokens[0], "RIG") == 0 && count == 9) {
    char* end = nullptr;
    const long status = strtol(tokens[2], &end, 10);
    if (end == tokens[2] || *end != '\0') {
      return kNoUpdate;
    }

    float angles[6];
    for (size_t index = 0; index < 6; ++index) {
      if (!parseFloat(tokens[index + 3], angles[index])) {
        return kNoUpdate;
      }
    }

    uint16_t updates = kNoUpdate;
    if (state.rigStatus != status) {
      updates |= kRigStatusUpdate;
    }
    if (!state.haveRig || floatChanged(state.pitchAbsolute, angles[0]) ||
        floatChanged(state.pitchOffset, angles[1])) {
      updates |= kRigPitchUpdate;
    }
    if (!state.haveRig || floatChanged(state.rollAbsolute, angles[2]) ||
        floatChanged(state.rollOffset, angles[3])) {
      updates |= kRigRollUpdate;
    }
    if (!state.haveRig || floatChanged(state.yawAbsolute, angles[4]) ||
        floatChanged(state.yawOffset, angles[5])) {
      updates |= kRigYawUpdate;
    }

    state.rigStatus = static_cast<int>(status);
    state.pitchAbsolute = angles[0];
    state.pitchOffset = angles[1];
    state.rollAbsolute = angles[2];
    state.rollOffset = angles[3];
    state.yawAbsolute = angles[4];
    state.yawOffset = angles[5];
    state.haveRig = true;
    return updates;
  }

  return kNoUpdate;
}

void showFloat(float value, char* output, size_t outputSize) {
  if (isfinite(value)) {
    snprintf(output, outputSize, "%.1f", value);
  } else {
    snprintf(output, outputSize, "--");
  }
}

const char* rigStatusText(int status) {
  switch (status) {
    case 0: return "RUNNING";
    case 1: return "IDLE";
    case 2: return "RETURNING TO ZERO";
    case 3: return "EMERGENCY STOP";
    case 4: return "ENCODER ERROR";
    case 5: return "DRIVE DISABLED";
    case 6: return "MANUAL MOVE";
    default: return "WAITING FOR RIG";
  }
}

uint16_t rigStatusColor(int status) {
  switch (status) {
    case 0: return TFT_GREEN;
    case 1: return TFT_DARKGREY;
    case 2: return TFT_YELLOW;
    case 3:
    case 4: return TFT_RED;
    case 5: return TFT_YELLOW;
    case 6: return TFT_BLUE;
    default: return TFT_DARKGREY;
  }
}

void drawStaticDashboard() {
  M5.Lcd.fillScreen(TFT_BLACK);
  M5.Lcd.setTextSize(1);
  M5.Lcd.setTextColor(TFT_CYAN, TFT_BLACK);
  M5.Lcd.setCursor(8, 5);
  M5.Lcd.print("NET");
  M5.Lcd.drawFastHLine(8, 20, 304, TFT_DARKGREY);

  M5.Lcd.setCursor(8, 27);
  M5.Lcd.print("RIG");
  M5.Lcd.setTextColor(TFT_DARKGREY, TFT_BLACK);
  M5.Lcd.setCursor(8, 69);
  M5.Lcd.print("ABSOLUTE / OFFSET FROM ZERO");

  M5.Lcd.setTextColor(TFT_CYAN, TFT_BLACK);
  M5.Lcd.setTextSize(2);
  M5.Lcd.setCursor(8, 83);
  M5.Lcd.print("P");
  M5.Lcd.setCursor(8, 106);
  M5.Lcd.print("R");
  M5.Lcd.setCursor(8, 129);
  M5.Lcd.print("Y");

  M5.Lcd.drawFastHLine(8, 153, 304, TFT_DARKGREY);
  M5.Lcd.setTextSize(1);
  M5.Lcd.setTextColor(TFT_CYAN, TFT_BLACK);
  M5.Lcd.setCursor(8, 160);
  M5.Lcd.print("SIM");
  M5.Lcd.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Lcd.setCursor(38, 160);
  M5.Lcd.print("TIME");
  M5.Lcd.setCursor(174, 160);
  M5.Lcd.print("FPS");
  M5.Lcd.setCursor(8, 176);
  M5.Lcd.print("P");
  M5.Lcd.setCursor(111, 176);
  M5.Lcd.print("R");
  M5.Lcd.setCursor(214, 176);
  M5.Lcd.print("Y");
  M5.Lcd.setTextColor(TFT_DARKGREY, TFT_BLACK);
  M5.Lcd.setCursor(8, 198);
  M5.Lcd.print("BTN B: HOME  WHEEL BTN: JOG AXIS");
}

void drawJogMode() {
  const int y = 216;
  M5.Lcd.fillRect(8, y, 304, 16, TFT_BLACK);
  M5.Lcd.setTextSize(2);
  switch (jogMode) {
    case kJogPitch:
      M5.Lcd.setTextColor(TFT_YELLOW, TFT_BLACK);
      M5.Lcd.setCursor(8, y);
      M5.Lcd.print("JOG: PITCH");
      break;
    case kJogRoll:
      M5.Lcd.setTextColor(TFT_CYAN, TFT_BLACK);
      M5.Lcd.setCursor(8, y);
      M5.Lcd.print("JOG: ROLL");
      break;
    default:
      M5.Lcd.setTextColor(TFT_DARKGREY, TFT_BLACK);
      M5.Lcd.setCursor(8, y);
      M5.Lcd.print("JOG: wheel off");
      return;  // Off mode never shows the streaming hint.
  }
  if (state.rigStatus == kRigStatusStreaming) {
    M5.Lcd.print(" (sim)");  // Jog is inhibited while telemetry streams.
  }
}

void drawNetValues() {
  M5.Lcd.fillRect(38, 2, 274, 16, TFT_BLACK);
  M5.Lcd.setTextSize(1);
  M5.Lcd.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Lcd.setCursor(38, 5);
  char networkText[32];
  snprintf(networkText, sizeof(networkText), "%s:%s", state.ipAddress,
           state.port);
  M5.Lcd.print(networkText);
  M5.Lcd.setCursor(44 + strlen(networkText) * 6, 5);
  M5.Lcd.print(state.firmwareVersion);
}

void drawRigStatus() {
  const uint16_t color = rigStatusColor(state.rigStatus);
  M5.Lcd.fillRect(8, 38, 304, 28, TFT_BLACK);
  M5.Lcd.fillCircle(20, 52, 10, color);
  M5.Lcd.setTextSize(2);
  M5.Lcd.setTextColor(color, TFT_BLACK);
  M5.Lcd.setCursor(42, 42);
  M5.Lcd.printf("%d  %s", state.rigStatus, rigStatusText(state.rigStatus));
}

void drawRigAngle(float absolute, float offset, int y) {
  char absoluteText[12];
  char offsetText[12];
  showFloat(absolute, absoluteText, sizeof(absoluteText));
  showFloat(offset, offsetText, sizeof(offsetText));
  M5.Lcd.fillRect(64, y, 248, 21, TFT_BLACK);
  M5.Lcd.setTextSize(2);
  M5.Lcd.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Lcd.setCursor(64, y);
  M5.Lcd.printf("%s / %s", absoluteText, offsetText);
}

void drawSimValue(float value, int x, int y, int width) {
  char valueText[12];
  showFloat(value, valueText, sizeof(valueText));
  M5.Lcd.fillRect(x, y, width, 14, TFT_BLACK);
  M5.Lcd.setTextSize(1);
  M5.Lcd.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Lcd.setCursor(x, y);
  M5.Lcd.print(valueText);
}

void drawAllValues() {
  drawNetValues();
  drawRigStatus();
  drawRigAngle(state.pitchAbsolute, state.pitchOffset, 83);
  drawRigAngle(state.rollAbsolute, state.rollOffset, 106);
  drawRigAngle(state.yawAbsolute, state.yawOffset, 129);
  drawSimValue(state.simulationTime, 68, 160, 96);
  drawSimValue(state.frameRate, 200, 160, 112);
  drawSimValue(state.simulatorPitch, 18, 176, 80);
  drawSimValue(state.simulatorRoll, 121, 176, 80);
  drawSimValue(state.simulatorYaw, 224, 176, 88);
  drawJogMode();
}

void drawChangedValues(uint16_t updates) {
  if (updates & kNetUpdate) drawNetValues();
  if (updates & kRigStatusUpdate) drawRigStatus();
  if (updates & kRigPitchUpdate) {
    drawRigAngle(state.pitchAbsolute, state.pitchOffset, 83);
  }
  if (updates & kRigRollUpdate) {
    drawRigAngle(state.rollAbsolute, state.rollOffset, 106);
  }
  if (updates & kRigYawUpdate) {
    drawRigAngle(state.yawAbsolute, state.yawOffset, 129);
  }
  if (updates & kSimTimeUpdate) {
    drawSimValue(state.simulationTime, 68, 160, 96);
  }
  if (updates & kSimFrameRateUpdate) {
    drawSimValue(state.frameRate, 200, 160, 112);
  }
  if (updates & kSimPitchUpdate) {
    drawSimValue(state.simulatorPitch, 18, 176, 80);
  }
  if (updates & kSimRollUpdate) {
    drawSimValue(state.simulatorRoll, 121, 176, 80);
  }
  if (updates & kSimYawUpdate) {
    drawSimValue(state.simulatorYaw, 224, 176, 88);
  }
  if (updates & (kJogUpdate | kRigStatusUpdate)) {
    drawJogMode();  // Re-draw for mode toggles and the (sim) inhibit hint.
  }
}

uint16_t acceptLine() {
  if (lineOverflow || lineLength == 0) {
    lineLength = 0;
    lineOverflow = false;
    return kNoUpdate;
  }

  lineBuffer[lineLength] = '\0';
  const uint16_t updates = parseStatusLine(lineBuffer);
  lineLength = 0;
  return updates;
}

uint16_t readStatusLines() {
  uint16_t updates = kNoUpdate;
  while (Serial2.available() > 0) {
    const char value = static_cast<char>(Serial2.read());
    if (value == '\n') {
      updates |= acceptLine();
      continue;
    }
    if (value == '\r') {
      continue;
    }
    if (lineLength + 1 < sizeof(lineBuffer)) {
      lineBuffer[lineLength++] = value;
    } else {
      lineOverflow = true;
    }
  }
  return updates;
}
}

void setup() {
  M5.begin();
  M5.Lcd.setRotation(1);
  Wire.begin(kEncoderSdaPin, kEncoderSclPin);
  applyJogModeIndicators();  // Wheel LED off until an axis is selected.
  drawStaticDashboard();
  drawAllValues();

  Serial2.begin(kUartBaud, SERIAL_8N1, kUartRxPin, kUartTxPin);
}

void loop() {
  M5.update();
  if (M5.BtnB.wasPressed()) {
    Serial2.println("H");
  }
  uint16_t updates = readStatusLines();
  updates |= serviceJogEncoder();
  drawChangedValues(updates);
}