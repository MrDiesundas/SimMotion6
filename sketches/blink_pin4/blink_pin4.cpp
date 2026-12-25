// Teensy 4.1 test sketch
//  - EN outputs / LEDs on pins 4, 8 and 30 follow the enable switch input
//    EN_ON_DETECT (pin 32, 10k pull-down on the PCB): HIGH -> outputs HIGH (LEDs on),
//    LOW -> outputs LOW (LEDs off). Debounced 20 ms.
//    (on the SimMotion PCB pins 4/8/30 are P/R/Y_EN_LV and only drive the RJ45 jack LEDs;
//     the servo SON is switched by the e-stop relay K1, seen here as EN_ON_DETECT)
//  - reads three AS5048A magnetic encoders (P, R, Y) over SPI every 100 ms,
//    prints them on USB and sends an AX status line to the M5Stack on Serial1
//  - manual jog: J,<P|R|Y>,<ticks> (from the M5Stack encoder or USB) moves one servo
//    axis by ticks * JOG_PULSES_PER_TICK pulses (pulse + direction via AM26C31).
//    Only while EN_ON_DETECT is HIGH (drive enabled); queued pulses are dropped as soon
//    as it goes LOW.
//
// M5Stack link: Serial1 115200 8N1, Teensy pin 1 (TX1) -> M5_RX, pin 0 (RX1) <- M5_TX
//   Teensy -> M5:
//   AX,<ms>,<P en>,<P deg>,<P agc>,<P flags>,<R en>,...,<Y en>,<Y deg>,<Y agc>,<Y flags>
//   en: 1 = EN output HIGH (LED on)
//   flags: 1 SPI_ERR, 2 MAG_LOW, 4 MAG_HIGH, 8 COF, 16 OCF
//   M5 -> Teensy:
//   J,<P|R|Y>,<ticks>      ticks: signed encoder detents
//
// Servo pulse/dir pins (PCB nets *_PULSE_LV / *_DIR_LV):
//   P: pulse 2, dir 3     R: pulse 5, dir 6     Y: pulse 29, dir 33
//
// AS5048A wiring (Teensy SPI0, shared bus via RJ45 jacks):
//   SCK -> 13    MISO -> 12    MOSI -> 11
//   CS:  P -> 10 (SPI_CS_P)   R -> 37 (SPI_CS_R)   Y -> 36 (SPI_CS_Y)
#include <Arduino.h>
#include <SPI.h>

// ---------- EN outputs / enable switch ----------
constexpr uint8_t EN_ON_DETECT_PIN = 32;
constexpr uint32_t EN_DEBOUNCE_MS = 20;

// ---------- AS5048A ----------
struct Channel { const char *name; uint8_t cs; uint8_t en; };
constexpr Channel CHANNELS[] = {
  {"P", 10, 4},
  {"R", 37, 8},
  {"Y", 36, 30},
};

// AX line flag bits
constexpr uint8_t FLAG_SPI_ERR  = 1;
constexpr uint8_t FLAG_MAG_LOW  = 2;
constexpr uint8_t FLAG_MAG_HIGH = 4;
constexpr uint8_t FLAG_COF      = 8;
constexpr uint8_t FLAG_OCF      = 16;
constexpr uint32_t SENSOR_PERIOD_MS = 100;
const SPISettings AS5048_SPI(1000000, MSBFIRST, SPI_MODE1);  // up to 10 MHz allowed

// Register addresses
constexpr uint16_t REG_NOP        = 0x0000;
constexpr uint16_t REG_CLEAR_ERR  = 0x0001;
constexpr uint16_t REG_DIAG_AGC   = 0x3FFD;
constexpr uint16_t REG_MAGNITUDE  = 0x3FFE;
constexpr uint16_t REG_ANGLE      = 0x3FFF;

// Even parity over bits 0..14, placed in bit 15
static uint16_t withParity(uint16_t v) {
  v &= 0x7FFF;
  return v | ((__builtin_popcount(v) & 1) << 15);
}

static uint16_t transfer16(uint8_t cs, uint16_t out) {
  SPI.beginTransaction(AS5048_SPI);
  digitalWrite(cs, LOW);
  uint16_t in = SPI.transfer16(out);
  digitalWrite(cs, HIGH);
  SPI.endTransaction();
  delayMicroseconds(1);  // CS high time between frames (>= 350 ns)
  return in;
}

// Read a register. The AS5048A returns the answer on the *next* frame,
// so send the read command, then a NOP to clock the result out.
// Returns true if the frame is valid (parity OK, no error flag).
static bool readReg(uint8_t cs, uint16_t addr, uint16_t &value) {
  transfer16(cs, withParity(0x4000 | addr));     // bit 14 = read
  uint16_t r = transfer16(cs, withParity(REG_NOP));
  value = r & 0x3FFF;
  bool parityOk = (__builtin_popcount(r) & 1) == 0;
  bool errFlag  = r & 0x4000;
  if (errFlag) {                                  // clear error register
    transfer16(cs, withParity(0x4000 | REG_CLEAR_ERR));
    transfer16(cs, withParity(REG_NOP));
  }
  return parityOk && !errFlag;
}

static char lastAx[160] = "(none yet)";
static bool enPinLevel = LOW;                    // debounced EN_ON_DETECT (drive enabled)

// ---------- Manual jog (pulse + direction) ----------
// Drive default PA11 = 10000 pulses per motor revolution:
// 500 pulses per detent = 18 deg at the motor (0.36 deg at a 1:50 gearbox).
constexpr int32_t JOG_PULSES_PER_TICK = 500;
constexpr int32_t JOG_MAX_PENDING = 10 * JOG_PULSES_PER_TICK;  // stop <= 0.25 s after the wheel
constexpr uint32_t JOG_ISR_PERIOD_US = 25;  // one edge per ISR -> 20 kHz pulse rate (2 rev/s motor)
constexpr uint8_t JOG_DIR_SETUP_TICKS = 2;  // 50 us direction setup before the first pulse

struct JogAxis {
  uint8_t pulsePin;
  uint8_t dirPin;
  bool dirInvert;                // flip if + ticks move the axis the wrong way
};
constexpr JogAxis JOG_AXES[] = {
  {2, 3, false},                 // P
  {5, 6, false},                 // R
  {29, 33, false},               // Y
};
constexpr int JOG_AXIS_COUNT = sizeof(JOG_AXES) / sizeof(JOG_AXES[0]);

static IntervalTimer jogTimer;
static volatile int32_t jogPending[JOG_AXIS_COUNT];   // pulses still to send (signed)
static volatile int32_t jogPosition[JOG_AXIS_COUNT];  // pulses sent since boot (signed)
static volatile bool jogPulseHigh[JOG_AXIS_COUNT];
static volatile int8_t jogDir[JOG_AXIS_COUNT];        // 0 = not set yet, +1 / -1
static volatile uint8_t jogSettle[JOG_AXIS_COUNT];

static void jogIsr() {
  for (int i = 0; i < JOG_AXIS_COUNT; ++i) {
    const JogAxis &ax = JOG_AXES[i];
    if (jogPulseHigh[i]) {                       // finish the pulse (25 us high, 50 us period)
      digitalWriteFast(ax.pulsePin, LOW);
      jogPulseHigh[i] = false;
      continue;
    }
    const int32_t pending = jogPending[i];
    if (pending == 0) continue;
    const int8_t dir = pending > 0 ? 1 : -1;
    if (dir != jogDir[i]) {                      // change direction, then wait the setup time
      digitalWriteFast(ax.dirPin, (dir > 0) != ax.dirInvert ? HIGH : LOW);
      jogDir[i] = dir;
      jogSettle[i] = JOG_DIR_SETUP_TICKS;
      continue;
    }
    if (jogSettle[i] > 0) {
      --jogSettle[i];
      continue;
    }
    digitalWriteFast(ax.pulsePin, HIGH);
    jogPulseHigh[i] = true;
    jogPending[i] = pending - dir;
    jogPosition[i] = jogPosition[i] + dir;
  }
}

static void jogStopAll() {
  noInterrupts();
  for (int i = 0; i < JOG_AXIS_COUNT; ++i) jogPending[i] = 0;
  interrupts();
}

// Handles "J,<P|R|Y>,<ticks>". Returns false if the line is not a jog command.
static bool handleJogLine(const char *line, const char *source) {
  if (line[0] != 'J' || line[1] != ',') return false;
  int axis = -1;
  for (int i = 0; i < JOG_AXIS_COUNT; ++i) {
    if (line[2] == CHANNELS[i].name[0]) axis = i;
  }
  char *end = nullptr;
  const long ticks = (axis >= 0 && line[3] == ',') ? strtol(line + 4, &end, 10) : 0;
  if (axis < 0 || end == line + 4 || *end != '\0' || ticks < -1000 || ticks > 1000) {
    Serial.printf("JOG %s: bad command '%s'\n", source, line);
    return true;
  }
  if (enPinLevel != HIGH) {
    Serial.printf("JOG %s: %s %+ld ignored, drive not enabled (EN_ON_DETECT LOW)\n", source,
                  CHANNELS[axis].name, ticks);
    return true;
  }
  noInterrupts();
  int32_t p = jogPending[axis] + static_cast<int32_t>(ticks) * JOG_PULSES_PER_TICK;
  if (p > JOG_MAX_PENDING) p = JOG_MAX_PENDING;
  if (p < -JOG_MAX_PENDING) p = -JOG_MAX_PENDING;
  jogPending[axis] = p;
  const int32_t pos = jogPosition[axis];
  interrupts();
  Serial.printf("JOG %s: %s %+ld ticks -> pending %ld, position %ld pulses\n", source,
                CHANNELS[axis].name, ticks, static_cast<long>(p), static_cast<long>(pos));
  return true;
}

// Line assembler for one input stream; returns a finished line or nullptr.
struct LineReader {
  char buf[48];
  size_t len = 0;
  bool overflow = false;
  const char *feed(char c) {
    if (c == '\r') return nullptr;
    if (c == '\n') {
      const bool ok = !overflow && len > 0;
      buf[ok ? len : 0] = '\0';
      len = 0;
      overflow = false;
      return ok ? buf : nullptr;
    }
    if (len + 1 < sizeof(buf)) buf[len++] = c; else overflow = true;
    return nullptr;
  }
};
static LineReader usbLine;
static LineReader m5Line;

// ---------- UART pin test (USB commands: 'p' = pin test, 'u' = back to UART) ----------
// In pin test mode Serial1 is stopped; pin 1 (TX1) toggles at 10 Hz, pin 0 (RX1) at 5 Hz.
constexpr uint8_t UART_RX_PIN = 0;
constexpr uint8_t UART_TX_PIN = 1;
static bool pinTestMode = false;

// Reads a pin with the internal pull-down and pull-up. A healthy, unconnected pin
// follows the pull (0 then 1); a pin stuck at one level is shorted or driven externally.
static void pullTest(uint8_t pin) {
  pinMode(pin, INPUT_PULLDOWN);
  delay(5);
  int withPullDown = digitalRead(pin);
  pinMode(pin, INPUT_PULLUP);
  delay(5);
  int withPullUp = digitalRead(pin);
  const char *verdict = (withPullDown == 0 && withPullUp == 1) ? "OK (follows pulls)"
                      : (withPullDown == 1 && withPullUp == 1) ? "STUCK HIGH (short to 3.3V or driven high)"
                      : (withPullDown == 0 && withPullUp == 0) ? "STUCK LOW (short to GND or driven low)"
                      : "odd";
  Serial.printf("  pin %u: pull-down -> %d, pull-up -> %d : %s\n", pin, withPullDown, withPullUp, verdict);
}

static void startPinTest() {
  Serial1.end();
  Serial.println("PIN TEST: Serial1 stopped. Pull test (disconnect the M5Stack for a clean result):");
  pullTest(UART_RX_PIN);
  pullTest(UART_TX_PIN);
  pinMode(UART_RX_PIN, OUTPUT);
  pinMode(UART_TX_PIN, OUTPUT);
  Serial.println("PIN TEST: toggling pin 1 at 10 Hz and pin 0 at 5 Hz. Send 'u' to return to UART.");
  pinTestMode = true;
}

static void stopPinTest() {
  pinMode(UART_RX_PIN, INPUT);
  pinMode(UART_TX_PIN, INPUT);
  Serial1.begin(115200);
  pinTestMode = false;
  Serial.println("UART mode: Serial1 115200 running again.");
}

void setup() {
  for (const Channel &ch : CHANNELS) {
    pinMode(ch.en, OUTPUT);
    digitalWrite(ch.en, LOW);                // LED off until the switch reads HIGH
    pinMode(ch.cs, OUTPUT);                  // all CS high before SPI starts
    digitalWrite(ch.cs, HIGH);
  }
  pinMode(EN_ON_DETECT_PIN, INPUT);          // external 10k pull-down (R12)
  SPI.begin();  // SCK 13, MISO 12, MOSI 11
  for (const JogAxis &ax : JOG_AXES) {       // pulse idle LOW, direction LOW
    pinMode(ax.pulsePin, OUTPUT);
    digitalWriteFast(ax.pulsePin, LOW);
    pinMode(ax.dirPin, OUTPUT);
    digitalWriteFast(ax.dirPin, LOW);
  }
  jogTimer.begin(jogIsr, JOG_ISR_PERIOD_US);

  Serial1.begin(115200);                     // M5Stack
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}
  Serial.println("AS5048A test, per channel: deg  mag  agc  flags");
}

void loop() {
  uint32_t now = millis();

  // USB: single keys '?' (build stamp + last AX line), 'p' (pin test), 'u' (back to UART)
  // act immediately; "J,<P|R|Y>,<ticks>" + newline jogs an axis.
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (usbLine.len == 0 && c == '?') {
      Serial.printf("BUILD %s %s  mode %s  EN %s  jog pos P %ld R %ld Y %ld  last: %s\n",
                    __DATE__, __TIME__, pinTestMode ? "PIN TEST" : "UART",
                    enPinLevel ? "ON" : "OFF", static_cast<long>(jogPosition[0]),
                    static_cast<long>(jogPosition[1]), static_cast<long>(jogPosition[2]), lastAx);
    } else if (usbLine.len == 0 && c == 'p') {
      if (!pinTestMode) startPinTest();
    } else if (usbLine.len == 0 && c == 'u') {
      if (pinTestMode) stopPinTest();
    } else if (const char *line = usbLine.feed(c)) {
      if (!handleJogLine(line, "USB")) Serial.printf("unknown command '%s'\n", line);
    }
  }
  // M5Stack: jog commands from the encoder
  while (!pinTestMode && Serial1.available() > 0) {
    if (const char *line = m5Line.feed(static_cast<char>(Serial1.read()))) {
      if (!handleJogLine(line, "M5")) Serial.printf("M5: unknown line '%s'\n", line);
    }
  }
  if (pinTestMode) {
    static uint32_t lastToggle = 0;
    static uint8_t phase = 0;
    if (now - lastToggle >= 50) {            // 50 ms steps: pin 1 = 10 Hz, pin 0 = 5 Hz
      lastToggle = now;
      ++phase;
      digitalWriteFast(UART_TX_PIN, phase & 1);
      digitalWriteFast(UART_RX_PIN, (phase >> 1) & 1);
    }
  }

  // EN outputs follow EN_ON_DETECT once it has been stable for EN_DEBOUNCE_MS
  static bool enRaw = LOW;
  static uint32_t enRawSince = 0;
  const bool raw = digitalReadFast(EN_ON_DETECT_PIN);
  if (raw != enRaw) {
    enRaw = raw;
    enRawSince = now;
  }
  if (enRaw == LOW) jogStopAll();            // drive off: drop queued pulses at once (no debounce)
  if (enRaw != enPinLevel && now - enRawSince >= EN_DEBOUNCE_MS) {
    enPinLevel = enRaw;
    for (const Channel &ch : CHANNELS) digitalWriteFast(ch.en, enPinLevel);
    Serial.printf("EN_ON_DETECT %s -> EN outputs %s\n", enPinLevel ? "HIGH" : "LOW",
                  enPinLevel ? "ON" : "OFF");
  }

  static uint32_t lastSensor = 0;
  if (now - lastSensor >= SENSOR_PERIOD_MS) {
    lastSensor = now;

    char ax[160];
    int axLen = snprintf(ax, sizeof(ax), "AX,%lu", (unsigned long)now);

    for (const Channel &ch : CHANNELS) {
      uint16_t angle, mag, diag;
      bool okA = readReg(ch.cs, REG_ANGLE, angle);
      bool okM = readReg(ch.cs, REG_MAGNITUDE, mag);
      bool okD = readReg(ch.cs, REG_DIAG_AGC, diag);

      float deg = angle * (360.0f / 16384.0f);
      uint8_t agc = diag & 0xFF;  // 0 = strong field, 255 = weak field

      Serial.printf("%s: %7.2f deg m%5u a%3u ", ch.name, deg, mag, agc);
      if (diag & 0x0100) Serial.print("OCF ");          // offset compensation finished
      if (diag & 0x0200) Serial.print("COF ");          // CORDIC overflow
      if (diag & 0x0400) Serial.print("MAG_HIGH ");     // magnet too close/strong
      if (diag & 0x0800) Serial.print("MAG_LOW ");      // magnet too far/weak
      if (!(okA && okM && okD)) Serial.print("SPI_ERR ");
      Serial.print("| ");

      uint8_t flags = 0;
      if (!(okA && okM && okD)) flags |= FLAG_SPI_ERR;
      if (diag & 0x0800) flags |= FLAG_MAG_LOW;
      if (diag & 0x0400) flags |= FLAG_MAG_HIGH;
      if (diag & 0x0200) flags |= FLAG_COF;
      if (diag & 0x0100) flags |= FLAG_OCF;
      bool enabled = enPinLevel == HIGH;     // all EN pins follow pin 32
      axLen += snprintf(ax + axLen, sizeof(ax) - axLen, ",%d,%.2f,%u,%u",
                        enabled ? 1 : 0, deg, agc, flags);
    }
    Serial.println();
    if (!pinTestMode) Serial1.println(ax);
    memcpy(lastAx, ax, sizeof(lastAx));
  }
}
