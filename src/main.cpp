/*
 * Teensy 4.1 motion controller: receives simulator telemetry, drives
 * stepper axes with AS5600 feedback, and reports status/accepts commands
 * over the M5Stack UART.
 *
 * History
 * 2026-10-10 - V5.0: Added M5Stack homing/status support, smooth pin-32
 * 2026-10-10 - V5.1: Added re-arm functionality, and 3.2:1 motor transmission scaling.
 * 2026-10-10 - V5.2: Improved telemetry handling (interpolation) and axis control.
 * 2026-10-11 - V5.3: Addapt ip address to 10.0.0.2 and adapt msfs2024_to_xplane_udp.py to optimizes smoothness
 * 2026-10-12 - V5.4: Add jerk-limited velocity ramp while preserving V5.3 tuning.
 * 2026-10-12 - V5.6: Restore the V5.3-era 1 kHz filtered PD controller and measured pulse-rate limits.
 * 2026-10-14 - V5.7: Telemetry timeout 650 ms, resume wash-in 250 ms, 1500 ms power-settle soft-start on enable.
 * 2026-10-17 - V5.8: Stall hardening: status output throttled to 2 Hz, CON debug lines off by default,
 *                    encoder reads tolerate transient I2C glitches (retry + consecutive-failure e-stop),
 *                    pin-32 e-stop input debounced (20 ms) instead of latched directly from the ISR.
 * 2026-10-17 - V5.9: Jump profiler: 1 kHz window maxima (WND line), threshold breach events (JMP line,
 *                    USB only), encoder plausibility gate, step-pulse counter in the driver ISR.
 * 2026-10-17 - V5.10: Fix V5.9 slow-command freeze (speed floor 1 -> 50 steps/s, period cap 20 ms:
 *                     the PIT only reloads LDVAL at interval end, so 400-1000 ms periods stalled
 *                     X-Plane cruise tracking). Non-blocking USB status (drop, never stall, when the
 *                     host stops draining - the joystick-logger standby hang). 2 s WDOG1 watchdog.
 * 2026-10-18 - V5.11: Linkage calibration vs the WitMotion platform IMU: the AS5600 sits upstream of
 *                     the gearbox/linkage, so pitch drives 3.3x / roll 2.8x more encoder travel per
 *                     commanded platform degree. Per-axis encoder-to-platform ratio + steps-per-degree;
 *                     limits and RIG reporting remain in real platform degrees.
 * 2026-10-19 - V5.12: kRollLinkageFactor = 1.4f (before 2.8) and kPitchLinkageFactor = 1.6f (before 3.3) 
 * 2026-10-20 - V5.13: kRollLinkageFactor = 0.7f (before 1.4) and kPitchLinkageFactor = 0.8f (before 1.6) 
 *                     and Limiting switch rised up to 40 degrees for pitch and roll
 * 2026-10-20 - V5.14: Change ethernet from NativeEthernet library to QNEthernet library for better performance and stability
 * 2026-10-21 - V5.15: Reduced wire clock to 100kHz
 * 2026-10-22 - V5.16: Crash-hunt bisect switches: kSerialIoEnabled (serial-I/O exclusion run
 *                     showed steady-state serial is NOT the crash cause; interfaces back on)
 *                     and kEmulateEncoderAngles (synthetic AS5600 angles, I2C untouched) to
 *                     isolate the encoder bus as an EMI suspect. Added
 *                     python/udp_telemetry_stress.py capture tool.
 * 2026-10-24 - V5.17: Phase breadcrumb in slot #1 (a watchdog reset now names the exact
 *                     setup()/loop() region that hung). DWT CYCCNT vs millis() stall probe:
 *                     blue pin-7 LED latch + one-shot STALL / STALL-ended USB lines + freeze
 *                     accounting. Boot crash report retained until a USB host listens.
 *                     SIM/RIG records gain boot_ms for mid-capture reboot detection
 *                     (m5stack parser + README, serial logger legacy-compatible parsing,
 *                     reboot_jumps(), tests).
 * 2026-10-24 - V5.18: Re-enable the real AS5600 encoders on I2C
 *                     (kEmulateEncoderAngles = false) after the phone-charger run
 *                     showed 20+ min freeze-free operation => PC USB power/ground
 *                     loop back as prime suspect.
 * 2026-10-24 - V5.19: UDP log channel (io/UdpLogStream): SIM/RIG/NET status plus
 *                     WND/JMP/STALL diagnostics mirror to 10.0.0.1:49002 as one
 *                     datagram per line (drops on congestion, never blocks), and
 *                     the retained boot CrashReport delivers over Ethernet when
 *                     no USB host attaches - the rig can run phone-charger
 *                     powered with no USB cable while
 *                     python/teensy_serial_logger.py --udp captures.
 * 2026-10-24 - V5.20: Manual jog command J <P|R> <ticks> (1 tick = kJogStepDeg,
 *                     2.0 deg after on-rig tuning) for the M5Stack Unit Encoder
 *                     (U135) wheel on
 *                     Port A: a delta move on the current manual target, clamped
 *                     by the axis travel limits, ignored while telemetry
 *                     streams or homing runs. M stays the explicit USB takeover.
 * 2026-10-25 - V5.21: Angle-dependent kPitchLinkageFactor / kRollLinkageFactor: the
 *                     calibrated values (pitch 0.8, roll 0.7) now apply at +-20 deg and
 *                     beyond, scaling linearly up to 2x around 0 deg (pitch 1.6,
 *                     roll 1.4). Encoder<->position conversion integrates the curve so
 *                     both directions remain exact inverses; steps-per-degree and the
 *                     encoder resolution use the same multiplier.
 * 2026-11-06 - V6.00: Adapt on new hardware
 */

#include <Arduino.h>
#include <Wire.h>

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "io/As5600Encoder.h"
#include "io/StepDirDriver.h"
#include "io/UdpLogStream.h"
#include "io/UdpTelemetryReceiver.h"
#include "motion/Config.h"

namespace {
constexpr int kEmergencyStatusPin = 32;  // External emergency-stop status; LOW means active.
constexpr uint32_t kHeartbeatIntervalMs = 500;
constexpr uint8_t kEncoderAddress = 0x36;  // I2C address shared by the AS5600 encoders.
// AS5600 bus speed: 100 kHz (not 400 kHz) trades sample freshness (~280 us per
// angle read vs ~70 us) for noise margin - longer bits are far harder for
// stepper/EMI glitches to corrupt and tolerate weaker pull-ups and longer
// wires. Reads still fit the 1 kHz control tick (2 axes ~0.56 ms).
constexpr uint32_t kI2cClockHz = 100000;
// Serial I/O bisect switch. 2026-10-22 test: crashes persisted with both
// interfaces off => steady-state serial I/O is NOT the root cause; serial is
// back on for full logging. Set to false to re-run the exclusion at any time.
constexpr bool kSerialIoEnabled = true;
// One jog-wheel detent (M5Stack Unit Encoder U135) in platform degrees. The
// wheel sends signed tick counts; this firmware owns the conversion so the
// step size has a single source of truth. Tuned on-rig 2026-10-24: 0.1 too
// slow, 10.0 too coarse -> settled on 2.0 deg per detent.
constexpr float kJogStepDeg = 2.0f;
constexpr char kFirmwareVersion[] = "V5.21 25.10.2026";  // Version reported to the M5Stack.

struct MotorPositionParameters {
  float encoderZeroDegrees;      // AS5600 angle that represents axis position zero.
  float encoderDirectionSign;    // Converts encoder rotation to positive axis rotation.
  float encoderToPlatformRatio;  // Encoder-shaft to REAL platform ratio, incl. the linkage.
};

struct MotorMotionParameters {
  float motorStepsPerRevolution;     // Effective motor steps per axis revolution.
  float maximumSpeedStepsPerSecond;  // Measured pitch/roll pulse-rate limit.
  float positionGain;                // Proportional gain: deg/s per degree of error.
  float derivativeGain;              // Derivative damping gain.
  float maximumPositionDegrees;      // Legacy mechanical travel limit.
};

struct AxisState {
  AxisState(const char* axisName, char axisCommand, bool isEnabled,
            bool wrapTarget, io::As5600Encoder* axisEncoder,
            io::StepDirDriver* axisMotor, int axisStepPin, int axisDirectionPin,
            int axisEnablePin, MotorPositionParameters axisPositionParameters,
            MotorMotionParameters axisMotionParameters)
      : name(axisName),
        command(axisCommand),
        enabled(isEnabled),
        wrapTelemetryTarget(wrapTarget),
        encoder(axisEncoder),
        motor(axisMotor),
        stepPin(axisStepPin),
        directionPin(axisDirectionPin),
        enablePin(axisEnablePin),
        positionParameters(axisPositionParameters),
        motionParameters(axisMotionParameters),
        positionDegrees(0.0f),
        targetDegrees(0.0f),
        commandedVelocity(0.0f),
        commandedAcceleration(0.0f),
        commandedJerk(0.0f),
        previousPositionErrorDegrees(0.0f),
        filteredPositionErrorRateDegreesPerSecond(0.0f),
        controllerStateInitialized(false),
        streamResumeStartPositionDegrees(0.0f),
        streamResumeStartedAtMs(0),
        streamResumeDurationMs(0),
        streamResumeEased(false),
        haveEncoderSample(false),
        encoderFailures(0),
        encoderOutliers(0),
        encoderOutlierStreak(0),
        previousProfilerTargetDegrees(0.0f),
        previousProfilerPositionDegrees(0.0f),
        profilerStateInitialized(false),
        windowMaxTargetStepDegrees(0.0f),
        windowMaxPositionErrorDegrees(0.0f),
        windowMaxPositionStepDegrees(0.0f),
        windowMaxCommandedVelocity(0.0f),
        reportedStepCount(0),
        motorEnabled(false),
        motorEnabledAtMs(0),
        driverInhibited(false),
        streamStopping(false),
        streamResuming(false),
        returningToZero(false) {}

  const char* name;
  char command;
  bool enabled;
  bool wrapTelemetryTarget;
  io::As5600Encoder* encoder;
  io::StepDirDriver* motor;
  int stepPin;
  int directionPin;
  int enablePin;
  MotorPositionParameters positionParameters;
  MotorMotionParameters motionParameters;
  float positionDegrees;
  float targetDegrees;
  float commandedVelocity;
  float commandedAcceleration;
  float commandedJerk;
  float previousPositionErrorDegrees;
  float filteredPositionErrorRateDegreesPerSecond;
  bool controllerStateInitialized;
  float streamResumeStartPositionDegrees;
  uint32_t streamResumeStartedAtMs;
  uint32_t streamResumeDurationMs;
  bool streamResumeEased;
  bool haveEncoderSample;
  uint8_t encoderFailures;  // Consecutive failed I2C reads; basis for the fault latch.
  uint16_t encoderOutliers;  // Cumulative rejected glitch samples (reported in WND).
  uint8_t encoderOutlierStreak;  // Consecutive outliers; accepted as real motion past the limit.
  float previousProfilerTargetDegrees;
  float previousProfilerPositionDegrees;
  bool profilerStateInitialized;
  float windowMaxTargetStepDegrees;  // 1 kHz window maxima, cleared on WND emit.
  float windowMaxPositionErrorDegrees;
  float windowMaxPositionStepDegrees;
  float windowMaxCommandedVelocity;  // Discriminator: PD demand during a freeze.
  uint32_t reportedStepCount;  // Step counter snapshot for the WND delta.
  bool motorEnabled;
  uint32_t motorEnabledAtMs;  // millis() when the motor was last enabled, for the soft-start ramp.
  bool driverInhibited;
  bool streamStopping;
  bool streamResuming;
  bool returningToZero;
};

constexpr float kAxisRangeLimitDegrees = 30.0f;  // Fallback limit for axes without a measured legacy bound.
constexpr float kEncoderToPlatformRatio = 1.2f;  // Legacy encoder-shaft to platform-angle conversion.
constexpr float kLegacyDegreesPerStep = 0.0045f;  // Original measured platform degrees per motor pulse.
// The AS5600 encoders sit upstream of the gearbox/linkage: one encoder degree
// moves the real platform less than the legacy calibration assumed, so the
// rig under-moved. Calibrated 2026-10-18 against the WitMotion IMU on the real
// platform: pitch needs 3.3x and roll 2.8x more encoder travel per commanded
// platform degree. Yaw is unused on the rig -> 1.0.
// V5.21: these factors are the ANGLE-DEPENDENT BASE value: they apply at
// |angle| >= kLinkageBaseAngleDegrees (+-20 deg); between there and 0 deg the
// effective factor scales linearly up to exactly 2x at neutral (pitch 0.8 ->
// 1.6, roll 0.7 -> 1.4 around 0 deg).
constexpr float kPitchLinkageFactor = 0.8f; //3.3 reuced from 1.6 to 0.8 (base at +-20 deg)
constexpr float kRollLinkageFactor = 0.7f; //2.8 reduced from 1.4 to 0.7 (base at +-20 deg)
constexpr float kYawLinkageFactor = 1.0f;
// Platform angle where the linkage curve reaches the calibrated base factor
// (1x); the multiplier is 2x at 0 deg and held at 1x beyond +-20 deg.
constexpr float kLinkageBaseAngleDegrees = 20.0f;
constexpr float kMaximumCommandRateDegreesPerSecond = 120.0f;
constexpr float kDerivativeFilterAlphaAt1kHz = 0.1f;
constexpr float kStopVelocityStepsPerSecond = 1.0f;
// V5.21: angle-dependent linkage gain. Multiplier for a calibrated (base)
// linkage factor at a given platform angle: exactly 2x at 0 deg, falling
// linearly to 1x at +-kLinkageBaseAngleDegrees and held there out to the
// travel limit.
float linkageAngleMultiplier(float positionDegrees) {
  const float magnitude =
      fminf(fabsf(positionDegrees), kLinkageBaseAngleDegrees);
  return 2.0f - magnitude / kLinkageBaseAngleDegrees;
}

// Platform position -> encoder travel (signed encoder degrees, zero at the
// axis neutral). Because the factor varies with the angle, travel is the
// INTEGRAL of the effective ratio (base ratio x multiplier), i.e. "encoder
// travel per platform degree" summed over the move. That keeps this mapping
// the exact inverse of encoderAngleToPosition at every angle, so the RIG
// absolute-angle report and the feedback path never disagree.
float linkageTravelEncoderDegrees(const AxisState& axis,
                                  float positionDegrees) {
  const float magnitude = fabsf(positionDegrees);
  float scaledMagnitude;  // Travel before scaling by the base ratio.
  if (magnitude <= kLinkageBaseAngleDegrees) {
    // Integral of (2 - p/B) dp = 2p - p^2/(2B) over the ramp region.
    scaledMagnitude =
        2.0f * magnitude -
        magnitude * magnitude / (2.0f * kLinkageBaseAngleDegrees);
  } else {
    // Ramp corner (1.5B at |p| = B) plus the flat region beyond it.
    scaledMagnitude = magnitude + 0.5f * kLinkageBaseAngleDegrees;
  }
  scaledMagnitude *= axis.positionParameters.encoderToPlatformRatio;
  return positionDegrees < 0.0f ? -scaledMagnitude : scaledMagnitude;
}

float encoderResolutionDegrees(const AxisState& axis) {
  // One AS5600 count expressed in real platform degrees for this axis. The
  // angle-dependent factor scales it: near neutral one count covers more
  // platform degrees (factor is 2x there).
  return 360.0f / (4096.0f * axis.positionParameters.encoderToPlatformRatio *
                   linkageAngleMultiplier(axis.positionDegrees));
}
constexpr MotorPositionParameters kPitchPosition = {
    100.0f, -1.0f,
    kEncoderToPlatformRatio * kPitchLinkageFactor};  // Pitch zero, direction, ratio.
constexpr MotorPositionParameters kRollPosition = {
    123.0f, -1.0f,
    kEncoderToPlatformRatio * kRollLinkageFactor};  // Roll zero, direction, ratio.
constexpr MotorPositionParameters kYawPosition = {
    0.0f, 1.0f,
    kEncoderToPlatformRatio * kYawLinkageFactor};  // Yaw zero, direction, ratio.

// The original firmware measured a 14 kHz reliable pitch/roll pulse-rate
// ceiling. Its active controller used Kp=12, Kd=0.5, and a 0.1 derivative
// filter at 1 kHz. The same motor and transmission make those values reusable.
constexpr MotorMotionParameters kPitchMotion = {
    360.0f / kLegacyDegreesPerStep * kPitchLinkageFactor,  // Pulses per REAL platform revolution.
    14000.0f,                                 // Measured maximum pulse rate (steps/second).
    12.0f,                                    // Proportional gain (deg/s per degree).
    0.5f,                                     // Derivative damping gain.
    40.0f};                                   // Pitch travel limit in real platform degrees. 19 ->
constexpr MotorMotionParameters kRollMotion = {
    360.0f / kLegacyDegreesPerStep * kRollLinkageFactor,  // Pulses per REAL platform revolution.
    14000.0f,                                 // Measured maximum pulse rate (steps/second).
    12.0f,                                    // Proportional gain (deg/s per degree).
    0.5f,                                     // Derivative damping gain.
    40.0f};                                   // Roll travel limit in real platform degrees. 18 ->
constexpr MotorMotionParameters kYawMotion = {
    360.0f / kLegacyDegreesPerStep * kYawLinkageFactor,  // Pulses per REAL platform revolution.
    5000.0f,                                  // Original yaw frequency ceiling.
    12.0f,                                    // Controller remains disabled by default.
    0.5f,
    kAxisRangeLimitDegrees};

constexpr uint32_t kStreamWashInDurationMs = 250;  // Blend duration when telemetry resumes normally.
constexpr uint32_t kEnableSwitchWashInDurationMs = 2000;  // Slower blend after pin 32 re-arms.
constexpr uint32_t kTelemetryInterpolationDelayMs = 40;  // Buffer time for smoothing uneven UDP arrivals.
constexpr size_t kTelemetryHistorySize = 16;  // Retain samples across short packet gaps.
constexpr uint32_t kEmergencyReleaseDebounceMs = 50;  // Pin 32 must remain released this long.
constexpr uint32_t kEmergencyPressDebounceMs = 20;  // Pin 32 must stay LOW this long before latching.
constexpr uint32_t kControlIntervalUs = 1000;  // Original Teensy controller update period.
constexpr float kMaximumControlDeltaSeconds = 0.020f;  // Stall cap: never integrate a tick longer than this.
constexpr uint32_t kM5StatusIntervalMs = 500;  // Status cadence (2 Hz) for USB and M5Stack; debug output only.
constexpr bool kEmitControllerStatusLines = false;  // Heavy CON lines (USB only); enable for controller debugging.
constexpr uint8_t kEncoderReadRetries = 2;  // Extra read attempts per tick before counting a failure.
constexpr uint8_t kEncoderFailureLimit = 10;  // Consecutive failed ticks before latching a hardware fault.

// ---- Encoder emulation (crash-hunt build) ---------------------------------
// true = the I2C bus is never touched: synthetic angle values drive the
// plausibility filter, motion filters, control loop and RIG status exactly as
// a real sensor would. This isolates the AS5600/Wire bus as a crash suspect
// (EMI coupling under 48 V motor load). Set false to re-enable the encoders.
constexpr bool kEmulateEncoderAngles = false;  // V5.18: real AS5600 on I2C again.
constexpr float kEmulatedPitchDegrees = 100.0f;
constexpr float kEmulatedRollDegrees = 123.0f;
// Peak of the uniform white noise added per 1 kHz control tick. 0.05 deg is
// below the real AS5600 quantization (360/4096 = 0.088 deg per count), so the
// motors dither less than they do with real sensors.
constexpr float kEmulatedNoiseAmplitudeDeg = 0.05f;

// Jump profiler. Window maxima are sampled at the 1 kHz control tick and
// reported every status cycle (WND line, USB only); threshold breaches emit an
// immediate JMP event line. Thresholds sit far above physical behaviour:
// max real platform rate is ~19 deg/s = ~0.02 deg per 1 ms tick (V5.11 linkage).
constexpr float kJumpTargetStepThresholdDegrees = 0.5f;  // Per-tick target step; sim cannot demand >0.12.
constexpr float kJumpPositionErrorThresholdDegrees = 3.0f;
constexpr float kJumpPositionStepThresholdDegrees = 0.5f;  // Per-tick measured step; 8x physical max.
constexpr uint32_t kJumpEventMinIntervalMs = 100;  // Rate limit for JMP event lines.
// Encoder plausibility gate: a single-tick change beyond this is an I2C
// glitch, not motion. Physically impossible by ~250x (max ~0.02 deg/tick).
constexpr float kEncoderPlausibilityLimitDegrees = 5.0f;
constexpr uint8_t kEncoderOutlierAcceptLimit = 5;  // Consecutive outliers accepted as real motion.

// USB output must never stall loop(): with the joystick logger armed (but not
// capturing) nobody drains COM port, the 4 KB USB TX buffer fills after a few
// minutes, and a blocking Serial.print froze the whole firmware (LED stuck,
// ISRs creeping the motors). Writes are dropped instead when the buffer is
// nearly full; the UART to the M5Stack always drains in hardware.
constexpr int kUsbHeadroomBytes = 512;
bool usbHasRoomFor(int bytes) {
  return Serial.availableForWrite() >= bytes;
}
// Every USB message outside setup() must pass this gate: verify space for the
// WHOLE message first, then emit; drop when the host stopped draining (e-stop
// reports retry on the next loop instead of being lost). One unguarded
// blocking Serial.print freezes loop() - LED stuck, step ISRs creeping on the
// last command - until the watchdog resets. 96 B covers the longest message.
constexpr int kUsbMessageBytes = 96;
// One JMP line is at most ~45 bytes ("JMP,P," + three floats + millis + CRLF).
// Each line is gated individually: up to three lines can follow one pre-loop
// check, and a single blocked Serial.print would freeze loop() until the USB
// host drains the TX buffer again (the V5.10 failure mode).
constexpr int kJumpEventLineBytes = 64;
bool usbMessageFits() {
  return usbHasRoomFor(kUsbMessageBytes);
}

// i.MX RT WDOG1: ~2 s timeout (32.768 kHz / 256 prescaler, WT = 0xFF counts).
// Any future hard hang reboots the controller into the fail-safe e-stop
// interlock instead of leaving the rig running on stale step ISRs.
// Sequences per NXP i.MX RT1060 RM, WDOG chapter:
//   unlock WCR for update: 0xC520, 0xD928  (must be back-to-back writes)
//   service (feed):        0x5555, 0xAAAA  (NOT 0xB520/0x2828 - that wrong
//                            pair enabled the dog but could never feed it)
constexpr uint16_t kWdogTimeoutCounts = 0xFF;  // (0xFF + 1) / 128 Hz = 2.0 s
void watchdogBegin() {
  CCM_CCGR3 |= CCM_CCGR3_WDOG1(CCM_CCGR_ON);
  WDOG1_WSR = 0xC520;  // unlock WCR writes
  WDOG1_WSR = 0xD928;
  // Read-modify-write: only set WDE + timeout, preserve all other bits (the
  // reset-value bits include status/option bits we must not disturb).
  WDOG1_WCR |= WDOG_WCR_WT(kWdogTimeoutCounts) | WDOG_WCR_WDE;
}
void watchdogFeed() {
  WDOG1_WSR = 0x5555;  // service sequence, first half
  WDOG1_WSR = 0xAAAA;  // service sequence, second half (actually feeds)
}
constexpr size_t kSerialLineBufferSize = 64;  // Maximum command line length, including terminator.

// Power-settle soft start. When an axis motor is enabled the stepper supply may
// still be ramping, so the platform cannot move yet; a raw PD loop would keep a
// large position error and peg the velocity command, then slam the axis the
// instant the supply reaches voltage. Two layers prevent that:
//   1. kPowerSettleDelayMs: after the emergency stop is released, wait this long
//      before enabling ANY driver, so the stepper supply charges unloaded and
//      reaches full voltage before control engages. Set to 0 to disable.
//   2. kMotorSettleRampMs: ramp the commanded velocity authority 0 -> 1 over this
//      window after each enable, as a second, gentler layer.
constexpr uint32_t kPowerSettleDelayMs = 3000;  // PSU settle wait after e-stop release.
constexpr uint32_t kMotorSettleRampMs = 1500;  // Duration of the enable soft-start ramp.
constexpr float kMotorSettleMinAuthority = 0.0f;  // Authority at the instant of enable.

io::As5600Encoder pitchEncoder(Wire);
io::As5600Encoder rollEncoder(Wire1);
io::As5600Encoder yawEncoder(Wire2);
io::StepDirDriver pitchMotor;
io::StepDirDriver rollMotor;
io::StepDirDriver yawMotor;

AxisState pitchAxis = {"pitch", 'P', true, false, &pitchEncoder, &pitchMotor,
                       2, 3, 4, kPitchPosition, kPitchMotion};
AxisState rollAxis = {"roll", 'R', true, false, &rollEncoder, &rollMotor,
                      9, 10, 11, kRollPosition, kRollMotion};
AxisState yawAxis = {"yaw", 'Y', false, true, &yawEncoder, &yawMotor,
                     29, 33, 36, kYawPosition, kYawMotion};
AxisState* const kAxes[] = {&pitchAxis, &rollAxis, &yawAxis};

io::UdpTelemetryReceiver telemetryReceiver;
io::UdpLogStream udpLog;  // V5.19 outbound log mirror (10.0.0.1:49002).
motion::SimulatorTelemetry latestTelemetry = {};
motion::SimulatorTelemetry telemetryHistory[kTelemetryHistorySize] = {};
size_t telemetryHistoryCount = 0;
size_t telemetryHistoryNext = 0;
bool telemetryActive = false;
uint32_t windowMaxUdpGapMs = 0;  // Longest inter-packet gap seen in the current WND window.
uint32_t lastJumpEventAtMs = 0;  // Rate limiter for JMP event lines.
bool enableSwitchResumePending = false;
uint32_t powerSettleStartedAtMs = 0;  // millis() when e-stop released; gates driver enable.
bool powerSettlePending = false;  // True while waiting out the post-e-stop PSU settle.
volatile bool emergencyStopActive = false;
volatile bool emergencyStopFault = false;
volatile bool startupEmergencySwitchTriggered = false;
volatile bool startupSwitchSeenReleased = false;
volatile bool startupAcknowledgementRequired = true;
volatile uint32_t emergencySwitchLowSinceMs = 0;  // ISR-set onset time of a LOW pin 32; 0 = released.
volatile bool emergencySwitchLatchedForThisPress = false;
bool emergencyStopReported = false;
uint32_t emergencyHighSinceMs = 0;
uint32_t lastTelemetryAtMs = 0;
uint32_t lastM5StatusAtMs = 0;
int lastM5StatusCode = -1;
char serialLine[kSerialLineBufferSize];
size_t serialLineLength = 0;
char m5SerialLine[kSerialLineBufferSize];
size_t m5SerialLineLength = 0;
bool homingActive = false;
uint32_t heartbeatLastToggledAtMs = 0;
bool heartbeatLedOn = false;
// Retained crash report (fault record, reset cause, breadcrumbs) waiting for
// a listening USB host; queued in setup(), delivered from loop(), and the
// record is only cleared by the print itself. See setup() for the rationale.
bool bootReportPending = false;

// Crash breadcrumbs: values live in retained RAM (cache-flushed by the API)
// and are printed by CrashReport at the NEXT boot. Slot meaning:
//   #1 phase (kPhase* below: the exact setup()/loop() region that was active,
//       written immediately before each risky operation),
//   #2 worst loop() pass gap in ms, #3 loop() pass counter,
//   #4 (telemetry age in ms << 1) | stream active,
//   #5 e-stop/motor/encoder state, #6 millis() at the last refresh.
// On the next boot: #2 near 2000 => loop() stalled while time kept advancing;
// no fault record AND no watchdog flag => supply/EMI event; watchdog flag with
// #1 naming a region => loop() hung inside that region until WDOG1 fired.
constexpr unsigned kBreadcrumbPhase = 1;
constexpr unsigned kBreadcrumbMaxGap = 2;
constexpr unsigned kBreadcrumbLoopPasses = 3;
constexpr unsigned kBreadcrumbTelemetry = 4;
constexpr unsigned kBreadcrumbState = 5;
constexpr unsigned kBreadcrumbTime = 6;
// Phase codes for breadcrumb #1 (>= 100 = setup, < 100 = loop() regions).
// The core only holds 6 breadcrumb slots, so slot #1 (old stage marker) is
// reused: stage = (phase >= 100).
constexpr uint32_t kPhaseSetupSerialWait = 101;  // before while (!Serial) wait
constexpr uint32_t kPhaseSetupEncoders = 102;    // driver/encoder init loop
constexpr uint32_t kPhaseSetupNetwork = 103;     // UDP telemetry receiver begin
constexpr uint32_t kPhaseSetupWatchdog = 104;    // watchdog armed (setup done)
constexpr uint32_t kPhaseLoopTop = 0;            // loop top (250 ms refresh)
constexpr uint32_t kPhaseEncodersEnter = 1;      // about to read the encoders
constexpr uint32_t kPhaseEncoderAxisBase = 10;   // + axis ordinal: one read
constexpr uint32_t kPhaseEncodersDone = 20;      // encoder pass finished
constexpr uint32_t kPhaseControl = 30;           // axis control update
constexpr uint32_t kPhaseJumpCheck = 40;         // jump event check
constexpr uint32_t kPhaseStatusPrint = 50;       // status/USB/M5 prints
constexpr uint32_t kPhaseSerialCommand = 60;     // serial command handling
constexpr uint32_t kBreadcrumbRefreshIntervalMs = 250;
uint32_t lastLoopPassAtMs = 0;
uint32_t maxLoopGapMs = 0;
uint32_t loopPasses = 0;
uint32_t lastBreadcrumbRefreshedAtMs = 0;
uint32_t lastBreadcrumbPhase = 0xFFFFFFFFu;

// Phase breadcrumb (slot #1): written immediately before each risky region so
// a watchdog reset names the call site where setup()/loop() hung. Value-
// throttled (hot paths only write when the phase actually changes) and gated
// on bootReportPending so a still-undelivered crash report is never
// overwritten by markers of the run that is crashing right now.
void setPhase(uint32_t phase) {
  if (bootReportPending || phase == lastBreadcrumbPhase) {
    return;
  }
  lastBreadcrumbPhase = phase;
  CrashReport.breadcrumb(kBreadcrumbPhase, phase);
}

// Live stall probe (crash hunt, works without serial): the ARM cycle counter
// keeps free-running even if SysTick/millis() stalls. Cross-checking it
// against millis() detects the failure signature of the observed crashes:
// loop() alive (so the watchdog is fed and never resets) but time frozen -
// heartbeat LED stuck, telemetry timeout dead - while the PIT step ISRs keep
// creeping the axes toward their limits. On detection the onboard blue LED
// latches ON and a one-shot STALL line goes to USB; the PC keeps draining USB
// during a firmware stall, so the logger receives it live. A second line
// reports what moved during the stall when time resumes.
// Note: red LED pin 4 is wired to the pitch enable signal in hardware, so it
// cannot be used here; green pin 5 is still free.
constexpr int kTimebaseStallLedPin = 7;
constexpr uint32_t kTimebaseCheckWindowMs = 2000;
uint32_t timebaseWindowStartCycles = 0;
uint32_t timebaseWindowStartMillis = 0;
bool millisStallLatched = false;
bool stallReportPending = false;
bool stallRecoveryPending = false;
bool stallRecoveryReported = false;
uint32_t stallDetectedAtPasses = 0;
uint32_t stallDetectedAtPackets = 0;
uint32_t stallDetectedAtPitchSteps = 0;
uint32_t stallDetectedAtRollSteps = 0;
uint32_t telemetryPacketCount = 0;
// CYCCNT wraps every ~71.6 s, so stall length is accumulated per frozen
// window instead of subtracting wrap-prone snapshots.
uint32_t stallFrozenMsAccum = 0;

// STALL lines go to both log sinks (USB + the V5.19 UDP mirror); snprintf
// keeps one shared payload instead of two Serial/udp printf argument lists.
void writeStallReport(Stream& output, uint32_t nowMs) {
  char message[192];
  const int length = snprintf(
      message, sizeof(message),
      "STALL,millis frozen: millis=%lu micros=%lu gap=%lu passes=%lu"
      " packets=%lu stepsP=%lu stepsR=%lu\n",
      static_cast<unsigned long>(nowMs),
      static_cast<unsigned long>(micros()),
      static_cast<unsigned long>(maxLoopGapMs),
      static_cast<unsigned long>(loopPasses),
      static_cast<unsigned long>(telemetryPacketCount),
      static_cast<unsigned long>(pitchAxis.motor->stepCount()),
      static_cast<unsigned long>(rollAxis.motor->stepCount()));
  if (length > 0) {
    output.print(message);
  }
}

void writeStallRecovery(Stream& output) {
  char message[192];
  const int length = snprintf(
      message, sizeof(message),
      "STALL ended after ~%lu ms: passes=%lu packets=%lu stepsP=%lu"
      " stepsR=%lu (P/R = what moved while frozen)\n",
      static_cast<unsigned long>(stallFrozenMsAccum),
      static_cast<unsigned long>(loopPasses - stallDetectedAtPasses),
      static_cast<unsigned long>(telemetryPacketCount - stallDetectedAtPackets),
      static_cast<unsigned long>(pitchAxis.motor->stepCount() -
                                 stallDetectedAtPitchSteps),
      static_cast<unsigned long>(rollAxis.motor->stepCount() -
                                 stallDetectedAtRollSteps));
  if (length > 0) {
    output.print(message);
  }
}

void updateLoopHealth(uint32_t nowMs) {
  if (lastLoopPassAtMs != 0) {
    const uint32_t gapMs = static_cast<uint32_t>(nowMs - lastLoopPassAtMs);
    if (gapMs > maxLoopGapMs) {
      maxLoopGapMs = gapMs;
    }
  }
  lastLoopPassAtMs = nowMs;
  ++loopPasses;

  // Timebase cross-check: cheap per pass (one register read + subtract),
  // one division per completed window.
  const uint32_t cyclesNow = ARM_DWT_CYCCNT;
  if (timebaseWindowStartCycles == 0) {
    timebaseWindowStartCycles = cyclesNow;
    timebaseWindowStartMillis = nowMs;
  } else {
    const uint32_t elapsedCycles = cyclesNow - timebaseWindowStartCycles;  // wrap-safe
    const uint32_t cyclesPerMs = F_CPU_ACTUAL / 1000u;
    if (elapsedCycles >= kTimebaseCheckWindowMs * cyclesPerMs) {
      const uint32_t elapsedMs = elapsedCycles / cyclesPerMs;
      const uint32_t millisDelta = nowMs - timebaseWindowStartMillis;
      timebaseWindowStartCycles = cyclesNow;
      timebaseWindowStartMillis = nowMs;
      if (millisDelta < elapsedMs / 2u) {
        // millis() advanced less than half the cycle-derived wall time: the
        // timebase stalled while the CPU kept running.
        if (!millisStallLatched) {
          millisStallLatched = true;
          stallDetectedAtPasses = loopPasses;
          stallDetectedAtPackets = telemetryPacketCount;
          stallDetectedAtPitchSteps = pitchAxis.motor->stepCount();
          stallDetectedAtRollSteps = rollAxis.motor->stepCount();
          stallReportPending = true;
          digitalWriteFast(kTimebaseStallLedPin, HIGH);
        } else {
          stallFrozenMsAccum += elapsedMs;
        }
      } else if (millisStallLatched && !stallRecoveryReported) {
        stallRecoveryPending = true;
      }
    }
  }
  if (stallReportPending) {
    // Emit to every sink that can take it; the pending flag clears only when
    // at least one transport accepted the line, so a full USB buffer no
    // longer withholds the evidence from the UDP mirror (and vice versa).
    bool delivered = false;
    if (usbHasRoomFor(kUsbHeadroomBytes)) {
      writeStallReport(Serial, nowMs);
      delivered = true;
    }
    if (udpLog.started()) {
      writeStallReport(udpLog, nowMs);
      delivered = true;
    }
    if (delivered) {
      stallReportPending = false;
    }
  }
  if (stallRecoveryPending) {
    bool delivered = false;
    if (usbHasRoomFor(kUsbHeadroomBytes)) {
      writeStallRecovery(Serial);
      delivered = true;
    }
    if (udpLog.started()) {
      writeStallRecovery(udpLog);
      delivered = true;
    }
    if (delivered) {
      stallRecoveryPending = false;
      stallRecoveryReported = true;
    }
  }

  if (static_cast<uint32_t>(nowMs - lastBreadcrumbRefreshedAtMs) <
      kBreadcrumbRefreshIntervalMs) {
    return;
  }
  lastBreadcrumbRefreshedAtMs = nowMs;
  if (bootReportPending) {
    // Keep the previous run's breadcrumbs intact until the deferred crash
    // report has been delivered to a listening host.
    return;
  }

  uint32_t telemetryAgeMs = 0x7FFF;
  if (lastTelemetryAtMs != 0) {
    const uint32_t ageMs = static_cast<uint32_t>(nowMs - lastTelemetryAtMs);
    telemetryAgeMs = ageMs > 0x7FFF ? 0x7FFF : ageMs;
  }
  uint32_t state = 0;
  if (emergencyStopActive) {
    state |= 1u << 0;
  }
  if (emergencyStopFault) {
    state |= 1u << 1;
  }
  if (powerSettlePending) {
    state |= 1u << 2;
  }
  if (homingActive) {
    state |= 1u << 3;
  }
  if (pitchAxis.motorEnabled) {
    state |= 1u << 4;
  }
  if (rollAxis.motorEnabled) {
    state |= 1u << 5;
  }
  state |= static_cast<uint32_t>(pitchAxis.encoderFailures) << 8;
  state |= static_cast<uint32_t>(rollAxis.encoderFailures) << 16;
  if (millisStallLatched) {
    state |= 1u << 6;  // Survives a reset: next boot's report shows the stall.
  }

  setPhase(kPhaseLoopTop);
  CrashReport.breadcrumb(kBreadcrumbMaxGap, maxLoopGapMs);
  CrashReport.breadcrumb(kBreadcrumbLoopPasses, loopPasses);
  CrashReport.breadcrumb(kBreadcrumbTelemetry,
                         (telemetryAgeMs << 1) | (telemetryActive ? 1u : 0u));
  CrashReport.breadcrumb(kBreadcrumbState, state);
  CrashReport.breadcrumb(kBreadcrumbTime, nowMs);
}

float wrapDegrees(float degrees) {
  while (degrees > 180.0f) {
    degrees -= 360.0f;
  }
  while (degrees <= -180.0f) {
    degrees += 360.0f;
  }
  return degrees;
}

float encoderAngleToPosition(const AxisState& axis, float encoderDegrees) {
  // Exact inverse of positionToEncoderAngle / linkageTravelEncoderDegrees
  // under the angle-dependent ratio: recover the platform position whose
  // integrated travel equals the measured encoder travel.
  const float encoderTravelDegrees =
      wrapDegrees(encoderDegrees - axis.positionParameters.encoderZeroDegrees) *
      axis.positionParameters.encoderDirectionSign;
  const float baseRatio = axis.positionParameters.encoderToPlatformRatio;
  const float rampCorner = 1.5f * kLinkageBaseAngleDegrees;  // Travel at +-20 deg.
  const float scaledMagnitude = fabsf(encoderTravelDegrees) / baseRatio;
  float positionMagnitude;
  if (scaledMagnitude <= rampCorner) {
    // Solve 2p - p^2/(2B) = scaled: the SMALLER root is the one inside the
    // ramp; the larger root sits beyond the corner and is not on the curve.
    const float b = kLinkageBaseAngleDegrees;
    positionMagnitude =
        2.0f * b - sqrtf(4.0f * b * b - 2.0f * b * scaledMagnitude);
  } else {
    positionMagnitude = scaledMagnitude - 0.5f * kLinkageBaseAngleDegrees;
  }
  return encoderTravelDegrees < 0.0f ? -positionMagnitude : positionMagnitude;
}

float clampAxisPosition(const AxisState& axis, float requestedDegrees) {
  const float limitDegrees = axis.motionParameters.maximumPositionDegrees;
  return fminf(limitDegrees, fmaxf(-limitDegrees, requestedDegrees));
}

float telemetryTarget(const AxisState& axis,
                      const motion::SimulatorTelemetry& telemetry) {
  float requestedDegrees = telemetry.pitchDegrees;
  if (axis.command == 'R') {
    requestedDegrees = telemetry.rollDegrees;
  } else if (axis.command == 'Y') {
    requestedDegrees = telemetry.yawDegrees;
  }
  if (axis.wrapTelemetryTarget) {
    requestedDegrees = wrapDegrees(requestedDegrees);
  }
  return clampAxisPosition(axis, requestedDegrees);
}

void recordTelemetry(const motion::SimulatorTelemetry& telemetry) {
  if (!telemetryActive) {
    telemetryHistoryCount = 0;
    telemetryHistoryNext = 0;
  }
  telemetryHistory[telemetryHistoryNext] = telemetry;
  telemetryHistoryNext = (telemetryHistoryNext + 1) % kTelemetryHistorySize;
  if (telemetryHistoryCount < kTelemetryHistorySize) {
    ++telemetryHistoryCount;
  }
}

float interpolateTelemetryTarget(const AxisState& axis,
                                 const motion::SimulatorTelemetry& older,
                                 const motion::SimulatorTelemetry& newer,
                                 float blend) {
  const float olderTarget = telemetryTarget(axis, older);
  const float newerTarget = telemetryTarget(axis, newer);
  float targetDelta = newerTarget - olderTarget;
  if (axis.wrapTelemetryTarget) {
    targetDelta = wrapDegrees(targetDelta);
  }
  return clampAxisPosition(axis, olderTarget + targetDelta * blend);
}

float telemetryTargetAt(const AxisState& axis, uint32_t nowMs) {
  if (telemetryHistoryCount == 0) {
    return telemetryTarget(axis, latestTelemetry);
  }

  const size_t oldestIndex =
      (telemetryHistoryNext + kTelemetryHistorySize - telemetryHistoryCount) %
      kTelemetryHistorySize;
  const motion::SimulatorTelemetry* nearest = &telemetryHistory[oldestIndex];
  uint32_t nearestDistance = UINT32_MAX;

  for (size_t index = 0; index < telemetryHistoryCount; ++index) {
    const size_t currentIndex =
        (oldestIndex + index) % kTelemetryHistorySize;
    const motion::SimulatorTelemetry& current =
        telemetryHistory[currentIndex];
    const uint32_t currentAge =
        static_cast<uint32_t>(nowMs - current.receivedAtMs);
    const uint32_t currentDistance =
        currentAge > kTelemetryInterpolationDelayMs
            ? currentAge - kTelemetryInterpolationDelayMs
            : kTelemetryInterpolationDelayMs - currentAge;
    if (currentDistance < nearestDistance) {
      nearest = &current;
      nearestDistance = currentDistance;
    }

    if (index + 1 == telemetryHistoryCount) {
      continue;
    }
    const size_t newerIndex = (currentIndex + 1) % kTelemetryHistorySize;
    const motion::SimulatorTelemetry& newer = telemetryHistory[newerIndex];
    const uint32_t newerAge =
        static_cast<uint32_t>(nowMs - newer.receivedAtMs);
    if (currentAge >= kTelemetryInterpolationDelayMs &&
        newerAge <= kTelemetryInterpolationDelayMs) {
      const uint32_t sampleInterval = currentAge - newerAge;
      if (sampleInterval == 0) {
        return telemetryTarget(axis, newer);
      }
      const float blend =
          static_cast<float>(currentAge - kTelemetryInterpolationDelayMs) /
          static_cast<float>(sampleInterval);
      return interpolateTelemetryTarget(axis, current, newer, blend);
    }
  }

  return telemetryTarget(axis, *nearest);
}

bool anyAxisInState(bool AxisState::*state) {
  for (const AxisState* axis : kAxes) {
    if (axis->enabled && axis->*state) {
      return true;
    }
  }
  return false;
}

int currentM5StatusCode() {
  if (emergencyStopActive) {
    return emergencyStopFault ? 4 : 3;
  }
  if (anyAxisInState(&AxisState::driverInhibited)) {
    return 5;
  }
  if (anyAxisInState(&AxisState::returningToZero)) {
    return 2;
  }
  if (telemetryActive) {
    return 0;
  }
  if (anyAxisInState(&AxisState::motorEnabled)) {
    return 6;
  }
  return 1;
}

void writeNetworkStatusLine(Stream& output) {
  output.print("NET,");
  output.print(motion::kNetworkConfig.localIp[0]);
  output.print('.');
  output.print(motion::kNetworkConfig.localIp[1]);
  output.print('.');
  output.print(motion::kNetworkConfig.localIp[2]);
  output.print('.');
  output.print(motion::kNetworkConfig.localIp[3]);
  output.print(',');
  output.print(motion::kNetworkConfig.udpPort);
  output.print(',');
  output.println(kFirmwareVersion);
}

void writeSimulatorStatusLine(Stream& output, uint32_t nowMs) {
  output.print("SIM,");
  // Teensy uptime since boot: a backwards jump between records is the
  // reboot signature the PC-side logger looks for.
  output.print(nowMs);
  output.print(',');
  output.print(telemetryActive ? latestTelemetry.simulationTimeSeconds : NAN, 2);
  output.print(',');
  output.print(telemetryActive ? latestTelemetry.frameRate : NAN, 2);
  output.print(',');
  output.print(telemetryActive ? latestTelemetry.pitchDegrees : NAN, 2);
  output.print(',');
  output.print(telemetryActive ? latestTelemetry.rollDegrees : NAN, 2);
  output.print(',');
  output.println(telemetryActive ? latestTelemetry.yawDegrees : NAN, 2);
}

float positionToEncoderAngle(const AxisState& axis, float positionDegrees) {
  // Inverse of encoderAngleToPosition (sign is +-1): angle-dependent linkage
  // travel plus the axis zero.
  float encoderDegrees =
      linkageTravelEncoderDegrees(axis, positionDegrees) *
          axis.positionParameters.encoderDirectionSign +
      axis.positionParameters.encoderZeroDegrees;
  while (encoderDegrees < 0.0f) {
    encoderDegrees += 360.0f;
  }
  while (encoderDegrees >= 360.0f) {
    encoderDegrees -= 360.0f;
  }
  return encoderDegrees;
}

void writeRigStatusLine(Stream& output, uint32_t nowMs) {
  output.print("RIG,");
  output.print(nowMs);  // Same boot timestamp as the SIM line above.
  output.print(',');
  output.print(currentM5StatusCode());
  for (const AxisState* axis : kAxes) {
    float absoluteDegrees = NAN;
    float relativeDegrees = NAN;
    // Report from the control loop's cached sample; re-reading the encoder
    // here would put blocking I2C into the status-print path.
    if (axis->enabled && axis->haveEncoderSample) {
      relativeDegrees = axis->positionDegrees;
      absoluteDegrees = positionToEncoderAngle(*axis, relativeDegrees);
    }
    output.print(',');
    output.print(absoluteDegrees, 2);
    output.print(',');
    output.print(relativeDegrees, 2);
  }
  output.println();
}

void writeControllerStatusLines() {
  for (const AxisState* axis : kAxes) {
    if (!axis->enabled) {
      continue;
    }

    const float positionError =
        clampAxisPosition(*axis, axis->targetDegrees) - axis->positionDegrees;
    Serial.print("CON,");
    Serial.print(axis->command);
    Serial.print(',');
    Serial.print(axis->targetDegrees, 2);
    Serial.print(',');
    Serial.print(axis->positionDegrees, 2);
    Serial.print(',');
    Serial.print(positionError, 2);
    Serial.print(',');
    Serial.print(axis->commandedVelocity, 1);
    Serial.print(',');
    Serial.print(axis->commandedAcceleration, 1);
    Serial.print(',');
    Serial.print(axis->commandedJerk, 1);
    Serial.print(',');
    Serial.print(axis->motionParameters.positionGain, 2);
    Serial.print(',');
    Serial.print(axis->motionParameters.derivativeGain, 2);
    Serial.print(',');
    Serial.print(axis->motionParameters.maximumSpeedStepsPerSecond, 1);
    Serial.print(',');
    Serial.print(axis->motionParameters.maximumPositionDegrees, 1);
    Serial.print(',');
    Serial.println(axis->filteredPositionErrorRateDegreesPerSecond, 2);
  }
}

void writeJumpWindowLines(uint32_t nowMs);
void checkJumpEvents();

void emitM5StatusIfDue(uint32_t nowMs) {
  const int statusCode = currentM5StatusCode();
  const bool statusChanged = statusCode != lastM5StatusCode;
  const bool intervalElapsed =
      static_cast<uint32_t>(nowMs - lastM5StatusAtMs) >= kM5StatusIntervalMs;
  if (!statusChanged && !intervalElapsed) {
    return;
  }

  // M5Stack UART always drains in hardware; emit unconditionally.
  writeSimulatorStatusLine(Serial1, nowMs);
  writeNetworkStatusLine(Serial1);
  writeRigStatusLine(Serial1, nowMs);
  // PC-side UDP log mirror (V5.19): fire-and-forget and independent of the
  // USB buffer, so captures keep working with no USB cable attached.
  writeSimulatorStatusLine(udpLog, nowMs);
  writeNetworkStatusLine(udpLog);
  writeRigStatusLine(udpLog, nowMs);
  writeJumpWindowLines(nowMs);  // USB + UDP mirror; drops per sink when full
  // USB block is skipped (not stalled) when the host stopped draining.
  if (usbHasRoomFor(kUsbHeadroomBytes)) {
    writeSimulatorStatusLine(Serial, nowMs);
    writeNetworkStatusLine(Serial);
    writeRigStatusLine(Serial, nowMs);
    if (kEmitControllerStatusLines) {
      writeControllerStatusLines();
    }
  }

  lastM5StatusAtMs = nowMs;
  lastM5StatusCode = statusCode;
}

// WND lines: 1 kHz window maxima per axis since the previous status cycle.
// Emitted to the USB logger and (V5.19) the UDP log mirror; the M5 parser
// ignores unknown prefixes either way. Windows are always reset, even when a
// sink drops the print - diagnostics must never affect control, and stale
// maxima would otherwise keep re-triggering JMP events.
void printJumpWindowLine(const AxisState& axis, uint32_t stepCount,
                         Stream& output) {
  output.print("WND,");
  output.print(axis.command);
  output.print(',');
  output.print(axis.windowMaxTargetStepDegrees, 4);
  output.print(',');
  output.print(axis.windowMaxPositionErrorDegrees, 3);
  output.print(',');
  output.print(axis.windowMaxPositionStepDegrees, 4);
  output.print(',');
  output.print(stepCount - axis.reportedStepCount);
  output.print(',');
  output.print(axis.encoderOutliers);
  output.print(',');
  output.print(windowMaxUdpGapMs);
  output.print(',');
  output.println(axis.windowMaxCommandedVelocity, 1);
}

void writeJumpWindowLines(uint32_t nowMs) {
  const bool printEnabled = usbHasRoomFor(kUsbHeadroomBytes);
  for (AxisState* axis : kAxes) {
    if (!axis->enabled) {
      continue;
    }
    const uint32_t stepCount = axis->motor->stepCount();
    if (printEnabled) {
      printJumpWindowLine(*axis, stepCount, Serial);
    }
    // UDP mirror: UdpLogStream drops the line itself when the link or pbuf
    // pool cannot take it; never blocks and never depends on USB state.
    printJumpWindowLine(*axis, stepCount, udpLog);
    axis->reportedStepCount = stepCount;
    axis->windowMaxTargetStepDegrees = 0.0f;
    axis->windowMaxPositionErrorDegrees = 0.0f;
    axis->windowMaxPositionStepDegrees = 0.0f;
    axis->windowMaxCommandedVelocity = 0.0f;
  }
  windowMaxUdpGapMs = 0;
  (void)nowMs;
}

// Immediate event line when a window maximum crosses a jump threshold; lets a
// sub-500 ms jump surface between status cycles. Rate limited, and dropped
// entirely when the USB buffer is nearly full (never block the control path).
void checkJumpEvents() {
  const uint32_t nowMs = millis();
  if (static_cast<uint32_t>(nowMs - lastJumpEventAtMs) < kJumpEventMinIntervalMs) {
    return;
  }
  if (!kSerialIoEnabled && !udpLog.started()) {
    return;
  }
  for (const AxisState* axis : kAxes) {
    if (!axis->enabled) {
      continue;
    }
    if (axis->windowMaxTargetStepDegrees < kJumpTargetStepThresholdDegrees &&
        axis->windowMaxPositionErrorDegrees < kJumpPositionErrorThresholdDegrees &&
        axis->windowMaxPositionStepDegrees < kJumpPositionStepThresholdDegrees) {
      continue;
    }
    // Re-check per line: two more lines may follow the gate above, and one
    // blocked print would stall loop() until the host starts draining USB.
    // Each sink is gated independently (V5.19): the USB side keeps the
    // V5.9/V5.10 buffer rules, while the UDP mirror only needs its socket
    // and drops on congestion internally - so an event still surfaces when
    // USB is stalled or absent entirely.
    const bool usbFits = kSerialIoEnabled && usbHasRoomFor(kJumpEventLineBytes);
    if (!usbFits && !udpLog.started()) {
      return;
    }
    if (usbFits) {
      Serial.print("JMP,");
      Serial.print(axis->command);
      Serial.print(',');
      Serial.print(axis->windowMaxTargetStepDegrees, 4);
      Serial.print(',');
      Serial.print(axis->windowMaxPositionErrorDegrees, 3);
      Serial.print(',');
      Serial.print(axis->windowMaxPositionStepDegrees, 4);
      Serial.print(',');
      Serial.println(nowMs);
    }
    if (udpLog.started()) {
      udpLog.print("JMP,");
      udpLog.print(axis->command);
      udpLog.print(',');
      udpLog.print(axis->windowMaxTargetStepDegrees, 4);
      udpLog.print(',');
      udpLog.print(axis->windowMaxPositionErrorDegrees, 3);
      udpLog.print(',');
      udpLog.print(axis->windowMaxPositionStepDegrees, 4);
      udpLog.print(',');
      udpLog.println(nowMs);
    }
    lastJumpEventAtMs = nowMs;
  }
}

void latchEmergencyStop(bool hardwareFault) {
  if (hardwareFault) {
    emergencyStopFault = true;
  }
  emergencyStopActive = true;
  for (AxisState* axis : kAxes) {
    axis->motor->emergencyStopFromIsr();
  }
}

void handleEmergencyStop() {
  // ISR context: only record the LOW onset. Latching is confirmed in loop()
  // after kEmergencyPressDebounceMs of a stable LOW, so a noise spike on the
  // e-stop line (stepper EMI, long wiring) no longer halts the rig.
  if (digitalReadFast(kEmergencyStatusPin) == LOW) {
    if (emergencySwitchLowSinceMs == 0) {
      const uint32_t nowMs = millis();
      emergencySwitchLowSinceMs = nowMs == 0 ? 1 : nowMs;  // 0 is the released sentinel.
    }
  } else {
    emergencySwitchLowSinceMs = 0;
    emergencySwitchLatchedForThisPress = false;
  }
}

void serviceEmergencyStopSwitch(uint32_t nowMs) {
  const uint32_t lowSinceMs = emergencySwitchLowSinceMs;
  if (lowSinceMs == 0 || emergencySwitchLatchedForThisPress) {
    return;
  }
  if (digitalReadFast(kEmergencyStatusPin) == HIGH) {
    // Released again before the debounce elapsed: transient spike, ignore.
    emergencySwitchLowSinceMs = 0;
    return;
  }
  if (static_cast<uint32_t>(nowMs - lowSinceMs) < kEmergencyPressDebounceMs) {
    return;  // Wait for a stable LOW.
  }
  emergencySwitchLatchedForThisPress = true;
  if (startupAcknowledgementRequired && startupSwitchSeenReleased) {
    startupEmergencySwitchTriggered = true;
  }
  latchEmergencyStop(false);
}

void updateHeartbeatLed() {
  const uint32_t nowMs = millis();
  if (static_cast<uint32_t>(nowMs - heartbeatLastToggledAtMs) <
      kHeartbeatIntervalMs) {
    return;
  }

  heartbeatLastToggledAtMs = nowMs;
  heartbeatLedOn = !heartbeatLedOn;
  digitalWrite(LED_BUILTIN, heartbeatLedOn ? HIGH : LOW);
}

void setManualTarget(AxisState& axis, float requestedDegrees) {
  if (!axis.enabled) {
    if (usbMessageFits()) {
      Serial.print(axis.name);
      Serial.println(" axis is disabled in configuration");
    }
    return;
  }
  if (!axis.haveEncoderSample) {
    if (usbMessageFits()) {
      Serial.print(axis.name);
      Serial.println(" encoder not ready; command ignored");
    }
    return;
  }

  axis.targetDegrees = clampAxisPosition(axis, requestedDegrees);
  for (AxisState* configuredAxis : kAxes) {
    configuredAxis->streamStopping = false;
    configuredAxis->streamResuming = false;
    configuredAxis->returningToZero = false;
    configuredAxis->controllerStateInitialized = false;
  }
  telemetryActive = false;
  axis.driverInhibited = false;
  if (powerSettlePending) {
    // Stepper supply is still settling after an e-stop release/power-on; defer
    // enabling this driver so the manual move does not slam on a weak rail.
    if (usbMessageFits()) {
      Serial.println("Power still settling; manual move deferred");
    }
    return;
  }
  axis.motor->enable();
  axis.motorEnabled = true;
  axis.motorEnabledAtMs = millis();  // Start the power-settle soft-start ramp.
  if (usbMessageFits()) {
    Serial.print(axis.name);
    Serial.print(" target: ");
    Serial.print(axis.targetDegrees, 2);
    Serial.println(" deg");
    if (axis.targetDegrees != requestedDegrees) {
      Serial.println("Target clamped to axis travel limits");
    }
  }
}

void homeEnabledAxes() {
  if (emergencyStopActive) {
    if (usbMessageFits()) {
      Serial.println("Homing rejected; emergency stop is active");
    }
    return;
  }

  bool hasEnabledAxis = false;
  for (const AxisState* axis : kAxes) {
    if (axis->enabled) {
      hasEnabledAxis = true;
      if (!axis->haveEncoderSample) {
        if (usbMessageFits()) {
          Serial.print("Homing rejected; ");
          Serial.print(axis->name);
          Serial.println(" encoder not ready");
        }
        return;
      }
    }
  }
  if (!hasEnabledAxis) {
    if (usbMessageFits()) {
      Serial.println("Homing rejected; no axes are enabled");
    }
    return;
  }

  telemetryActive = false;
  homingActive = true;
  for (AxisState* axis : kAxes) {
    if (!axis->enabled) {
      continue;
    }
    axis->targetDegrees = 0.0f;
    axis->streamStopping = false;
    axis->streamResuming = false;
    axis->returningToZero = true;
    axis->driverInhibited = false;
    axis->controllerStateInitialized = false;
  }
  if (usbMessageFits()) {
    Serial.println("Homing enabled axes to encoder zero offsets");
  }
}

AxisState* findAxis(char command) {
  for (AxisState* axis : kAxes) {
    if (axis->command == command) {
      return axis;
    }
  }
  return nullptr;
}

void skipWhitespace(char*& value) {
  while (*value == ' ' || *value == '\t') {
    ++value;
  }
}

void handleSerialLine(char* line) {
  // Reached once per complete command line (rare), so this marker is cheap.
  setPhase(kPhaseSerialCommand);
  if (emergencyStopActive) {
    return;
  }
  skipWhitespace(line);

  if ((*line == 'h' || *line == 'H') && line[1] == '\0') {
    homeEnabledAxes();
    return;
  }
  if (*line == 'm' || *line == 'M') {
    char* valueStart = line + 1;
    skipWhitespace(valueStart);
    AxisState* axis = &pitchAxis;
    if ((*valueStart == 'P' || *valueStart == 'p' ||
         *valueStart == 'R' || *valueStart == 'r' ||
         *valueStart == 'Y' || *valueStart == 'y') &&
        (valueStart[1] == ' ' || valueStart[1] == '\t')) {
      axis = findAxis(static_cast<char>(toupper(*valueStart)));
      valueStart += 1;
      skipWhitespace(valueStart);
    }
    char* valueEnd = nullptr;
    const float requestedDegrees = strtof(valueStart, &valueEnd);
    skipWhitespace(valueEnd);
    if (valueEnd == valueStart || *valueEnd != '\0' ||
        !isfinite(requestedDegrees)) {
      if (usbMessageFits()) {
        Serial.println("Usage: M [P|R|Y] <position_degrees>");
      }
      return;
    }
    setManualTarget(*axis, requestedDegrees);
    return;
  }
  if (*line == 'j' || *line == 'J') {
    // Jog-wheel delta move: J <P|R> <ticks>, 1 tick = kJogStepDeg platform degrees.
    // Sent by the M5Stack Unit Encoder (U135); also usable from USB serial.
    char* valueStart = line + 1;
    skipWhitespace(valueStart);
    if ((*valueStart != 'P' && *valueStart != 'p' && *valueStart != 'R' &&
         *valueStart != 'r') ||
        (valueStart[1] != ' ' && valueStart[1] != '\t')) {
      if (usbMessageFits()) {
        Serial.println("Usage: J <P|R> <ticks>");
      }
      return;
    }
    AxisState* axis = findAxis(static_cast<char>(toupper(*valueStart)));
    valueStart += 1;
    skipWhitespace(valueStart);
    char* valueEnd = nullptr;
    const long ticks = strtol(valueStart, &valueEnd, 10);
    skipWhitespace(valueEnd);
    if (valueEnd == valueStart || *valueEnd != '\0') {
      if (usbMessageFits()) {
        Serial.println("Usage: J <P|R> <ticks>");
      }
      return;
    }
    if (ticks == 0) {
      return;  // Encoder jitter; nothing to do.
    }
    if (telemetryActive || homingActive) {
      // The jog wheel must never yank the rig out of a live telemetry stream
      // or fight a homing move; M stays the explicit takeover command.
      if (usbMessageFits()) {
        Serial.println("Jog ignored; streaming or homing");
      }
      return;
    }
    setManualTarget(*axis, axis->targetDegrees + ticks * kJogStepDeg);
    return;
  }
  if (*line == 's' || *line == 'S') {
    for (AxisState* axis : kAxes) {
      if (!axis->enabled) {
        continue;
      }
      axis->targetDegrees = axis->positionDegrees;
      axis->streamStopping = false;
      axis->streamResuming = false;
      axis->returningToZero = false;
      axis->commandedVelocity = 0.0f;
      axis->commandedAcceleration = 0.0f;
      axis->commandedJerk = 0.0f;
      axis->controllerStateInitialized = false;
      axis->motor->stop();
    }
    if (usbMessageFits()) {
      Serial.println("Motion stopped");
    }
    return;
  }
  if (*line == 'd' || *line == 'D') {
    for (AxisState* axis : kAxes) {
      if (!axis->enabled) {
        continue;
      }
      axis->motor->disable();
      axis->motorEnabled = false;
      axis->driverInhibited = true;
      axis->streamStopping = false;
      axis->streamResuming = false;
      axis->returningToZero = false;
      axis->commandedVelocity = 0.0f;
      axis->commandedAcceleration = 0.0f;
      axis->commandedJerk = 0.0f;
      axis->controllerStateInitialized = false;
    }
    if (usbMessageFits()) {
      Serial.println("Drivers disabled");
    }
    return;
  }
  if (*line != '\0') {
    if (usbMessageFits()) {
      Serial.println("Commands: H, M [P|R|Y] <degrees>, J <P|R> <ticks>, S, D");
    }
  }
}

void readSerialCommands(Stream& input, char* line, size_t& lineLength) {
  while (input.available() > 0) {
    const char value = static_cast<char>(input.read());
    if (value == '\r' || value == '\n') {
      if (lineLength > 0) {
        line[lineLength] = '\0';
        handleSerialLine(line);
        lineLength = 0;
      }
    } else if (lineLength < kSerialLineBufferSize - 1) {
      line[lineLength++] = value;
    } else {
      lineLength = 0;
      if (usbMessageFits()) {
        Serial.println("Command too long");
      }
    }
  }
}

// Uniform white noise in [-A, +A] via xorshift32: deterministic, a few
// cycles, one sample per control tick (1 kHz).
float emulateAngleNoise() {
  static uint32_t rng = 0x9E3779B9u;
  rng ^= rng << 13;
  rng ^= rng >> 17;
  rng ^= rng << 5;
  const float unit =
      static_cast<float>(rng & 0xFFFFFFu) / 16777215.0f;  // [0, 1]
  return (unit * 2.0f - 1.0f) * kEmulatedNoiseAmplitudeDeg;
}

bool readEnabledEncoders() {
  bool faultLatchRequired = false;
  setPhase(kPhaseEncodersEnter);
  size_t axisOrdinal = 0;
  for (AxisState* axis : kAxes) {
    const uint32_t axisPhase = kPhaseEncoderAxisBase + axisOrdinal++;
    if (!axis->enabled) {
      continue;
    }
    float encoderDegrees = 0.0f;
    setPhase(axisPhase);
    const bool hadEncoderSample = axis->haveEncoderSample;
    bool readOk;
    float emulatedPositionDegrees = 0.0f;
    if (kEmulateEncoderAngles) {
      // Emulation: no I2C transaction at all. The synthetic position carries
      // the emulated base angle plus per-tick noise, so every consumer
      // downstream (plausibility, filters, control, RIG status) behaves
      // exactly as with a real sensor sample.
      emulatedPositionDegrees =
          (axis->command == 'P' ? kEmulatedPitchDegrees
                                : axis->command == 'R' ? kEmulatedRollDegrees
                                                       : 0.0f) +
          emulateAngleNoise();
      readOk = true;
    } else {
      readOk = axis->encoder->readAngleDegrees(encoderDegrees);
      for (uint8_t attempt = 0;
           !readOk && attempt < kEncoderReadRetries; ++attempt) {
        readOk = axis->encoder->readAngleDegrees(encoderDegrees);
      }
    }
    if (readOk) {
      const float positionDegrees =
          kEmulateEncoderAngles
              ? emulatedPositionDegrees
              : encoderAngleToPosition(*axis, encoderDegrees);
      if (axis->haveEncoderSample) {
        const float positionStep =
            fabsf(positionDegrees - axis->positionDegrees);
        if (positionStep > kEncoderPlausibilityLimitDegrees &&
            axis->encoderOutlierStreak < kEncoderOutlierAcceptLimit) {
          // Physically impossible in one tick: treat as an I2C glitch and keep
          // the last good sample. A sustained streak is accepted as real
          // motion (e.g. the rig was pushed while drivers were off).
          if (axis->encoderOutliers < 65535) {
            ++axis->encoderOutliers;
          }
          ++axis->encoderOutlierStreak;
          continue;
        }
      }
      axis->encoderOutlierStreak = 0;
      axis->positionDegrees = positionDegrees;
      axis->haveEncoderSample = true;
      axis->encoderFailures = 0;
      if (kEmulateEncoderAngles && !hadEncoderSample) {
        // First synthetic sample: align the target so enabling the driver
        // later holds the emulated pose instead of driving somewhere else
        // at full speed.
        axis->targetDegrees = clampAxisPosition(*axis, positionDegrees);
        axis->controllerStateInitialized = false;
      }
    } else if (axis->encoderFailures < 255) {
      // Transient I2C glitch (EMI, brief NACK): keep the last good sample and
      // keep counting. Only a sustained outage latches the hardware fault, so
      // one bad read no longer halts the whole rig.
      ++axis->encoderFailures;
    }
    if (axis->encoderFailures >= kEncoderFailureLimit) {
      faultLatchRequired = true;
    }
  }
  setPhase(kPhaseEncodersDone);
  return !faultLatchRequired;
}

void updateAxisControl(AxisState& axis, float deltaSeconds) {
  if (!axis.enabled) {
    return;
  }

  // Clear the power-settle latch once the post-e-stop PSU settle window elapses.
  if (powerSettlePending &&
      static_cast<uint32_t>(millis() - powerSettleStartedAtMs) >=
          kPowerSettleDelayMs) {
    powerSettlePending = false;
    if (usbMessageFits()) {
      Serial.println("Power settled; enabling motor control.");
    }
  }

  // Do not enable any driver until the stepper supply has settled after an
  // emergency-stop release. Engaging on a ramping rail is what slams the axis.
  if ((telemetryActive || axis.returningToZero) && axis.haveEncoderSample &&
      !axis.driverInhibited && !axis.motorEnabled && !powerSettlePending) {
    axis.motor->enable();
    axis.motorEnabled = true;
    axis.motorEnabledAtMs = millis();  // Start the power-settle soft-start ramp.
  }

  if (!axis.motorEnabled) {
    return;
  }

  const float positionError =
      clampAxisPosition(axis, axis.targetDegrees) - axis.positionDegrees;

  // Jump profiler: sample window maxima every control tick. Target step is
  // measured against the previous tick's target, position step against the
  // previous tick's (plausibility-gated) position.
  if (!axis.profilerStateInitialized) {
    axis.previousProfilerTargetDegrees = axis.targetDegrees;
    axis.previousProfilerPositionDegrees = axis.positionDegrees;
    axis.profilerStateInitialized = true;
  } else {
    const float targetStep =
        fabsf(axis.targetDegrees - axis.previousProfilerTargetDegrees);
    const float measuredStep = fabsf(axis.positionDegrees -
                                     axis.previousProfilerPositionDegrees);
    if (targetStep > axis.windowMaxTargetStepDegrees) {
      axis.windowMaxTargetStepDegrees = targetStep;
    }
    if (measuredStep > axis.windowMaxPositionStepDegrees) {
      axis.windowMaxPositionStepDegrees = measuredStep;
    }
  }
  if (fabsf(positionError) > axis.windowMaxPositionErrorDegrees) {
    axis.windowMaxPositionErrorDegrees = fabsf(positionError);
  }
  axis.previousProfilerTargetDegrees = axis.targetDegrees;
  axis.previousProfilerPositionDegrees = axis.positionDegrees;

  // Steps per REAL platform degree follow the angle-dependent linkage factor:
  // 2x around neutral, the calibrated base value at +-20 deg and beyond.
  // Evaluated at the measured position so the plant gain matches the encoder
  // conversion (same multiplier), keeping the PD gains valid at every angle.
  const float stepsPerDegree =
      axis.motionParameters.motorStepsPerRevolution / 360.0f *
      linkageAngleMultiplier(axis.positionDegrees);
  if (!axis.controllerStateInitialized) {
    axis.previousPositionErrorDegrees = positionError;
    axis.filteredPositionErrorRateDegreesPerSecond = 0.0f;
    axis.controllerStateInitialized = true;
  }
  const float errorRate =
      (positionError - axis.previousPositionErrorDegrees) / deltaSeconds;
  // Fixed-alpha first-order filter. The control tick is pinned at ~1 kHz (and
  // deltaSeconds is stall-clamped), so the legacy powf()-based recalculation
  // of the equivalent constant buys nothing but CPU time in the 1 kHz path.
  axis.filteredPositionErrorRateDegreesPerSecond +=
      kDerivativeFilterAlphaAt1kHz *
      (errorRate - axis.filteredPositionErrorRateDegreesPerSecond);
  axis.previousPositionErrorDegrees = positionError;

  float requestedRateDegreesPerSecond =
      axis.motionParameters.positionGain * positionError +
      axis.motionParameters.derivativeGain *
          axis.filteredPositionErrorRateDegreesPerSecond;
  if (requestedRateDegreesPerSecond > kMaximumCommandRateDegreesPerSecond) {
    requestedRateDegreesPerSecond = kMaximumCommandRateDegreesPerSecond;
  } else if (requestedRateDegreesPerSecond <
             -kMaximumCommandRateDegreesPerSecond) {
    requestedRateDegreesPerSecond = -kMaximumCommandRateDegreesPerSecond;
  }

  if ((axis.positionDegrees >= axis.motionParameters.maximumPositionDegrees &&
       positionError > 0.0f) ||
      (axis.positionDegrees <= -axis.motionParameters.maximumPositionDegrees &&
       positionError < 0.0f)) {
    requestedRateDegreesPerSecond = 0.0f;
  }
  if (axis.returningToZero &&
      fabsf(positionError) <= 0.5f * encoderResolutionDegrees(axis)) {
    requestedRateDegreesPerSecond = 0.0f;
    axis.returningToZero = false;
    axis.previousPositionErrorDegrees = positionError;
    axis.filteredPositionErrorRateDegreesPerSecond = 0.0f;
  }

  float requestedVelocity =
      requestedRateDegreesPerSecond * stepsPerDegree;
  if (requestedVelocity > axis.motionParameters.maximumSpeedStepsPerSecond) {
    requestedVelocity = axis.motionParameters.maximumSpeedStepsPerSecond;
  } else if (requestedVelocity <
             -axis.motionParameters.maximumSpeedStepsPerSecond) {
    requestedVelocity = -axis.motionParameters.maximumSpeedStepsPerSecond;
  }

  // Power-settle soft start: scale the commanded velocity by an authority that
  // ramps 0 -> 1 over kMotorSettleRampMs after the motor was enabled. While the
  // stepper supply is still settling the platform cannot track, so this prevents
  // the pegged PD command from slamming the axis the moment full voltage arrives.
  // Uses a raised-cosine (smoothstep) profile for a gentle start and stop.
  float settleAuthority = 1.0f;
  if (kMotorSettleRampMs > 0) {
    const uint32_t nowMs = millis();
    const uint32_t sinceEnableMs =
        static_cast<uint32_t>(nowMs - axis.motorEnabledAtMs);
    if (sinceEnableMs < kMotorSettleRampMs) {
      const float t = static_cast<float>(sinceEnableMs) /
                      static_cast<float>(kMotorSettleRampMs);
      const float smooth = t * t * (3.0f - 2.0f * t);  // smoothstep 0..1
      settleAuthority = kMotorSettleMinAuthority +
                        (1.0f - kMotorSettleMinAuthority) * smooth;
    }
  }
  axis.commandedVelocity = requestedVelocity * settleAuthority;
  if (fabsf(axis.commandedVelocity) > axis.windowMaxCommandedVelocity) {
    axis.windowMaxCommandedVelocity = fabsf(axis.commandedVelocity);
  }
  if (kEmitControllerStatusLines) {
    // Diagnostics for the CON debug lines only; skipped when compiled out.
    const float previousAcceleration = axis.commandedAcceleration;
    const float previousVelocity = axis.commandedVelocity;
    axis.commandedAcceleration =
        (axis.commandedVelocity - previousVelocity) / deltaSeconds;
    axis.commandedJerk =
        (axis.commandedAcceleration - previousAcceleration) / deltaSeconds;
  }
  axis.motor->setVelocity(axis.commandedVelocity);

  if (axis.streamStopping &&
      fabsf(axis.commandedVelocity) <= kStopVelocityStepsPerSecond) {
    axis.streamStopping = false;
  }
}
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  // Crash hunting: queue the retained fault record (if any), the decoded
  // reset cause (fault, watchdog 1/2, lockup, power), and the previous run's
  // breadcrumbs for delivery. Delivery waits for a USB host and the record is
  // cleared only by the print itself: the PC-side logger dies on the reboot's
  // USB detach, so printing (and thereby erasing) the report unconditionally
  // at boot threw the evidence away. Once the logger is re-attached, loop()
  // delivers the report - even minutes later.
  // Determine the flag FIRST: every phase marker (setPhase) is gated on it,
  // so no early setup marker can overwrite the previous run's evidence.
  bootReportPending = (bool)CrashReport || SRC_SRSR != 0;

  Serial.begin(115200);
  if (kSerialIoEnabled) {
    Serial1.begin(115200);
  }
  setPhase(kPhaseSetupSerialWait);
  while (!Serial && millis() < 4000) {
  }

  if (bootReportPending && Serial) {
    Serial.println(CrashReport);  // printTo() clears the record afterwards.
    bootReportPending = false;
    lastBreadcrumbPhase = 0xFFFFFFFFu;  // printTo() cleared slot #1; re-arm.
  }

  // Arm the live stall probe: enable the free-running ARM cycle counter
  // (independent of SysTick/millis) and the blue stall LED.
  ARM_DEMCR |= ARM_DEMCR_TRCENA;
  ARM_DWT_CTRL |= ARM_DWT_CTRL_CYCCNTENA;
  pinMode(kTimebaseStallLedPin, OUTPUT);
  digitalWriteFast(kTimebaseStallLedPin, LOW);

  setPhase(kPhaseSetupEncoders);
  for (AxisState* axis : kAxes) {
    if (!axis->motor->begin(axis->stepPin, axis->directionPin,
                            axis->enablePin)) {
      Serial.print("Step/direction driver initialization failed for ");
      Serial.println(axis->name);
      latchEmergencyStop(true);
      continue;
    }
    if (!axis->enabled) {
      axis->motor->disable();
      Serial.print(axis->name);
      Serial.println(" axis disabled in configuration");
      continue;
    }
    if (kEmulateEncoderAngles) {
      Serial.print(axis->name);
      Serial.println(" encoder ANGLES EMULATED (I2C bus untouched)");
      continue;
    }
    if (axis->command == 'Y') {
      Wire2.setSDA(39);
      Wire2.setSCL(38);
    }
    if (axis->encoder->begin(kEncoderAddress)) {
      if (axis->command == 'P') {
        Wire.setClock(kI2cClockHz);
      } else if (axis->command == 'R') {
        Wire1.setClock(kI2cClockHz);
      } else {
        Wire2.setClock(kI2cClockHz);
      }
      Serial.print("AS5600 ");
      Serial.print(axis->name);
      Serial.println(" feedback ready");
    } else {
      Serial.print("AS5600 ");
      Serial.print(axis->name);
      Serial.println(" not found; emergency stop latched");
      latchEmergencyStop(true);
    }
  }

  emergencyStopActive = true;
  latchEmergencyStop(false);
  // Keep all drivers disabled until the stepper supply has settled from the
  // first power-on, mirroring the post-e-stop release behaviour.
  powerSettleStartedAtMs = millis();
  powerSettlePending = kPowerSettleDelayMs > 0;
  pinMode(kEmergencyStatusPin, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(kEmergencyStatusPin), handleEmergencyStop,
                  CHANGE);
  if (digitalRead(kEmergencyStatusPin) == LOW) {
    handleEmergencyStop();
  }

  setPhase(kPhaseSetupNetwork);
  if (telemetryReceiver.begin(motion::kNetworkConfig.localIp,
                              motion::kNetworkConfig.udpPort)) {
    Serial.print("UDP telemetry listening on port ");
    Serial.println(motion::kNetworkConfig.udpPort);
  } else {
    Serial.println("UDP receiver failed to start");
  }
  if (udpLog.begin(motion::kNetworkConfig.logHostIp,
                   motion::kNetworkConfig.udpLogPort)) {
    Serial.print("UDP log streaming to ");
    for (int octet = 0; octet < 4; ++octet) {
      if (octet > 0) {
        Serial.print('.');
      }
      Serial.print(motion::kNetworkConfig.logHostIp[octet]);
    }
    Serial.print(':');
    Serial.println(motion::kNetworkConfig.udpLogPort);
  } else {
    Serial.println("UDP log stream failed to start");
  }
  Serial.println("UDP pitch/roll/yaw controls enabled axes; use M [P|R|Y] <degrees>, S, D");
  heartbeatLastToggledAtMs = millis();
  digitalWrite(LED_BUILTIN, LOW);
  // Start the watchdog LAST: any hard hang of loop() from here on reboots the
  // controller into the fail-safe e-stop interlock instead of freezing the
  // heartbeat LED while the step ISRs keep creeping the motors.
  setPhase(kPhaseSetupWatchdog);
  watchdogBegin();
}

void loop() {
  watchdogFeed();
  updateLoopHealth(millis());
  if (bootReportPending && Serial) {
    Serial.println(CrashReport);  // Delivered on host (re)connect; clears.
    bootReportPending = false;
    lastBreadcrumbPhase = 0xFFFFFFFFu;  // printTo() cleared slot #1; re-arm.
  } else if (bootReportPending && udpLog.deliverable()) {
    // Standalone power (V5.19): no USB host will ever attach, so the
    // retained report goes out over Ethernet. deliverable() checks the link
    // first because printTo() clears the record even if the datagrams are
    // lost - with the link down the report stays pending instead.
    udpLog.println(CrashReport);
    bootReportPending = false;
    lastBreadcrumbPhase = 0xFFFFFFFFu;
  }
  updateHeartbeatLed();
  serviceEmergencyStopSwitch(millis());

  if (emergencyStopActive) {
    if (kSerialIoEnabled) {
      setPhase(kPhaseStatusPrint);
      emitM5StatusIfDue(millis());
    }
    if (emergencyStopFault && !emergencyStopReported && usbMessageFits()) {
      Serial.println("HARDWARE/ENCODER ERROR; EMERGENCY STOP ACTIVE.");
      emergencyStopReported = true;
    }
    const bool switchReleased =
        digitalReadFast(kEmergencyStatusPin) == HIGH;
    if (!switchReleased) {
      emergencyHighSinceMs = 0;
      if (startupAcknowledgementRequired && startupSwitchSeenReleased) {
        startupEmergencySwitchTriggered = true;
      }
      if (!emergencyStopReported && usbMessageFits()) {
        Serial.println(emergencyStopFault
                           ? "HARDWARE/ENCODER ERROR; EMERGENCY STOP ACTIVE."
                           : "EMERGENCY STOP ACTIVE! System halted.");
        emergencyStopReported = true;
      }
      return;
    }

    if (startupAcknowledgementRequired) {
      startupSwitchSeenReleased = true;
    }
    if (startupAcknowledgementRequired && !startupEmergencySwitchTriggered) {
      emergencyHighSinceMs = 0;
      if (!emergencyStopReported && usbMessageFits()) {
        Serial.println("STARTUP INTERLOCK: switch emergency stop, then release to arm.");
        emergencyStopReported = true;
      }
      return;
    }

    const uint32_t nowMs = millis();
    if (emergencyHighSinceMs == 0) {
      emergencyHighSinceMs = nowMs;
    }
    if (static_cast<uint32_t>(nowMs - emergencyHighSinceMs) <
        kEmergencyReleaseDebounceMs) {
      return;
    }

    if (!readEnabledEncoders()) {
      emergencyHighSinceMs = 0;
      if (!emergencyStopReported && usbMessageFits()) {
        Serial.println("HARDWARE/ENCODER ERROR; emergency stop remains latched.");
        emergencyStopReported = true;
      }
      return;
    }

    noInterrupts();
    const bool switchStillReleased =
        digitalReadFast(kEmergencyStatusPin) == HIGH;
    if (switchStillReleased) {
      for (AxisState* axis : kAxes) {
        axis->motor->resetEmergencyStop();
      }
      emergencyStopActive = false;
      emergencyStopFault = false;
      startupAcknowledgementRequired = false;
      // Start the power-settle window: keep every driver disabled until the
      // stepper supply has charged, so control never engages on a weak rail.
      powerSettleStartedAtMs = millis();
      powerSettlePending = kPowerSettleDelayMs > 0;
    }
    interrupts();
    emergencyHighSinceMs = 0;
    if (!switchStillReleased) {
      return;
    }

    emergencyStopReported = false;
    telemetryActive = false;
    enableSwitchResumePending = true;
    for (AxisState* axis : kAxes) {
      if (!axis->enabled) {
        continue;
      }
      axis->streamStopping = false;
      axis->streamResuming = false;
      axis->returningToZero = false;
      axis->driverInhibited = false;
      axis->motorEnabled = false;
      axis->commandedVelocity = 0.0f;
      axis->commandedAcceleration = 0.0f;
      axis->commandedJerk = 0.0f;
      axis->controllerStateInitialized = false;
      axis->targetDegrees = axis->positionDegrees;
    }
    if (usbMessageFits()) {
      Serial.println("Emergency stop released; waiting for fresh telemetry");
    }
  }

  if (kSerialIoEnabled) {
    readSerialCommands(Serial, serialLine, serialLineLength);
    readSerialCommands(Serial1, m5SerialLine, m5SerialLineLength);
  }

  motion::SimulatorTelemetry receivedTelemetry = {};
  if (telemetryReceiver.receive(receivedTelemetry) && !homingActive) {
    if (!telemetryActive) {
      const uint32_t resumeDurationMs =
          enableSwitchResumePending ? kEnableSwitchWashInDurationMs
                                    : kStreamWashInDurationMs;
      for (AxisState* axis : kAxes) {
        if (!axis->enabled) {
          continue;
        }
        axis->streamStopping = false;
        axis->streamResuming = true;
        axis->streamResumeStartPositionDegrees =
            clampAxisPosition(*axis, axis->positionDegrees);
        axis->controllerStateInitialized = false;
        axis->streamResumeStartedAtMs = receivedTelemetry.receivedAtMs;
        axis->streamResumeDurationMs = resumeDurationMs;
        axis->streamResumeEased = enableSwitchResumePending;
      }
      enableSwitchResumePending = false;
    }
    ++telemetryPacketCount;
    recordTelemetry(receivedTelemetry);
    latestTelemetry = receivedTelemetry;
    if (lastTelemetryAtMs != 0) {
      const uint32_t udpGapMs =
          static_cast<uint32_t>(receivedTelemetry.receivedAtMs - lastTelemetryAtMs);
      if (udpGapMs > windowMaxUdpGapMs) {
        windowMaxUdpGapMs = udpGapMs;
      }
    }
    lastTelemetryAtMs = latestTelemetry.receivedAtMs;
    telemetryActive = true;
  }

  const uint32_t nowMs = millis();
  if (telemetryActive) {
    for (AxisState* axis : kAxes) {
      if (!axis->enabled || !axis->streamResuming) {
        continue;
      }
      const uint32_t elapsedMs =
          static_cast<uint32_t>(nowMs - axis->streamResumeStartedAtMs);
      if (elapsedMs >= axis->streamResumeDurationMs) {
        axis->streamResuming = false;
        axis->targetDegrees = telemetryTargetAt(*axis, nowMs);
      } else {
        const float blend = static_cast<float>(elapsedMs) /
                            static_cast<float>(axis->streamResumeDurationMs);
        const float easedBlend = axis->streamResumeEased
                                     ? blend * blend * (3.0f - 2.0f * blend)
                                     : blend;
        const float requestedDegrees = telemetryTargetAt(*axis, nowMs);
        float targetDeltaDegrees =
            requestedDegrees - axis->streamResumeStartPositionDegrees;
        if (axis->wrapTelemetryTarget) {
          targetDeltaDegrees = wrapDegrees(targetDeltaDegrees);
        }
        axis->targetDegrees = clampAxisPosition(
            *axis, axis->streamResumeStartPositionDegrees +
                       targetDeltaDegrees * easedBlend);
      }
    }
    for (AxisState* axis : kAxes) {
      if (axis->enabled && !axis->streamResuming) {
        axis->targetDegrees = telemetryTargetAt(*axis, nowMs);
      }
    }
  }

  if (telemetryActive &&
      static_cast<uint32_t>(nowMs - lastTelemetryAtMs) >
          motion::kNetworkConfig.packetTimeoutMs) {
    telemetryActive = false;
    for (AxisState* axis : kAxes) {
      if (axis->enabled) {
        axis->streamResuming = false;
        axis->streamStopping = true;
        axis->targetDegrees =
            clampAxisPosition(*axis, axis->positionDegrees);
        axis->previousPositionErrorDegrees =
            axis->targetDegrees - axis->positionDegrees;
        axis->controllerStateInitialized = true;
      }
    }
    if (usbMessageFits()) {
      Serial.println("Stream stopped");
    }
  }

  if (kSerialIoEnabled) {
    setPhase(kPhaseStatusPrint);
    emitM5StatusIfDue(nowMs);
  }

  static uint32_t lastControlAtUs = micros();
  const uint32_t nowUs = micros();
  // Unsigned subtraction is wrap-safe across the ~71.6 min micros() rollover.
  const uint32_t elapsedUs = nowUs - lastControlAtUs;
  if (elapsedUs < kControlIntervalUs) {
    return;
  }
  lastControlAtUs = nowUs;
  // Clamp the integration step: after a long stall (e-stop handling, blocking
  // I2C, prints) the first tick would otherwise divide by the whole stall
  // length, poisoning the derivative filter and acceleration/jerk terms.
  const float deltaSeconds =
      fminf(static_cast<float>(elapsedUs) / 1000000.0f,
            kMaximumControlDeltaSeconds);

  if (!readEnabledEncoders()) {
    latchEmergencyStop(true);
    return;
  }

  setPhase(kPhaseControl);
  for (AxisState* axis : kAxes) {
    updateAxisControl(*axis, deltaSeconds);
  }
  setPhase(kPhaseJumpCheck);
  checkJumpEvents();

  if (homingActive && !anyAxisInState(&AxisState::returningToZero)) {
    homingActive = false;
    if (usbMessageFits()) {
      Serial.println("Homing complete");
    }
  }
}
