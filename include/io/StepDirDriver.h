#pragma once

#include <IntervalTimer.h>
#include <stdint.h>

namespace io {

class StepDirDriver {
 public:
  bool begin(int stepPin, int directionPin, int enablePin);
  void enable();
  void setVelocity(float velocityStepsPerSecond);
  void emergencyStopFromIsr();
  void resetEmergencyStop();
  void stop();
  void disable();
  // Cumulative step pulses issued since begin(); safe to read from main context.
  uint32_t stepCount() const { return stepCount_; }

 private:
  static void timerCallback0();
  static void timerCallback1();
  static void timerCallback2();
  void handleTimerInterrupt();

  static StepDirDriver* activeDrivers_[3];
  IntervalTimer stepTimer_;
  int stepPin_ = -1;
  int directionPin_ = -1;
  int enablePin_ = -1;
  int driverIndex_ = -1;
  volatile bool enabled_ = false;
  volatile bool timerRunning_ = false;
  volatile bool emergencyStopped_ = false;
  bool directionKnown_ = false;
  bool directionPositive_ = true;
  volatile bool stepHigh_ = false;
  volatile uint32_t stepPeriodUs_ = 0;
  volatile uint32_t stepCount_ = 0;
};

}