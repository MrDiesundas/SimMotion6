#include "io/StepDirDriver.h"

#include <Arduino.h>
#include <math.h>

namespace {
constexpr uint32_t kStepPulseWidthUs = 2;
constexpr uint32_t kDirectionSetupTimeUs = 5;
constexpr uint32_t kMinimumStepPeriodUs = 4;
// Motion slower than this stops the timer. The floor also CAPS the effective
// step period (1/50 = 20 ms): the PIT only reloads LDVAL at the END of the
// current interval, so a pathologically slow command (1-2.5 steps/s = 400 ms
// to 1 s period, common while X-Plane cruise holds a tiny attitude error)
// stalls the axis for up to that stale period before any update() applies.
// The V5.9 floor of 1.0 steps/s caused exactly such ~0.5-1 s freezes.
// 50 steps/s = ~0.2 deg/s platform creep, below anything the rig should do.
constexpr float kMinimumCommandedSpeedStepsPerSecond = 50.0f;
// Belt-and-braces clamp: any single stale reload interval stays invisible.
constexpr uint32_t kMaximumStepPeriodUs = 20000;
}

namespace io {

StepDirDriver* StepDirDriver::activeDrivers_[3] = {nullptr, nullptr, nullptr};

bool StepDirDriver::begin(int stepPin, int directionPin, int enablePin) {
	if (driverIndex_ < 0) {
		for (int i = 0; i < 3; ++i) {
			if (activeDrivers_[i] == nullptr) {
				driverIndex_ = i;
				activeDrivers_[i] = this;
				break;
			}
		}
	}
	if (driverIndex_ < 0) {
		return false;
	}

	stepPin_ = stepPin;
	directionPin_ = directionPin;
	enablePin_ = enablePin;

	pinMode(stepPin_, OUTPUT);
	pinMode(directionPin_, OUTPUT);
	pinMode(enablePin_, OUTPUT);
	digitalWrite(stepPin_, LOW);
	digitalWrite(directionPin_, LOW);
	digitalWrite(enablePin_, HIGH);
	return true;
}

void StepDirDriver::enable() {
	if (enablePin_ < 0 || emergencyStopped_) {
		return;
	}
	stop();
	digitalWrite(enablePin_, LOW);
	enabled_ = true;
	directionKnown_ = false;
}

void StepDirDriver::setVelocity(float velocityStepsPerSecond) {
	if (!enabled_ || emergencyStopped_ || stepPin_ < 0) {
		return;
	}
	if (fabsf(velocityStepsPerSecond) <
			kMinimumCommandedSpeedStepsPerSecond) {
		stop();
		return;
	}

	const float speed = fabsf(velocityStepsPerSecond);
	uint32_t stepPeriodUs = static_cast<uint32_t>(1000000.0f / speed);
	if (stepPeriodUs < kMinimumStepPeriodUs) {
		stepPeriodUs = kMinimumStepPeriodUs;
	} else if (stepPeriodUs > kMaximumStepPeriodUs) {
		stepPeriodUs = kMaximumStepPeriodUs;
	}
	stepPeriodUs_ = stepPeriodUs;

	const bool directionPositive = velocityStepsPerSecond > 0.0f;
	if (!directionKnown_ || directionPositive != directionPositive_) {
		stepTimer_.end();
		timerRunning_ = false;
		digitalWriteFast(stepPin_, LOW);
		stepHigh_ = false;
		directionPositive_ = directionPositive;
		directionKnown_ = true;
		digitalWriteFast(directionPin_, directionPositive_ ? LOW : HIGH);
		void (*callback)() = driverIndex_ == 0 ? timerCallback0
				: driverIndex_ == 1 ? timerCallback1 : timerCallback2;
		timerRunning_ = stepTimer_.begin(callback, kDirectionSetupTimeUs);
		return;
	}

	if (!timerRunning_) {
		void (*callback)() = driverIndex_ == 0 ? timerCallback0
				: driverIndex_ == 1 ? timerCallback1 : timerCallback2;
		timerRunning_ = stepTimer_.begin(callback, stepPeriodUs_);
	} else if (!stepHigh_) {
		// Running timers only reload from inside their own ISR; push the new
		// low-phase period here or a stale reload rate persists. Skipped while
		// a step pulse is high so the pulse width stays intact (the ISR picks
		// up the fresh period on its next low-phase update).
		stepTimer_.update(stepPeriodUs_ - kStepPulseWidthUs);
	}
}

void StepDirDriver::timerCallback0() {
	if (activeDrivers_[0] != nullptr) {
		activeDrivers_[0]->handleTimerInterrupt();
	}
}

void StepDirDriver::timerCallback1() {
	if (activeDrivers_[1] != nullptr) {
		activeDrivers_[1]->handleTimerInterrupt();
	}
}

void StepDirDriver::timerCallback2() {
	if (activeDrivers_[2] != nullptr) {
		activeDrivers_[2]->handleTimerInterrupt();
	}
}

void StepDirDriver::handleTimerInterrupt() {
	if (!enabled_ || emergencyStopped_) {
		digitalWriteFast(stepPin_, LOW);
		stepHigh_ = false;
		return;
	}

	if (!stepHigh_) {
		digitalWriteFast(stepPin_, HIGH);
		stepHigh_ = true;
		++stepCount_;
		stepTimer_.update(kStepPulseWidthUs);
		return;
	}

	digitalWriteFast(stepPin_, LOW);
	stepHigh_ = false;
	const uint32_t lowTimeUs = stepPeriodUs_ - kStepPulseWidthUs;
	stepTimer_.update(lowTimeUs);
}

void StepDirDriver::emergencyStopFromIsr() {
	emergencyStopped_ = true;
	enabled_ = false;
	stepTimer_.end();
	timerRunning_ = false;
	stepHigh_ = false;
	if (stepPin_ >= 0) {
		digitalWriteFast(stepPin_, LOW);
	}
	if (enablePin_ >= 0) {
		digitalWriteFast(enablePin_, HIGH);
	}
}

void StepDirDriver::resetEmergencyStop() {
	stepTimer_.end();
	timerRunning_ = false;
	stepPeriodUs_ = 0;
	stepHigh_ = false;
	directionKnown_ = false;
	if (stepPin_ >= 0) {
		digitalWriteFast(stepPin_, LOW);
	}
	if (enablePin_ >= 0) {
		digitalWriteFast(enablePin_, HIGH);
	}
	enabled_ = false;
	emergencyStopped_ = false;
}

void StepDirDriver::stop() {
	stepTimer_.end();
	timerRunning_ = false;
	stepPeriodUs_ = 0;
	if (stepPin_ >= 0) {
		digitalWriteFast(stepPin_, LOW);
		stepHigh_ = false;
	}
}

void StepDirDriver::disable() {
	stop();
	if (enablePin_ >= 0) {
		digitalWrite(enablePin_, HIGH);
	}
	enabled_ = false;
}

}  // namespace io