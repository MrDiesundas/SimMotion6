#include "io/As5600Encoder.h"

#include <Arduino.h>
#include <Wire.h>

namespace {
constexpr uint8_t kAngleRegister = 0x0E;
constexpr uint8_t kAngleMask = 0x0F;
constexpr float kDegreesPerCount = 360.0f / 4096.0f;
}

namespace io {

bool As5600Encoder::begin(uint8_t i2cAddress) {
	i2cAddress_ = i2cAddress;
	wire_.begin();
	wire_.beginTransmission(i2cAddress_);
	return wire_.endTransmission() == 0;
}

bool As5600Encoder::readAngleDegrees(float& angleDegrees) {
	wire_.beginTransmission(i2cAddress_);
	wire_.write(kAngleRegister);
	if (wire_.endTransmission(false) != 0) {
		return false;
	}

	if (wire_.requestFrom(i2cAddress_, static_cast<uint8_t>(2)) != 2 ||
			wire_.available() < 2) {
		return false;
	}

	const uint16_t angle =
			(static_cast<uint16_t>(wire_.read() & kAngleMask) << 8) |
			static_cast<uint16_t>(wire_.read());
	angleDegrees = angle * kDegreesPerCount;
	return true;
}

}