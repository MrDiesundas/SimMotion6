#pragma once

#include <Wire.h>
#include <stdint.h>

namespace io {

class As5600Encoder {
 public:
  explicit As5600Encoder(TwoWire& wire = Wire) : wire_(wire) {}

  bool begin(uint8_t i2cAddress);
  bool readAngleDegrees(float& angleDegrees);

 private:
  TwoWire& wire_;
  uint8_t i2cAddress_ = 0x36;
};

}