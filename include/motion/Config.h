#pragma once

#include <stdint.h>

namespace motion {

struct AxisMechanicalParameters {
  float motorStepsPerRevolution;
  float gearboxReduction;
  float leverArmLengthMeters;
  float seatPivotRadiusMeters;
  float connectingRodLengthMeters;
  float encoderZeroDegrees;
  float minimumMotorRotationDegrees;
  float maximumMotorRotationDegrees;
  float minimumSeatAngleDegrees;
  float maximumSeatAngleDegrees;
  float neutralLeverAngleDegrees;
  float neutralSeatAngleDegrees;
  int8_t directionSign;
};

struct MechanicalConfig {
  AxisMechanicalParameters pitch;
  AxisMechanicalParameters roll;
  bool linkageGeometryComplete;
  bool motorRotationLimitsComplete;
};

extern const MechanicalConfig kMechanicalConfig;

inline float stepsPerOutputRevolution(const AxisMechanicalParameters& axis) {
  return axis.motorStepsPerRevolution * axis.gearboxReduction;
}

struct NetworkConfig {
  uint8_t localIp[4];
  uint16_t udpPort;
  uint32_t packetTimeoutMs;
  uint8_t logHostIp[4];  // PC end of the direct link: outbound log destination.
  uint16_t udpLogPort;   // Port the PC-side logger binds (teensy --udp mode).
};

extern const NetworkConfig kNetworkConfig;

}