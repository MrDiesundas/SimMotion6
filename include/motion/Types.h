#pragma once

#include <stddef.h>
#include <stdint.h>

namespace motion {

struct SimulatorTelemetry {
  uint32_t receivedAtMs;
  float simulationTimeSeconds;
  float frameRate;
  float speed;
  float mach;
  float vvi;
  float gLoad;
  float pitchDegrees;
  float rollDegrees;
  float heaveMeters;
  float yawDegrees;
};

struct Pose {
  float xMeters;
  float yMeters;
  float zMeters;
  float rollDegrees;
  float pitchDegrees;
  float yawDegrees;
};

struct ActuatorTarget {
  float positionMeters;
};

struct ActuatorState {
  float positionMeters;
  float velocityMetersPerSecond;
  bool valid;
};

struct ActuatorCommand {
  float velocityMetersPerSecond;
  bool enabled;
};

}