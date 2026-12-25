#pragma once

#include <QNEthernet.h>

#include <stdint.h>

#include "motion/Types.h"

namespace io {

class UdpTelemetryReceiver {
 public:
  bool begin(const uint8_t* localIp, uint16_t port);
  bool receive(motion::SimulatorTelemetry& telemetry);

 private:
  qindesign::network::EthernetUDP udp_;
  bool started_ = false;
};

}