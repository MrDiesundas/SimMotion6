#pragma once

#include <Arduino.h>
#include <QNEthernet.h>

namespace io {

// Non-blocking UDP mirror of the USB log channel, added in V5.19 so the rig
// can run phone-charger powered with no USB cable attached (the PC-ground
// loop stays physically cut while captures continue over Ethernet).
//
// Protocol: every completed line ('\n') becomes ONE datagram sent to
// kNetworkConfig.logHostIp:udpLogPort - the same bytes the USB logger sees,
// so python/teensy_serial_logger.py --udp parses both formats identically.
//
// Drop policy mirrors the V5.10 USB rules: bytes are copied into a line
// buffer, send() failures (link down, pbuf pool exhausted) silently lose the
// line, and this class NEVER blocks the 1 kHz control loop.
class UdpLogStream : public Stream {
 public:
  // Call after Ethernet has been started (telemetryReceiver.begin()).
  // Returns true when the local socket is bound.
  bool begin(const uint8_t* hostIp, uint16_t port);

  bool started() const { return started_; }

  // True when a one-shot message (the retained boot CrashReport) may be
  // handed over: socket bound AND cable link up. The CrashReport record is
  // cleared by the print itself regardless of UDP delivery, so the link must
  // be verified first - otherwise the evidence would be erased by a datagram
  // sent into a disconnected port.
  bool deliverable() const {
    return started_ && qindesign::network::Ethernet.linkState();
  }

  size_t write(uint8_t byte) override;
  size_t write(const uint8_t* buffer, size_t size) override;
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
  void flush() override {}
  using Print::write;

 private:
  void sendLine();

  static constexpr size_t kLineCapacity = 512;
  char line_[kLineCapacity];
  size_t length_ = 0;
  bool discarding_ = false;  // Current line exceeded capacity; drop to '\n'.
  bool started_ = false;
  IPAddress host_;
  uint16_t port_ = 0;
  qindesign::network::EthernetUDP udp_;
};

}  // namespace io
