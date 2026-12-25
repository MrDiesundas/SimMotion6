#include "io/UdpLogStream.h"

namespace io {

using qindesign::network::Ethernet;

bool UdpLogStream::begin(const uint8_t* hostIp, uint16_t port) {
  if (hostIp == nullptr || port == 0) {
    return false;
  }
  host_ = IPAddress(hostIp[0], hostIp[1], hostIp[2], hostIp[3]);
  port_ = port;
  length_ = 0;
  discarding_ = false;
  // Bind the local socket (source port = destination port; both ends live on
  // different hosts on the direct link, so there is no collision).
  started_ = udp_.begin(port);
  return started_;
}

size_t UdpLogStream::write(uint8_t byte) {
  if (!started_) {
    return 0;
  }
  const char character = static_cast<char>(byte);
  if (character == '\n') {
    if (discarding_ || length_ == 0) {
      discarding_ = false;
      length_ = 0;
      return 1;
    }
    sendLine();
    return 1;
  }
  if (discarding_) {
    return 1;
  }
  if (length_ >= kLineCapacity - 1) {
    // A single oversized line is dropped whole; partial rows would only
    // produce parser noise on the PC (field-count checks reject them anyway).
    discarding_ = true;
    length_ = 0;
    return 1;
  }
  line_[length_++] = character;
  return 1;
}

size_t UdpLogStream::write(const uint8_t* buffer, size_t size) {
  size_t written = 0;
  while (written < size && write(buffer[written]) == 1) {
    ++written;
  }
  return written;
}

void UdpLogStream::sendLine() {
  line_[length_++] = '\n';
  // send() collapses beginPacket()/write()/endPacket() (less overhead than
  // the three-call sequence) and returns false on link/pool failure - the
  // line is then simply lost, exactly like the drop-when-full USB path.
  (void)Ethernet.linkState();  // Cheap link probe; failure path is in send().
  (void)udp_.send(host_, port_, line_, length_);
  length_ = 0;
}

}  // namespace io
