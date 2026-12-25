#include "io/UdpTelemetryReceiver.h"

#include <QNEthernet.h>
#include <Arduino.h>

#include <math.h>
#include <stdlib.h>
#include <string.h>

using qindesign::network::Ethernet;
using qindesign::network::EthernetUDP;

namespace {
constexpr size_t kPacketBufferSize = 192;
constexpr size_t kXPlaneHeaderSize = 5;
constexpr size_t kXPlaneRecordSize = 36;

bool hasXPlaneHeader(const uint8_t* packet, size_t packetSize) {
	return packetSize >= kXPlaneHeaderSize &&
			(memcmp(packet, "DATA*", kXPlaneHeaderSize) == 0 ||
			 memcmp(packet, "DATA\0", kXPlaneHeaderSize) == 0);
}

bool parseXPlanePacket(const uint8_t* packet, size_t packetSize,
		motion::SimulatorTelemetry& telemetry) {
	if (!hasXPlaneHeader(packet, packetSize)) {
		return false;
	}

	const size_t payloadSize = packetSize - kXPlaneHeaderSize;
	if (payloadSize == 0 || payloadSize % kXPlaneRecordSize != 0) {
		return false;
	}

	motion::SimulatorTelemetry parsed = {};
	parsed.simulationTimeSeconds = millis() / 1000.0f;
	parsed.frameRate = NAN;
	parsed.mach = NAN;
	parsed.vvi = NAN;
	parsed.gLoad = NAN;
	parsed.heaveMeters = NAN;
	bool hasSpeed = false;
	bool hasAttitude = false;

	for (size_t offset = kXPlaneHeaderSize; offset < packetSize;
			offset += kXPlaneRecordSize) {
		int32_t dataIndex = -1;
		float values[8];
		memcpy(&dataIndex, packet + offset, sizeof(dataIndex));
		memcpy(values, packet + offset + sizeof(dataIndex), sizeof(values));

		if (dataIndex == 0 && isfinite(values[0])) {
			parsed.frameRate = values[0];
		} else if (dataIndex == 3 && isfinite(values[0])) {
			parsed.speed = values[0];
			hasSpeed = true;
		} else if (dataIndex == 4 && isfinite(values[0]) &&
				isfinite(values[1]) && isfinite(values[2])) {
			parsed.mach = values[0];
			parsed.vvi = values[1];
			parsed.gLoad = values[2];
		} else if (dataIndex == 17 && isfinite(values[0]) &&
				isfinite(values[1]) && isfinite(values[2])) {
			parsed.pitchDegrees = values[0];
			parsed.rollDegrees = values[1];
			parsed.yawDegrees = values[2];
			hasAttitude = true;
		}
	}

	if (!hasSpeed || !hasAttitude) {
		return false;
	}
	telemetry = parsed;
	return true;
}

bool parseTelemetry(char* packet, motion::SimulatorTelemetry& telemetry) {
	char* token = packet;
	char* separator = strchr(token, ';');
	if (separator == nullptr) {
		return false;
	}
	*separator = '\0';
	if (strcmp(token, "X") != 0) {
		return false;
	}
	token = separator + 1;

	motion::SimulatorTelemetry parsed = {};
	parsed.frameRate = NAN;
	parsed.mach = NAN;
	parsed.vvi = NAN;
	parsed.gLoad = NAN;
	bool hasTime = false;
	bool hasSpeed = false;
	bool hasPitch = false;
	bool hasRoll = false;
	bool hasHeave = false;

	while (token != nullptr && *token != '\0') {
		separator = strchr(token, ';');
		if (separator != nullptr) {
			*separator = '\0';
		}

		char* equals = strchr(token, '=');
		if (equals != nullptr) {
			*equals = '\0';
			float* destination = nullptr;
			bool* found = nullptr;
			if (strcmp(token, "time") == 0) {
				destination = &parsed.simulationTimeSeconds;
				found = &hasTime;
			} else if (strcmp(token, "frame_rate") == 0) {
				destination = &parsed.frameRate;
			} else if (strcmp(token, "speed") == 0) {
				destination = &parsed.speed;
				found = &hasSpeed;
			} else if (strcmp(token, "mach") == 0) {
				destination = &parsed.mach;
			} else if (strcmp(token, "vvi") == 0) {
				destination = &parsed.vvi;
			} else if (strcmp(token, "g_load") == 0) {
				destination = &parsed.gLoad;
			} else if (strcmp(token, "pitch") == 0) {
				destination = &parsed.pitchDegrees;
				found = &hasPitch;
			} else if (strcmp(token, "roll") == 0) {
				destination = &parsed.rollDegrees;
				found = &hasRoll;
			} else if (strcmp(token, "heave") == 0) {
				destination = &parsed.heaveMeters;
				found = &hasHeave;
			} else if (strcmp(token, "yaw") == 0) {
				destination = &parsed.yawDegrees;
			}

			if (destination != nullptr) {
				char* valueStart = equals + 1;
				char* valueEnd = nullptr;
				const float value = strtof(valueStart, &valueEnd);
				if (valueEnd == valueStart || *valueEnd != '\0' || !isfinite(value)) {
					return false;
				}
				*destination = value;
				if (found != nullptr) {
					*found = true;
				}
			}
		}

		token = separator == nullptr ? nullptr : separator + 1;
	}

	if (!hasTime || !hasSpeed || !hasPitch || !hasRoll || !hasHeave) {
		return false;
	}
	telemetry = parsed;
	return true;
}
}

namespace io {

bool UdpTelemetryReceiver::begin(const uint8_t* localIp, uint16_t port) {
	if (localIp == nullptr) {
		return false;
	}

	// Static IP for the direct PC-to-Teensy Ethernet link. QNEthernet uses the
	// Teensy's built-in unique MAC address; only the address config is needed
	// here. A zero gateway is correct for this subnet-local link.
	if (!Ethernet.begin(IPAddress(localIp[0], localIp[1], localIp[2], localIp[3]),
			IPAddress(255, 255, 255, 0), IPAddress(0, 0, 0, 0))) {
		return false;
	}
	started_ = udp_.begin(port) != 0;
	return started_;
}

bool UdpTelemetryReceiver::receive(motion::SimulatorTelemetry& telemetry) {
	if (!started_) {
		return false;
	}

	const int packetSize = udp_.parsePacket();
	if (packetSize <= 0) {
		return false;
	}
	if (static_cast<size_t>(packetSize) >= kPacketBufferSize) {
		while (udp_.available() > 0) {
			udp_.read();
		}
		return false;
	}

	uint8_t packet[kPacketBufferSize];
	const int bytesRead = udp_.read(packet, packetSize);
	if (bytesRead != packetSize) {
		return false;
	}

	const bool xplaneHeaderPresent =
			hasXPlaneHeader(packet, static_cast<size_t>(packetSize));
	bool parsed = false;
	if (xplaneHeaderPresent) {
		parsed = parseXPlanePacket(packet, static_cast<size_t>(packetSize), telemetry);
	} else {
		packet[bytesRead] = '\0';
		parsed = parseTelemetry(reinterpret_cast<char*>(packet), telemetry);
	}
	if (!parsed) {
		return false;
	}
	telemetry.receivedAtMs = millis();
	return true;
}

}  // namespace io