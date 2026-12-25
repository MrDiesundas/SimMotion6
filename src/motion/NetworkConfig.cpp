#include "motion/Config.h"

namespace motion {

const NetworkConfig kNetworkConfig = {
    {10, 0, 0, 2},        // Static IP for the direct PC-to-Teensy Ethernet link.
    49001,                 // UDP telemetry listening port.
    650,                   // Packet timeout in ms. Raised from 200 so a single VR
                           // reprojection/ASW hiccup (~200-500 ms) rides through
                           // the interpolation buffer instead of forcing a
                           // stream-stop hold + re-engage cycle every few seconds.
    {10, 0, 0, 1},        // PC adapter address on the direct link (README) and
                           // destination of the V5.19 outbound UDP log stream.
    49002};                // PC-side log port; teensy_serial_logger.py --udp binds it.

}