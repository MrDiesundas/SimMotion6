import argparse
import math
import socket
import struct
import time


def raised_cosine_bump(phase, center, duration, period):
    offset = (phase - center + period / 2.0) % period - period / 2.0
    if abs(offset) >= duration / 2.0:
        return 0.0
    return 0.5 * (1.0 + math.cos(2.0 * math.pi * offset / duration))


def sine_with_bumps(elapsed, amplitude, period, bump_amplitude, bump_duration):
    phase = elapsed % period
    value = amplitude * math.sin(2.0 * math.pi * phase / period)
    if bump_amplitude == 0.0 or bump_duration == 0.0:
        # Bumps disabled: either parameter set to zero skips them entirely.
        return value
    positive_bump = raised_cosine_bump(
        phase, period / 4.0, bump_duration, period
    )
    negative_bump = raised_cosine_bump(
        phase, 3.0 * period / 4.0, bump_duration, period
    )
    return value + bump_amplitude * (positive_bump - negative_bump)


def pack_xplane_group(index, values):
    padded_values = tuple(values) + (0.0,) * (8 - len(values))
    return struct.pack("<i8f", index, *padded_values)


def build_xplane_packet(frame_rate, speed, mach, vvi, g_load, pitch, roll, heading):
    return b"DATA*" + b"".join(
        (
            pack_xplane_group(0, (frame_rate,)),
            pack_xplane_group(3, (speed,)),
            pack_xplane_group(4, (mach, vvi, g_load)),
            pack_xplane_group(17, (pitch, roll, heading)),
        )
    )


def main():
    parser = argparse.ArgumentParser(
        description="Send sample X-Plane-style telemetry over UDP."
    )
    parser.add_argument(
        "--host",
        default="10.0.0.2",
        help="Teensy 4.1 IP address (default: 10.0.0.2)",
    )
    parser.add_argument("--port", type=int, default=49001, help="UDP port")
    parser.add_argument("--rate", type=float, default=40.0, help="Packets per second")
    parser.add_argument(
        "--pitch-amplitude", type=float, default=40.0, help="Pitch sine amplitude in degrees"
    )
    parser.add_argument(
        "--pitch-period", type=float, default=8.0, help="Pitch sine period in seconds"
    )
    parser.add_argument(
        "--roll-amplitude", type=float, default=40.0, help="Roll sine amplitude in degrees"
    )
    parser.add_argument(
        "--roll-period", type=float, default=8.0, help="Roll sine period in seconds",
    )

    parser.add_argument(
        "--bump-amplitude",
        type=float,
        default=0.0,
        help="Bump amplitude in degrees; set to 0 to disable bumps",
    )

    # default 0.3
    parser.add_argument(
        "--bump-duration",
        type=float,
        default=0.0,
        help="Bump duration in seconds; set to 0 to disable bumps",
    )
    args = parser.parse_args()

    if not 0 < args.rate <= 1000:
        parser.error("--rate must be greater than 0 and at most 1000")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if args.pitch_amplitude < 0:
        parser.error("--pitch-amplitude must be zero or greater")
    if args.pitch_period <= 0:
        parser.error("--pitch-period must be greater than zero")
    if args.roll_amplitude < 0:
        parser.error("--roll-amplitude must be zero or greater")
    if args.roll_period <= 0:
        parser.error("--roll-period must be greater than zero")
    if args.bump_amplitude < 0:
        parser.error("--bump-amplitude must be zero or greater")
    if args.bump_duration < 0:
        parser.error("--bump-duration must be zero or greater")
    if args.bump_amplitude > 0.0 and args.bump_duration > 0.0:
        if args.bump_duration >= min(args.pitch_period, args.roll_period) / 2.0:
            parser.error("--bump-duration must be less than half either sine period")

    destination = (args.host, args.port)
    period = 1.0 / args.rate
    started = time.monotonic()
    next_send = started

    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp_socket:
            while True:
                elapsed = time.monotonic() - started
                speed = 120.0 + 8.0 * math.sin(elapsed * 0.25)
                pitch = sine_with_bumps(
                    elapsed,
                    args.pitch_amplitude,
                    args.pitch_period,
                    args.bump_amplitude,
                    args.bump_duration,
                )
                roll = sine_with_bumps(
                    elapsed,
                    args.roll_amplitude,
                    args.roll_period,
                    args.bump_amplitude,
                    args.bump_duration,
                )
                heave = 0.1 * math.sin(elapsed * 0.4)
                vertical_speed_fpm = 0.1 * 0.4 * math.cos(elapsed * 0.4) * 196.8504
                vertical_acceleration = -0.1 * 0.4 * 0.4 * math.sin(elapsed * 0.4)
                g_load = 1.0 + vertical_acceleration / 9.80665
                mach = speed / 661.47
                yaw = (45.0 + elapsed * 5.0) % 360.0

                packet = build_xplane_packet(
                    args.rate, speed, mach, vertical_speed_fpm, g_load,
                    pitch, roll, yaw
                )
                udp_socket.sendto(packet, destination)
                print(
                    f"X-Plane DATA* time={elapsed:.2f}; frame_rate={args.rate:.1f}; "
                    f"speed={speed:.2f}; mach={mach:.3f}; vvi={vertical_speed_fpm:.2f}; "
                    f"g_load={g_load:.3f}; pitch={pitch:.2f}; roll={roll:.2f}; "
                    f"heading={yaw:.2f}; heave={heave:.3f}",
                    flush=True,
                )

                next_send += period
                time.sleep(max(0.0, next_send - time.monotonic()))
    except KeyboardInterrupt:
        print("\nTelemetry sender stopped.")


if __name__ == "__main__":
    main()