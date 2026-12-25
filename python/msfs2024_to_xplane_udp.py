"""Forward MSFS 2024 SimConnect attitude as X-Plane DATA* UDP packets."""

import argparse
from collections import deque
import math
import os
import socket
import sys
import threading
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path

from udp_telemetry_sender import build_xplane_packet


SIMCONNECT_VARIABLES = (
    "PLANE_PITCH_DEGREES",
    "PLANE_BANK_DEGREES",
    "PLANE_HEADING_DEGREES_TRUE",
    "AIRSPEED_INDICATED",
)
MAX_TELEMETRY_AGE_SECONDS = 0.10
RESAMPLING_DELAY_SECONDS = 0.04
OUTPUT_HOLD_GRACE_SECONDS = 0.10
SIMCONNECT_SAMPLE_HISTORY_SIZE = 16
SIMCONNECT_VALUES_PER_SAMPLE = len(SIMCONNECT_VARIABLES)
DEFAULT_PITCH_GAIN = 1.0


class MsfsUnavailableError(RuntimeError):
    """Raised when SimConnect cannot yet reach a running MSFS instance."""


def telemetry_sample_is_fresh(sample, now, max_age_seconds):
    if sample is None:
        return False
    received_at, values = sample
    return (
        len(values) == SIMCONNECT_VALUES_PER_SAMPLE
        and now - received_at <= max_age_seconds
        and all(math.isfinite(value) for value in values)
    )


def last_output_is_within_hold_grace(last_interpolated_at, now):
    if last_interpolated_at is None:
        return False
    output_age = now - last_interpolated_at
    return 0.0 <= output_age <= OUTPUT_HOLD_GRACE_SECONDS


def advance_output_deadline(previous_deadline, now, period):
    next_deadline = previous_deadline + period
    if next_deadline <= now:
        missed_periods = math.floor((now - next_deadline) / period) + 1
        next_deadline += missed_periods * period
    return next_deadline


def interpolate_telemetry_values(older, newer, blend):
    values = []
    for index, (older_value, newer_value) in enumerate(zip(older, newer)):
        difference = newer_value - older_value
        if index == 2:
            difference = (difference + math.pi) % (2.0 * math.pi) - math.pi
        values.append(older_value + difference * blend)
    return tuple(values)


def interpolate_telemetry_sample(samples, target_time):
    for index, (older, newer) in enumerate(zip(samples, samples[1:])):
        older_time, older_values = older
        newer_time, newer_values = newer
        if older_time <= target_time <= newer_time:
            interval = newer_time - older_time
            if interval <= 0:
                return newer
            blend = (target_time - older_time) / interval
            interpolated_values = []
            for value_index, (older_value, newer_value) in enumerate(
                zip(older_values, newer_values)
            ):
                difference = _telemetry_difference(
                    value_index, older_value, newer_value
                )
                secant = difference / interval
                older_slope = secant
                newer_slope = secant

                if index > 0:
                    previous_time, previous_values = samples[index - 1]
                    previous_interval = older_time - previous_time
                    if previous_interval > 0:
                        previous_difference = _telemetry_difference(
                            value_index,
                            previous_values[value_index],
                            older_value,
                        )
                        older_slope = _monotone_slope(
                            previous_difference / previous_interval, secant
                        )

                if index + 2 < len(samples):
                    following_time, following_values = samples[index + 2]
                    following_interval = following_time - newer_time
                    if following_interval > 0:
                        following_difference = _telemetry_difference(
                            value_index,
                            newer_value,
                            following_values[value_index],
                        )
                        newer_slope = _monotone_slope(
                            secant, following_difference / following_interval
                        )

                blend_squared = blend * blend
                blend_cubed = blend_squared * blend
                start_weight = 2.0 * blend_cubed - 3.0 * blend_squared + 1.0
                start_tangent = blend_cubed - 2.0 * blend_squared + blend
                end_weight = -2.0 * blend_cubed + 3.0 * blend_squared
                end_tangent = blend_cubed - blend_squared
                interpolated_values.append(
                    older_value * start_weight
                    + older_slope * interval * start_tangent
                    + (older_value + difference) * end_weight
                    + newer_slope * interval * end_tangent
                )
            return (
                target_time,
                tuple(interpolated_values),
            )
    return None


def _telemetry_difference(value_index, older_value, newer_value):
    difference = newer_value - older_value
    if value_index == 2:
        difference = (difference + math.pi) % (2.0 * math.pi) - math.pi
    return difference


def _monotone_slope(first, second):
    if first == 0.0 or second == 0.0 or first * second < 0.0:
        return 0.0
    return math.copysign(min(abs(first), abs(second)), first)


def attitude_radians_to_degrees(pitch, bank, heading, pitch_gain=DEFAULT_PITCH_GAIN):
    values = (pitch, bank, heading)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("MSFS attitude values must be finite")
    if not math.isfinite(pitch_gain) or pitch_gain <= 0:
        raise ValueError("Pitch gain must be a finite positive number")
    return (
        -math.degrees(pitch) * pitch_gain,
        -math.degrees(bank),
        math.degrees(heading) % 360.0,
    )


def connect_to_msfs():
    try:
        from ctypes import POINTER, c_double, cast

        from SimConnect import AircraftRequests, SimConnect
        from SimConnect.Constants import SIMCONNECT_OBJECT_ID_USER, SIMCONNECT_UNUSED
        from SimConnect.Enum import (
            SIMCONNECT_DATA_REQUEST_FLAG,
            SIMCONNECT_DATATYPE,
            SIMCONNECT_PERIOD,
            SIMCONNECT_RECV_ID,
            SIMCONNECT_RECV_SIMOBJECT_DATA,
        )
    except ImportError as error:
        raise RuntimeError(
            "SimConnect is not installed. Install python/requirements-msfs.txt."
        ) from error

    class StreamingSimConnect(SimConnect):
        def __init__(self):
            self.sample_lock = threading.Lock()
            self.sample_history = deque(maxlen=SIMCONNECT_SAMPLE_HISTORY_SIZE)
            self.received_count = 0
            self.stream_request_id = None
            super().__init__()
            try:
                self.start_telemetry_stream()
            except RuntimeError:
                self.exit()
                raise

        def start_telemetry_stream(self):
            requests = AircraftRequests(self, _time=0, _attemps=1)
            variables = [requests.find(name) for name in SIMCONNECT_VARIABLES]
            if any(request is None for request in variables):
                raise RuntimeError(
                    "SimConnect could not create all required SimVar requests."
                )

            definition_id = self.new_def_id()
            self.stream_request_id = self.new_request_id().value
            for request in variables:
                datum_name, units = request.definitions[0]
                result = self.dll.AddToDataDefinition(
                    self.hSimConnect,
                    definition_id.value,
                    datum_name,
                    units,
                    SIMCONNECT_DATATYPE.SIMCONNECT_DATATYPE_FLOAT64,
                    0.0,
                    SIMCONNECT_UNUSED,
                )
                if not self.IsHR(result, 0):
                    raise RuntimeError(
                        f"Could not add SimConnect variable {datum_name.decode()}."
                    )

            result = self.dll.RequestDataOnSimObject(
                self.hSimConnect,
                self.stream_request_id,
                definition_id.value,
                SIMCONNECT_OBJECT_ID_USER,
                SIMCONNECT_PERIOD.SIMCONNECT_PERIOD_VISUAL_FRAME,
                SIMCONNECT_DATA_REQUEST_FLAG.SIMCONNECT_DATA_REQUEST_FLAG_DEFAULT,
                0,
                0,
                0,
            )
            if not self.IsHR(result, 0):
                raise RuntimeError("Could not start the SimConnect telemetry stream.")

        def my_dispatch_proc(self, data, callback_data, context):
            if (
                data.contents.dwID
                == SIMCONNECT_RECV_ID.SIMCONNECT_RECV_ID_SIMOBJECT_DATA
            ):
                received = cast(
                    data, POINTER(SIMCONNECT_RECV_SIMOBJECT_DATA)
                ).contents
                if (
                    received.dwRequestID == self.stream_request_id
                    and received.dwDefineCount == SIMCONNECT_VALUES_PER_SAMPLE
                ):
                    values = cast(
                        received.dwData,
                        POINTER(c_double * SIMCONNECT_VALUES_PER_SAMPLE),
                    ).contents
                    sample = (
                        time.monotonic(),
                        tuple(values),
                    )
                    with self.sample_lock:
                        self.sample_history.append(sample)
                        self.received_count += 1
                    return

            super().my_dispatch_proc(data, callback_data, context)

    try:
        simconnect = StreamingSimConnect()
    except ConnectionError as error:
        raise MsfsUnavailableError(
            "Could not connect to MSFS."
        ) from error
    return simconnect


def wait_for_msfs(
    connect=connect_to_msfs,
    retry_interval_seconds=5.0,
    sleep=time.sleep,
    report=print,
):
    while True:
        try:
            simconnect = connect()
        except MsfsUnavailableError:
            report(
                "MSFS 2024 is not available yet; waiting for MSFS...",
                flush=True,
            )
            sleep(retry_interval_seconds)
        else:
            report("Connected to MSFS 2024.", flush=True)
            return simconnect


def save_crash_log(traceback_text, app_data_directory=None):
    app_data_directory = Path(
        app_data_directory
        or os.environ.get("LOCALAPPDATA")
        or Path.home()
    )
    log_path = (
        app_data_directory
        / "SimMotion5"
        / "logs"
        / "msfs_bridge_crash.log"
    )
    try:
        log_path.parent.mkdir(parents=True, exist_ok=True)
        with log_path.open("a", encoding="utf-8") as crash_log:
            crash_log.write(
                f"\n--- {datetime.now(timezone.utc).isoformat()} ---\n"
                f"{traceback_text.rstrip()}\n"
            )
    except OSError as error:
        print(
            f"Could not save crash log to {log_path}: {error}",
            file=sys.stderr,
            flush=True,
        )
        return None
    return log_path


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Forward MSFS 2024 pitch, bank, heading, and airspeed to the "
            "Teensy as X-Plane DATA* UDP packets."
        )
    )
    parser.add_argument(
        "--host",
        default="10.0.0.2",
        help="Teensy IP address (default: 10.0.0.2)",
    )
    parser.add_argument("--port", type=int, default=49001, help="Teensy UDP port")
    parser.add_argument(
        "--rate",
        type=float,
        default=200.0,
        help="Output packet rate in Hz (default: 200)",
    )
    parser.add_argument(
        "--pitch-gain",
        type=float,
        default=DEFAULT_PITCH_GAIN,
        help="Multiply MSFS pitch angle by this factor (default: 1)",
    )
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if not 0 < args.rate <= 1000:
        parser.error("--rate must be greater than 0 and at most 1000")
    if not math.isfinite(args.pitch_gain) or args.pitch_gain <= 0:
        parser.error("--pitch-gain must be a finite positive number")
    return args


def main():
    args = parse_args()
    destination = (args.host, args.port)
    simconnect = wait_for_msfs()
    last_report = 0.0
    last_forwarded_count = 0

    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp_socket:
            print(
                f"Forwarding raw MSFS telemetry to {args.host}:{args.port} "
                "(no interpolation, one packet per received frame)",
                flush=True,
            )
            while True:
                with simconnect.sample_lock:
                    samples = tuple(simconnect.sample_history)
                    received_count = simconnect.received_count

                # Honest passthrough: emit exactly one packet for each newly
                # received SimConnect frame, using its raw values. No
                # interpolation, no fixed-rate timer, and no replay of the last
                # packet, so the delivered stream mirrors MSFS frame timing.
                pending = received_count - last_forwarded_count
                if pending > 0:
                    # The pending frames are the newest entries of the history.
                    # If frames arrived faster than we forwarded and the deque
                    # overflowed, forward what is still retained.
                    new_samples = (
                        samples[-pending:] if pending <= len(samples) else samples
                    )
                    for sample in new_samples:
                        raw_values = sample[1]
                        pitch, bank, heading = attitude_radians_to_degrees(
                            raw_values[0],
                            raw_values[1],
                            raw_values[2],
                            args.pitch_gain,
                        )
                        speed = raw_values[3]
                        packet = build_xplane_packet(
                            args.rate,
                            speed,
                            0.0,
                            0.0,
                            1.0,
                            pitch,
                            bank,
                            heading,
                        )
                        udp_socket.sendto(packet, destination)
                    last_forwarded_count = received_count

                now = time.monotonic()
                if now - last_report >= 1.0:
                    if received_count > 0:
                        latest = samples[-1]
                        pitch, bank, heading = attitude_radians_to_degrees(
                            latest[1][0],
                            latest[1][1],
                            latest[1][2],
                            args.pitch_gain,
                        )
                        speed = latest[1][3]
                        print(
                            f"MSFS -> {args.host}:{args.port} "
                            f"frames={received_count} "
                            f"pitch={pitch:.2f} deg, bank={bank:.2f} deg, "
                            f"heading={heading:.2f} deg, speed={speed:.1f} kt",
                            flush=True,
                        )
                    else:
                        print("Waiting for MSFS telemetry...", flush=True)
                    last_report = now

                time.sleep(0.001)
    except KeyboardInterrupt:
        print("\nMSFS telemetry bridge stopped.")
    finally:
        simconnect.exit()


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as error:
        crash_log = save_crash_log(traceback.format_exc())
        message = str(error)
        if crash_log is not None:
            message += f"\nCrash details saved to: {crash_log}"
        raise SystemExit(message) from error
    except Exception:
        crash_log = save_crash_log(traceback.format_exc())
        if crash_log is not None:
            print(f"Crash details saved to: {crash_log}", file=sys.stderr)
        raise
