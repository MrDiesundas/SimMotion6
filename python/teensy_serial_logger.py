"""Capture Teensy status records (USB serial or the V5.19 UDP channel) and plot angles."""

import argparse
import csv
from datetime import datetime
import html
import math
from pathlib import Path
import threading
import time
from typing import Any


CSV_FIELDS = (
    "elapsed_s",
    "boot_ms",
    "record_type",
    "sim_time_s",
    "frame_rate_hz",
    "sim_pitch_deg",
    "sim_roll_deg",
    "sim_yaw_deg",
    "rig_status",
    "rig_pitch_abs_deg",
    "rig_pitch_deg",
    "rig_roll_abs_deg",
    "rig_roll_deg",
    "rig_yaw_abs_deg",
    "rig_yaw_deg",
)

SIM_FIELDS = (
    "sim_time_s",
    "frame_rate_hz",
    "sim_pitch_deg",
    "sim_roll_deg",
    "sim_yaw_deg",
)

RIG_FIELDS = (
    "rig_pitch_abs_deg",
    "rig_pitch_deg",
    "rig_roll_abs_deg",
    "rig_roll_deg",
    "rig_yaw_abs_deg",
    "rig_yaw_deg",
)

CHARTS = (
    ("Pitch (degrees)", "sim_pitch_deg", "rig_pitch_deg"),
    ("Roll (degrees)", "sim_roll_deg", "rig_roll_deg"),
    ("Yaw / heading (degrees)", "sim_yaw_deg", "rig_yaw_deg"),
)


def parse_status_record(line: str) -> dict[str, Any] | None:
    """Parse a timestamped SIM or RIG firmware line; ignore other/malformed rows.

    Accepts both firmware formats: the current firmware emits
    ``<host_elapsed>,SIM,<millis>,...`` / ``<host_elapsed>,RIG,<millis>,...``
    (record type first, then the Teensy boot timestamp -- the same order the
    M5Stack parser expects), while older captures lack the boot timestamp.
    The two are told apart by the fixed per-type field count, so boot_ms
    never collides with the SIM time or RIG status field. Legacy rows get
    boot_ms = 0.0 so reboot detection never false-triggers on old logs.
    """
    parts = line.strip().split(",")
    if len(parts) < 2 or parts[1] not in ("SIM", "RIG"):
        return None

    record_type = parts[1]
    # Legacy counts: [elapsed, TYPE, ...values]; the new format inserts the
    # Teensy boot timestamp directly after the record type.
    legacy_count = 2 + (len(SIM_FIELDS) if record_type == "SIM" else 7)
    value_offset = 2
    boot_ms = 0.0
    if len(parts) == legacy_count + 1:
        try:
            boot_ms = float(parts[2])
        except ValueError:
            return None
        if not math.isfinite(boot_ms) or boot_ms < 0:
            return None
        value_offset = 3
    elif len(parts) != legacy_count:
        return None

    try:
        elapsed = float(parts[0])
        if not math.isfinite(elapsed):
            return None
        values = parts[value_offset:]
        record: dict[str, Any] = {field: "" for field in CSV_FIELDS}
        record["elapsed_s"] = elapsed
        record["boot_ms"] = boot_ms
        record["record_type"] = record_type
        if record_type == "SIM":
            parsed_values = [float(value) for value in values]
            if any(math.isinf(value) for value in parsed_values):
                return None
            record.update(zip(SIM_FIELDS, parsed_values))
        else:
            record["rig_status"] = values[0]
            for field, value in zip(RIG_FIELDS, values[1:]):
                parsed_value = float(value)
                record[field] = parsed_value
    except ValueError:
        return None

    return record


def reboot_jumps(
    records: list[dict[str, Any]],
) -> list[tuple[float, float, float]]:
    """Find backwards jumps of the Teensy boot timestamp across records.

    Each jump marks a mid-capture reboot: (host_elapsed_s, previous_boot_ms,
    new_boot_ms). Legacy rows (boot_ms = 0.0) never form a jump because they
    all sit at the same baseline.
    """
    jumps: list[tuple[float, float, float]] = []
    previous: float | None = None
    for record in records:
        value = record.get("boot_ms", "")
        if not isinstance(value, (int, float)) or isinstance(value, bool):
            continue
        boot_ms = float(value)
        if not math.isfinite(boot_ms):
            continue
        if previous is not None and boot_ms < previous:
            jumps.append((float(record["elapsed_s"]), previous, boot_ms))
        previous = boot_ms
    return jumps


def read_capture_records(log_path: Path) -> list[dict[str, Any]]:
    """Read the raw elapsed-time-prefixed log and retain valid SIM/RIG records."""
    records = []
    with log_path.open(encoding="utf-8-sig") as log_file:
        for line in log_file:
            record = parse_status_record(line)
            if record is not None:
                records.append(record)
    return records


def write_csv(records: list[dict[str, Any]], csv_path: Path) -> None:
    with csv_path.open("w", newline="", encoding="utf-8") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=CSV_FIELDS)
        writer.writeheader()
        writer.writerows(records)


def _finite_series(
    records: list[dict[str, Any]], field: str
) -> list[tuple[float, float]]:
    points = []
    for record in records:
        value = record[field]
        if value == "":
            continue
        value = float(value)
        if math.isfinite(value):
            points.append((float(record["elapsed_s"]), value))
    return points


def source_description(port: str, baud: int) -> str:
    """Capture-source label for plot headers; baud <= 0 means UDP (no baud)."""
    if baud <= 0:
        return html.escape(port)
    return f"{html.escape(port)}, {baud} baud"


def write_svg_plot(
    records: list[dict[str, Any]], svg_path: Path, port: str, baud: int
) -> None:
    width, height = 1200, 820
    left, right = 95, 1140
    plot_width = right - left
    panel_top, panel_height, panel_gap = 78, 205, 35
    x_max = max((float(row["elapsed_s"]) for row in records), default=1.0)
    x_max = max(x_max, 1.0)
    x_ticks = [
        tick
        for tick in range(0, int(math.ceil(x_max / 5.0)) * 5 + 1, 5)
        if tick <= x_max
    ]
    colors = {"SIM": "#1769aa", "RIG": "#d35400"}
    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" '
        f'height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        "<style>text{font-family:Arial,sans-serif;fill:#222}"
        ".grid{stroke:#ddd;stroke-width:1}"
        ".axis{stroke:#555;stroke-width:1.2}"
        ".sim{fill:none;stroke:#1769aa;stroke-width:2}"
        ".rig{fill:none;stroke:#d35400;stroke-width:2;stroke-dasharray:7 4}"
        "</style>",
        '<text x="600" y="30" text-anchor="middle" font-size="20" '
        'font-weight="bold">Teensy simulator and rig values</text>',
        f'<text x="600" y="52" text-anchor="middle" font-size="12">'
        f'{source_description(port, baud)} - '
        f'x-axis is capture time</text>',
    ]

    for chart_index, (title, sim_field, rig_field) in enumerate(CHARTS):
        top = panel_top + chart_index * (panel_height + panel_gap)
        bottom = top + panel_height
        series = {
            "SIM": _finite_series(records, sim_field),
            "RIG": _finite_series(records, rig_field),
        }
        all_values = [value for points in series.values() for _, value in points]
        svg.append(
            f'<text x="{left}" y="{top - 12}" font-size="15" '
            f'font-weight="bold">{html.escape(title)}</text>'
        )
        for name, points in series.items():
            if not points:
                svg.append(
                    f'<text x="{right}" y="{top + 18}" text-anchor="end" '
                    f'font-size="11" fill="{colors[name]}">'
                    f'{name}: no finite samples</text>'
                )
        if not all_values:
            svg.append(
                f'<text x="{left + 20}" y="{top + 40}" font-size="13">'
                "No finite samples received</text>"
            )
            continue

        low, high = min(all_values), max(all_values)
        padding = max(1.0, (high - low) * 0.08)
        low -= padding
        high += padding

        def y_position(value: float) -> float:
            return bottom - (value - low) * panel_height / (high - low)

        for tick in range(5):
            value = low + (high - low) * tick / 4
            y = y_position(value)
            svg.extend(
                (
                    f'<line class="grid" x1="{left}" y1="{y:.1f}" '
                    f'x2="{right}" y2="{y:.1f}"/>',
                    f'<text x="{left - 10}" y="{y + 4:.1f}" '
                    f'text-anchor="end" font-size="11">{value:.1f}</text>',
                )
            )

        for tick in x_ticks:
            x = left + tick / x_max * plot_width
            svg.extend(
                (
                    f'<line class="grid" x1="{x:.1f}" y1="{top}" '
                    f'x2="{x:.1f}" y2="{bottom}"/>',
                    f'<text x="{x:.1f}" y="{bottom + 17}" '
                    f'text-anchor="middle" font-size="11">{tick}</text>',
                )
            )

        svg.extend(
            (
                f'<line class="axis" x1="{left}" y1="{bottom}" '
                f'x2="{right}" y2="{bottom}"/>',
                f'<line class="axis" x1="{left}" y1="{top}" '
                f'x2="{left}" y2="{bottom}"/>',
            )
        )
        for name, points in series.items():
            if not points:
                continue
            path = " ".join(
                ("M" if index == 0 else "L")
                + f"{left + elapsed / x_max * plot_width:.1f},"
                + f"{y_position(value):.1f}"
                for index, (elapsed, value) in enumerate(points)
            )
            svg.append(f'<path class="{name.lower()}" d="{path}"/>')

    svg.extend(
        (
            '<line x1="860" y1="69" x2="883" y2="69" '
            'stroke="#1769aa" stroke-width="2"/>',
            '<text x="889" y="73" font-size="12">SIM</text>',
            '<line x1="950" y1="69" x2="973" y2="69" '
            'stroke="#d35400" stroke-width="2" stroke-dasharray="7 4"/>',
            '<text x="979" y="73" font-size="12">RIG measured</text>',
            f'<text x="600" y="{height - 10}" text-anchor="middle" '
            'font-size="13">Elapsed capture time (seconds)</text>',
            "</svg>",
        )
    )
    svg_path.write_text("\n".join(svg), encoding="utf-8")


def capture_serial(
    port_name: str,
    baud: int,
    duration: float,
    log_path: Path,
    epoch: float | None = None,
) -> None:
    try:
        import serial
    except ImportError as error:
        raise RuntimeError(
            "pyserial is required; install it with "
            '"python -m pip install -r python/requirements-teensy-logger.txt"'
        ) from error

    try:
        port_handle = serial.Serial(port_name, baudrate=baud, timeout=0.2)
    except serial.SerialException as error:
        raise RuntimeError(
            f'Could not open serial port "{port_name}" ({error}). '
            "The port is likely in use by another program (serial monitor, "
            "WitMotion tool) or is the same port passed as --imu-port."
        ) from error
    started = time.monotonic()
    # Optional shared epoch: gives this log the same time base as other
    # recorders (e.g. the WitMotion IMU) that start before the port opens.
    reference = started if epoch is None else epoch
    deadline = started + duration
    active_port = port_handle
    try:
        with log_path.open("w", encoding="utf-8", newline="\n") as log_file:
            print(f"Capturing {port_name} at {baud} baud for {duration:g} seconds")
            try:
                while True:
                    if time.monotonic() >= deadline:
                        break
                    try:
                        raw_line = active_port.readline()
                    except (serial.SerialException, OSError) as error:
                        # The Teensy vanished mid-capture (USB detach on
                        # reboot/crash). Annotate the gap and keep retrying the
                        # same port until the deadline, so the reboot's
                        # CrashReport and the post-boot status lines land in
                        # this same capture.
                        elapsed = time.monotonic() - reference
                        log_file.write(
                            f"{elapsed:.3f},# serial port lost: {error}\n"
                        )
                        log_file.flush()
                        print(
                            f"\nSerial port lost ({error}); "
                            "retrying until the capture ends...",
                            flush=True,
                        )
                        try:
                            active_port.close()
                        except OSError:
                            pass
                        active_port = None
                        while time.monotonic() < deadline:
                            time.sleep(0.25)
                            try:
                                active_port = serial.Serial(
                                    port_name, baudrate=baud, timeout=0.2
                                )
                                break
                            except (serial.SerialException, OSError):
                                continue
                        if active_port is None:
                            print(
                                f"Serial port {port_name} did not come back; "
                                "finishing the capture with the log so far."
                            )
                            break
                        elapsed = time.monotonic() - reference
                        log_file.write(f"{elapsed:.3f},# serial port reconnected\n")
                        log_file.flush()
                        print(f"Serial port {port_name} reconnected.", flush=True)
                        continue
                    if not raw_line:
                        continue
                    elapsed = time.monotonic() - reference
                    line = raw_line.decode("utf-8", errors="replace").rstrip("\r\n")
                    log_file.write(f"{elapsed:.3f},{line}\n")
                    log_file.flush()
            except KeyboardInterrupt:
                print("\nCapture interrupted; processing the log collected so far.")
    finally:
        if active_port is not None:
            try:
                active_port.close()
            except OSError:
                pass


# A gap of at least this many seconds between received datagrams is annotated
# in the raw log: with UDP there is no cable to unplug, so silence is the only
# visible signature of a Teensy that stopped emitting (freeze or power loss).
UDP_SILENCE_ANNOTATION_SECONDS = 5.0


def capture_udp(
    listen_port: int,
    duration: float,
    log_path: Path,
    epoch: float | None = None,
    stop_event: threading.Event | None = None,
) -> None:
    """Capture the firmware's UDP log stream (V5.19+) to a raw log.

    The Teensy sends one datagram per line to 10.0.0.1:listen_port with the
    same bytes the USB logger sees, so the downstream CSV/plot/reboot
    detection pipeline is unchanged. The socket needs no reconnect handling:
    datagrams that never arrive are simply absent, and long gaps between
    arrivals are annotated as silence in the raw log.

    ``stop_event`` (optional) ends the capture early - the joystick toggle
    logger sets it on the second button press; ``duration`` remains the
    hard cap either way.
    """
    import socket

    started = time.monotonic()
    # Optional shared epoch: same time base as recorders that start earlier.
    reference = started if epoch is None else epoch
    deadline = started + duration

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("", listen_port))
    sock.settimeout(0.2)
    last_packet_at: float | None = None
    try:
        with log_path.open("w", encoding="utf-8", newline="\n") as log_file:
            print(
                f"Capturing UDP log on port {listen_port} "
                f"for {duration:g} seconds"
            )
            try:
                while True:
                    if stop_event is not None and stop_event.is_set():
                        break
                    now = time.monotonic()
                    if now >= deadline:
                        break
                    try:
                        payload, _sender = sock.recvfrom(2048)
                    except socket.timeout:
                        continue
                    except OSError as error:
                        log_file.write(
                            f"{now - reference:.3f},# udp socket lost: {error}\n"
                        )
                        log_file.flush()
                        print(
                            f"\nUDP socket lost ({error}); finishing the capture.",
                            flush=True,
                        )
                        break
                    now = time.monotonic()
                    if (
                        last_packet_at is not None
                        and now - last_packet_at
                        >= UDP_SILENCE_ANNOTATION_SECONDS
                    ):
                        log_file.write(
                            f"{now - reference:.3f},"
                            f"# udp silence {now - last_packet_at:.1f}s\n"
                        )
                    last_packet_at = now
                    for line in payload.decode("utf-8", errors="replace").split(
                        "\n"
                    ):
                        line = line.rstrip("\r")
                        if not line:
                            continue
                        log_file.write(f"{now - reference:.3f},{line}\n")
                    log_file.flush()
            except KeyboardInterrupt:
                print(
                    "\nCapture interrupted; processing the log collected so far."
                )
    finally:
        sock.close()


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Capture Teensy SIM/RIG serial status and plot the angles."
    )
    parser.add_argument("--port", default="COM23", help="Teensy USB serial port")
    parser.add_argument("--baud", type=int, default=115200, help="serial baud rate")
    parser.add_argument(
        "--udp",
        type=int,
        nargs="?",
        const=49002,
        default=None,
        metavar="PORT",
        help="capture the firmware UDP log stream instead of USB serial; "
        "PORT defaults to 49002 when given without a value (firmware V5.19+)",
    )
    parser.add_argument(
        "--duration", type=float, default=30.0, help="capture duration in seconds"
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path(__file__).resolve().parent.parent / "logs",
        help="directory for raw log, parsed CSV, and SVG plot",
    )
    args = parser.parse_args(argv)
    if not args.port.strip():
        parser.error("--port must not be empty")
    if args.baud <= 0:
        parser.error("--baud must be greater than zero")
    if args.udp is not None and not 1 <= args.udp <= 65535:
        parser.error("--udp must be a valid UDP port number (1-65535)")
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error("--duration must be a finite value greater than zero")
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    stem = f"teensy_{timestamp}"
    log_path = args.output_dir / f"{stem}.log"
    csv_path = args.output_dir / f"{stem}.csv"
    svg_path = args.output_dir / f"{stem}.svg"

    if args.udp is not None:
        capture_udp(args.udp, args.duration, log_path)
        source_port = f"UDP 0.0.0.0:{args.udp}"
        source_baud = 0
    else:
        capture_serial(args.port, args.baud, args.duration, log_path)
        source_port = args.port
        source_baud = args.baud
    records = read_capture_records(log_path)
    write_csv(records, csv_path)
    write_svg_plot(records, svg_path, source_port, source_baud)

    sim_count = sum(row["record_type"] == "SIM" for row in records)
    rig_count = sum(row["record_type"] == "RIG" for row in records)
    print(f"Valid status rows: SIM={sim_count}, RIG={rig_count}")
    print(f"Raw log: {log_path}")
    print(f"Parsed CSV: {csv_path}")
    print(f"Plot: {svg_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
