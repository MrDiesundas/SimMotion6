"""Joystick-triggered Teensy USB serial capture with Interactive Plotly Dashboard.

Standby loop: wait for button -> capture -> save log & interactive HTML -> open browser -> re-arm.
Each press produces a new timestamped set of .log and .html in the output dir.
Optional WitMotion IMU (--imu-port) is recorded in parallel on a background
thread and plotted as a third trace in the Pitch/Roll/Yaw charts.
"""

import argparse
import html
import math
import sys
import threading
import time
import webbrowser
from datetime import datetime
from pathlib import Path

# Entfernt: write_csv und write_svg_plot
from teensy_serial_logger import (
    capture_serial,
    read_capture_records,
    reboot_jumps,
)


def wait_for_buttonPress(
    button_index: int,
    target_name: str | None,
    stop_event: threading.Event,
) -> None:
    """Block until the joystick button is pressed (pygame poll loop)."""
    try:
        import pygame
    except ImportError as error:
        raise RuntimeError(
            "pygame is required for the joystick trigger; install it with "
            '"python -m pip install pygame"'
        ) from error

    pygame.display.init()
    pygame.joystick.init()
    pygame.event.set_allowed(None)
    pygame.event.set_allowed([pygame.JOYBUTTONDOWN, pygame.JOYBUTTONUP])

    if pygame.joystick.get_count() == 0:
        raise RuntimeError("No joystick detected.")

    joystick = None
    for index in range(pygame.joystick.get_count()):
        candidate = pygame.joystick.Joystick(index)
        name = candidate.get_name()
        if target_name and target_name.lower() not in name.lower():
            continue
        joystick = candidate
        break
    if joystick is None:
        raise RuntimeError(f'Joystick "{target_name}" not found.')
    joystick.init()
    print(f"Using joystick: {joystick.get_name()} (button {button_index})", flush=True)
    pygame.event.clear()

    while not stop_event.is_set():
        triggered = False
        for event in pygame.event.get():
            if event.type == pygame.JOYBUTTONDOWN and event.button == button_index:
                triggered = True
        if triggered:
            pygame.event.clear()
            return
        time.sleep(0.01)


class WitMotionAngleRecorder:
    """Polls a WitMotion IMU on a background thread during the capture.

    Produces (elapsed_s, roll, pitch, yaw) samples on the same time base as
    the Teensy log (shared epoch passed to capture_serial). The pitch sign is
    corrected for the mounting orientation; the roll mounting offset is
    removed and roll/yaw are unwrapped across the +/-180 deg boundary so the
    plotted curves stay continuous around zero. Values stay unscaled: the IMU
    measures the REAL platform pose and is the reference for calibrating the
    firmware (see the linkage factors in src/main.cpp).
    """

    def __init__(
        self,
        port: str,
        baud: int,
        epoch: float,
        rate_hz: float = 50.0,
        roll_offset_deg: float = 180.0,
    ):
        self._port = port
        self._baud = baud
        self._epoch = epoch
        self._interval = 1.0 / rate_hz
        self._roll_offset = roll_offset_deg
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._imu = None
        self.samples: list[tuple[float, float, float, float]] = []

    def start(self) -> None:
        try:
            from witmotion import IMU
        except ImportError as error:
            raise RuntimeError(
                "witmotion is required for --imu-port; install it with "
                '"python -m pip install witmotion"'
            ) from error
        try:
            self._imu = IMU(self._port, self._baud)
        except Exception as error:
            raise RuntimeError(
                f'WitMotion IMU on "{self._port}" could not be opened: {error}'
            ) from error
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        print(f"Using WitMotion IMU on {self._port} ({self._baud} baud)", flush=True)

    @staticmethod
    def _unwrap(
        value: float, previous: float | None, offset: float
    ) -> tuple[float, float]:
        """Keep an angle series continuous across the +/-180 deg boundary."""
        if previous is not None:
            delta = value - previous
            if delta > 180.0:
                offset -= 360.0
            elif delta < -180.0:
                offset += 360.0
        return value + offset, offset

    def _run(self) -> None:
        # get_angle() liefert (None, None, None), bis der erste 0x53-Frame da ist.
        roll_unwrap = 0.0
        yaw_unwrap = 0.0
        prev_roll: float | None = None
        prev_yaw: float | None = None
        while not self._stop_event.is_set():
            roll, pitch, yaw = self._imu.get_angle()
            if roll is not None and pitch is not None and yaw is not None:
                # Sensor pitch is mirrored in this mounting -> negate it.
                # The roll mounting offset is removed first and the result
                # folded back into the +/-180 deg window, so the unwrap keeps
                # the curve continuous around zero no matter which side of
                # the raw +180/-180 wrap the sensor samples land on.
                roll_norm = ((roll - self._roll_offset + 180.0) % 360.0) - 180.0
                roll_cont, roll_unwrap = self._unwrap(roll_norm, prev_roll, roll_unwrap)
                yaw_cont, yaw_unwrap = self._unwrap(yaw, prev_yaw, yaw_unwrap)
                prev_roll, prev_yaw = roll_norm, yaw
                self.samples.append(
                    (time.monotonic() - self._epoch, roll_cont, -pitch, yaw_cont)
                )
            self._stop_event.wait(self._interval)

    def stop(self) -> list[tuple[float, float, float, float]]:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._imu is not None:
            try:
                self._imu.close()
            except Exception:
                pass  # close must never mask the capture results
        return self.samples


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Capture Teensy SIM/RIG/WND/JMP serial status, started by a "
            "joystick button press."
        )
    )
    parser.add_argument("--port", default="COM23", help="Teensy USB serial port")
    parser.add_argument("--baud", type=int, default=115200, help="serial baud rate")
    parser.add_argument(
        "--imu-port",
        default="",
        help="WitMotion IMU serial port (e.g. COM14); empty = no IMU logging",
    )
    parser.add_argument(
        "--imu-baud", type=int, default=115200, help="WitMotion IMU baud rate"
    )
    parser.add_argument(
        "--imu-roll-offset",
        type=float,
        default=180.0,
        help="roll mounting offset in degrees, removed before unwrapping",
    )
    parser.add_argument(
        "--duration", type=float, default=30.0, help="capture duration in seconds"
    )
    parser.add_argument(
        "--button", type=int, default=12, help="joystick button index that starts a capture"
    )
    parser.add_argument(
        "--stick",
        default="SparkFun Pro Micro",
        help="substring of the joystick name to select (empty = first joystick)",
    )
    # Geändert auf komfortablen Standard-Loop via store_false
    parser.add_argument(
        "--no-loop",
        dest="loop",
        action="store_false",
        help="exit after a single capture instead of re-arming",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path(__file__).resolve().parent.parent / "logs",
        help="directory for raw log and interactive HTML dashboard",
    )
    args = parser.parse_args(argv)
    if not args.port.strip():
        parser.error("--port must not be empty")
    if args.baud <= 0:
        parser.error("--baud must be greater than zero")
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error("--duration must be a finite value greater than zero")
    if args.button < 0:
        parser.error("--button must be zero or greater")
    if not math.isfinite(args.imu_roll_offset):
        parser.error("--imu-roll-offset must be a finite value")
    imu_port = args.imu_port.strip()
    if imu_port and imu_port.lower() == args.port.strip().lower():
        parser.error(
            f"--port and --imu-port are both {imu_port}; choose different ports "
            "(the WitMotion recorder keeps the IMU port open during the capture)"
        )
    return args


def _numeric_value(record: dict, field: str) -> float | None:
    """Return a finite float for the field, or None if empty/non-numeric."""
    value = record.get(field, "")
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def _series(records: list[dict], field: str) -> tuple[list[float], list[float]]:
    """Collect (elapsed_s, value) pairs for a field, skipping empty entries."""
    x_data: list[float] = []
    y_data: list[float] = []
    for index, record in enumerate(records):
        value = _numeric_value(record, field)
        if value is None:
            continue
        x_data.append(float(record.get("elapsed_s", index)))
        y_data.append(value)
    return x_data, y_data


# Common grid for the peak statistics: matches the 2 Hz firmware status
# cadence, so every series is band-limited to the same bandwidth before the
# finite-difference velocity/acceleration/jerk peaks are taken.
_STATS_GRID_SECONDS = 0.5


def _differentiate(
    times: list[float], values: list[float]
) -> tuple[list[float], list[float]] | None:
    """Derive values along an irregular time base; drops intervals with dt <= 0."""
    derived_times: list[float] = []
    derived_values: list[float] = []
    for index in range(1, len(times)):
        dt = times[index] - times[index - 1]
        if dt <= 1e-9:
            continue
        derived_times.append((times[index] + times[index - 1]) / 2.0)
        derived_values.append((values[index] - values[index - 1]) / dt)
    if not derived_values:
        return None
    return derived_times, derived_values


def _resample_uniform(
    times: list[float], values: list[float], grid_seconds: float
) -> tuple[list[float], list[float]]:
    """Bin-average a series onto a uniform grid.

    The peak statistics of all series (Telemetry, Rig, IMU) are compared
    against each other, but they are sampled at very different rates
    (Telemetry/Rig at 2 Hz from the firmware, the IMU at 50 Hz). Finite
    differences amplify noise by 1/dt per derivative order, so the faster
    and noisier IMU series would show orders-of-magnitude larger
    acceleration/jerk peaks even when the real motion is identical.
    Bin-averaging every series onto the same grid puts them on a common
    bandwidth before differentiation, which makes the peaks comparable
    again (the empty bins of a sparse series are simply skipped).
    """
    if not values or grid_seconds <= 0.0:
        return times, values
    origin = times[0]
    buckets: dict[int, list[float]] = {}
    for timestamp, value in zip(times, values):
        index = int(math.floor((timestamp - origin) / grid_seconds))
        bucket = buckets.setdefault(index, [0.0, 0.0])
        bucket[0] += value
        bucket[1] += 1.0
    grid_times: list[float] = []
    grid_values: list[float] = []
    for index in sorted(buckets):
        total, count = buckets[index]
        grid_times.append(origin + (index + 0.5) * grid_seconds)
        grid_values.append(total / count)
    return grid_times, grid_values


def _stats_from_series(
    times: list[float], values: list[float]
) -> dict[str, float]:
    """Peak |angle|, |velocity|, |acceleration| and |jerk| of one sampled series.

    The series is resampled onto the common _STATS_GRID_SECONDS grid first so
    peaks of differently-sampled series stay comparable (see
    _resample_uniform).
    """
    stats: dict[str, float] = {}
    if not values:
        return stats
    if len(times) < 2:
        stats["angle"] = max(abs(value) for value in values)
        return stats
    # Only bin-average series that are actually oversampled relative to the
    # grid. For a sparse series (one sample per grid interval, e.g. the 2 Hz
    # telemetry) the resampling would offer no noise reduction, while small
    # timestamp jitter could shuffle samples between adjacent bins and thus
    # distort the finite differences.
    deltas = sorted(b - a for a, b in zip(times, times[1:]) if b > a)
    if deltas and deltas[len(deltas) // 2] < _STATS_GRID_SECONDS / 4.0:
        times, values = _resample_uniform(times, values, _STATS_GRID_SECONDS)
    stats["angle"] = max(abs(value) for value in values)
    for metric in ("velocity", "acceleration", "jerk"):
        differentiated = _differentiate(times, values)
        if differentiated is None:
            break
        times, values = differentiated
        stats[metric] = max(abs(value) for value in values)
    return stats


def _axis_stats(records: list[dict], field: str) -> dict[str, float]:
    """Peak statistics for one record field via finite differences."""
    return _stats_from_series(*_series(records, field))


_STATS_CSS = """<style>
  body { font-family: system-ui, "Segoe UI", sans-serif; margin: 16px; }
  table.stats { border-collapse: collapse; margin-bottom: 12px; font-size: 14px; }
  table.stats caption { caption-side: top; text-align: left; font-weight: 600; padding-bottom: 6px; }
  table.stats th, table.stats td { border: 1px solid #d9d9d9; padding: 6px 12px; text-align: right; }
  table.stats th { background: #f5f5f5; }
  table.stats th:first-child, table.stats th:nth-child(2),
  table.stats td:first-child, table.stats td:nth-child(2) { text-align: left; }
  div.reboot-warning {
    background: #fff3f3;
    border: 1px solid #d9534f;
    border-left: 6px solid #d9534f;
    border-radius: 4px;
    color: #a94442;
    padding: 10px 14px 8px;
    margin-bottom: 12px;
    font-size: 14px;
    font-weight: 600;
  }
  div.reboot-warning ul { margin: 6px 0 0 20px; font-weight: 400; }
</style>"""


def _reboot_banner_html(records: list[dict]) -> str:
    """Red warning box listing every backwards Teensy boot-timestamp jump."""
    jumps = reboot_jumps(records)
    if not jumps:
        return ""
    items = "".join(
        f"<li>Capture t = {elapsed:.3f} s: millis jumped "
        f"{previous:.0f} ms -> {current:.0f} ms</li>"
        for elapsed, previous, current in jumps
    )
    return (
        f"<div class=\"reboot-warning\">WARNING: {len(jumps)} Teensy reboot(s) "
        f"detected during this capture:<ul>{items}</ul></div>"
    )


def _stats_table_html(
    plots: list[tuple[str, str, str]],
    records: list[dict],
    imu_series: dict[str, tuple[list[float], list[float]]] | None = None,
) -> str:
    """Render peak motion statistics for every axis/series as an HTML table."""
    header_row = (
        "<tr><th>Axis</th><th>Series</th><th>Max angle (°)</th>"
        "<th>Max velocity / (°/s)</th>"
        "<th>Max acceleration / (°/s²)</th><th>Max jerk / (°/s³)</th></tr>"
    )
    entries: list[tuple[str, str, dict[str, float]]] = []
    for plot_title, telemetry_key, rig_key in plots:
        entries.append((plot_title, "Telemetry", _axis_stats(records, telemetry_key)))
        entries.append((plot_title, "Rig", _axis_stats(records, rig_key)))
        if imu_series and plot_title in imu_series:
            entries.append(
                (plot_title, "IMU", _stats_from_series(*imu_series[plot_title]))
            )
    body_rows = []
    for plot_title, series_name, stats in entries:
        cells = []
        for metric in ("angle", "velocity", "acceleration", "jerk"):
            value = stats.get(metric)
            cells.append("<td>–</td>" if value is None else f"<td>{value:.2f}</td>")
        body_rows.append(
            f"<tr><td>{plot_title}</td><td>{series_name}</td>{''.join(cells)}</tr>"
        )
    return (
        '<table class="stats">\n'
        "<caption>Peak motion statistics per axis "
        "(absolute maxima from finite differences; all series bin-averaged to a "
        f"{_STATS_GRID_SECONDS:g} s grid for comparable bandwidth)</caption>\n"
        f"<thead>{header_row}</thead>\n"
        f"<tbody>{''.join(body_rows)}</tbody>\n"
        "</table>"
    )


def create_plotly_dashboard(
    records: list[dict],
    html_path: Path,
    title: str,
    imu_samples: list[tuple[float, float, float, float]] | None = None,
) -> None:
    """Generates an interactive Plotly HTML dashboard with linked X-axes for zooming."""
    try:
        from plotly.subplots import make_subplots
        import plotly.graph_objects as go
    except ImportError as error:
        raise RuntimeError(
            "plotly is required for the interactive dashboard; install it with "
            '"pip install plotly"'
        ) from error

    if not records:
        print("Warning: No records captured to plot.")
        return

    # Drei vertikale Subplots: Pitch, Roll, Yaw – je Telemetrie (SIM) und Rig (RIG)
    plots = [
        ("Pitch", "sim_pitch_deg", "rig_pitch_deg"),
        ("Roll", "sim_roll_deg", "rig_roll_deg"),
        ("Yaw", "sim_yaw_deg", "rig_yaw_deg"),
    ]
    # Nur Plots behalten, für die tatsächlich Daten vorhanden sind
    plots = [
        plot
        for plot in plots
        if any(
            _numeric_value(row, plot[1]) is not None
            or _numeric_value(row, plot[2]) is not None
            for row in records
        )
    ]
    if not plots:
        print("Warning: No plottable angle data captured.")
        return

    # WitMotion-Samples (elapsed, roll, pitch, yaw) den Subplots zuordnen.
    imu_series: dict[str, tuple[list[float], list[float]]] = {}
    if imu_samples:
        imu_indices = {"Pitch": 2, "Roll": 1, "Yaw": 3}
        for imu_title, sample_index in imu_indices.items():
            if not any(row[0] == imu_title for row in plots):
                continue
            x_values: list[float] = []
            y_values: list[float] = []
            for sample in imu_samples:
                value = sample[sample_index]
                if isinstance(value, (int, float)) and math.isfinite(value):
                    x_values.append(float(sample[0]))
                    y_values.append(float(value))
            if x_values:
                imu_series[imu_title] = (x_values, y_values)

    # Erstelle ein vertikales Subplot-Layout. shared_xaxes verlinkt das gemeinsame Zoomen!
    fig = make_subplots(
        rows=len(plots),
        cols=1,
        shared_xaxes=True,
        subplot_titles=[plot[0] for plot in plots],
        vertical_spacing=0.08
    )

    for row_index, (plot_title, telemetry_key, rig_key) in enumerate(plots, start=1):
        for key, trace_name in (
            (telemetry_key, f"Telemetry {plot_title.lower()}"),
            (rig_key, f"Rig {plot_title.lower()}"),
        ):
            x_data, y_data = _series(records, key)
            if not x_data:
                continue
            fig.add_trace(
                go.Scatter(
                    x=x_data,
                    y=y_data,
                    mode="lines+markers",
                    name=trace_name
                ),
                row=row_index,
                col=1
            )
        if plot_title in imu_series:
            x_data, y_data = imu_series[plot_title]
            fig.add_trace(
                go.Scatter(
                    x=x_data,
                    y=y_data,
                    mode="lines",
                    name=f"IMU {plot_title.lower()}"
                ),
                row=row_index,
                col=1
            )
        fig.update_yaxes(title_text="Angle / degree", row=row_index, col=1)

    fig.update_layout(
        title=title,
        height=350 * len(plots) + 200,  # Skaliert die Höhe dynamisch anhand der Subplots
        showlegend=True,
        template="plotly_white",
        hovermode="x unified"
    )

    # Achsenbeschriftung für das unterste Element setzen
    fig.update_xaxes(title_text="Time / s", row=len(plots), col=1)

    # Statistik-Tabelle (max. Geschwindigkeit, Beschleunigung, Ruck) über dem Plot zeigen
    reboot_banner = _reboot_banner_html(records)
    stats_table = _stats_table_html(plots, records, imu_series)
    plot_div = fig.to_html(full_html=False, include_plotlyjs="cdn")
    page = (
        "<!DOCTYPE html>\n"
        '<html lang="en">\n'
        "<head>\n"
        '<meta charset="utf-8">\n'
        f"<title>{html.escape(title)}</title>\n"
        f"{_STATS_CSS}\n"
        "</head>\n"
        "<body>\n"
        f"{reboot_banner}\n"
        f"{stats_table}\n"
        f"{plot_div}\n"
        "</body>\n"
        "</html>\n"
    )
    html_path.write_text(page, encoding="utf-8")


def run_capture(args: argparse.Namespace) -> None:
    args.output_dir.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    stem = f"teensy_{timestamp}"
    log_path = args.output_dir / f"{stem}.log"
    html_path = args.output_dir / f"{stem}.html"  # Geändert von .csv/.svg zu .html

    # Gemeinsame Zeitbasis: der IMU-Thread startet vor dem Teensy-Port,
    # beide Recorder schreiben in denselben elapsed_s-Maßstab.
    epoch = time.monotonic()
    recorder = (
        WitMotionAngleRecorder(
            args.imu_port.strip(),
            args.imu_baud,
            epoch,
            roll_offset_deg=args.imu_roll_offset,
        )
        if args.imu_port.strip()
        else None
    )
    if recorder is not None:
        recorder.start()
    try:
        capture_serial(args.port, args.baud, args.duration, log_path, epoch=epoch)
    finally:
        imu_samples = recorder.stop() if recorder is not None else None
    records = read_capture_records(log_path)
    
    # Plotly Dashboard generieren
    dashboard_title = f"Teensy Capture {timestamp} on {args.port}"
    create_plotly_dashboard(
        records, html_path, dashboard_title, imu_samples=imu_samples
    )

    sim_count = sum(row["record_type"] == "SIM" for row in records)
    rig_count = sum(row["record_type"] == "RIG" for row in records)
    print(f"Valid status rows: SIM={sim_count}, RIG={rig_count}")
    for elapsed_s, previous_ms, current_ms in reboot_jumps(records):
        print(
            f"WARNING: Teensy reboot detected at capture t={elapsed_s:.3f} s "
            f"(millis {previous_ms:.0f} -> {current_ms:.0f})",
            flush=True,
        )
    if imu_samples is not None:
        print(f"IMU angle samples: {len(imu_samples)}")
    print(f"Raw log: {log_path}")
    print(f"Interactive Dashboard created: {html_path}")
    
    # Dashboard im Standard-Webbrowser öffnen
    print("Opening plot in standard browser...")
    webbrowser.open(html_path.as_uri())


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    stick_name = args.stick.strip() or None
    stop_event = threading.Event()
    try:
        while True:
            print(
                f"Armed: waiting for joystick button {args.button} "
                f"({args.duration:g} s capture on {args.port})...",
                flush=True,
            )
            wait_for_buttonPress(args.button, stick_name, stop_event)
            print("Button pressed - capturing.")
            run_capture(args)
            if not args.loop:
                break
            time.sleep(0.5)  # Leicht erhöhtes Debounce für saubereres Re-Arming
    except KeyboardInterrupt:
        print("\nStopped.")
        return 0
    except RuntimeError as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
