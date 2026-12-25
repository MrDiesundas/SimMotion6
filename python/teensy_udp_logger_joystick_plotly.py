"""Session-long joystick-toggle UDP logger with an interactive Plotly dashboard.

Firmware V5.19 streams SIM/RIG/NET/WND/JMP/STALL lines over UDP to the PC
(10.0.0.1:49002) - this script captures them WITHOUT a USB cable, so the rig
can run phone-charger powered while the PC ground loop stays physically cut.

Standby loop for the entire flight session:
  press button -> high beep, capture starts
  press button -> low beep, capture stops (also auto-stops after the cap,
                  10 minutes by default) -> Plotly HTML opens in the browser
  -> re-armed for the next capture. Ctrl+C exits.

Each press-pair produces a timestamped .log and .html in the output dir.
An optional WitMotion IMU (--imu-port) is recorded in parallel and plotted as
a third trace when the port can be opened; if it cannot (no device, port in
use), the capture simply continues without it.
"""

import argparse
import math
import sys
import threading
import time
import webbrowser
from datetime import datetime
from pathlib import Path

from teensy_serial_logger import (
    capture_udp,
    read_capture_records,
    reboot_jumps,
)
from teensy_serial_logger_joystick_plotly import (
    WitMotionAngleRecorder,
    create_plotly_dashboard,
)


# Audible start/stop markers (Hz): must be distinguishable at the rig.
_TONE_START_HZ = 1000
_TONE_STOP_HZ = 500
_TONE_DURATION_MS = 250


def play_tone(starting: bool) -> None:
    """Audible marker: high tone = logging started, low tone = logging stopped."""
    frequency = _TONE_START_HZ if starting else _TONE_STOP_HZ
    try:
        import winsound

        winsound.Beep(frequency, _TONE_DURATION_MS)
    except Exception:
        # No winsound/audio device: fall back to the terminal bell so the
        # start/stop distinction is still audible.
        print("\a", end="", flush=True)


class JoystickButtonSource:
    """pygame button-edge source, initialized once for the whole session.

    pygame is not thread-safe, so it lives entirely on the calling thread:
    capture_udp runs on a worker thread while the main thread polls this
    source. One press is reported once (edge), then swallowed for
    _DEBOUNCE_SECONDS so a single physical click can never both start and
    stop a capture.
    """

    _DEBOUNCE_SECONDS = 0.5

    def __init__(self, button_index: int, target_name: str | None):
        try:
            import pygame
        except ImportError as error:
            raise RuntimeError(
                "pygame is required for the joystick trigger; install it with "
                '"python -m pip install pygame"'
            ) from error

        self._pygame = pygame
        self._button_index = button_index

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
        self._joystick = joystick
        self._ignore_until = 0.0
        pygame.event.clear()
        print(
            f"Using joystick: {joystick.get_name()} (button {button_index})",
            flush=True,
        )

    def poll_pressed(self) -> bool:
        """True once per debounced JOYBUTTONDOWN edge on the trigger button."""
        triggered = False
        for event in self._pygame.event.get():
            if (
                event.type == self._pygame.JOYBUTTONDOWN
                and event.button == self._button_index
            ):
                triggered = True
        now = time.monotonic()
        if not triggered or now < self._ignore_until:
            return False
        self._ignore_until = now + self._DEBOUNCE_SECONDS
        self._pygame.event.clear()
        return True

    def close(self) -> None:
        try:
            self._pygame.joystick.quit()
            self._pygame.display.quit()
        except Exception:
            pass  # teardown must never mask session results


def run_capture(args: argparse.Namespace, joystick: "JoystickButtonSource") -> str:
    """One button-toggle capture; returns why it ended ("button" / "max duration")."""
    args.output_dir.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    stem = f"teensy_udp_{timestamp}"
    log_path = args.output_dir / f"{stem}.log"
    html_path = args.output_dir / f"{stem}.html"

    # Capture runs on a worker thread so the main thread keeps polling the
    # joystick (pygame must stay on one thread); duration is the hard cap,
    # the stop_event ends the capture on the second button press.
    epoch = time.monotonic()
    # Optional WitMotion IMU in parallel (same time base as the UDP log).
    # A missing/unopenable port must never block a capture: skip the IMU.
    recorder = None
    if args.imu_port.strip():
        recorder = WitMotionAngleRecorder(
            args.imu_port.strip(),
            args.imu_baud,
            epoch,
            roll_offset_deg=args.imu_roll_offset,
        )
        try:
            recorder.start()
        except RuntimeError as error:
            print(f"IMU unavailable ({error}); capturing without IMU.", flush=True)
            recorder = None
    stop_event = threading.Event()
    worker = threading.Thread(
        target=capture_udp,
        args=(args.udp, args.max_duration, log_path),
        kwargs={"epoch": epoch, "stop_event": stop_event},
        daemon=True,
    )
    worker.start()
    play_tone(starting=True)
    print(
        f"Logging UDP :{args.udp} for up to {args.max_duration:g} s; "
        f"press button {args.button} to stop -> {log_path.name}",
        flush=True,
    )

    stop_reason = "max duration"
    hard_deadline = epoch + args.max_duration + 2.0
    try:
        while worker.is_alive():
            if joystick.poll_pressed():
                stop_reason = "button"
                stop_event.set()
                break
            if time.monotonic() >= hard_deadline:
                # Safety net only: capture_udp's own deadline should have
                # ended the worker already.
                stop_event.set()
                break
            time.sleep(0.01)
    except KeyboardInterrupt:
        stop_event.set()
        raise
    finally:
        worker.join(timeout=2.0)
        imu_samples = recorder.stop() if recorder is not None else None
    play_tone(starting=False)

    records = read_capture_records(log_path)
    sim_count = sum(row["record_type"] == "SIM" for row in records)
    rig_count = sum(row["record_type"] == "RIG" for row in records)
    print(f"Valid status rows: SIM={sim_count}, RIG={rig_count}", flush=True)
    for elapsed_s, previous_ms, current_ms in reboot_jumps(records):
        print(
            f"WARNING: Teensy reboot detected at capture t={elapsed_s:.3f} s "
            f"(millis {previous_ms:.0f} -> {current_ms:.0f})",
            flush=True,
        )
    print(f"Raw log: {log_path}", flush=True)
    if imu_samples is not None:
        print(f"IMU angle samples: {len(imu_samples)}", flush=True)

    if not records:
        print("No status records captured; skipping the dashboard.", flush=True)
        return stop_reason

    create_plotly_dashboard(
        records,
        html_path,
        f"Teensy UDP Capture {timestamp} (udp :{args.udp}, {stop_reason})",
        imu_samples=imu_samples,
    )
    if html_path.exists():
        print(f"Interactive dashboard: {html_path}", flush=True)
        webbrowser.open(html_path.as_uri())
    return stop_reason


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Joystick-toggle UDP logger for the firmware V5.19 log channel: "
            "one press starts, the next stops (10 min cap by default), then a "
            "Plotly dashboard opens in the browser. Runs for the whole flight "
            "session until Ctrl+C."
        )
    )
    parser.add_argument(
        "--udp", type=int, default=49002, help="UDP log port (firmware V5.19+)"
    )
    parser.add_argument(
        "--max-duration",
        type=float,
        default=600.0,
        help="auto-stop cap per capture in seconds (default: 600 = 10 min)",
    )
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
        "--button",
        type=int,
        default=12,
        help="joystick button index that toggles logging",
    )
    parser.add_argument(
        "--stick",
        default="SparkFun Pro Micro",
        help="substring of the joystick name to select (empty = first joystick)",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path(__file__).resolve().parent.parent / "logs",
        help="directory for raw logs and interactive HTML dashboards",
    )
    args = parser.parse_args(argv)
    if not 1 <= args.udp <= 65535:
        parser.error("--udp must be a valid UDP port number (1-65535)")
    if not math.isfinite(args.max_duration) or args.max_duration <= 0:
        parser.error("--max-duration must be a finite value greater than zero")
    if args.imu_baud <= 0:
        parser.error("--imu-baud must be greater than zero")
    if not math.isfinite(args.imu_roll_offset):
        parser.error("--imu-roll-offset must be a finite value")
    if args.button < 0:
        parser.error("--button must be zero or greater")
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    joystick: JoystickButtonSource | None = None
    try:
        joystick = JoystickButtonSource(args.button, args.stick.strip() or None)
        while True:
            print(
                f"Armed: press joystick button {args.button} to START logging "
                f"(max {args.max_duration:g} s; press again to stop)...",
                flush=True,
            )
            while not joystick.poll_pressed():
                time.sleep(0.01)
            reason = run_capture(args, joystick)
            print(f"Capture finished ({reason}).\n", flush=True)
    except KeyboardInterrupt:
        print("\nStopped.")
        return 0
    except RuntimeError as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1
    finally:
        if joystick is not None:
            joystick.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
