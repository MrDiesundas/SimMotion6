"""Tests for the joystick-toggle UDP logger (teensy_udp_logger_joystick_plotly)."""

import socket
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

from teensy_udp_logger_joystick_plotly import parse_args, run_capture


class _FakeJoystick:
    """Stands in for JoystickButtonSource: presses once after a delay."""

    def __init__(self, after: float):
        self._after = after
        self._started = time.monotonic()

    def poll_pressed(self) -> bool:
        return time.monotonic() - self._started >= self._after


class UdpJoystickLoggerTests(unittest.TestCase):
    def test_parse_args_defaults(self):
        args = parse_args([])

        self.assertEqual(args.udp, 49002)
        self.assertEqual(args.max_duration, 600.0)
        self.assertEqual(args.button, 12)
        self.assertEqual(args.imu_port, "")
        self.assertEqual(args.imu_baud, 115200)

    def test_parse_args_rejects_invalid_values(self):
        with self.assertRaises(SystemExit):
            parse_args(["--udp", "0"])
        with self.assertRaises(SystemExit):
            parse_args(["--max-duration", "0"])
        with self.assertRaises(SystemExit):
            parse_args(["--imu-baud", "0"])

    def test_run_capture_stops_on_button_and_opens_dashboard(self):
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.bind(("127.0.0.1", 0))
        listen_port = probe.getsockname()[1]
        probe.close()

        sender_stop = threading.Event()

        def sender():
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                while not sender_stop.is_set():
                    try:
                        sock.sendto(
                            b"SIM,100,0.00,20.00,1.00,-2.00,3.00\r\n",
                            ("127.0.0.1", listen_port),
                        )
                    except OSError:
                        return
                    time.sleep(0.05)

        thread = threading.Thread(target=sender, daemon=True)
        thread.start()
        opened: list[str] = []

        def fake_dashboard(records, html_path, title, imu_samples=None):
            html_path.write_text("<html></html>", encoding="utf-8")

        class _FailingRecorder:
            """IMU recorder that cannot open its port (device unplugged)."""

            def __init__(self, *args, **kwargs):
                pass

            def start(self):
                raise RuntimeError("port busy")

            def stop(self):
                return None

        try:
            with tempfile.TemporaryDirectory() as directory:
                args = parse_args(
                    [
                        "--udp",
                        str(listen_port),
                        "--max-duration",
                        "30",
                        "--imu-port",
                        "COM3",
                        "--output-dir",
                        directory,
                    ]
                )
                with mock.patch(
                    "teensy_udp_logger_joystick_plotly.play_tone"
                ), mock.patch(
                    "teensy_udp_logger_joystick_plotly.WitMotionAngleRecorder",
                    _FailingRecorder,
                ), mock.patch(
                    "teensy_udp_logger_joystick_plotly.create_plotly_dashboard",
                    side_effect=fake_dashboard,
                ), mock.patch(
                    "teensy_udp_logger_joystick_plotly.webbrowser.open",
                    side_effect=lambda uri: opened.append(uri) or True,
                ):
                    # The button "presses" after 0.4 s so the UDP sender gets
                    # a head start and the log contains parseable records.
                    reason = run_capture(args, _FakeJoystick(after=0.4))
                log_files = list(Path(directory).glob("*.log"))
                html_files = list(Path(directory).glob("*.html"))
        finally:
            sender_stop.set()
            thread.join(timeout=2)

        self.assertEqual(reason, "button")
        self.assertEqual(len(log_files), 1)
        self.assertEqual(len(html_files), 1)
        self.assertEqual(len(opened), 1)


if __name__ == "__main__":
    unittest.main()