import csv
import math
import sys
import tempfile
import types
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest import mock

from teensy_serial_logger import (
    CSV_FIELDS,
    capture_serial,
    capture_udp,
    parse_args,
    parse_status_record,
    read_capture_records,
    reboot_jumps,
    write_csv,
    write_svg_plot,
)


class TeensySerialLoggerTests(unittest.TestCase):
    def test_parse_sim_record(self):
        record = parse_status_record(
            "0.006,SIM,26503,265.03,20.00,8.09,14.73,63.75"
        )

        self.assertIsNotNone(record)
        self.assertEqual(record["record_type"], "SIM")
        self.assertEqual(record["boot_ms"], 26503.0)
        self.assertEqual(record["sim_pitch_deg"], 8.09)
        self.assertEqual(record["sim_yaw_deg"], 63.75)
        self.assertEqual(record["rig_pitch_deg"], "")

    def test_parse_legacy_sim_record_without_boot_timestamp(self):
        record = parse_status_record("0.006,SIM,265.03,20.00,8.09,14.73,63.75")

        self.assertIsNotNone(record)
        self.assertEqual(record["boot_ms"], 0.0)
        self.assertEqual(record["sim_yaw_deg"], 63.75)

    def test_parse_sim_status_without_active_telemetry(self):
        record = parse_status_record("0.006,SIM,1012,nan,nan,nan,nan,nan")

        self.assertIsNotNone(record)
        self.assertEqual(record["boot_ms"], 1012.0)
        self.assertTrue(math.isnan(record["sim_pitch_deg"]))

    def test_parse_rig_record_keeps_nan_for_unavailable_encoder_values(self):
        record = parse_status_record(
            "0.012,RIG,12045,0,91.32,7.23,105.56,14.54,nan,nan"
        )

        self.assertIsNotNone(record)
        self.assertEqual(record["boot_ms"], 12045.0)
        self.assertEqual(record["rig_status"], "0")
        self.assertEqual(record["rig_pitch_deg"], 7.23)
        self.assertTrue(math.isnan(record["rig_yaw_deg"]))

    def test_rejects_malformed_and_unrelated_serial_rows(self):
        self.assertIsNone(parse_status_record("0.174,RIG,0SIM,315.47,20.00"))
        self.assertIsNone(parse_status_record("0.174,NET,10.0.0.2,49001,V5.6"))
        self.assertIsNone(parse_status_record("nan,SIM,265,20,8,14,63"))
        # New-format rows with a broken boot timestamp or wrong field counts.
        self.assertIsNone(parse_status_record("0.174,SIM,abc,265,20,8,14,63"))
        self.assertIsNone(parse_status_record("0.174,SIM,100,265,20"))
        self.assertIsNone(parse_status_record("0.174,RIG,100,0SIM,315.47,20.00"))
        self.assertIsNone(parse_status_record("0.174,abc,SIM,265,20,8,14,63"))
        # A "# serial port lost" annotation is not a status record.
        self.assertIsNone(
            parse_status_record("3.201,# serial port lost: device disconnected")
        )

    def test_reboot_jumps_detect_backwards_boot_timestamp(self):
        with tempfile.TemporaryDirectory() as directory:
            log_path = Path(directory) / "capture.log"
            log_path.write_text(
                "0.000,SIM,5000,0.00,20.00,1.00,-2.00,3.00\n"
                "0.500,RIG,5500,0,91.00,0.90,105.00,-1.90,nan,nan\n"
                "1.000,SIM,340,0.10,20.00,1.50,-2.50,3.50\n"
                "1.500,RIG,840,0,91.10,1.00,105.10,-1.80,nan,nan\n",
                encoding="utf-8",
            )
            records = read_capture_records(log_path)

        self.assertEqual(len(records), 4)
        self.assertEqual(reboot_jumps(records), [(1.0, 5500.0, 340.0)])

    def test_reboot_jumps_empty_for_legacy_and_monotonic_logs(self):
        legacy = [
            parse_status_record("0.000,SIM,0.00,20.00,1.00,-2.00,3.00"),
            parse_status_record("0.500,RIG,0,91.00,0.90,105.00,-1.90,nan,nan"),
        ]
        self.assertEqual(reboot_jumps(legacy), [])

        monotonic = [
            parse_status_record("0.000,SIM,100,0.00,20.00,1.00,-2.00,3.00"),
            parse_status_record("0.500,SIM,600,0.10,20.00,1.10,-2.10,3.10"),
        ]
        self.assertEqual(reboot_jumps(monotonic), [])

    def test_read_capture_csv_and_svg(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            log_path = base / "capture.log"
            log_path.write_text(
                "0.000,SIM,100,0.00,20.00,1.00,-2.00,3.00\n"
                "0.001,RIG,120,0,91.00,0.90,105.00,-1.90,nan,nan\n",
                encoding="utf-8",
            )
            records = read_capture_records(log_path)
            csv_path = base / "capture.csv"
            svg_path = base / "capture.svg"

            write_csv(records, csv_path)
            write_svg_plot(records, svg_path, "COM23", 115200)

            with csv_path.open(encoding="utf-8", newline="") as csv_file:
                parsed = list(csv.DictReader(csv_file))
            self.assertEqual(len(parsed), 2)
            self.assertEqual(tuple(parsed[0]), CSV_FIELDS)
            self.assertEqual(parsed[0]["sim_pitch_deg"], "1.0")
            self.assertEqual(parsed[0]["boot_ms"], "100.0")
            svg = ET.parse(svg_path)
            namespaces = {"svg": "http://www.w3.org/2000/svg"}
            rig_paths = svg.findall(".//svg:path[@class=\'rig\']", namespaces)
            self.assertEqual(len(rig_paths), 2)
            self.assertNotIn("x1=\"5320.0\"", svg_path.read_text())
            self.assertIn("RIG: no finite samples", svg_path.read_text())

    def test_capture_serial_reconnects_after_port_loss(self):
        class FakeSerialError(OSError):
            pass

        class FakePort:
            def __init__(self):
                self.reads = 0
                self.open_count = 0

            def readline(self):
                self.reads += 1
                if self.reads == 1:
                    return b"SIM,100,0.00,20.00,1.00,-2.00,3.00\r\n"
                if self.reads == 2:
                    raise FakeSerialError("device disconnected")
                if self.reads == 3:
                    return b"SIM,200,0.50,20.00,2.00,-3.00,4.00\r\n"
                return b""

            def close(self):
                pass

        port = FakePort()
        fake_serial = types.ModuleType("serial")
        fake_serial.SerialException = FakeSerialError

        def fake_serial_factory(*args, **kwargs):
            port.open_count += 1
            return port

        fake_serial.Serial = fake_serial_factory

        with tempfile.TemporaryDirectory() as directory:
            log_path = Path(directory) / "capture.log"
            with mock.patch.dict(sys.modules, {"serial": fake_serial}):
                capture_serial("FAKE", 115200, 1.0, log_path)
            content = log_path.read_text(encoding="utf-8")
            records = read_capture_records(log_path)

        self.assertEqual(port.open_count, 2)
        self.assertIn("# serial port lost", content)
        self.assertIn("# serial port reconnected", content)
        self.assertEqual(len(records), 2)
        self.assertEqual(records[1]["boot_ms"], 200.0)

    def test_capture_udp_writes_lines_and_silence_annotation(self):
        import socket
        import threading
        import time

        import teensy_serial_logger as logger_module

        # Pick a free port, then close the probe: capture_udp must be the
        # only socket bound to it (mirrors how the real logger starts).
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.bind(("127.0.0.1", 0))
        listen_port = probe.getsockname()[1]
        probe.close()

        stop = threading.Event()

        def sender():
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                while not stop.is_set():
                    try:
                        sock.sendto(
                            b"SIM,100,0.00,20.00,1.00,-2.00,3.00\r\n",
                            ("127.0.0.1", listen_port),
                        )
                    except OSError:
                        return
                    time.sleep(0.3)

        thread = threading.Thread(target=sender, daemon=True)
        thread.start()
        try:
            with tempfile.TemporaryDirectory() as directory:
                log_path = Path(directory) / "capture.log"
                # 0.3 s sender cadence with a 0.15 s threshold makes the
                # silence annotation fire deterministically between packets.
                with mock.patch.object(
                    logger_module, "UDP_SILENCE_ANNOTATION_SECONDS", 0.15
                ):
                    capture_udp(listen_port, 0.9, log_path)
                content = log_path.read_text(encoding="utf-8")
                records = read_capture_records(log_path)
        finally:
            stop.set()
            thread.join(timeout=2)

        self.assertIn(",SIM,100,0.00,20.00,1.00,-2.00,3.00", content)
        self.assertIn("# udp silence", content)
        self.assertGreaterEqual(len(records), 1)
        self.assertEqual(records[0]["boot_ms"], 100.0)

    def test_capture_udp_stops_early_on_stop_event(self):
        import socket
        import threading
        import time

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
        stop_event = threading.Event()
        timer = threading.Timer(0.3, stop_event.set)
        timer.start()
        try:
            with tempfile.TemporaryDirectory() as directory:
                log_path = Path(directory) / "capture.log"
                started = time.monotonic()
                capture_udp(listen_port, 30.0, log_path, stop_event=stop_event)
                elapsed = time.monotonic() - started
                records = read_capture_records(log_path)
        finally:
            timer.cancel()
            sender_stop.set()
            thread.join(timeout=2)

        # The 30 s cap must be cut short by the stop_event (with margin for
        # the 0.2 s socket poll cycle and thread scheduling).
        self.assertLess(elapsed, 3.0)
        self.assertGreaterEqual(len(records), 1)

    def test_cli_udp_option(self):
        self.assertIsNone(parse_args([]).udp)
        self.assertEqual(parse_args(["--udp"]).udp, 49002)
        self.assertEqual(parse_args(["--udp", "51000"]).udp, 51000)
        with self.assertRaises(SystemExit):
            parse_args(["--udp", "0"])

    def test_cli_defaults_match_teensy_capture(self):
        args = parse_args([])

        self.assertEqual(args.port, "COM23")
        self.assertEqual(args.baud, 115200)
        self.assertEqual(args.duration, 30.0)


if __name__ == "__main__":
    unittest.main()
