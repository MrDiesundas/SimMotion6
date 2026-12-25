import math
import struct
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from msfs2024_to_xplane_udp import (
    DEFAULT_PITCH_GAIN,
    MsfsUnavailableError,
    MAX_TELEMETRY_AGE_SECONDS,
    OUTPUT_HOLD_GRACE_SECONDS,
    RESAMPLING_DELAY_SECONDS,
    SIMCONNECT_VALUES_PER_SAMPLE,
    advance_output_deadline,
    attitude_radians_to_degrees,
    interpolate_telemetry_sample,
    interpolate_telemetry_values,
    last_output_is_within_hold_grace,
    parse_args,
    save_crash_log,
    telemetry_sample_is_fresh,
    wait_for_msfs,
)
from udp_telemetry_sender import build_xplane_packet


class MsfsTelemetryPacketTests(unittest.TestCase):
    def test_bridge_defaults_to_200_hz(self):
        with patch("sys.argv", ["msfs2024_to_xplane_udp.py"]):
            self.assertEqual(parse_args().rate, 200.0)

    def test_msfs_sample_timeout_precedes_teensy_timeout(self):
        self.assertEqual(MAX_TELEMETRY_AGE_SECONDS, 0.10)
        self.assertLess(MAX_TELEMETRY_AGE_SECONDS, 0.20)

    def test_last_interpolated_output_can_only_be_reused_for_bounded_grace(self):
        self.assertEqual(OUTPUT_HOLD_GRACE_SECONDS, 0.10)
        self.assertTrue(last_output_is_within_hold_grace(10.0, 10.0))
        self.assertTrue(last_output_is_within_hold_grace(10.0, 10.1))
        self.assertFalse(last_output_is_within_hold_grace(10.0, 10.1001))
        self.assertFalse(last_output_is_within_hold_grace(10.1, 10.0))
        self.assertFalse(last_output_is_within_hold_grace(None, 10.0))

    def test_output_deadline_keeps_cadence_after_a_late_iteration(self):
        period = 0.005

        self.assertAlmostEqual(advance_output_deadline(1.0, 1.002, period), 1.005)
        self.assertAlmostEqual(advance_output_deadline(1.0, 1.009, period), 1.010)
        self.assertAlmostEqual(advance_output_deadline(1.0, 1.023, period), 1.025)

    def test_resampling_delay_matches_teensy_interpolation_buffer(self):
        self.assertEqual(RESAMPLING_DELAY_SECONDS, 0.04)

    def test_samples_are_interpolated_at_requested_time(self):
        samples = (
            (10.0, (0.0, 0.2, 0.3, 100.0)),
            (10.1, (0.2, 0.4, 0.5, 120.0)),
        )
        sample = interpolate_telemetry_sample(samples, 10.025)

        self.assertAlmostEqual(sample[0], 10.025)
        self.assertAlmostEqual(sample[1][0], 0.05)
        self.assertAlmostEqual(sample[1][1], 0.25)
        self.assertAlmostEqual(sample[1][2], 0.35)
        self.assertAlmostEqual(sample[1][3], 105.0)

    def test_cubic_resampling_softens_changes_without_overshooting(self):
        samples = (
            (10.0, (0.0, 0.0, 0.0, 100.0)),
            (10.1, (1.0, 0.0, 0.0, 100.0)),
            (10.2, (1.5, 0.0, 0.0, 100.0)),
            (10.3, (1.6, 0.0, 0.0, 100.0)),
        )

        sample = interpolate_telemetry_sample(samples, 10.15)

        self.assertGreater(sample[1][0], 1.0)
        self.assertAlmostEqual(sample[1][0], 1.3)
        self.assertLessEqual(sample[1][0], 1.5)

    def test_cubic_heading_resampling_takes_shortest_path_across_north(self):
        samples = tuple(
            (
                timestamp,
                (0.0, 0.0, math.radians(heading), 100.0),
            )
            for timestamp, heading in (
                (10.0, 358.0),
                (10.1, 359.0),
                (10.2, 1.0),
                (10.3, 2.0),
            )
        )

        sample = interpolate_telemetry_sample(samples, 10.15)

        self.assertAlmostEqual(sample[1][2], 2.0 * math.pi)

    def test_heading_interpolation_uses_shortest_arc(self):
        values = interpolate_telemetry_values(
            (0.0, 0.0, math.radians(359.0), 100.0),
            (0.0, 0.0, math.radians(1.0), 100.0),
            0.5,
        )

        self.assertAlmostEqual(values[2], 2.0 * math.pi)

    def test_interpolation_requires_a_sample_on_each_side(self):
        samples = (
            (10.0, (0.0, 0.0, 0.0, 100.0)),
            (10.1, (0.1, 0.1, 0.1, 110.0)),
        )

        self.assertIsNone(interpolate_telemetry_sample(samples, 9.99))
        self.assertIsNone(interpolate_telemetry_sample(samples, 10.11))

    def test_stream_sample_is_fresh_with_four_finite_values(self):
        sample = (10.0, (0.1, 0.2, 0.3, 120.0))
        self.assertTrue(telemetry_sample_is_fresh(sample, 10.5, 1.0))

    def test_stream_sample_is_rejected_if_stale_or_incomplete(self):
        stale = (10.0, (0.1, 0.2, 0.3, 120.0))
        incomplete = (10.0, (0.1, 0.2, 0.3))
        self.assertFalse(telemetry_sample_is_fresh(stale, 11.1, 1.0))
        self.assertFalse(telemetry_sample_is_fresh(incomplete, 10.1, 1.0))
        self.assertFalse(telemetry_sample_is_fresh(None, 10.1, 1.0))

    def test_stream_sample_rejects_non_finite_values(self):
        sample = (
            10.0,
            (0.1, 0.2, float("nan"), 120.0),
        )
        self.assertEqual(SIMCONNECT_VALUES_PER_SAMPLE, 4)
        self.assertFalse(telemetry_sample_is_fresh(sample, 10.1, 1.0))

    def test_attitude_is_converted_from_radians_to_xplane_degrees(self):
        attitude = attitude_radians_to_degrees(
            math.radians(12.5),
            math.radians(-8.25),
            math.radians(270.0),
        )
        self.assertAlmostEqual(attitude[0], -12.5)
        self.assertEqual(DEFAULT_PITCH_GAIN, 1.0)
        self.assertAlmostEqual(attitude[1], 8.25)
        self.assertAlmostEqual(attitude[2], 270.0)

    def test_pitch_gain_can_be_adjusted(self):
        attitude = attitude_radians_to_degrees(
            math.radians(4.0),
            math.radians(6.0),
            0.0,
            pitch_gain=3.0,
        )
        self.assertAlmostEqual(attitude[0], -12.0)
        self.assertAlmostEqual(attitude[1], -6.0)

    def test_non_positive_pitch_gain_is_rejected(self):
        with self.assertRaises(ValueError):
            attitude_radians_to_degrees(0.0, 0.0, 0.0, pitch_gain=0.0)

    def test_heading_wraps_to_xplane_heading_range(self):
        attitude = attitude_radians_to_degrees(0.0, 0.0, math.radians(361.0))
        self.assertEqual(attitude[2], 1.0)

    def test_non_finite_attitude_is_rejected(self):
        with self.assertRaises(ValueError):
            attitude_radians_to_degrees(float("nan"), 0.0, 0.0)

    def test_crash_log_is_saved_and_appended_under_app_data(self):
        with tempfile.TemporaryDirectory() as app_data_directory:
            first_log = save_crash_log("First traceback", app_data_directory)
            second_log = save_crash_log("Second traceback", app_data_directory)

            expected_path = (
                Path(app_data_directory)
                / "SimMotion5"
                / "logs"
                / "msfs_bridge_crash.log"
            )
            self.assertEqual(first_log, expected_path)
            self.assertEqual(second_log, expected_path)
            contents = expected_path.read_text(encoding="utf-8")
            self.assertIn("First traceback", contents)
            self.assertIn("Second traceback", contents)

    def test_wait_for_msfs_retries_until_connection_succeeds(self):
        connected = object()
        results = iter(
            (
                MsfsUnavailableError("not running"),
                MsfsUnavailableError("still loading"),
                connected,
            )
        )
        reports = []
        sleeps = []

        def connect():
            result = next(results)
            if isinstance(result, Exception):
                raise result
            return result

        result = wait_for_msfs(
            connect=connect,
            retry_interval_seconds=5.0,
            sleep=sleeps.append,
            report=lambda message, **kwargs: reports.append(message),
        )

        self.assertIs(result, connected)
        self.assertEqual(sleeps, [5.0, 5.0])
        self.assertEqual(
            reports,
            [
                "MSFS 2024 is not available yet; waiting for MSFS...",
                "MSFS 2024 is not available yet; waiting for MSFS...",
                "Connected to MSFS 2024.",
            ],
        )

    def test_wait_for_msfs_does_not_retry_non_connection_errors(self):
        def connect():
            raise RuntimeError("SimConnect configuration error")

        with self.assertRaisesRegex(RuntimeError, "configuration error"):
            wait_for_msfs(
                connect=connect,
                sleep=lambda _: self.fail("Unexpected retry"),
                report=lambda *_args, **_kwargs: None,
            )

    def test_output_contains_teensy_required_xplane_groups(self):
        packet = build_xplane_packet(20.0, 120.0, 0.0, 0.0, 1.0, 5.0, -3.0, 90.0)
        self.assertEqual(packet[:5], b"DATA*")
        groups = {
            values[0]: values[1:]
            for offset in range(5, len(packet), 36)
            for values in [struct.unpack_from("<i8f", packet, offset)]
        }
        self.assertAlmostEqual(groups[3][0], 120.0)
        self.assertAlmostEqual(groups[17][0], 5.0)
        self.assertAlmostEqual(groups[17][1], -3.0)
        self.assertAlmostEqual(groups[17][2], 90.0)


if __name__ == "__main__":
    unittest.main()
