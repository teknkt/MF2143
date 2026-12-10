"""Host-side fault handling checks; these do not replace XRP hardware tests."""

import importlib.util
import io
import math
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import patch

PATH = Path(__file__).resolve().parents[1] / "xrp_navigation_sensor_check.py"
SPEC = importlib.util.spec_from_file_location("sensor_check", PATH)
sensor = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(sensor)


class SensorChecks(unittest.TestCase):
    def test_timeout_and_bad_values_are_not_clear_space(self):
        for value in (None, 65535, -1, 0, 1, 401, math.nan, math.inf, True):
            self.assertFalse(sensor.valid_distance(value), repr(value))
        self.assertTrue(sensor.valid_distance(2))
        self.assertTrue(sensor.valid_distance(400))

    def test_invalid_reading_discards_old_filtered_range(self):
        ranges = sensor.RangeFilter()
        self.assertEqual(ranges.add(20), (None, "WARMUP"))
        ranges.add(21)
        self.assertEqual(ranges.add(19), (20.0, "VALID"))
        self.assertEqual(ranges.add(65535), (None, "UNKNOWN"))
        self.assertEqual(ranges.add(30), (None, "WARMUP"))

    def test_median_rejects_single_range_spike(self):
        ranges = sensor.RangeFilter()
        for value in (20, 21, 390, 19, 20):
            result = ranges.add(value)
        self.assertEqual(result, (20.0, "VALID"))

    def test_heading_error_takes_short_direction_across_wrap(self):
        self.assertEqual(sensor.wrap_degrees(1 - 359), 2)
        self.assertEqual(sensor.wrap_degrees(359 - 1), -2)

    def test_main_only_stops_drivetrain(self):
        class Drive:
            stops = 0

            def stop(self):
                self.stops += 1

            def get_left_encoder_position(self):
                return 0

            def get_right_encoder_position(self):
                return 0

        drive = Drive()  # Deliberately has no motion methods.
        imu = types.SimpleNamespace(calibrate=lambda duration: None,
                                    reset_yaw=lambda: None, get_yaw=lambda: 0,
                                    is_connected=lambda: True)
        board = types.SimpleNamespace(wait_for_button=lambda: None,
                                      is_button_pressed=lambda: False)
        devices = {
            "differential_drive": ("DifferentialDrive", "get_default_differential_drive", drive),
            "imu": ("IMU", "get_default_imu", imu),
            "rangefinder": ("Rangefinder", "get_default_rangefinder",
                            types.SimpleNamespace(distance=lambda: 25)),
            "board": ("Board", "get_default_board", board),
        }
        modules = {"XRPLib": types.ModuleType("XRPLib")}
        for name, (cls, factory, device) in devices.items():
            module = types.ModuleType("XRPLib." + name)
            setattr(module, cls, types.SimpleNamespace(**{factory: lambda d=device: d}))
            modules[module.__name__] = module
        commands = iter(("PING", "MARK", "DRIVE", "STOP"))
        timer = types.SimpleNamespace(ticks_ms=lambda: 1000,
                                      ticks_add=lambda a, b: a + b,
                                      ticks_diff=lambda a, b: a - b,
                                      sleep=lambda seconds: None,
                                      sleep_ms=lambda ms: None)
        output = io.StringIO()
        with patch.dict(sys.modules, modules), patch.object(sensor, "time", timer), \
             patch.object(sensor, "Commands", return_value=types.SimpleNamespace(read=lambda: next(commands))), \
             patch("sys.stdout", output):
            sensor.main()
        self.assertIn("PONG", output.getvalue())
        self.assertIn("MARK heading_deg", output.getvalue())
        self.assertIn("unsupported command", output.getvalue())
        self.assertIn("STOPPED", output.getvalue())
        self.assertGreaterEqual(drive.stops, 6)


if __name__ == "__main__":
    unittest.main()
