import unittest
from pathlib import Path
from line_follow_9_december import LineFollower, angle_error
from start_xrp import build_program
from test_mission import Clock, Drive, Sensors, Imu


class LineNineTests(unittest.TestCase):
    def setUp(self):
        self.clock, self.drive, self.sensors, self.imu = Clock(), Drive(), Sensors(), Imu()
        self.log = []
        self.line = LineFollower(self.drive, self.sensors, self.imu, self.clock, self.log.append)

    def ready(self):
        self.line.start(0)
        self.assertIsNone(self.line.update(2000))
        self.assertEqual(self.line.phase, 'follow')

    def test_stationary_calibration_rejects_fast_imu_drift(self):
        self.line.start(0)
        self.imu.yaw = 20
        self.assertEqual(self.line.update(2000), 'line9 IMU unstable while stationary')
        self.assertEqual(self.drive.effort, (0, 0))

    def test_white_white_drives_forward_and_gray_stops(self):
        self.ready()
        self.line.update(2001)
        self.assertEqual(self.drive.effort, (-0.20, -0.20))
        self.sensors.right = 0.75  # Intermediate after normalization.
        self.line.update(2020)
        self.assertEqual(self.drive.effort, (0, 0))
        self.assertEqual(self.line.update(3020), 'line9 uncertain sensor readings')

    def test_left_black_reverses_until_white_then_turns_one_degree(self):
        self.ready()
        self.sensors.right = 0.95  # Software-left (swapped).
        self.line.update(2020)
        self.assertEqual(self.line.phase, 'reverse')
        self.line.update(2040)
        self.assertEqual(self.drive.effort, (0.12, 0.12))
        self.drive.left_position = self.drive.right_position = 0.11
        self.line.update(2060)
        self.assertEqual(self.line.phase, 'reverse')
        self.assertEqual(self.drive.effort, (0.12, 0.12))
        self.sensors.right = 0.5
        self.line.update(2080)
        self.line.update(2100)
        self.line.update(2120)
        self.assertEqual(self.line.phase, 'rotate')
        self.line.update(2140)
        self.assertEqual(self.drive.effort, (-0.16, 0.16))
        self.imu.yaw = 1.1
        self.line.update(2160)
        self.assertEqual(self.line.phase, 'follow')
        self.assertEqual(self.drive.effort, (0, 0))
        self.line.update(2180)
        self.assertEqual(self.drive.effort, (-0.20, -0.20))
        self.assertTrue(any('line_position_unverified' in item for item in self.log))

    def test_right_black_turns_opposite_direction(self):
        self.ready()
        self.sensors.left = 0.95
        self.line.update(2020)
        self.drive.left_position = self.drive.right_position = 0.11
        self.sensors.left = 0.5
        self.line.update(2040)
        self.line.update(2060)
        self.line.update(2080)
        self.line.update(2100)
        self.assertEqual(self.drive.effort, (0.16, -0.16))

    def test_reverse_one_stalled_wheel_stops(self):
        self.ready()
        self.sensors.right = 0.95
        self.line.begin_recovery(2100, 'left')
        self.drive.left_position = 0.11
        self.assertEqual(self.line.update(3300), 'line9 reverse wheel or encoder stalled')
        self.assertEqual(self.drive.effort, (0, 0))

    def test_rotation_stuck_imu_stops(self):
        self.ready()
        self.sensors.right = 0.95
        self.line.begin_recovery(2100, 'left')
        self.drive.left_position = self.drive.right_position = 0.11
        self.sensors.right = 0.5
        self.line.update(2120)
        self.line.update(2140)
        self.line.update(2160)
        self.assertEqual(self.line.update(3360), 'line9 rotation or IMU not moving')
        self.assertEqual(self.drive.effort, (0, 0))

    def test_both_black_stops(self):
        self.ready()
        self.sensors.left = self.sensors.right = 0.95
        self.assertEqual(self.line.update(2020), 'line9 both sensors black')
        self.assertEqual(self.drive.effort, (0, 0))

    def test_heading_wrap_and_loader(self):
        self.assertAlmostEqual(angle_error(179, -179), -2)
        program = build_program(Path(__file__).resolve().parent, '9dec')
        compile(program, '<xrp-program>', 'exec')
        self.assertIn('LINE9_REFERENCE', program)

    def test_loader_defaults_to_9dec_and_preserves_standard_option(self):
        folder = Path(__file__).resolve().parent
        self.assertIn('LINE9_REFERENCE', build_program(folder))
        self.assertNotIn('LINE9_REFERENCE', build_program(folder, 'standard'))


if __name__ == '__main__':
    unittest.main()
