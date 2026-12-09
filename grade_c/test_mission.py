import unittest
from pathlib import Path

from line_following import LineFollower
from mission import Mission
from voice_control import VoiceActions
from arm_pickup import ArmPickup


class Clock:
    now = 0
    def ticks_ms(self): return self.now
    def ticks_add(self, value, delta): return value + delta
    def ticks_diff(self, a, b): return a - b


class Drive:
    def __init__(self):
        self.speed = self.effort = (0, 0)
        self.left_position = self.right_position = 0.0
    def set_speed(self, left, right): self.speed = (left, right)
    def set_effort(self, left, right): self.effort = (left, right)
    def get_left_encoder_position(self): return self.left_position
    def get_right_encoder_position(self): return self.right_position


class Sensors:
    left = right = 0.5
    def get_left(self): return self.left
    def get_right(self): return self.right


class Imu:
    yaw = 0
    def get_yaw(self): return self.yaw


class Servo:
    def __init__(self): self.angles = []
    def set_angle(self, angle): self.angles.append(angle)


class MissionTests(unittest.TestCase):
    def setUp(self):
        self.clock, self.drive, self.sensors, self.servo = Clock(), Drive(), Sensors(), Servo()
        self.imu = Imu()
        self.line = LineFollower(self.drive, self.sensors, self.imu, self.clock)
        self.voice = VoiceActions(self.drive, self.servo, self.clock)
        self.messages = []
        self.pickup = ArmPickup(self.drive, self.servo, self.clock, self.messages.append)
        self.mission = Mission(self.drive, self.line, self.voice, self.clock, self.messages.append, self.pickup)

    def test_requires_heartbeat_and_rearms_after_loss(self):
        self.mission.handle('FOLLOW_LINE')
        self.assertEqual(self.mission.state, 'STOPPED')
        self.mission.handle('KWS_TEST_PING')
        self.mission.handle('FOLLOW_LINE')
        for _ in range(26): self.mission.update()
        self.assertEqual(self.drive.speed, (-12.0, -12.0))
        self.clock.now = 3001
        self.mission.update()
        self.assertEqual(self.mission.state, 'STOPPED')
        self.assertEqual(self.drive.speed, (0, 0))
        self.mission.handle('KWS_TEST_PING')
        self.mission.update()
        self.assertEqual(self.mission.state, 'STOPPED')

    def test_voice_interrupts_line_and_stops_after_action(self):
        self.mission.handle('KWS_TEST_PING')
        self.mission.handle('FOLLOW_LINE')
        for _ in range(26): self.mission.update()
        self.mission.handle('KWS_TEST_CMD,1,left')
        self.assertEqual(self.mission.state, 'VOICE')
        self.assertEqual(self.drive.speed, (0, 0))
        self.assertEqual(self.drive.effort, (-0.18, 0.18))
        self.clock.now = 2999
        self.mission.handle('KWS_TEST_PING')
        self.clock.now = 3000
        self.mission.update()
        self.assertEqual(self.mission.state, 'STOPPED')
        self.assertEqual(self.drive.effort, (0, 0))

    def test_down_servo_is_cancelled_on_link_loss(self):
        self.mission.handle('KWS_TEST_PING')
        self.mission.handle('ARM')
        self.mission.handle('KWS_TEST_CMD,2,down')
        self.assertEqual(self.servo.angles, [80])
        self.clock.now = 3001
        self.mission.update()
        self.assertEqual(self.servo.angles, [80])
        self.assertEqual(self.mission.state, 'STOPPED')

    def test_both_black_stops(self):
        self.mission.handle('KWS_TEST_PING')
        self.mission.handle('FOLLOW_LINE')
        for _ in range(25): self.mission.update()
        self.sensors.left = self.sensors.right = 0.8
        self.mission.update()
        self.assertEqual(self.mission.state, 'STOPPED')
        self.assertEqual(self.drive.effort, (0, 0))

    def test_stop_disarms_even_with_fresh_heartbeat(self):
        self.mission.handle('KWS_TEST_PING')
        self.mission.handle('ARM')
        self.mission.handle('STOP')
        self.mission.handle('KWS_TEST_CMD,3,go')
        self.assertEqual(self.mission.state, 'STOPPED')
        self.assertEqual(self.drive.effort, (0, 0))

    def test_proportional_line_following_corrects_both_sides(self):
        self.mission.handle('KWS_TEST_PING')
        self.mission.handle('FOLLOW_LINE')
        for _ in range(25): self.mission.update()
        self.sensors.right = 0.8
        self.mission.update()
        left, right = self.drive.speed
        self.assertAlmostEqual(left, -11.1)
        self.assertAlmostEqual(right, -12.9)
        self.sensors.right = 0.5
        self.sensors.left = 0.8
        self.mission.update()
        self.assertAlmostEqual(self.drive.speed[0], -12.9)
        self.assertAlmostEqual(self.drive.speed[1], -11.1)
        self.sensors.left = 0.5
        self.mission.update()
        self.assertEqual(self.drive.speed, (-12.0, -12.0))

    def test_go_is_forward_and_back_is_not_a_supported_keyword(self):
        self.mission.handle('KWS_TEST_PING')
        self.mission.handle('ARM')
        self.mission.handle('KWS_TEST_CMD,1,back')
        self.assertEqual(self.drive.effort, (0, 0))
        self.mission.handle('KWS_TEST_CMD,2,go')
        self.assertEqual(self.drive.effort, (-0.20, -0.20))

    def test_recovery_gets_five_seconds_before_timing_out(self):
        self.line.start(0)
        for _ in range(25): self.line.update(0)
        self.line.phase = 'recover'
        self.line.recovery_start = 0
        self.line.recovery_yaw = 0
        self.line.recovery_direction = 1
        self.line.minimum_signal = 0.8
        self.assertIsNone(self.line.update(4000))
        self.assertEqual(self.drive.effort, (-0.18, 0.20))
        self.assertEqual(self.line.update(5000), 'line recovery timed out')
        self.assertEqual(self.drive.effort, (0, 0))

    def test_pickup_moves_forward_then_raises_slowly(self):
        self.mission.handle('KWS_TEST_PING')
        self.mission.handle('PICKUP')
        self.assertEqual(self.servo.angles, [115])
        self.clock.now = 500
        self.mission.update()
        self.assertEqual(self.drive.effort, (-0.30, -0.30))
        self.clock.now = 1300
        self.mission.update()
        self.assertEqual(self.drive.effort, (0, 0))
        for i in range(18):
            self.clock.now = 1300 + i * 40
            self.mission.update()
        self.assertEqual(self.servo.angles[-1], 80)
        self.assertEqual(self.mission.state, 'STOPPED')
        self.assertFalse(self.mission.armed)

    def test_pickup_link_loss_stops_without_continuing_arm(self):
        self.mission.handle('KWS_TEST_PING')
        self.mission.handle('PICKUP')
        self.clock.now = 500
        self.mission.update()
        self.clock.now = 3001
        self.mission.update()
        self.assertEqual(self.drive.effort, (0, 0))
        self.assertEqual(self.servo.angles, [115])
        self.assertEqual(self.mission.state, 'STOPPED')

    def test_integral_builds_with_persistent_small_error(self):
        self.line.start(0)
        for _ in range(25): self.line.update(0)
        self.sensors.right = 0.6
        self.line.update(20)
        first = self.line.integral
        self.line.update(40)
        self.assertLess(self.line.integral, first)
        self.assertLess(abs(self.line.integral), 0.5)

    def test_integral_does_not_wind_up_in_saturation(self):
        self.line.start(0)
        for _ in range(25): self.line.update(0)
        self.sensors.right = 0.9
        for t in range(20, 2000, 20): self.line.update(t)
        self.assertEqual(self.line.integral, 0.0)

    def test_uncalibrated_yaw_does_not_drive_correction(self):
        self.line.start(0)
        for _ in range(25): self.line.update(0)
        self.imu.yaw = 5
        self.line.update(20)
        self.assertAlmostEqual(self.drive.speed[0], -12.0)
        self.assertAlmostEqual(self.drive.speed[1], -12.0)

    def test_sensor_diagnostics_report_raw_values_and_targets(self):
        lines = []
        self.line.report = lines.append
        self.line.start(0)
        for _ in range(25): self.line.update(0)
        self.line.update(500)
        self.assertTrue(any('sensor_L=' in line and 'yaw_delta=' in line and 'right_measured=' in line for line in lines))

    def test_stalled_right_wheel_stops(self):
        self.line.start(0)
        for _ in range(25): self.line.update(0)
        self.drive.left_position = -5
        self.assertEqual(self.line.update(1500), 'wheel or encoder stalled')
        self.assertEqual(self.drive.speed, (0, 0))

    def test_large_yaw_deviation_no_longer_stops_line(self):
        self.line.start(0)
        for _ in range(25): self.line.update(0)
        self.imu.yaw = 46
        self.assertIsNone(self.line.update(20))
        self.assertEqual(self.drive.speed, (-12.0, -12.0))


class LoaderTests(unittest.TestCase):
    def test_in_memory_program_is_valid_python_without_local_imports(self):
        from start_xrp import build_program
        program = build_program(Path(__file__).resolve().parent)
        compile(program, '<xrp-program>', 'exec')
        self.assertNotIn('from mission import Mission', program)


if __name__ == '__main__':
    unittest.main()
