import unittest

from line_following import LineFollower
from mission import Mission
from voice_control import VoiceActions


class Clock:
    now = 0
    def ticks_ms(self): return self.now
    def ticks_add(self, value, delta): return value + delta
    def ticks_diff(self, a, b): return a - b


class Drive:
    def __init__(self): self.speed = self.effort = (0, 0)
    def set_speed(self, left, right): self.speed = (left, right)
    def set_effort(self, left, right): self.effort = (left, right)


class Sensors:
    left = right = 0.5
    def get_left(self): return self.left
    def get_right(self): return self.right


class Imu:
    def get_yaw(self): return 0


class Servo:
    def __init__(self): self.angles = []
    def set_angle(self, angle): self.angles.append(angle)


class MissionTests(unittest.TestCase):
    def setUp(self):
        self.clock, self.drive, self.sensors, self.servo = Clock(), Drive(), Sensors(), Servo()
        self.line = LineFollower(self.drive, self.sensors, Imu(), self.clock)
        self.voice = VoiceActions(self.drive, self.servo, self.clock)
        self.messages = []
        self.mission = Mission(self.drive, self.line, self.voice, self.clock, self.messages.append)

    def test_requires_heartbeat_and_rearms_after_loss(self):
        self.mission.handle('FOLLOW_LINE')
        self.assertEqual(self.mission.state, 'STOPPED')
        self.mission.handle('KWS_TEST_PING')
        self.mission.handle('FOLLOW_LINE')
        for _ in range(26): self.mission.update()
        self.assertEqual(self.drive.speed, (10.0, 10.0))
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
        self.assertEqual(self.servo.angles, [150])
        self.clock.now = 3001
        self.mission.update()
        self.assertEqual(self.servo.angles, [150])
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

    def test_forward_line_steering_uses_front_sensor_sign(self):
        self.mission.handle('KWS_TEST_PING')
        self.mission.handle('FOLLOW_LINE')
        for _ in range(25): self.mission.update()
        self.sensors.right = 0.6
        self.mission.update()
        left, right = self.drive.speed
        self.assertGreater(left, 0)
        self.assertGreater(right, 0)
        self.assertLess(left, right)

    def test_go_is_forward_and_back_is_not_a_supported_keyword(self):
        self.mission.handle('KWS_TEST_PING')
        self.mission.handle('ARM')
        self.mission.handle('KWS_TEST_CMD,1,back')
        self.assertEqual(self.drive.effort, (0, 0))
        self.mission.handle('KWS_TEST_CMD,2,go')
        self.assertEqual(self.drive.effort, (0.18, 0.18))


if __name__ == '__main__':
    unittest.main()
