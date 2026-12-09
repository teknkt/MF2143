"""Desktop-only simulation of motor direction, stop and link-failure handling."""
import unittest
import pickup_motion as motion


class FakeDrive:
    def __init__(self):
        self.left = self.right = 0.0
        self.left_effort = self.right_effort = 0.0
        self.commands = []

    def set_speed(self, left, right):
        pass

    def set_effort(self, left, right):
        self.left_effort, self.right_effort = left, right
        self.commands.append((left, right))

    def get_left_encoder_position(self):
        return self.left

    def get_right_encoder_position(self):
        return self.right


class FakeServo:
    def __init__(self):
        self.angles = []

    def set_angle(self, angle):
        self.angles.append(angle)


class PickupMotionTests(unittest.TestCase):
    def setUp(self):
        self.t = 0
        self.drive = FakeDrive()
        self.servo = FakeServo()
        motion.time.ticks_ms = lambda: self.t
        motion.time.ticks_diff = lambda a, b: a - b
        def sleep(ms):
            self.t += ms
            self.drive.left += self.drive.left_effort * ms / 20
            self.drive.right += self.drive.right_effort * ms / 20
        motion.time.sleep_ms = sleep

    def test_reverse_approach_lift_forward_return(self):
        motion.run_pickup(self.drive, self.servo, lambda: None)
        self.assertIn((-motion.LEFT_EFFORT, -motion.RIGHT_EFFORT), self.drive.commands)
        self.assertIn((motion.LEFT_EFFORT, motion.RIGHT_EFFORT), self.drive.commands)
        self.assertLess(abs(self.drive.left), 0.3)
        self.assertLess(abs(self.drive.right), 0.3)
        self.assertEqual(self.servo.angles[0], motion.ARM_UP)
        self.assertIn(motion.ARM_DOWN, self.servo.angles)
        self.assertEqual(self.servo.angles[-1], motion.ARM_UP)
        self.assertEqual(self.drive.commands[-1], (0, 0))

    def test_heartbeat_failure_stops_and_does_not_return(self):
        def check():
            if self.drive.left < -0.5:
                raise motion.PickupFault('heartbeat lost')
        with self.assertRaises(motion.PickupFault):
            motion.run_pickup(self.drive, self.servo, check)
        self.assertEqual(self.drive.commands[-1], (0, 0))
        self.assertNotIn((motion.LEFT_EFFORT, motion.RIGHT_EFFORT), self.drive.commands)


if __name__ == '__main__':
    unittest.main()
