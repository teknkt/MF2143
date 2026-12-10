import unittest

from integration.return_to_line import ReturnToLine


class Clock:
    def ticks_add(self, a, b): return a + b
    def ticks_diff(self, a, b): return a - b


class Drive:
    left = right = 0
    def __init__(self): self.commands = []
    def get_left_encoder_position(self): return self.left
    def get_right_encoder_position(self): return self.right
    def set_speed(self, l, r): self.commands.append((l, r))
    def set_effort(self, l, r): self.commands.append((l, r))


class Imu:
    angle = 0
    def get_yaw(self): return self.angle


class Line:
    black_threshold = .70
    values = (.5, .5)
    def readings(self): return self.values


class ReturnTests(unittest.TestCase):
    def setUp(self):
        self.drive, self.line, self.imu = Drive(), Line(), Imu()
        self.messages = []
        self.returner = ReturnToLine(self.drive, self.line, self.imu, Clock(), self.messages.append, -1)

    def begin_search(self):
        self.returner.start(0, [(0, 0, 0)], 0)
        self.assertIsNone(self.returner.update(0))
        self.assertEqual(self.returner.phase, 'find_line')

    def assert_stopped(self):
        self.assertFalse(self.returner.active)
        self.assertEqual(self.drive.commands[-1], (0, 0))

    def test_return_requires_a_recorded_origin(self):
        for path, heading in (([], 0), ([(0, 0, 0)], None)):
            with self.assertRaises(ValueError):
                self.returner.start(0, path, heading)
            self.assert_stopped()

    def test_reaching_encoder_origin_is_not_proof_of_tape(self):
        self.begin_search()
        self.assertFalse(any('LINE_FOUND' in m for m in self.messages))
        self.assertTrue(self.returner.active)

    def test_uniform_floor_never_finishes_and_search_is_bounded(self):
        self.begin_search()
        outcome = None
        for now in range(200, 20000, 200):
            self.imu.angle = self.returner.scan_offsets[self.returner.scan_index]
            outcome = self.returner.update(now)
            if outcome: break
        self.assertEqual(outcome, 'line not found in bounded tape search')
        self.assert_stopped()

    def test_saturated_black_without_white_strip_crossings_does_not_finish(self):
        self.begin_search()
        for _ in range(10):
            self.assertIsNone(self.returner.tape_crossings(.95, .95, 0))
        self.assertEqual(self.returner.tape_peaks, [None, None])

    def test_both_distinct_sensor_strip_crossings_are_needed(self):
        self.begin_search()
        self.returner.tape_crossings(.2, .2, -5)
        for _ in range(3): self.assertIsNone(self.returner.tape_crossings(.95, .2, -5))
        for _ in range(3): self.assertIsNone(self.returner.tape_crossings(.2, .2, -5))
        self.assertEqual(self.returner.tape_peaks, [-5, None])
        for _ in range(3): self.assertIsNone(self.returner.tape_crossings(.2, .95, 5))
        for _ in range(2): self.assertIsNone(self.returner.tape_crossings(.2, .2, 5))
        self.assertEqual(self.returner.tape_crossings(.2, .2, 5), 0)

    def test_invalid_sensor_and_excessive_heading_stop_return(self):
        self.begin_search()
        self.line.values = (float('nan'), .5)
        self.assertIn('invalid', self.returner.update(200))
        self.assert_stopped()
        self.setUp(); self.begin_search()
        self.imu.angle = 21
        self.assertIn('angle limit', self.returner.update(200))
        self.assert_stopped()

    def test_stalled_path_and_excess_travel_stop(self):
        self.drive.left = self.drive.right = -2
        self.returner.start(0, [(0, 0, 0), (-2, -2, 0)], 0)
        self.assertIn('stalled', self.returner.update(1500))
        self.assert_stopped()
        self.setUp(); self.begin_search()
        self.drive.left = self.drive.right = 20
        self.assertIn('travel budget', self.returner.update(200))
        self.assert_stopped()


if __name__ == '__main__':
    unittest.main()
