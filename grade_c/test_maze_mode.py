import unittest
from maze_mode import MazeMode


class MazeTests(unittest.TestCase):
    def test_scan_nearest_and_one_cm_steps(self):
        maze = MazeMode(close_wall_cm=15)
        self.assertEqual(maze.start()['action'], 'scan_360')
        for yaw, distance in ((0, 60), (90, 30), (180, 50), (270, 70), (0, 60)):
            maze.observe_scan(yaw, distance)
        self.assertEqual(maze.scan_finished()['yaw'], 90)
        self.assertEqual(maze.completed('rotate_to_rear_yaw')['standoff_cm'], 10)
        self.assertEqual(maze.completed('approach_wall')['action'], 'turn_parallel')
        self.assertTrue(maze.completed('turn_parallel')['placeholder'])
        self.assertEqual(maze.corner_result(False)['distance_cm'], 1.0)

    def test_corner_flip_then_wall_check(self):
        maze = MazeMode(close_wall_cm=15)
        maze.state = 'CHECK_CORNER'
        self.assertEqual(maze.corner_result(True, 'right')['action'], 'turn_90')
        self.assertEqual(maze.completed('turn_90')['action'], 'measure_rear_wall')
        self.assertEqual(maze.wall_result(50)['action'], 'turn_180')
        maze.completed('turn_180')
        self.assertEqual(maze.wall_result(10)['action'], 'turn_parallel')

    def test_arrow_preempts_and_no_direction_is_invented(self):
        maze = MazeMode(close_wall_cm=15)
        maze.start()
        self.assertEqual(maze.observe_scan(30, 50, {'score': 0.9})['action'], 'stop_then_approach_arrow')
        self.assertEqual(maze.completed('approach_arrow')['action'], 'read_arrow_direction')
        self.assertEqual(maze.arrow_direction('unknown')['action'], 'stop')

    def test_incomplete_scan_and_invalid_range_stop(self):
        maze = MazeMode(close_wall_cm=15)
        maze.start()
        maze.observe_scan(0, 10)
        self.assertEqual(maze.scan_finished()['action'], 'stop')
        maze.state = 'CHECK_WALL'
        self.assertEqual(maze.wall_result(None)['action'], 'stop')

    def test_exit_sweep_remains_placeholder(self):
        maze = MazeMode(close_wall_cm=15)
        maze.state = 'WAIT_ARROW_DIRECTION'
        self.assertEqual(maze.arrow_direction('left')['direction'], 'left')
        maze.completed('turn_arrow_direction')
        maze.completed('turn_180_for_ultrasonic')
        self.assertTrue(maze.exit_centered()['placeholder'])
        self.assertEqual(maze.line_detected()['action'], 'follow_line')


if __name__ == '__main__':
    unittest.main()
