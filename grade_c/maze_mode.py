"""Experimental maze decision logic. No hardware is driven by this module.

An external executor must perform each returned intent, verify completion and
provide fresh observations. No autonomous robot entry point is wired up yet.
"""

SCAN_SWEEP_DEG = 360.0
STEP_CM = 1.0
ROTATION_SPEED = 'slow'
MAX_VALID_CM = 200.0


def delta_angle(new, old):
    return (new - old + 180.0) % 360.0 - 180.0


class MazeMode:
    """Event-driven planner: caller owns motors, safety and sensor freshness."""

    def __init__(self, close_wall_cm, wall_standoff_cm=10.0):
        if wall_standoff_cm <= 0 or close_wall_cm <= 0:
            raise ValueError('Measured wall distances must be positive')
        self.standoff = wall_standoff_cm
        self.close_wall = close_wall_cm
        self.state = 'IDLE'
        self.pending = None
        self.nearest = None
        self.scan_degrees = 0.0
        self.last_yaw = None

    def start(self):
        self.state = 'SCAN'
        self.nearest = None
        self.scan_degrees = 0.0
        self.last_yaw = None
        self.pending = None
        return {'action': 'scan_360', 'speed': ROTATION_SPEED}

    def observe_scan(self, yaw, rear_distance_cm, arrow=None):
        """Call throughout scan; rear sensor points in the robot's rear direction."""
        if arrow is not None:
            return self.arrow_seen(arrow)
        if self.state != 'SCAN':
            return None
        if self.last_yaw is not None:
            delta = delta_angle(yaw, self.last_yaw)
            # Wrong-way motion is not counted as completing the sweep.
            if delta < -2:
                return self.fault('scan yaw moved in unexpected direction')
            self.scan_degrees += max(0.0, delta)
        self.last_yaw = yaw
        if rear_distance_cm is not None and 0 < rear_distance_cm <= MAX_VALID_CM:
            if self.nearest is None or rear_distance_cm < self.nearest[0]:
                self.nearest = (rear_distance_cm, yaw)
        return None

    def scan_finished(self):
        if self.state != 'SCAN' or self.scan_degrees < 359 or self.nearest is None:
            return self.fault('incomplete scan or no valid wall')
        self.state = 'ALIGN_WALL'
        return {'action': 'rotate_to_rear_yaw', 'yaw': self.nearest[1], 'speed': ROTATION_SPEED}

    def completed(self, action, success=True):
        if not success:
            return self.fault('motion failed: ' + action)
        expected = {'ALIGN_WALL': 'rotate_to_rear_yaw', 'APPROACH': 'approach_wall',
                    'PARALLEL': 'turn_parallel', 'MOVE': 'move_step',
                    'CORNER_TURN': 'turn_90', 'FLIP': 'turn_180',
                    'ARROW_APPROACH': 'approach_arrow', 'ARROW_TURN': 'turn_arrow_direction',
                    'EXIT_SENSOR_TURN': 'turn_180_for_ultrasonic'}
        if expected.get(self.state) != action:
            return self.fault('unexpected motion completion')
        if self.state == 'ALIGN_WALL':
            self.state = 'APPROACH'
            return {'action': 'approach_wall', 'sensor': 'rear', 'standoff_cm': self.standoff}
        if self.state == 'APPROACH':
            self.state = 'PARALLEL'
            return {'action': 'turn_parallel', 'speed': ROTATION_SPEED}
        if self.state in ('PARALLEL', 'MOVE'):
            self.state = 'CHECK_CORNER'
            return {'action': 'inspect_corner', 'rotate_robot': True,
                    'speed': ROTATION_SPEED, 'placeholder': True}
        if self.state in ('CORNER_TURN', 'FLIP'):
            self.state = 'CHECK_WALL'
            return {'action': 'measure_rear_wall'}
        if self.state == 'ARROW_APPROACH':
            self.state = 'WAIT_ARROW_DIRECTION'
            return {'action': 'read_arrow_direction', 'placeholder': True}
        if self.state == 'ARROW_TURN':
            self.state = 'EXIT_SENSOR_TURN'
            return {'action': 'turn_180_for_ultrasonic', 'speed': ROTATION_SPEED}
        self.state = 'EXIT_ALIGNMENT'
        return {'action': 'measure_and_center_exit', 'placeholder': True}

    def corner_result(self, corner_close, turn_direction=None):
        if self.state != 'CHECK_CORNER':
            return self.fault('corner result in wrong state')
        if corner_close is None:
            return {'action': 'stop', 'reason': 'corner detection not implemented'}
        if corner_close:
            if turn_direction not in ('left', 'right'):
                return self.fault('corner turn direction unknown')
            self.state = 'CORNER_TURN'
            self.pending = None
            return {'action': 'turn_90', 'direction': turn_direction, 'speed': ROTATION_SPEED}
        self.state = 'MOVE'
        return {'action': 'move_step', 'distance_cm': STEP_CM}

    def wall_result(self, rear_distance_cm):
        if self.state != 'CHECK_WALL':
            return self.fault('wall result in wrong state')
        if rear_distance_cm is None or rear_distance_cm <= 0 or rear_distance_cm > MAX_VALID_CM:
            return self.fault('invalid rear ultrasonic reading')
        if rear_distance_cm <= self.close_wall:
            self.state = 'PARALLEL'
            return {'action': 'turn_parallel', 'speed': ROTATION_SPEED}
        if self.pending == 'flipped':
            return self.fault('wall not detected after 180-degree flip')
        self.pending = 'flipped'
        self.state = 'FLIP'
        return {'action': 'turn_180', 'speed': ROTATION_SPEED}

    def arrow_seen(self, arrow):
        # Stop any active action; approach is only an intent until implemented.
        self.state = 'ARROW_APPROACH'
        return {'action': 'stop_then_approach_arrow', 'detection': arrow, 'placeholder': True}

    def arrow_direction(self, direction):
        if self.state != 'WAIT_ARROW_DIRECTION' or direction not in ('left', 'right', 'straight'):
            return self.fault('arrow direction unavailable or invalid')
        self.state = 'ARROW_TURN'
        return {'action': 'turn_arrow_direction', 'direction': direction, 'speed': ROTATION_SPEED}

    def exit_centered(self):
        if self.state != 'EXIT_ALIGNMENT':
            return self.fault('exit alignment not completed')
        self.state = 'EXIT_SWEEP'
        return {'action': 'sweep_for_exit_line', 'placeholder': True}

    def line_detected(self):
        if self.state != 'EXIT_SWEEP':
            return self.fault('line detected outside exit sweep')
        self.state = 'FOLLOW_EXIT_LINE'
        return {'action': 'follow_line'}

    def fault(self, reason):
        self.state = 'FAULT'
        return {'action': 'stop', 'reason': reason}
