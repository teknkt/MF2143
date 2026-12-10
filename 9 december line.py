"""9 December front-sensor line test: reverse until white, then turn 1°.

Two white sensors may also mean a lost line. Sensor mapping and motor signs
are provisional; use only with supervision and a reachable physical stop.
"""

WHITE_LEFT, BLACK_LEFT = 0.56, 0.95
WHITE_RIGHT, BLACK_RIGHT = 0.55, 0.95
WHITE_MAX = 0.30       # Normalized 0=calibrated white, 1=calibrated black.
BLACK_MIN = 0.70
LINE9_FORWARD_EFFORT = -0.20
REVERSE_EFFORT = 0.12  # Slow continuous reverse; tune only after a supervised test.
MAX_BACKTRACK_CM = 1.0   # Stop if white isn't found within this distance.
BACKTRACK_TIMEOUT_MS = 10000
STALL_WINDOW_MS = 1200
MIN_PROGRESS_CM = 0.02
TURN_EFFORT = 0.16
TURN_MOTOR_SIGN = 1    # Provisional: verify physical turn toward each sensor.
ROTATE_TIMEOUT_MS = 4000
ROTATE_TARGET_DEG = 1.0
ROTATE_NO_CHANGE_MS = 1200
MIN_YAW_CHANGE_DEG = 0.2
CLEAR_SAMPLES = 3
UNCERTAIN_TIMEOUT_MS = 1000
START_CALIBRATION_MS = 2000
MAX_STATIONARY_DRIFT_DEG_PER_SEC = 4.0
MAX_RECOVERIES = 3


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def angle_error(target, actual):
    # XRPLib documents yaw in degrees; the reported 300 divisions are unverified.
    return (target - actual + 180) % 360 - 180


class LineFollower:
    def __init__(self, drive, reflectance, imu, clock, report=None):
        self.drive, self.sensors, self.imu, self.clock = drive, reflectance, imu, clock
        self.report = report or (lambda message: None)
        self.phase = 'idle'

    def stop(self):
        self.drive.set_effort(0, 0)
        self.drive.set_speed(0, 0)
        self.phase = 'idle'

    def start(self, now):
        self.stop()
        self.phase = 'calibrate'
        self.started = now
        self.initial_sample = self.imu.get_yaw()
        self.min_yaw_offset = self.max_yaw_offset = 0.0
        self.recoveries = 0
        self.last_log = now
        self.uncertain_since = None
        self.white_since = None
        self.straight_watch = None
        self.report('LINE9,keep_still_calibrating')

    def read_sensors(self):
        # Preserve the original experiment's swapped logical labels.
        left, right = self.sensors.get_right(), self.sensors.get_left()
        return (clamp((left - WHITE_LEFT) / (BLACK_LEFT - WHITE_LEFT), 0.0, 1.0),
                clamp((right - WHITE_RIGHT) / (BLACK_RIGHT - WHITE_RIGHT), 0.0, 1.0))

    def fail(self, message):
        self.stop()
        return message

    def begin_recovery(self, now, black_side):
        if self.recoveries >= MAX_RECOVERIES:
            return self.fail('line9 recovery limit')
        self.drive.set_effort(0, 0)
        self.recoveries += 1
        self.black_side = black_side
        self.back_left = self.drive.get_left_encoder_position()
        self.back_right = self.drive.get_right_encoder_position()
        self.back_started = self.left_progress_at = self.right_progress_at = now
        self.best_left = self.best_right = 0.0
        self.white_count = 0
        self.phase = 'reverse'
        self.report('LINE9_RECOVERY,reverse,black_side={}'.format(black_side))
        return None

    def update(self, now):
        if self.phase == 'idle':
            return None
        yaw = self.imu.get_yaw()
        if yaw != yaw or abs(yaw) > 1e9:
            return self.fail('line9 invalid IMU yaw')
        if self.phase == 'calibrate':
            delta = -angle_error(self.initial_sample, yaw)
            self.min_yaw_offset = min(self.min_yaw_offset, delta)
            self.max_yaw_offset = max(self.max_yaw_offset, delta)
            elapsed = self.clock.ticks_diff(now, self.started)
            if elapsed >= START_CALIBRATION_MS:
                span = self.max_yaw_offset - self.min_yaw_offset
                if span > MAX_STATIONARY_DRIFT_DEG_PER_SEC * elapsed / 1000.0:
                    return self.fail('line9 IMU unstable while stationary')
                self.reference_yaw = yaw
                self.phase = 'follow'
                self.report('LINE9_REFERENCE,yaw={:.2f},stationary_span={:.2f}'.format(yaw, span))
            return None

        left, right = self.read_sensors()
        left_black, right_black = left >= BLACK_MIN, right >= BLACK_MIN
        left_white, right_white = left <= WHITE_MAX, right <= WHITE_MAX
        if left_black and right_black:
            return self.fail('line9 both sensors black')

        if self.phase == 'reverse':
            dl = self.drive.get_left_encoder_position() - self.back_left
            dr = self.drive.get_right_encoder_position() - self.back_right
            if dl < -0.05 or dr < -0.05:
                return self.fail('line9 reverse encoder direction mismatch')
            if left_white and right_white:
                self.drive.set_effort(0, 0)
                self.white_count += 1
                if self.white_count >= CLEAR_SAMPLES:
                    self.phase = 'rotate'
                    self.rotate_started = self.yaw_progress_at = now
                    self.rotate_start_yaw = self.last_progress_yaw = yaw
                    self.report('LINE9_RECOVERY,rotate_toward={}'.format(self.black_side))
                return None
            self.white_count = 0
            if dl >= MAX_BACKTRACK_CM or dr >= MAX_BACKTRACK_CM:
                return self.fail('line9 reverse limit before both white')
            if self.clock.ticks_diff(now, self.back_started) >= BACKTRACK_TIMEOUT_MS:
                return self.fail('line9 reverse timeout')
            if dl - self.best_left >= MIN_PROGRESS_CM:
                self.best_left, self.left_progress_at = dl, now
            if dr - self.best_right >= MIN_PROGRESS_CM:
                self.best_right, self.right_progress_at = dr, now
            if (self.clock.ticks_diff(now, self.left_progress_at) >= STALL_WINDOW_MS or
                    self.clock.ticks_diff(now, self.right_progress_at) >= STALL_WINDOW_MS):
                return self.fail('line9 reverse wheel or encoder stalled')
            self.drive.set_effort(REVERSE_EFFORT, REVERSE_EFFORT)
            return None

        if self.phase == 'rotate':
            yaw_change = abs(angle_error(self.rotate_start_yaw, yaw))
            if yaw_change >= ROTATE_TARGET_DEG:
                self.drive.set_effort(0, 0)
                self.phase = 'follow'
                self.straight_watch = None
                self.report('LINE9_RECOVERY,turn_complete,line_position_unverified')
                return None
            if self.clock.ticks_diff(now, self.rotate_started) >= ROTATE_TIMEOUT_MS:
                return self.fail('line9 rotation timeout')
            if abs(angle_error(self.last_progress_yaw, yaw)) >= MIN_YAW_CHANGE_DEG:
                self.last_progress_yaw, self.yaw_progress_at = yaw, now
            elif self.clock.ticks_diff(now, self.yaw_progress_at) >= ROTATE_NO_CHANGE_MS:
                return self.fail('line9 rotation or IMU not moving')
            # Rotation signs depend on motor wiring; verify physically first.
            direction = TURN_MOTOR_SIGN * (1 if self.black_side == 'left' else -1)
            self.drive.set_effort(-direction * TURN_EFFORT, direction * TURN_EFFORT)
            return None

        if left_white and right_white:
            self.uncertain_since = None
            if self.white_since is None:
                self.white_since = now
            elif self.clock.ticks_diff(now, self.white_since) >= 2000:
                self.recoveries = 0
            if self.straight_watch is None:
                self.straight_watch = (now, self.drive.get_left_encoder_position(),
                                       self.drive.get_right_encoder_position())
            elif self.clock.ticks_diff(now, self.straight_watch[0]) >= STALL_WINDOW_MS:
                dl = abs(self.drive.get_left_encoder_position() - self.straight_watch[1])
                dr = abs(self.drive.get_right_encoder_position() - self.straight_watch[2])
                if dl < MIN_PROGRESS_CM or dr < MIN_PROGRESS_CM:
                    return self.fail('line9 forward wheel or encoder stalled')
                self.straight_watch = (now, self.drive.get_left_encoder_position(),
                                       self.drive.get_right_encoder_position())
            self.drive.set_effort(LINE9_FORWARD_EFFORT, LINE9_FORWARD_EFFORT)
        elif (left_black and right_white) or (right_black and left_white):
            self.straight_watch = None
            self.white_since = None
            return self.begin_recovery(now, 'left' if left_black else 'right')
        else:
            self.drive.set_effort(0, 0)
            self.straight_watch = None
            self.white_since = None
            if self.uncertain_since is None:
                self.uncertain_since = now
            elif self.clock.ticks_diff(now, self.uncertain_since) >= UNCERTAIN_TIMEOUT_MS:
                return self.fail('line9 uncertain sensor readings')
        if self.clock.ticks_diff(now, self.last_log) >= 500:
            delta = -angle_error(self.reference_yaw, yaw)
            self.report('LINE9,left={:.2f},right={:.2f},yaw_delta={:.1f},state={}'.format(left, right, delta, self.phase))
            self.last_log = now
        return None
