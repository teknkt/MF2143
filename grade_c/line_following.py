"""Cooperative adaptation of the promising sensor-first line follower.

Negative wheel commands and flipped steering match the latest robot test. Sensor mapping
and this proportional/IMU adaptation still require physical verification.
"""

BASE_SPEED = 12.0  # First incremental increase from 10 cm/s; verify on the robot.
RIGHT_SPEED_TRIM = 0.0  # Disabled while diagnosing the observed right turn.
KP = 3.0
KI = 0.1  # Initial integral gain; tune from supervised track tests.
INTEGRAL_LIMIT = 0.5  # Maximum absolute integral contribution in cm/s.
MAX_INTEGRATION_DT = 0.1
MAX_CORRECTION = 1.0
DEADBAND = 0.05
YAW_KP = 0.08
YAW_CONTROL_ENABLED = False  # Disabled pending stationary-drift/sign calibration.
YAW_STEERING_SIGN = -1  # Provisional after the left/right motor-output swap.
YAW_LIMIT = 0.5
YAW_DEADBAND = 0.5
STEERING_SIGN = -1  # Flipped for the user's current sensor-placement test.
TEST_MS = 0  # No fixed-duration cutoff; other fault stops remain active.
SATURATION_TIMEOUT_MS = 3000
RECOVERY_EFFORT = 0.18
RIGHT_RECOVERY_EFFORT = 0.20
RECOVERY_TIMEOUT_MS = 5000
RECOVERY_YAW_LIMIT = 12.0
RECOVERY_ERROR = 0.08
MAX_RECOVERIES = 3
STALL_WINDOW_MS = 1500
MIN_ENCODER_PROGRESS_CM = 0.1


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


class LineFollower:
    def __init__(self, drive, reflectance, imu, clock, report=None):
        self.drive, self.sensors, self.imu, self.clock = drive, reflectance, imu, clock
        self.report = report
        self.phase = 'idle'

    def stop(self):
        self.drive.set_speed(0, 0)
        self.drive.set_effort(0, 0)
        self.phase = 'idle'

    def start(self, now):
        self.stop()
        self.phase = 'calibrate'
        self.count = 0
        self.left_sum = self.right_sum = 0.0
        self.started = now
        self.saturated_since = None
        self.recoveries = 0
        self.integral = 0.0
        self.last_integral_time = now
        self.last_log = now

    def readings(self):
        # Preserve the left/right swap used by the original promising version.
        return self.sensors.get_right(), self.sensors.get_left()

    def update(self, now):
        if self.phase == 'idle':
            return None
        left, right = self.readings()
        if self.phase == 'calibrate':
            self.count += 1
            self.left_sum += left
            self.right_sum += right
            if self.count >= 25:
                self.baseline = (self.left_sum - self.right_sum) / self.count
                self.minimum_signal = max(0.42, max(self.left_sum, self.right_sum) / self.count - 0.05)
                self.initial_yaw = self.imu.get_yaw()
                self.started = now
                self.last_integral_time = now
                self.last_log = now
                self.encoder_left = self.drive.get_left_encoder_position()
                self.encoder_right = self.drive.get_right_encoder_position()
                self.stall_left = self.encoder_left
                self.stall_right = self.encoder_right
                self.stall_started = now
                self.phase = 'follow'
                if self.report:
                    self.report('LINE_CAL,baseline={:.3f},start_yaw={:.1f}'.format(self.baseline, self.initial_yaw))
            return None
        if TEST_MS and self.clock.ticks_diff(now, self.started) >= TEST_MS:
            self.stop()
            return 'line follower timed out'
        if self.phase == 'recovery_pause':
            if self.clock.ticks_diff(now, self.pause_started) >= 150:
                self.recovery_start = now
                self.recovery_yaw = self.imu.get_yaw()
                self.phase = 'recover'
            return None
        if left >= 0.70 and right >= 0.70:
            self.stop()
            return 'both sensors black'
        error = (left - right) - self.baseline
        if self.phase == 'recover':
            yaw_change = (self.imu.get_yaw() - self.recovery_yaw + 180) % 360 - 180
            if abs(error) <= RECOVERY_ERROR and max(left, right) >= self.minimum_signal:
                self.drive.set_effort(0, 0)
                self.saturated_since = None
                self.integral = 0.0
                self.last_integral_time = now
                self.last_log = now
                self.encoder_left = self.drive.get_left_encoder_position()
                self.encoder_right = self.drive.get_right_encoder_position()
                self.stall_left = self.encoder_left
                self.stall_right = self.encoder_right
                self.stall_started = now
                self.phase = 'follow'
                return None
            if self.clock.ticks_diff(now, self.recovery_start) >= RECOVERY_TIMEOUT_MS:
                self.stop()
                return 'line recovery timed out'
            if abs(yaw_change) >= RECOVERY_YAW_LIMIT:
                self.stop()
                return 'line recovery yaw limit'
            self.drive.set_effort(-self.recovery_direction * RECOVERY_EFFORT,
                                  self.recovery_direction * RIGHT_RECOVERY_EFFORT)
            return None
        effective_error = 0.0 if abs(error) <= DEADBAND else STEERING_SIGN * error
        dt = clamp(self.clock.ticks_diff(now, self.last_integral_time) / 1000.0, 0.0, MAX_INTEGRATION_DT)
        self.last_integral_time = now
        candidate = clamp(self.integral + KI * effective_error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT)
        yaw = (self.imu.get_yaw() - self.initial_yaw + 180) % 360 - 180
        left_position = self.drive.get_left_encoder_position()
        right_position = self.drive.get_right_encoder_position()
        if self.clock.ticks_diff(now, self.stall_started) >= STALL_WINDOW_MS:
            left_progress = abs(left_position - self.stall_left)
            right_progress = abs(right_position - self.stall_right)
            if left_progress < MIN_ENCODER_PROGRESS_CM or right_progress < MIN_ENCODER_PROGRESS_CM:
                if self.report:
                    self.report('LINE_STALL,left_delta={:.3f},right_delta={:.3f}'.format(left_progress, right_progress))
                self.stop()
                return 'wheel or encoder stalled'
            self.stall_left, self.stall_right = left_position, right_position
            self.stall_started = now
        heading = (clamp(YAW_STEERING_SIGN * YAW_KP * yaw, -YAW_LIMIT, YAW_LIMIT)
                   if YAW_CONTROL_ENABLED and abs(yaw) > YAW_DEADBAND else 0.0)
        proposed = KP * effective_error + candidate + heading
        # Do not integrate further into actuator saturation; allow unwinding.
        if not ((proposed > MAX_CORRECTION and effective_error > 0) or
                (proposed < -MAX_CORRECTION and effective_error < 0)):
            self.integral = candidate
        correction = clamp(KP * effective_error + self.integral + heading, -MAX_CORRECTION, MAX_CORRECTION)
        if abs(correction) >= MAX_CORRECTION:
            if self.saturated_since is None:
                self.saturated_since = now
            elif self.clock.ticks_diff(now, self.saturated_since) >= SATURATION_TIMEOUT_MS:
                if self.recoveries >= MAX_RECOVERIES:
                    self.stop()
                    return 'line recovery limit'
                self.drive.set_speed(0, 0)
                self.drive.set_effort(0, 0)
                self.recoveries += 1
                self.recovery_direction = 1 if correction > 0 else -1
                self.pause_started = now
                self.phase = 'recovery_pause'
                return None
        else:
            self.saturated_since = None
        # Current motor wiring is reversed relative to the original experiment.
        left_target = -(BASE_SPEED + correction)
        right_target = -(BASE_SPEED - correction + RIGHT_SPEED_TRIM)
        self.drive.set_speed(left_target, right_target)
        if self.report and self.clock.ticks_diff(now, self.last_log) >= 500:
            elapsed = self.clock.ticks_diff(now, self.last_log) / 1000.0
            measured_left = (left_position - self.encoder_left) / elapsed
            measured_right = (right_position - self.encoder_right) / elapsed
            self.report('LINE,sensor_L={:.3f},sensor_R={:.3f},baseline={:.3f},error={:.3f},yaw_delta={:.1f},P={:.3f},I={:.3f},yaw_corr={:.3f},left_target={:.2f},right_target={:.2f},left_measured={:.2f},right_measured={:.2f}'.format(
                left, right, self.baseline, error, yaw, KP * effective_error,
                self.integral, heading, left_target, right_target, measured_left, measured_right))
            self.last_log = now
            self.encoder_left, self.encoder_right = left_position, right_position
        return None
