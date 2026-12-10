# Adapted from origin/line-following commit 27ba681, grade_c/line_following.py.
# Original remains unchanged. Initial UART integration uses conservative limits.
"""Cooperative adaptation of the promising sensor-first line follower.

Negative wheel commands and flipped steering match the latest robot test. Sensor mapping
and this proportional/IMU adaptation still require physical verification.
"""

import math

BASE_SPEED = 3.0  # Initial supervised UART integration trial, cm/s.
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
MAX_RECOVERIES = 0  # Automatic recovery turns disabled for initial integration.
LINE_GAP_MS = 600
STALL_WINDOW_MS = 1500
MIN_ENCODER_PROGRESS_CM = 0.1
CONTROLLER_MODE = 'pi'  # Preserve the measured baseline; 'pd' is opt-in.
PD_KP = 2.5
PD_KD = 0.20
SENSOR_FILTER_TAU = 0.06
DERIVATIVE_FILTER_TAU = 0.10
DERIVATIVE_LIMIT = 0.5
PD_DEADBAND = 0.02
SIGNAL_FLOOR_MARGIN = 0.05
ABSOLUTE_SIGNAL_FLOOR = 0.42
FINISH_MARKER = 'stop'  # 'crossbar' only on a track with a known black end bar.
BLACK_THRESHOLD = 0.70  # Inherited threshold; verify against this track's readings.
CROSSBAR_CONFIRM_MS = 150


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


class LineFollower:
    def __init__(self, drive, reflectance, imu, clock, report=None):
        self.drive, self.sensors, self.imu, self.clock = drive, reflectance, imu, clock
        self.report = report
        self.phase = 'idle'
        self.check_stall = True
        self.black_threshold=BLACK_THRESHOLD
        self.track_return_origin=False
        self.return_black_threshold=.85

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
        self.last_line_seen = now
        self.filtered_error = 0.0
        self.previous_filtered_error = 0.0
        self.filtered_derivative = 0.0
        self.low_signal_since = None
        self.last_signal_log = now
        self.marker_since = None
        if self.track_return_origin:
            self.line_return_tail=[self.return_pose()]
            self.line_return_tail_complete=True
            self.line_anchor_source='placed_on_line_at_start'
            self.line_anchor_hits=0

    def return_pose(self):
        pose=(self.drive.get_left_encoder_position(),self.drive.get_right_encoder_position(),self.imu.get_yaw())
        if not all(math.isfinite(v) for v in pose):raise ValueError('Invalid saved line-origin feedback')
        return pose

    def track_line_origin(self,left,right,confirm=True):
        pose=self.return_pose()
        black=max(self.black_threshold,self.return_black_threshold)
        on_tape=confirm and max(left,right)>=black and abs(left-right)>=.15
        self.line_anchor_hits=getattr(self,'line_anchor_hits',0)+1 if on_tape else 0
        if self.line_anchor_hits>=3:
            self.line_return_tail=[pose]
            self.line_return_tail_complete=True
            self.line_anchor_source='reflectance_confirmed_tape'
            return
        if not getattr(self,'line_return_tail',None):
            self.line_return_tail=[pose]
            self.line_return_tail_complete=False
            self.line_anchor_source='unconfirmed'
            return
        pl,pr,pyaw=self.line_return_tail[-1]
        if (abs(pose[0]-pl)+abs(pose[1]-pr))/2>=.75 or abs((pose[2]-pyaw+180)%360-180)>=2:
            if len(self.line_return_tail)>=96:self.line_return_tail_complete=False
            else:self.line_return_tail.append(pose)

    def return_context(self):
        if not self.track_return_origin or not getattr(self,'line_return_tail',None):return None
        path=list(self.line_return_tail)
        path.append(self.return_pose())
        return path,path[0][2],self.line_return_tail_complete,self.line_anchor_source

    def readings(self):
        # Preserve the left/right swap used by the original promising version.
        return self.sensors.get_right(), self.sensors.get_left()

    def resume(self,now):
        """Resume the saved line calibration after a stationary bucket check."""
        if not hasattr(self,'baseline'):
            self.start(now)
            return
        self.stop()
        self.phase='follow'
        self.started=self.last_log=self.last_line_seen=self.last_integral_time=now
        self.last_signal_log=now
        self.initial_yaw=self.imu.get_yaw()
        self.integral=self.filtered_error=self.previous_filtered_error=self.filtered_derivative=0.0
        self.saturated_since=self.low_signal_since=self.marker_since=None
        self.recoveries=0
        self.encoder_left=self.drive.get_left_encoder_position()
        self.encoder_right=self.drive.get_right_encoder_position()
        self.stall_left,self.stall_right=self.encoder_left,self.encoder_right
        self.stall_started=now
        if self.track_return_origin:self.line_anchor_hits=0
        if self.report:self.report('LINE_RESUME,saved calibration retained; normal line/stall guards active')

    def update(self, now):
        if self.phase == 'idle':
            return None
        left, right = self.readings()
        if not (math.isfinite(left) and math.isfinite(right) and
                0 <= left <= 1 and 0 <= right <= 1):
            self.stop()
            return 'invalid reflectance reading'
        if self.track_return_origin:self.track_line_origin(left,right,confirm=self.phase=='follow')
        if self.phase == 'calibrate':
            self.count += 1
            self.left_sum += left
            self.right_sum += right
            if self.count >= 25:
                if (FINISH_MARKER == 'crossbar' and
                        min(self.left_sum, self.right_sum) / self.count >= BLACK_THRESHOLD):
                    self.stop()
                    return 'both sensors black at start; place before finish bar'
                self.startup_difference=(self.left_sum-self.right_sum)/self.count
                # We start ON the tape, not on a uniform calibration surface.
                # A large starting difference is position error, not electrical
                # bias. Learning it as bias caused permanent turning off-line.
                self.baseline=0.0
                # The higher starting sensor may be over tape. Using it as
                # a floor incorrectly rejects normal readings when centred.
                # This is only a low-reflectance heuristic, NOT proof of tape
                # presence: both-white also occurs off the line.
                self.minimum_signal = max(ABSOLUTE_SIGNAL_FLOOR,
                    min(self.left_sum, self.right_sum) / self.count - SIGNAL_FLOOR_MARGIN)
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
                    self.report('LINE_CAL,baseline={:.3f},start_yaw={:.1f},steering_sign={},white_warning_level={:.3f},controller={},cal_L={:.3f},cal_R={:.3f},startup_difference={:.3f},target=equal_sensor_readings'.format(
                        self.baseline, self.initial_yaw, STEERING_SIGN, self.minimum_signal, CONTROLLER_MODE,
                        self.left_sum / self.count, self.right_sum / self.count,self.startup_difference))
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
        if left >= BLACK_THRESHOLD and right >= BLACK_THRESHOLD:
            # Stop immediately, then confirm while stationary. Never drive
            # through a suspected bar just to debounce it.
            self.drive.set_speed(0, 0)
            self.drive.set_effort(0, 0)
            if self.marker_since is None:
                self.marker_since = now
                if self.report:
                    self.report('LINE_BLACK,L={:.3f},R={:.3f},threshold={:.3f},mode={}'.format(
                        left, right, BLACK_THRESHOLD, FINISH_MARKER))
            if FINISH_MARKER != 'crossbar':
                self.stop()
                return 'both sensors black'
            if self.clock.ticks_diff(now, self.marker_since) >= CROSSBAR_CONFIRM_MS:
                self.stop()
                return 'finish crossbar confirmed'
            return None
        if self.marker_since is not None:
            # A transient or a bar too narrow to remain under the stopped
            # sensors is ambiguous, not permission to resume blindly.
            self.stop()
            return 'unconfirmed black marker'
        if max(left, right) >= self.minimum_signal:
            self.last_line_seen = now
            if self.low_signal_since is not None and self.report:
                self.report('LINE_SIGNAL_RECOVERED,L={:.3f},R={:.3f},floor={:.3f}'.format(left, right, self.minimum_signal))
            self.low_signal_since = None
        else:
            first_low = self.low_signal_since is None
            if first_low:
                self.low_signal_since = now
            low_ms = self.clock.ticks_diff(now, self.low_signal_since)
            if self.report and (first_low or self.clock.ticks_diff(now, self.last_signal_log) >= 500):
                self.report('LINE_WHITE_REGION,L={:.3f},R={:.3f},warning_level={:.3f},white_ms={},action=normal_sensor_steering'.format(
                    left, right, self.minimum_signal, low_ms))
                self.last_signal_log = now
            # XRPLib defines 0 as white and 1 as black. A valid white reading
            # cannot alone establish a sensor fault or loss of the tape:
            # straddling a narrow line also leaves both sensors over white.
            # Do not stop or return here; continue the normal differential
            # controller. Invalid readings, saturation, stalls and STOP remain.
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
        if self.check_stall and STALL_WINDOW_MS and self.clock.ticks_diff(now, self.stall_started) >= STALL_WINDOW_MS:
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
        p_term, d_term = KP * effective_error, 0.0
        base_speed = BASE_SPEED
        if CONTROLLER_MODE == 'pd':
            # Time-based filtering makes behavior independent of minor UART
            # loop jitter. Derivative is filtered and bounded independently.
            control_dt = max(dt, 0.005)
            alpha = control_dt / (SENSOR_FILTER_TAU + control_dt)
            self.filtered_error += alpha * (error - self.filtered_error)
            slope = (self.filtered_error - self.previous_filtered_error) / control_dt
            beta = control_dt / (DERIVATIVE_FILTER_TAU + control_dt)
            self.filtered_derivative += beta * (slope - self.filtered_derivative)
            self.previous_filtered_error = self.filtered_error
            signed_error = STEERING_SIGN * self.filtered_error
            p_term = 0.0 if abs(self.filtered_error) <= PD_DEADBAND else PD_KP * signed_error
            d_term = clamp(STEERING_SIGN * PD_KD * self.filtered_derivative,
                           -DERIVATIVE_LIMIT, DERIVATIVE_LIMIT)
            self.integral = 0.0
            # Modest reduction when far off centre, never above requested speed.
            base_speed *= 1.0 - 0.25 * min(abs(self.filtered_error) / 0.30, 1.0)
        else:
            proposed = p_term + candidate + heading
            # Do not integrate further into saturation; allow unwinding.
            if not ((proposed > MAX_CORRECTION and effective_error > 0) or
                    (proposed < -MAX_CORRECTION and effective_error < 0)):
                self.integral = candidate
        correction = clamp(p_term + self.integral + d_term + heading, -MAX_CORRECTION, MAX_CORRECTION)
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
        left_target = -(base_speed + correction)
        right_target = -(base_speed - correction + RIGHT_SPEED_TRIM)
        self.drive.set_speed(left_target, right_target)
        if self.report and self.clock.ticks_diff(now, self.last_log) >= 500:
            elapsed = self.clock.ticks_diff(now, self.last_log) / 1000.0
            measured_left = (left_position - self.encoder_left) / elapsed
            measured_right = (right_position - self.encoder_right) / elapsed
            self.report('LINE,sensor_L={:.3f},sensor_R={:.3f},baseline={:.3f},error={:.3f},yaw_delta={:.1f},P={:.3f},I={:.3f},yaw_corr={:.3f},left_target={:.2f},right_target={:.2f},left_measured={:.2f},right_measured={:.2f},controller={},filtered_error={:.3f},D={:.3f},base_speed={:.2f}'.format(
                left, right, self.baseline, error, yaw, p_term,
                self.integral, heading, left_target, right_target, measured_left, measured_right,
                CONTROLLER_MODE, self.filtered_error, d_term, base_speed))
            self.last_log = now
            self.encoder_left, self.encoder_right = left_position, right_position
        return None
