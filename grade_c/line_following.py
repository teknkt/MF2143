"""Forward-driving adaptation of the sensor-first IMU line-follower."""

BASE_SPEED = 10.0
# Provisional: moving the sensor to the opposite end reverses the response to
# a line offset. Verify on hardware; reverse this sign if corrections diverge.
LINE_STEERING_SIGN = -1

def clamp(value, lower, upper):
    return max(lower, min(upper, value))


class LineFollower:
    def __init__(self, drive, reflectance, imu, clock):
        self.drive, self.sensors, self.imu, self.clock = drive, reflectance, imu, clock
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

    def readings(self):
        return self.sensors.get_right(), self.sensors.get_left()

    def update(self, now):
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
                self.phase = 'follow'
            return None
        if self.phase == 'idle':
            return None
        if self.clock.ticks_diff(now, self.started) >= 90000:
            self.stop()
            return 'line follower timed out'
        if left >= 0.70 and right >= 0.70:
            self.stop()
            return 'both sensors black'
        error = (left - right) - self.baseline
        if self.phase == 'recover':
            yaw_change = (self.imu.get_yaw() - self.recovery_yaw + 180) % 360 - 180
            if abs(error) <= 0.08 and max(left, right) >= self.minimum_signal:
                self.drive.set_effort(0, 0)
                self.saturated_since = None
                self.phase = 'follow'
                return None
            if self.clock.ticks_diff(now, self.recovery_start) >= 3000 or abs(yaw_change) >= 12.0:
                self.stop()
                return 'line recovery failed'
            self.drive.set_effort(self.recovery_direction * 0.18, -self.recovery_direction * 0.18)
            return None
        line = 0.0 if abs(error) <= 0.05 else clamp(LINE_STEERING_SIGN * 3.0 * error, -1.0, 1.0)
        yaw = (self.imu.get_yaw() - self.initial_yaw + 180) % 360 - 180
        heading = 0.0 if abs(yaw) <= 0.5 else clamp(0.08 * yaw, -0.5, 0.5)
        correction = clamp(line + heading, -1.0, 1.0)
        if abs(correction) >= 1.0:
            if self.saturated_since is None:
                self.saturated_since = now
            elif self.clock.ticks_diff(now, self.saturated_since) >= 3000:
                if self.recoveries >= 3:
                    self.stop()
                    return 'line recovery limit'
                self.drive.set_speed(0, 0)
                self.drive.set_effort(0, 0)
                self.recoveries += 1
                self.recovery_start = now
                self.recovery_yaw = self.imu.get_yaw()
                self.recovery_direction = 1 if correction > 0 else -1
                self.phase = 'recover'
                return None
        else:
            self.saturated_since = None
        self.drive.set_speed(BASE_SPEED + correction, BASE_SPEED - correction)
        return None
