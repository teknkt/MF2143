"""Non-blocking version of the existing XRP keyword actuation test."""

MOTOR_EFFORT = 0.18
FORWARD_EFFORT = -0.20  # Negative effort is forward on the current robot.
MOTION_MS = 3000
COOLDOWN_MS = 5000
RELEASE_QUIET_MS = 2500
SERVO_START = 80
SERVO_DOWN = 115
SERVO_UP = 80
SERVO_WAIT_MS = 1000


class VoiceActions:
    def __init__(self, drive, servo, clock):
        self.drive, self.servo, self.clock = drive, servo, clock
        self.busy_until = None
        self.lower_at = self.raise_at = None
        self.cooldown_until = self.last_word_seen = None
        self.latched = False

    def stop(self):
        self.drive.set_effort(0, 0)
        self.busy_until = self.lower_at = self.raise_at = None

    def can_accept(self, now):
        return (not self.latched and self.busy_until is None and
                (self.cooldown_until is None or self.clock.ticks_diff(now, self.cooldown_until) >= 0))

    def start(self, word, now):
        if word not in ('left', 'right', 'go', 'down'):
            return False
        allowed = self.can_accept(now)
        self.last_word_seen = now
        if not allowed:
            return False
        self.latched = True
        self.cooldown_until = self.clock.ticks_add(now, COOLDOWN_MS)
        if word == 'down':
            self.servo.set_angle(SERVO_START)
            self.lower_at = self.clock.ticks_add(now, SERVO_WAIT_MS)
            self.raise_at = self.clock.ticks_add(now, SERVO_WAIT_MS * 2)
            self.busy_until = self.clock.ticks_add(now, SERVO_WAIT_MS * 3)
        else:
            left, right = {'go': (FORWARD_EFFORT, FORWARD_EFFORT),
                           'left': (-MOTOR_EFFORT, MOTOR_EFFORT),
                           'right': (MOTOR_EFFORT, -MOTOR_EFFORT)}[word]
            self.drive.set_effort(left, right)
            self.busy_until = self.clock.ticks_add(now, MOTION_MS)
        return True

    def update(self, now):
        if self.latched and self.last_word_seen is not None and self.clock.ticks_diff(now, self.last_word_seen) >= RELEASE_QUIET_MS:
            self.latched = False
        if self.lower_at is not None and self.clock.ticks_diff(now, self.lower_at) >= 0:
            self.servo.set_angle(SERVO_DOWN)
            self.lower_at = None
        if self.raise_at is not None and self.clock.ticks_diff(now, self.raise_at) >= 0:
            self.servo.set_angle(SERVO_UP)
            self.raise_at = None
        if self.busy_until is not None and self.clock.ticks_diff(now, self.busy_until) >= 0:
            self.stop()
            return True
        return False
