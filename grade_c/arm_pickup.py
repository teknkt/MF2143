"""Cooperative manual pickup: fast down, short forward, slow up."""

DOWN_ANGLE = 115
UP_ANGLE = 80
LOWER_SETTLE_MS = 500
PICKUP_FORWARD_EFFORT = -0.30  # Provisional incremental increase.
PICKUP_FORWARD_MS = 800  # Provisional: timed movement, not distance control.
RAISE_STEP = 2
RAISE_STEP_MS = 40


class ArmPickup:
    def __init__(self, drive, servo, clock, report):
        self.drive, self.servo, self.clock, self.report = drive, servo, clock, report
        self.phase = 'idle'

    def stop(self):
        self.drive.set_effort(0, 0)
        self.phase = 'idle'

    def start(self, now):
        self.stop()
        self.servo.set_angle(DOWN_ANGLE)
        self.deadline = self.clock.ticks_add(now, LOWER_SETTLE_MS)
        self.phase = 'lower'
        self.report('PICKUP_STATE,LOWER')

    def update(self, now):
        if self.phase == 'lower' and self.clock.ticks_diff(now, self.deadline) >= 0:
            self.drive.set_effort(PICKUP_FORWARD_EFFORT, PICKUP_FORWARD_EFFORT)
            self.deadline = self.clock.ticks_add(now, PICKUP_FORWARD_MS)
            self.phase = 'forward'
            self.report('PICKUP_STATE,FORWARD')
        elif self.phase == 'forward' and self.clock.ticks_diff(now, self.deadline) >= 0:
            self.drive.set_effort(0, 0)
            self.angle = DOWN_ANGLE
            self.deadline = now
            self.phase = 'raise'
            self.report('PICKUP_STATE,RAISE')
        elif self.phase == 'raise' and self.clock.ticks_diff(now, self.deadline) >= 0:
            self.angle = max(UP_ANGLE, self.angle - RAISE_STEP)
            self.servo.set_angle(self.angle)
            self.deadline = self.clock.ticks_add(now, RAISE_STEP_MS)
            if self.angle == UP_ANGLE:
                self.stop()
                return True
        return False
