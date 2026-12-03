"""Experimental straight-line follower for a narrow line between rear sensors.

Assumes logical sensor labels match physical left/right when viewed in the
robot's direction of travel. Verify the correction sign at low speed.
Both sensors white is ambiguous: centered and lost look alike.
"""
from XRPLib.defaults import drivetrain, reflectance
import time

SWAP_LINE_SENSORS = True  # Matches previous logs, not yet physically verified.
BLACK_THRESHOLD = 0.70   # Raw reading; high means dark in recorded data.
BASE_SPEED = 8.0         # cm/s; XRP built-in wheel speed control.
TURN_DELTA = 1.5         # cm/s difference added/subtracted from the base.
REAR_SIGN = 1            # Experimental reversal after the previous run.
POLL_MS = 20
LOST_CONFIRM_MS = 300

print('Center the tape between the rear sensors, aligned with the line.')
print('Starting in 3 seconds; be ready to stop with Ctrl+C.')
time.sleep(3)
last_log = time.ticks_ms()
seen_black = False
white_since = None
try:
    while True:
        now = time.ticks_ms()
        left, right = reflectance.get_left(), reflectance.get_right()
        if SWAP_LINE_SENSORS:
            left, right = right, left
        left_black = left >= BLACK_THRESHOLD
        right_black = right >= BLACK_THRESHOLD
        if left_black and right_black:
            drivetrain.set_speed(0, 0)
            print('Both sensors detect black; stopping L:{:.2f} R:{:.2f}'.format(left, right))
            break
        if left_black or right_black:
            seen_black = True
            white_since = None
        elif seen_black:
            # At the centered position both can be white. Stop only when both
            # are near their measured white baseline after a black detection.
            if left < 0.40 and right < 0.40:
                if white_since is None:
                    white_since = now
                if time.ticks_diff(now, white_since) >= LOST_CONFIRM_MS:
                    print('Possible line loss after correction; stopping L:{:.2f} R:{:.2f}'.format(left, right))
                    break
            else:
                white_since = None
        if left_black:
            side = 1
            action = 'LEFT SENSOR BLACK'
        elif right_black:
            side = -1
            action = 'RIGHT SENSOR BLACK'
        else:
            side = 0
            action = 'BOTH WHITE: STRAIGHT'
        correction = REAR_SIGN * TURN_DELTA * side
        left_speed = BASE_SPEED - correction
        right_speed = BASE_SPEED + correction
        drivetrain.set_speed(left_speed, right_speed)
        if time.ticks_diff(now, last_log) >= 500:
            print('{} raw L:{:.2f} R:{:.2f} target L:{:.1f} R:{:.1f}'.format(
                action, left, right, left_speed, right_speed))
            last_log = now
        time.sleep_ms(POLL_MS)
finally:
    drivetrain.set_speed(0, 0)
    print('Motors stopped')
