"""Short XRP single-edge proportional test; supervised on a straight track.

Adapted from https://introtoroboticsv2.readthedocs.io/en/latest/course/line_following/proportional_control.html
Right here means the previously logged software-right sensor (raw get_left).
Set its sensing spot on one tape edge, halfway between white and black.
Steering direction depends on which edge and the rear-mounted sensor geometry.
"""
from XRPLib.defaults import drivetrain, reflectance
import time

WHITE = 0.35       # provisional raw values from previous observations
BLACK = 0.95
TARGET = (WHITE + BLACK) / 2
BASE_SPEED = 6.0   # cm/s
KP = 3.0           # cm/s per raw sensor unit
MAX_TURN = 1.5     # maximum differential adjustment in cm/s per wheel
STEERING_SIGN = 1  # reverse to -1 only if the physical test shows wrong direction
POLL_MS = 20
TEST_MS = 10000
LOST_MS = 300
WHITE_MARGIN = 0.08


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


print('Place the previously logged R sensor on one edge of the tape.')
print('Starting in 3 seconds. Keep the area clear and be ready to stop.')
time.sleep(3)
start = time.ticks_ms()
last_log = start
lost_since = None
try:
    while time.ticks_diff(time.ticks_ms(), start) < TEST_MS:
        now = time.ticks_ms()
        # Earlier code swapped the labels: logged R corresponds to get_left().
        edge = reflectance.get_left()
        other = reflectance.get_right()
        if edge < WHITE + WHITE_MARGIN and other < WHITE + WHITE_MARGIN:
            drivetrain.set_speed(0, 0)
            if lost_since is None:
                lost_since = now
            if time.ticks_diff(now, lost_since) >= LOST_MS:
                print('Line lost: raw edge:{:.2f} other:{:.2f}'.format(edge, other))
                break
        else:
            lost_since = None
            error = edge - TARGET
            correction = clamp(STEERING_SIGN * KP * error, -MAX_TURN, MAX_TURN)
            left = BASE_SPEED - correction
            right = BASE_SPEED + correction
            drivetrain.set_speed(left, right)
            if time.ticks_diff(now, last_log) >= 500:
                print('raw edge:{:.2f} other:{:.2f} target:{:.2f} error:{:.2f} speed L:{:.1f} R:{:.1f}'.format(
                    edge, other, TARGET, error, left, right))
                last_log = now
        time.sleep_ms(POLL_MS)
finally:
    drivetrain.set_speed(0, 0)
    print('Motors stopped')
