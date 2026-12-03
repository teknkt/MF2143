"""Two-sensor proportional line-following test, adapted from the XRP curriculum.

Source: https://introtoroboticsv2.readthedocs.io/en/latest/course/line_following/proportional_control_with_two_sensors.html
Confirm sensor mapping, colour polarity and steering sign on your robot first.
"""
from XRPLib.defaults import drivetrain, reflectance
import time

SWAP_LINE_SENSORS = True  # Confirm physically; labels here are from earlier tests.
STEERING_SIGN = 1  # Try -1 if a small displacement causes correction away from line.
BLACK_IS_HIGH = True  # Verify against the actual tape and floor.
BASE_LEFT = 0.27
BASE_RIGHT = 0.30
KP = 0.30  # Proportional motor-effort change per unit sensor difference.
LINE_THRESHOLD = 0.70
LOST_MS = 300
PERIOD_MS = 50
TEST_MS = 15000


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


print("Keep robot still during initialization; starts in 3 seconds.")
time.sleep(3)
start = time.ticks_ms()
last_print = start
lost_since = None

try:
    while time.ticks_diff(time.ticks_ms(), start) < TEST_MS:
        now = time.ticks_ms()
        left, right = reflectance.get_left(), reflectance.get_right()
        if SWAP_LINE_SENSORS:
            left, right = right, left
        # Convert readings so larger always means more black.
        left_dark = left if BLACK_IS_HIGH else 1.0 - left
        right_dark = right if BLACK_IS_HIGH else 1.0 - right

        if left_dark < LINE_THRESHOLD and right_dark < LINE_THRESHOLD:
            if lost_since is None:
                lost_since = now
            if time.ticks_diff(now, lost_since) >= LOST_MS:
                print("Line lost: stopping")
                break
        else:
            lost_since = None

        error = left_dark - right_dark
        correction = STEERING_SIGN * KP * error
        left_effort = clamp(BASE_LEFT - correction, 0.0, 0.5)
        right_effort = clamp(BASE_RIGHT + correction, 0.0, 0.5)
        drivetrain.set_effort(left_effort, right_effort)

        if time.ticks_diff(now, last_print) >= 500:
            print("L:{:.2f} R:{:.2f} error:{:.2f} correction:{:.2f} effort L:{:.2f} R:{:.2f}".format(
                left, right, error, correction, left_effort, right_effort))
            last_print = now
        time.sleep_ms(PERIOD_MS)
finally:
    drivetrain.set_effort(0, 0)
    print("Motors stopped")
