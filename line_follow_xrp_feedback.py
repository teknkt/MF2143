"""Two-sensor XRP line follower with stationary calibration and speed feedback."""
from XRPLib.defaults import drivetrain, reflectance
import time

SWAP_LINE_SENSORS = True
STEERING_SIGN = 1
BASE_SPEED = 6.0  # cm/s
KP = 5.0  # wheel-speed correction per unit sensor difference
MAX_SPEED = 10.0
LINE_THRESHOLD = 0.70
LOST_MS = 300
PERIOD_MS = 50
# Provisional ranges from the earlier calibration spin, after sensor swap.
WHITE_LEFT, BLACK_LEFT = 0.56, 0.95
WHITE_RIGHT, BLACK_RIGHT = 0.55, 0.95


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def read_sensors():
    left, right = reflectance.get_left(), reflectance.get_right()
    return (right, left) if SWAP_LINE_SENSORS else (left, right)


try:
    print("Place robot centred on line; motors start in 3 seconds")
    time.sleep(3)
    print("Following line using provisional saved sensor ranges.")
    last_print = time.ticks_ms()
    lost_since = None
    while True:
        now = time.ticks_ms()
        left, right = read_sensors()
        left_dark = clamp((left - WHITE_LEFT) / (BLACK_LEFT - WHITE_LEFT), 0.0, 1.0)
        right_dark = clamp((right - WHITE_RIGHT) / (BLACK_RIGHT - WHITE_RIGHT), 0.0, 1.0)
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
        left_speed = clamp(BASE_SPEED - correction, 0.0, MAX_SPEED)
        right_speed = clamp(BASE_SPEED + correction, 0.0, MAX_SPEED)
        drivetrain.set_speed(left_speed, right_speed)
        if time.ticks_diff(now, last_print) >= 500:
            print("L:{:.2f} R:{:.2f} error:{:.2f} correction:{:.2f} target cm/s L:{:.2f} R:{:.2f}".format(
                left_dark, right_dark, error, correction, left_speed, right_speed))
            last_print = now
        time.sleep_ms(PERIOD_MS)
finally:
    drivetrain.set_speed(0, 0)
    print("Motors stopped")
