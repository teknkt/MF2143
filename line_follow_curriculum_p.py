"""XRP straight-line encoder-speed experiment, initially adapted from:
https://introtoroboticsv2.readthedocs.io/en/latest/course/line_following/proportional_control_with_two_sensors.html

Uses equal wheel-speed targets while either sensor detects black; stops on loss.
Run with mpremote; Ctrl+C stops the motors. This does not change board main.py.
"""
from XRPLib.defaults import drivetrain, reflectance
import time

SWAP_LINE_SENSORS = True  # Matches the earlier experiments; verify physically.
WHITE_LEFT, BLACK_LEFT = 0.56, 0.95
WHITE_RIGHT, BLACK_RIGHT = 0.55, 0.95
BASE_SPEED = 12.0  # cm/s; equal targets using XRP encoder speed control
BLACK_THRESHOLD = 0.70
LOST_MS = 150
TEST_MS = 60000
POLL_MS = 20


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def readings():
    left, right = reflectance.get_left(), reflectance.get_right()
    if SWAP_LINE_SENSORS:
        left, right = right, left
    left = clamp((left - WHITE_LEFT) / (BLACK_LEFT - WHITE_LEFT), 0.0, 1.0)
    right = clamp((right - WHITE_RIGHT) / (BLACK_RIGHT - WHITE_RIGHT), 0.0, 1.0)
    return left, right


print('Starting in 3 seconds: place a sensor over the line; keep area clear')
time.sleep(3)
started = time.ticks_ms()
last_log = started
lost_since = None
last_measure = started
last_left_pos = drivetrain.get_left_encoder_position()
last_right_pos = drivetrain.get_right_encoder_position()
try:
    while time.ticks_diff(time.ticks_ms(), started) < TEST_MS:
        now = time.ticks_ms()
        left, right = readings()
        if max(left, right) < BLACK_THRESHOLD:
            # Stop immediately; only resume if the reading returns promptly.
            drivetrain.set_speed(0, 0)
            if lost_since is None:
                lost_since = now
            if time.ticks_diff(now, lost_since) >= LOST_MS:
                print('Line lost; stopping L:{:.2f} R:{:.2f}'.format(left, right))
                break
        else:
            lost_since = None
            # Narrow tape may be visible to only one sensor even when aligned.
            # Do not interpret that sensor difference as a turn request.
            drivetrain.set_speed(BASE_SPEED, BASE_SPEED)
            if time.ticks_diff(now, last_log) >= 500:
                left_pos = drivetrain.get_left_encoder_position()
                right_pos = drivetrain.get_right_encoder_position()
                elapsed = time.ticks_diff(now, last_measure) / 1000.0
                left_measured = (left_pos - last_left_pos) / elapsed
                right_measured = (right_pos - last_right_pos) / elapsed
                print('sensor L:{:.2f} R:{:.2f} | target L:{:.1f} R:{:.1f} | measured L:{:.1f} R:{:.1f} cm/s'.format(
                    left, right, BASE_SPEED, BASE_SPEED, left_measured, right_measured))
                last_left_pos, last_right_pos, last_measure = left_pos, right_pos, now
                last_log = now
        time.sleep_ms(POLL_MS)
finally:
    drivetrain.set_speed(0, 0)
    print('Motors stopped')
