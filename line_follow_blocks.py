"""Discrete XRP line follower using encoder-limited steps and sensor confidence."""
from XRPLib.defaults import drivetrain, reflectance
import time

SWAP_LINE_SENSORS = True  # Verify against physical left/right.
# Provisional ranges from earlier calibration; verify on this floor and tape.
WHITE_LEFT, BLACK_LEFT = 0.56, 0.95
WHITE_RIGHT, BLACK_RIGHT = 0.55, 0.95
BLACK_MIN = 0.70
WHITE_MAX = 0.30
STRAIGHT_DISTANCE_CM = 1.0
LEFT_EFFORT, RIGHT_EFFORT = 0.27, 0.30
TURN_EFFORT = 0.22
TURN_PULSE_MS = 100
STEP_TIMEOUT_MS = 1500
UNCERTAIN_TIMEOUT_MS = 10000
POLL_MS = 20
INTERMEDIATE_DIRECTION_MARGIN = 0.05


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def read_darkness():
    left, right = reflectance.get_left(), reflectance.get_right()
    if SWAP_LINE_SENSORS:
        left, right = right, left
    left = clamp((left - WHITE_LEFT) / (BLACK_LEFT - WHITE_LEFT), 0.0, 1.0)
    right = clamp((right - WHITE_RIGHT) / (BLACK_RIGHT - WHITE_RIGHT), 0.0, 1.0)
    return left, right


def straight_step():
    left_start = drivetrain.get_left_encoder_position()
    right_start = drivetrain.get_right_encoder_position()
    start = time.ticks_ms()
    try:
        while True:
            left_distance = drivetrain.get_left_encoder_position() - left_start
            right_distance = drivetrain.get_right_encoder_position() - right_start
            # Stop each wheel separately when its encoder reaches the target.
            left_done = left_distance >= STRAIGHT_DISTANCE_CM
            right_done = right_distance >= STRAIGHT_DISTANCE_CM
            if left_done and right_done:
                return True
            if time.ticks_diff(time.ticks_ms(), start) >= STEP_TIMEOUT_MS:
                print("Straight step timed out; encoder cm L:{:.2f} R:{:.2f}".format(left_distance, right_distance))
                return False
            drivetrain.set_effort(0 if left_done else LEFT_EFFORT,
                                  0 if right_done else RIGHT_EFFORT)
            time.sleep_ms(POLL_MS)
    finally:
        drivetrain.set_effort(0, 0)


def turn_step(left_black):
    try:
        # Stop the wheel on the dark side; drive the light-side wheel slowly.
        drivetrain.set_effort(0, TURN_EFFORT) if left_black else drivetrain.set_effort(TURN_EFFORT, 0)
        time.sleep_ms(TURN_PULSE_MS)
    finally:
        drivetrain.set_effort(0, 0)


try:
    drivetrain.set_speed(0, 0)  # Disable XRP speed control before direct effort.
    print("Place robot on line; starting in 3 seconds")
    time.sleep(3)
    uncertain_since = None
    last_report = time.ticks_ms()
    while True:
        left, right = read_darkness()
        left_black, right_black = left >= BLACK_MIN, right >= BLACK_MIN
        left_white, right_white = left <= WHITE_MAX, right <= WHITE_MAX
        if left_black and right_black:
            uncertain_since = None
            print("STRAIGHT 1cm L:{:.2f} R:{:.2f}".format(left, right))
            if not straight_step():
                break
        elif left_black and right_white:
            uncertain_since = None
            print("TURN LEFT L:{:.2f} R:{:.2f}".format(left, right))
            turn_step(True)
        elif right_black and left_white:
            uncertain_since = None
            print("TURN RIGHT L:{:.2f} R:{:.2f}".format(left, right))
            turn_step(False)
        elif ((not left_black and not left_white) or (not right_black and not right_white)) and abs(left - right) > INTERMEDIATE_DIRECTION_MARGIN:
            uncertain_since = None
            left_darker = left > right
            print("INTERMEDIATE: TURN {} L:{:.2f} R:{:.2f}".format(
                "LEFT" if left_darker else "RIGHT", left, right))
            turn_step(left_darker)
        else:
            drivetrain.set_effort(0, 0)
            now = time.ticks_ms()
            if uncertain_since is None:
                uncertain_since = now
                print("UNCERTAIN: stopped; waiting up to 10 seconds")
            if time.ticks_diff(now, last_report) >= 1000:
                print("WAIT L:{:.2f} R:{:.2f}".format(left, right))
                last_report = now
            if time.ticks_diff(now, uncertain_since) >= UNCERTAIN_TIMEOUT_MS:
                print("Uncertain timeout: stopping")
                break
            time.sleep_ms(POLL_MS)
finally:
    drivetrain.set_effort(0, 0)
    print("Motors stopped")
