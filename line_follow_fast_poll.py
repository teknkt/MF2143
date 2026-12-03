"""Discrete XRP line follower using encoder-limited steps and sensor confidence."""
from XRPLib.defaults import drivetrain, reflectance
import time

SWAP_LINE_SENSORS = True  # Verify against physical left/right.
# Provisional ranges from earlier calibration; verify on this floor and tape.
WHITE_LEFT, BLACK_LEFT = 0.56, 0.95
WHITE_RIGHT, BLACK_RIGHT = 0.55, 0.95
BLACK_MIN = 0.70
WHITE_MAX = 0.30
STRAIGHT_DISTANCE_CM = 0.1
LEFT_EFFORT, RIGHT_EFFORT = 0.27, 0.30
MIN_TURN_EFFORT = 0.1
MAX_TURN_EFFORT = 0.7
TURN_GAIN = 0.35
BOOST_STEP = 0.01
ERROR_TOLERANCE = 0.01
TURN_PULSE_MS = 100
STEP_TIMEOUT_MS = 1500
UNCERTAIN_TIMEOUT_MS = 10000
POLL_MS = 10
CORRECTION_TIMEOUT_MS = 30000
UNCERTAIN_MARGIN = 0.05  # Smaller differences don't reliably identify a side.
last_motion = (0.0, 0.0)  # Last nonzero moving command, not the stop after a pulse.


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
    global last_motion
    left_start = drivetrain.get_left_encoder_position()
    right_start = drivetrain.get_right_encoder_position()
    start = time.ticks_ms()
    try:
        while True:
            left_dark, right_dark = read_darkness()
            if left_dark < BLACK_MIN or right_dark < BLACK_MIN:
                print("Straight interrupted L:{:.2f} R:{:.2f}".format(left_dark, right_dark))
                return True  # finally stops both wheels; outer loop chooses correction.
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
            if not left_done and not right_done:
                last_motion = (LEFT_EFFORT, RIGHT_EFFORT)
            time.sleep_ms(POLL_MS)
    finally:
        drivetrain.set_effort(0, 0)


def turn_step(left_black, difference, effort):
    global last_motion
    try:
        print("CONTROL difference:{:.3f} turn_effort:{:.3f} left_effort:{:.3f} right_effort:{:.3f}".format(
            difference, effort, 0.0 if left_black else effort, effort if left_black else 0.0))
        last_motion = (0.0, effort) if left_black else (effort, 0.0)
        drivetrain.set_effort(*last_motion)
        start = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), start) < TURN_PULSE_MS:
            left, right = read_darkness()
            # Stop if both are black, the preferred side changes, or the
            # difference becomes too small to choose a direction.
            if (left >= BLACK_MIN and right >= BLACK_MIN) or abs(left - right) <= UNCERTAIN_MARGIN or (left > right) != left_black:
                break
            time.sleep_ms(POLL_MS)
    finally:
        drivetrain.set_effort(0, 0)


try:
    drivetrain.set_speed(0, 0)  # Disable XRP speed control before direct effort.
    print("Place robot on line; starting in 3 seconds")
    time.sleep(3)
    uncertain_since = None
    correction_since = None
    previous_error = None
    previous_direction = None
    correction_boost = 0.0
    last_report = time.ticks_ms()
    while True:
        left, right = read_darkness()
        left_black, right_black = left >= BLACK_MIN, right >= BLACK_MIN
        left_white, right_white = left <= WHITE_MAX, right <= WHITE_MAX
        if left_black and right_black:
            uncertain_since = None
            correction_since = None
            previous_error = previous_direction = None
            correction_boost = 0.0
            print("STRAIGHT target:{:.1f}mm L:{:.2f} R:{:.2f}".format(STRAIGHT_DISTANCE_CM * 10, left, right))
            if not straight_step():
                break
        elif left_black != right_black:
            uncertain_since = None
            now = time.ticks_ms()
            if correction_since is None:
                correction_since = now
            if time.ticks_diff(now, correction_since) >= CORRECTION_TIMEOUT_MS:
                print("Correction timed out: stopping")
                break
            print("TURN {} L:{:.2f} R:{:.2f}".format("LEFT" if left_black else "RIGHT", left, right))
            difference = left - right
            magnitude = abs(difference)
            if previous_direction != left_black:
                correction_boost = 0.0
            elif previous_error is not None:
                if magnitude < previous_error - ERROR_TOLERANCE:
                    correction_boost = max(0.0, correction_boost - BOOST_STEP)
                else:
                    correction_boost = min(MAX_TURN_EFFORT - MIN_TURN_EFFORT, correction_boost + BOOST_STEP)
            effort = clamp(MIN_TURN_EFFORT + TURN_GAIN * magnitude + correction_boost, MIN_TURN_EFFORT, MAX_TURN_EFFORT)
            print("ADAPT previous:{} error:{:.3f} boost:{:.2f}".format(previous_error, magnitude, correction_boost))
            previous_error, previous_direction = magnitude, left_black
            turn_step(left_black, difference, effort)
        elif abs(left - right) > UNCERTAIN_MARGIN:
            now = time.ticks_ms()
            uncertain_since = None
            if correction_since is None:
                correction_since = now
            if time.ticks_diff(now, correction_since) >= CORRECTION_TIMEOUT_MS:
                print("Correction timed out: stopping")
                break
            left_higher = left > right
            print("UNCERTAIN: TURN {} L:{:.2f} R:{:.2f}".format("LEFT" if left_higher else "RIGHT", left, right))
            difference = left - right
            magnitude = abs(difference)
            if previous_direction != left_higher:
                correction_boost = 0.0
            elif previous_error is not None:
                if magnitude < previous_error - ERROR_TOLERANCE:
                    correction_boost = max(0.0, correction_boost - BOOST_STEP)
                else:
                    correction_boost = min(MAX_TURN_EFFORT - MIN_TURN_EFFORT, correction_boost + BOOST_STEP)
            effort = clamp(MIN_TURN_EFFORT + TURN_GAIN * magnitude + correction_boost, MIN_TURN_EFFORT, MAX_TURN_EFFORT)
            print("ADAPT previous:{} error:{:.3f} boost:{:.2f}".format(previous_error, magnitude, correction_boost))
            previous_error, previous_direction = magnitude, left_higher
            turn_step(left_higher, difference, effort)
        else:
            correction_since = None
            previous_error = previous_direction = None
            correction_boost = 0.0
            now = time.ticks_ms()
            if uncertain_since is None:
                uncertain_since = now
                print("UNCERTAIN: holding last effort L:{:.2f} R:{:.2f} for up to 10 seconds".format(*last_motion))
            if time.ticks_diff(now, last_report) >= 1000:
                print("WAIT L:{:.2f} R:{:.2f}".format(left, right))
                last_report = now
            if time.ticks_diff(now, uncertain_since) >= UNCERTAIN_TIMEOUT_MS:
                print("Uncertain timeout: stopping")
                break
            drivetrain.set_effort(*last_motion)
            time.sleep_ms(POLL_MS)
finally:
    drivetrain.set_effort(0, 0)
    print("Motors stopped")
