"""Straight-line following and approximate return to starting reference.

Call start_reference() while robot is still, aligned in desired travel direction,
with at least one sensor on black. Call track_pose() frequently during ALL other
movement, including tasks, and call stop() before handing motor control over.
return_to_reference() returns approximately to the starting axle position, then
verifies the line and heading. No wall sensing; supervise all motion.
"""
from XRPLib.defaults import drivetrain, reflectance, imu
import time
import math

SWAP_LINE_SENSORS = True
WHITE_LEFT, BLACK_LEFT = 0.56, 0.95
WHITE_RIGHT, BLACK_RIGHT = 0.55, 0.95
BLACK_MIN = 0.70
REACQUIRE_THRESHOLD = 0.78
REACQUIRE_CONFIRM_MS = 60
LOSS_CONFIRM_MS = 80
LEFT_EFFORT, RIGHT_EFFORT = 0.22, 0.24
PROBE_LEFT_EFFORT, PROBE_RIGHT_EFFORT = 0.18, 0.20
TURN_EFFORT = 0.25
POLL_MS = 8
HEADING_KP = 0.012
MAX_HEADING_CORRECTION = 0.08
LINE_STEERING_GAIN = 0.15  # Effort correction per unit normalized sensor difference.
MAX_COMBINED_CORRECTION = 0.20
LINE_STEERING_SIGN = 1  # Reverse if the physical test shows steering away.
HEADING_TOLERANCE = 5.0
POSITION_TOLERANCE_CM = 3.0
TURN_TIMEOUT_MS = 6000
DRIVE_TIMEOUT_MS = 15000
SWEEP_HALF_ANGLE = 2.5  # degrees on either side of loss heading
SWEEP_TOLERANCE = 0.4
SWEEP_EFFORT = 0.18
SWEEP_LEG_TIMEOUT_MS = 5000
PROBE_DISTANCE_CM = 1.0
STRAIGHT_STEP_CM = 1.0
STRAIGHT_STEP_TIMEOUT_MS = 2000
PROBE_TIMEOUT_MS = 2000

reference_yaw = None
x_cm = y_cm = 0.0
last_left = last_right = 0.0
last_yaw = 0.0


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def angle_diff(target, actual):
    return (target - actual + 180) % 360 - 180


def sensors():
    left, right = reflectance.get_left(), reflectance.get_right()
    if SWAP_LINE_SENSORS:
        left, right = right, left
    left = clamp((left - WHITE_LEFT) / (BLACK_LEFT - WHITE_LEFT), 0.0, 1.0)
    right = clamp((right - WHITE_RIGHT) / (BLACK_RIGHT - WHITE_RIGHT), 0.0, 1.0)
    return left, right


def stop():
    drivetrain.set_effort(0, 0)


def start_reference():
    """Record current heading and position. Robot must be still and aligned."""
    global reference_yaw, x_cm, y_cm, last_left, last_right, last_yaw
    drivetrain.set_speed(0, 0)
    left, right = sensors()
    if max(left, right) < BLACK_MIN:
        raise ValueError("Place at least one line sensor over black before starting")
    reference_yaw = imu.get_yaw()
    last_yaw = reference_yaw
    last_left = drivetrain.get_left_encoder_position()
    last_right = drivetrain.get_right_encoder_position()
    x_cm = y_cm = 0.0
    print("Reference saved: yaw {:.1f}; sensors L:{:.2f} R:{:.2f}".format(reference_yaw, left, right))


def track_pose():
    """Update relative axle position; call frequently while moving in any mode."""
    global x_cm, y_cm, last_left, last_right, last_yaw
    if reference_yaw is None:
        raise RuntimeError("Call start_reference first")
    left = drivetrain.get_left_encoder_position()
    right = drivetrain.get_right_encoder_position()
    yaw = imu.get_yaw()
    distance = ((left - last_left) + (right - last_right)) / 2.0
    mid_yaw = last_yaw + angle_diff(yaw, last_yaw) / 2.0
    angle = math.radians(mid_yaw - reference_yaw)
    x_cm += distance * math.cos(angle)
    y_cm += distance * math.sin(angle)
    last_left, last_right, last_yaw = left, right, yaw
    return x_cm, y_cm, yaw


def sweep_leg(target_yaw):
    """Return detected yaw, or None at target; raise on timeout."""
    started = time.ticks_ms()
    detected_since = None
    try:
        while time.ticks_diff(time.ticks_ms(), started) < SWEEP_LEG_TIMEOUT_MS:
            _, _, yaw = track_pose()
            left, right = sensors()
            now = time.ticks_ms()
            if max(left, right) >= REACQUIRE_THRESHOLD:
                stop()
                if detected_since is None:
                    detected_since = now
                if time.ticks_diff(now, detected_since) >= REACQUIRE_CONFIRM_MS:
                    print("Line confirmed during sweep at yaw {:.2f}".format(yaw))
                    return yaw
                time.sleep_ms(POLL_MS)
                continue
            detected_since = None
            error = angle_diff(target_yaw, yaw)
            if abs(error) <= SWEEP_TOLERANCE:
                return None
            direction = 1 if error > 0 else -1
            drivetrain.set_effort(-direction * SWEEP_EFFORT, direction * SWEEP_EFFORT)
            time.sleep_ms(POLL_MS)
        raise RuntimeError("Sweep leg timed out; stopping")
    finally:
        stop()
        track_pose()


def scan_leg(target_yaw, best_yaw, best_reading):
    """Sweep to an endpoint, remembering the strongest black reading."""
    started = time.ticks_ms()
    try:
        while time.ticks_diff(time.ticks_ms(), started) < SWEEP_LEG_TIMEOUT_MS:
            _, _, yaw = track_pose()
            left, right = sensors()
            darkness = max(left, right)
            if darkness >= REACQUIRE_THRESHOLD and darkness > best_reading:
                best_yaw, best_reading = yaw, darkness
            error = angle_diff(target_yaw, yaw)
            if abs(error) <= SWEEP_TOLERANCE:
                return best_yaw, best_reading
            direction = 1 if error > 0 else -1
            drivetrain.set_effort(-direction * SWEEP_EFFORT, direction * SWEEP_EFFORT)
            time.sleep_ms(POLL_MS)
        raise RuntimeError("Sweep leg timed out; stopping")
    finally:
        stop()
        track_pose()


def reacquire_line(center):
    """Scan around the original loss heading and align to the best reading."""
    stop()
    print("Line lost: scanning +/- {:.1f} degrees from yaw {:.2f}".format(SWEEP_HALF_ANGLE, center))
    found, best = scan_leg(center - SWEEP_HALF_ANGLE, None, -1.0)
    found, best = scan_leg(center + SWEEP_HALF_ANGLE, found, best)
    if found is None:
        print("No line detected during sweep; stopping")
        return None
    # Correct for any coasting after the detection sample.
    started = time.ticks_ms()
    try:
        while time.ticks_diff(time.ticks_ms(), started) < SWEEP_LEG_TIMEOUT_MS:
            _, _, yaw = track_pose()
            error = angle_diff(found, yaw)
            if abs(error) <= SWEEP_TOLERANCE:
                stop()
                left, right = sensors()
                if max(left, right) >= REACQUIRE_THRESHOLD:
                    print("Reacquired yaw {:.2f}; resuming".format(found))
                    return found
                print("Line lost again after alignment; stopping")
                return None
            direction = 1 if error > 0 else -1
            drivetrain.set_effort(-direction * SWEEP_EFFORT, direction * SWEEP_EFFORT)
            time.sleep_ms(POLL_MS)
        print("Sweep alignment timed out")
        return None
    finally:
        stop()
        track_pose()


def probe_forward():
    """Drive up to 1 cm, stopping immediately if the line is lost."""
    start_left = drivetrain.get_left_encoder_position()
    start_right = drivetrain.get_right_encoder_position()
    started = time.ticks_ms()
    try:
        while time.ticks_diff(time.ticks_ms(), started) < PROBE_TIMEOUT_MS:
            track_pose()
            left, right = sensors()
            if max(left, right) < BLACK_MIN:
                print("Line lost during forward probe; sweeping again")
                return False
            left_cm = drivetrain.get_left_encoder_position() - start_left
            right_cm = drivetrain.get_right_encoder_position() - start_right
            if (left_cm + right_cm) / 2.0 >= PROBE_DISTANCE_CM:
                print("Forward probe complete")
                return True
            drivetrain.set_effort(PROBE_LEFT_EFFORT, PROBE_RIGHT_EFFORT)
            time.sleep_ms(POLL_MS)
        print("Forward probe timed out; stopping")
        return None
    finally:
        stop()
        track_pose()


def follow_line():
    """Follow until stopped or line lost. One high sensor is enough."""
    if reference_yaw is None:
        raise RuntimeError("Call start_reference first")
    last_log = time.ticks_ms()
    lost_since = None
    travel_yaw = reference_yaw
    step_start = None
    step_encoders = None
    try:
        while True:
            now = time.ticks_ms()
            x, y, yaw = track_pose()
            left, right = sensors()
            if max(left, right) < BLACK_MIN:
                stop()
                step_start = None
                step_encoders = None
                if lost_since is None:
                    lost_since = now
                if time.ticks_diff(now, lost_since) >= LOSS_CONFIRM_MS:
                    _, _, loss_yaw = track_pose()
                    while True:
                        found_yaw = reacquire_line(loss_yaw)
                        if found_yaw is None:
                            return False
                        travel_yaw = found_yaw
                        probe_result = probe_forward()
                        if probe_result is None:
                            return False
                        # Repeat the same fixed-angle scan after every probe.
            else:
                lost_since = None
                if step_start is None:
                    step_start = now
                    step_encoders = (drivetrain.get_left_encoder_position(), drivetrain.get_right_encoder_position())
                distance = ((drivetrain.get_left_encoder_position() - step_encoders[0]) +
                            (drivetrain.get_right_encoder_position() - step_encoders[1])) / 2.0
                if distance >= STRAIGHT_STEP_CM:
                    stop()
                    step_start = None
                    step_encoders = None
                    time.sleep_ms(POLL_MS)
                    continue
                if time.ticks_diff(now, step_start) >= STRAIGHT_STEP_TIMEOUT_MS:
                    print("Straight step timed out; stopping")
                    return False
                # XRP's yaw sign follows the library's heading controller.
                heading_correction = clamp(HEADING_KP * angle_diff(travel_yaw, yaw),
                                           -MAX_HEADING_CORRECTION, MAX_HEADING_CORRECTION)
                line_correction = LINE_STEERING_SIGN * LINE_STEERING_GAIN * (left - right)
                correction = clamp(heading_correction + line_correction,
                                   -MAX_COMBINED_CORRECTION, MAX_COMBINED_CORRECTION)
                drivetrain.set_effort(clamp(LEFT_EFFORT - correction, 0, 1),
                                      clamp(RIGHT_EFFORT + correction, 0, 1))
            if time.ticks_diff(now, last_log) >= 1000:
                print("line L:{:.2f} R:{:.2f} yaw:{:.1f} x:{:.1f} y:{:.1f}".format(left, right, yaw, x, y))
                last_log = now
            time.sleep_ms(POLL_MS)
    finally:
        stop()
        track_pose()


def turn_to_yaw(target):
    start = time.ticks_ms()
    try:
        while time.ticks_diff(time.ticks_ms(), start) < TURN_TIMEOUT_MS:
            _, _, yaw = track_pose()
            error = angle_diff(target, yaw)
            if abs(error) <= HEADING_TOLERANCE:
                return True
            # Positive heading error uses the XRP library's turn sign convention.
            direction = 1 if error > 0 else -1
            drivetrain.set_effort(-direction * TURN_EFFORT, direction * TURN_EFFORT)
            time.sleep_ms(POLL_MS)
        print("Heading turn timed out")
        return False
    finally:
        stop()
        track_pose()


def return_to_reference():
    """Return to initial axle position, align to initial yaw, verify black."""
    if reference_yaw is None:
        raise RuntimeError("Call start_reference first")
    stop()
    x, y, _ = track_pose()
    distance = math.sqrt(x * x + y * y)
    if distance > POSITION_TOLERANCE_CM:
        # Heading convention and encoder signs must be verified on this robot.
        target = reference_yaw + math.degrees(math.atan2(-y, -x))
        if not turn_to_yaw(target):
            return False
        start = time.ticks_ms()
        try:
            while time.ticks_diff(time.ticks_ms(), start) < DRIVE_TIMEOUT_MS:
                x, y, yaw = track_pose()
                if math.sqrt(x * x + y * y) <= POSITION_TOLERANCE_CM:
                    break
                error = angle_diff(target, yaw)
                correction = clamp(HEADING_KP * error, -MAX_HEADING_CORRECTION, MAX_HEADING_CORRECTION)
                drivetrain.set_effort(clamp(LEFT_EFFORT - correction, 0, 1),
                                      clamp(RIGHT_EFFORT + correction, 0, 1))
                time.sleep_ms(POLL_MS)
            else:
                print("Return drive timed out")
                return False
        finally:
            stop()
            track_pose()
    if not turn_to_yaw(reference_yaw):
        return False
    left, right = sensors()
    found = max(left, right) >= BLACK_MIN
    print("Return verification: line={} L:{:.2f} R:{:.2f}".format(found, left, right))
    return found


if __name__ == "__main__":
    print("Keep robot still and aligned on line during initialization; starting in 3 seconds")
    time.sleep(3)
    try:
        start_reference()
        follow_line()
    finally:
        stop()
