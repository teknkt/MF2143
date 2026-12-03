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
LEFT_EFFORT, RIGHT_EFFORT = 0.30, 0.30
TURN_EFFORT = 0.25
POLL_MS = 8  # Plus sensor reads and processing time.
DROP_TRIGGER = 0.12
HEADING_KP = 0.012
MAX_HEADING_CORRECTION = 0.08
HEADING_TOLERANCE = 5.0
POSITION_TOLERANCE_CM = 3.0
TURN_TIMEOUT_MS = 6000
DRIVE_TIMEOUT_MS = 15000
STEP_CM = 0.01  # 0.1 mm target; encoder resolution and coast limit accuracy.
STEP_TIMEOUT_MS = 2000
SCAN_HALF_DEGREES = 2.5
SCAN_TOLERANCE = 0.4
SCAN_EFFORT = 0.18
SCAN_TIMEOUT_MS = 5000
SCAN_THRESHOLD = 0.70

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


def follow_line():
    """Follow until stopped or line lost. One high sensor is enough."""
    if reference_yaw is None:
        raise RuntimeError("Call start_reference first")
    last_log = time.ticks_ms()
    try:
        while True:
            now = time.ticks_ms()
            x, y, yaw = track_pose()
            left, right = sensors()
            if max(left, right) < BLACK_MIN:
                stop()
                print("Line lost: stopping")
                return False
            else:
                # XRP's yaw sign follows the library's heading controller.
                correction = clamp(HEADING_KP * angle_diff(reference_yaw, yaw),
                                   -MAX_HEADING_CORRECTION, MAX_HEADING_CORRECTION)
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


def step_forward():
    """Move one short step; abort if neither sensor sees the line."""
    left_start = drivetrain.get_left_encoder_position()
    right_start = drivetrain.get_right_encoder_position()
    started = time.ticks_ms()
    try:
        while time.ticks_diff(time.ticks_ms(), started) < STEP_TIMEOUT_MS:
            track_pose()
            left, right = sensors()
            if max(left, right) < BLACK_MIN:
                print("Line lost during step")
                return False
            left_cm = drivetrain.get_left_encoder_position() - left_start
            right_cm = drivetrain.get_right_encoder_position() - right_start
            if (left_cm + right_cm) / 2.0 >= STEP_CM:
                return True
            drivetrain.set_effort(LEFT_EFFORT, RIGHT_EFFORT)
            time.sleep_ms(POLL_MS)
        print("Step timed out")
        return False
    finally:
        stop()
        track_pose()


def scan_leg(target, best_yaw, best_reading):
    """Sweep to target and record where either sensor reads darkest."""
    started = time.ticks_ms()
    try:
        while time.ticks_diff(time.ticks_ms(), started) < SCAN_TIMEOUT_MS:
            _, _, yaw = track_pose()
            left, right = sensors()
            reading = max(left, right)
            if reading > best_reading:
                best_yaw, best_reading = yaw, reading
            error = angle_diff(target, yaw)
            if abs(error) <= SCAN_TOLERANCE:
                return best_yaw, best_reading
            direction = 1 if error > 0 else -1
            drivetrain.set_effort(-direction * SCAN_EFFORT, direction * SCAN_EFFORT)
            time.sleep_ms(POLL_MS)
        raise RuntimeError("Scan timed out")
    finally:
        stop()
        track_pose()


def align_scan_yaw(target):
    """Use a tighter tolerance than the general return-to-reference turn."""
    started = time.ticks_ms()
    try:
        while time.ticks_diff(time.ticks_ms(), started) < SCAN_TIMEOUT_MS:
            _, _, yaw = track_pose()
            error = angle_diff(target, yaw)
            if abs(error) <= SCAN_TOLERANCE:
                return True
            direction = 1 if error > 0 else -1
            drivetrain.set_effort(-direction * SCAN_EFFORT, direction * SCAN_EFFORT)
            time.sleep_ms(POLL_MS)
        print("Scan alignment timed out")
        return False
    finally:
        stop()
        track_pose()


def startup_sweep():
    """Record raw sensor ranges during a +/-10 degree sweep, then return."""
    _, _, origin = track_pose()
    lows = [1.0, 1.0]
    highs = [0.0, 0.0]
    print("Startup sweep +/-10 degrees around yaw {:.2f}".format(origin))
    for target in (origin - 10.0, origin + 10.0, origin):
        started = time.ticks_ms()
        try:
            while time.ticks_diff(time.ticks_ms(), started) < SCAN_TIMEOUT_MS:
                _, _, yaw = track_pose()
                raw = [reflectance.get_left(), reflectance.get_right()]
                if SWAP_LINE_SENSORS:
                    raw.reverse()
                for i in range(2):
                    lows[i] = min(lows[i], raw[i])
                    highs[i] = max(highs[i], raw[i])
                error = angle_diff(target, yaw)
                if abs(error) <= SCAN_TOLERANCE:
                    break
                direction = 1 if error > 0 else -1
                drivetrain.set_effort(-direction * SCAN_EFFORT, direction * SCAN_EFFORT)
                time.sleep_ms(POLL_MS)
            else:
                print("Startup sweep timed out; stopping")
                return False
        finally:
            stop()
            track_pose()
    print("Observed raw ranges (low-high): L:{:.2f}-{:.2f} R:{:.2f}-{:.2f}".format(
        lows[0], highs[0], lows[1], highs[1]))
    print("Returning to line following; existing black/white calibration retained")
    return True


def follow_in_steps():
    """Drive while black is stable; scan only after a significant drop."""
    if reference_yaw is None:
        raise RuntimeError("Call start_reference first")
    peak = max(sensors())
    last_log = time.ticks_ms()
    try:
        while True:
            _, _, yaw = track_pose()
            left, right = sensors()
            reading = max(left, right)
            if reading < BLACK_MIN:
                print("Line lost: stopping L:{:.2f} R:{:.2f}".format(left, right))
                return False
            peak = max(peak, reading)
            if peak - reading < DROP_TRIGGER:
                drivetrain.set_effort(LEFT_EFFORT, RIGHT_EFFORT)
                now = time.ticks_ms()
                if time.ticks_diff(now, last_log) >= 1000:
                    print("DRIVE L:{:.2f} R:{:.2f} peak:{:.2f} yaw:{:.1f}".format(left, right, peak, yaw))
                    last_log = now
                time.sleep_ms(POLL_MS)
                continue
            stop()
            print("Reading dropped {:.2f}: scanning".format(peak - reading))
            scan_center = yaw
            best_yaw, best = scan_leg(scan_center - SCAN_HALF_DEGREES, None, -1.0)
            best_yaw, best = scan_leg(scan_center + SCAN_HALF_DEGREES, best_yaw, best)
            if best_yaw is None or best < SCAN_THRESHOLD:
                print("No confident black reading in scan; stopping")
                return False
            print("Strongest black {:.2f} at yaw {:.2f}".format(best, best_yaw))
            _, _, current_yaw = track_pose()
            # Reverse the correction relative to the heading after the scan.
            opposite_yaw = current_yaw - angle_diff(best_yaw, current_yaw)
            print("Reversing correction: current {:.2f}, target {:.2f}".format(current_yaw, opposite_yaw))
            if not align_scan_yaw(opposite_yaw):
                return False
            left, right = sensors()
            if max(left, right) < BLACK_MIN:
                print("Line no longer detected after alignment; stopping")
                return False
            print("Correction complete at yaw {:.2f}; short forward step L:{:.2f} R:{:.2f}".format(
                track_pose()[2], left, right))
            if not step_forward():
                return False
            left, right = sensors()
            if max(left, right) < BLACK_MIN:
                print("Line lost after correction step; stopping")
                return False
            peak = max(left, right)
    finally:
        stop()
        track_pose()


if __name__ == "__main__":
    print("Keep robot still and aligned on line during initialization; starting in 3 seconds")
    time.sleep(3)
    try:
        start_reference()
        if startup_sweep():
            follow_in_steps()
    finally:
        stop()
