"""Short, supervised proportional test for a narrow line and rear sensors.

Start aligned, with the line centered between sensors. Steering sign is an
unverified assumption; both-white can mean centered OR line lost.
"""
from XRPLib.defaults import drivetrain, reflectance, imu
import time

BASE_SPEED = 10.0       # cm/s, commanded in reverse so the sensor leads
KP = 3.0               # speed correction per unit of raw differential error
MAX_CORRECTION = 1.0   # cm/s per wheel
DEADBAND = 0.05
YAW_KP = 0.08          # cm/s correction per degree of yaw deviation
YAW_LIMIT = 0.5        # keep heading assist weaker than full line correction
YAW_DEADBAND = 0.5     # degrees
STEERING_SIGN = 1      # reverse after sensor-first test showed increasing error
POLL_MS = 20
TEST_MS = 90000
SATURATION_TIMEOUT_MS = 3000
RECOVERY_EFFORT = 0.18
RECOVERY_TIMEOUT_MS = 3000
RECOVERY_YAW_LIMIT = 12.0
RECOVERY_ERROR = 0.08
MAX_RECOVERIES = 3

def readings():
    # Same swapped labels as the user's existing logs.
    return reflectance.get_right(), reflectance.get_left()

def clamp(value, lower, upper):
    return max(lower, min(upper, value))

def recover(baseline, minimum_signal, direction):
    drivetrain.set_speed(0, 0)
    time.sleep_ms(150)
    started = time.ticks_ms()
    origin = imu.get_yaw()
    print('Recovery: searching toward last correction')
    try:
        while time.ticks_diff(time.ticks_ms(), started) < RECOVERY_TIMEOUT_MS:
            left, right = readings()
            error = (left - right) - baseline
            yaw_change = (imu.get_yaw() - origin + 180) % 360 - 180
            if left >= 0.70 and right >= 0.70:
                print('Recovery stopped: both sensors black')
                return False
            if abs(error) <= RECOVERY_ERROR and max(left, right) >= minimum_signal:
                print('Recovery candidate L:{:.2f} R:{:.2f} err:{:.2f} yaw:{:.1f}'.format(left, right, error, yaw_change))
                return True
            if abs(yaw_change) >= RECOVERY_YAW_LIMIT:
                print('Recovery stopped: yaw limit')
                return False
            drivetrain.set_effort(direction * RECOVERY_EFFORT, -direction * RECOVERY_EFFORT)
            time.sleep_ms(POLL_MS)
        print('Recovery stopped: search timed out')
        return False
    finally:
        drivetrain.set_effort(0, 0)

print('Sensor-first reverse test: align sensor end toward travel, tape centered.')
print('Keep still; starts in 3 seconds. Ctrl+C stops the motors.')
time.sleep(3)
try:
    # Remove stationary sensor offset, but only if initial placement is correct.
    left_sum = right_sum = 0.0
    for _ in range(25):
        left, right = readings()
        left_sum += left
        right_sum += right
        time.sleep_ms(POLL_MS)
    baseline = (left_sum - right_sum) / 25
    minimum_signal = max(0.42, max(left_sum, right_sum) / 25 - 0.05)
    print('Initial L-R reference: {:.2f}; driving'.format(baseline))
    start = time.ticks_ms()
    last_log = start
    left_pos = drivetrain.get_left_encoder_position()
    right_pos = drivetrain.get_right_encoder_position()
    initial_yaw = imu.get_yaw()
    print('Initial yaw reference: {:.1f} degrees'.format(initial_yaw))
    saturated_since = None
    recoveries = 0
    while time.ticks_diff(time.ticks_ms(), start) < TEST_MS:
        now = time.ticks_ms()
        left, right = readings()
        if left >= 0.70 and right >= 0.70:
            print('Both sensors black: stopping')
            break
        error = (left - right) - baseline
        if abs(error) <= DEADBAND:
            line_correction = 0.0
        else:
            line_correction = clamp(STEERING_SIGN * KP * error, -MAX_CORRECTION, MAX_CORRECTION)
        yaw_change = (imu.get_yaw() - initial_yaw + 180) % 360 - 180
        if abs(yaw_change) <= YAW_DEADBAND:
            yaw_correction = 0.0
        else:
            # Reverse driving: positive correction commands left less negative,
            # right more negative, producing negative yaw in the diagnostic.
            yaw_correction = clamp(YAW_KP * yaw_change, -YAW_LIMIT, YAW_LIMIT)
        correction = clamp(line_correction + yaw_correction, -MAX_CORRECTION, MAX_CORRECTION)
        if abs(correction) >= MAX_CORRECTION:
            if saturated_since is None:
                saturated_since = now
            elif time.ticks_diff(now, saturated_since) >= SATURATION_TIMEOUT_MS:
                if recoveries >= MAX_RECOVERIES:
                    print('Recovery limit reached; stopping')
                    break
                recoveries += 1
                if not recover(baseline, minimum_signal, 1 if correction > 0 else -1):
                    print('Could not confidently find line; stopping')
                    break
                saturated_since = None
                continue
        else:
            saturated_since = None
        # Reverse both wheel commands: travel direction changes, motors do not swap.
        left_target = -(BASE_SPEED - correction)
        right_target = -(BASE_SPEED + correction)
        drivetrain.set_speed(left_target, right_target)
        if time.ticks_diff(now, last_log) >= 500:
            next_left = drivetrain.get_left_encoder_position()
            next_right = drivetrain.get_right_encoder_position()
            elapsed = time.ticks_diff(now, last_log) / 1000.0
            measured_left = (next_left - left_pos) / elapsed
            measured_right = (next_right - right_pos) / elapsed
            print('raw L:{:.2f} R:{:.2f} err:{:.2f} line:{:.2f} yaw_corr:{:.2f} total:{:.2f} target L:{:.1f} R:{:.1f} measured L:{:.1f} R:{:.1f} cm/s yaw:{:.1f}'.format(
                left, right, error, line_correction, yaw_correction, correction, left_target, right_target,
                measured_left, measured_right, yaw_change))
            left_pos, right_pos = next_left, next_right
            last_log = now
        time.sleep_ms(POLL_MS)
finally:
    drivetrain.set_speed(0, 0)
    print('Motors stopped')
