"""Short, supervised proportional test for a narrow line and rear sensors.

Start aligned, with the line centered between sensors. Steering sign is an
unverified assumption; both-white can mean centered OR line lost.
"""
from XRPLib.defaults import drivetrain, reflectance, imu
import time

BASE_SPEED = 8.0       # cm/s; modest increase from the tested 7 cm/s target
KP = 3.0               # speed correction per unit of raw differential error
MAX_CORRECTION = 1.0   # cm/s per wheel
DEADBAND = 0.05
STEERING_SIGN = -1     # reversed experimentally after right reading increased
POLL_MS = 20

def readings():
    # Same swapped labels as the user's existing logs.
    return reflectance.get_right(), reflectance.get_left()

def clamp(value, lower, upper):
    return max(lower, min(upper, value))

print('Center tape between rear sensors and keep robot still; starting in 3 seconds')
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
    print('Initial L-R reference: {:.2f}; driving'.format(baseline))
    start = time.ticks_ms()
    last_log = start
    left_pos = drivetrain.get_left_encoder_position()
    right_pos = drivetrain.get_right_encoder_position()
    initial_yaw = imu.get_yaw()
    while True:
        now = time.ticks_ms()
        left, right = readings()
        if left >= 0.70 and right >= 0.70:
            print('Both sensors black: stopping')
            break
        error = (left - right) - baseline
        if abs(error) <= DEADBAND:
            correction = 0.0
        else:
            correction = clamp(STEERING_SIGN * KP * error, -MAX_CORRECTION, MAX_CORRECTION)
        left_target = BASE_SPEED - correction
        right_target = BASE_SPEED + correction
        drivetrain.set_speed(left_target, right_target)
        if time.ticks_diff(now, last_log) >= 500:
            next_left = drivetrain.get_left_encoder_position()
            next_right = drivetrain.get_right_encoder_position()
            elapsed = time.ticks_diff(now, last_log) / 1000.0
            measured_left = (next_left - left_pos) / elapsed
            measured_right = (next_right - right_pos) / elapsed
            yaw_change = (imu.get_yaw() - initial_yaw + 180) % 360 - 180
            print('raw L:{:.2f} R:{:.2f} err:{:.2f} correction:{:.2f} target L:{:.1f} R:{:.1f} measured L:{:.1f} R:{:.1f} cm/s yaw:{:.1f}'.format(
                left, right, error, correction, left_target, right_target,
                measured_left, measured_right, yaw_change))
            left_pos, right_pos = next_left, next_right
            last_log = now
        time.sleep_ms(POLL_MS)
finally:
    drivetrain.set_speed(0, 0)
    print('Motors stopped')
