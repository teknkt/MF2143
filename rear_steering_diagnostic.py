"""Short, supervised floor test of XRP speed targets, yaw and rear sensors."""
from XRPLib.defaults import drivetrain, reflectance, imu
import time

def pulse(label, left_target, right_target):
    drivetrain.set_speed(0, 0)
    time.sleep_ms(500)
    left0 = drivetrain.get_left_encoder_position()
    right0 = drivetrain.get_right_encoder_position()
    yaw0 = imu.get_yaw()
    start = time.ticks_ms()
    print('{}: targets L:{:.1f} R:{:.1f}'.format(label, left_target, right_target))
    try:
        drivetrain.set_speed(left_target, right_target)
        while time.ticks_diff(time.ticks_ms(), start) < 3000:
            time.sleep_ms(20)
    finally:
        drivetrain.set_speed(0, 0)
    elapsed = time.ticks_diff(time.ticks_ms(), start) / 1000
    dl = drivetrain.get_left_encoder_position() - left0
    dr = drivetrain.get_right_encoder_position() - right0
    dyaw = (imu.get_yaw() - yaw0 + 180) % 360 - 180
    print('{} result: avg L:{:.1f} R:{:.1f} cm/s, yaw change:{:.1f} deg, raw L:{:.2f} R:{:.2f}'.format(
        label, dl / elapsed, dr / elapsed, dyaw,
        reflectance.get_right(), reflectance.get_left()))

print('Floor test: three 3-second forward/turn pulses. Clear at least 2 m.')
print('Place centered and aligned on tape; watch the REAR sensor movement.')
print('Starting in 3 seconds; Ctrl+C stops motors.')
time.sleep(3)
try:
    pulse('STRAIGHT', 8, 8)
    pulse('LEFT SLOWER', 6.5, 9.5)
    pulse('RIGHT SLOWER', 9.5, 6.5)
finally:
    drivetrain.set_speed(0, 0)
    print('Motors stopped')
