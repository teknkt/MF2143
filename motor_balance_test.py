"""Run both motors at equal effort briefly for a supervised comparison."""
from XRPLib.defaults import drivetrain
import time

LEFT_EFFORT = 0.27
RIGHT_EFFORT = 0.30
print("Wheels clear of the ground. Starting in 3 seconds.")
time.sleep(3)
left_start = drivetrain.get_left_encoder_position()
right_start = drivetrain.get_right_encoder_position()
start = time.ticks_ms()
try:
    drivetrain.set_effort(LEFT_EFFORT, RIGHT_EFFORT)
    for _ in range(10):
        time.sleep(1)
        elapsed = time.ticks_diff(time.ticks_ms(), start) / 1000
        left = drivetrain.get_left_encoder_position() - left_start
        right = drivetrain.get_right_encoder_position() - right_start
        print("{:.1f}s  left: {:.2f} cm  right: {:.2f} cm".format(elapsed, left, right))
finally:
    drivetrain.set_effort(0, 0)
    print("Motors stopped")
