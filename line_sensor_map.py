"""Motor-free raw reflectance mapping for the XRP narrow-line setup.

Manually slide the unpowered robot sideways over the tape, slowly and without
rotating it. These labels match the previous line follower's swapped labels.
"""
from XRPLib.defaults import drivetrain, reflectance
import time

drivetrain.set_effort(0, 0)
print('Motors off. Slide the robot sideways across the tape and back slowly.')
print('Labels match previous logs: L=get_right(), R=get_left().')
print('time_s,raw_L,raw_R')
start = time.ticks_ms()
try:
    while time.ticks_diff(time.ticks_ms(), start) < 30000:
        elapsed = time.ticks_diff(time.ticks_ms(), start) / 1000
        print('{:.1f},{:.2f},{:.2f}'.format(
            elapsed, reflectance.get_right(), reflectance.get_left()))
        time.sleep_ms(200)
finally:
    drivetrain.set_effort(0, 0)
    print('Done; motors stopped.')
